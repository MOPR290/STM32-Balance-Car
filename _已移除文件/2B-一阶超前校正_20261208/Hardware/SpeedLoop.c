#include "stm32f10x.h"                  // Device header
#include "CurrentLoop.h"
#include "SpeedLoop.h"

/*================== 速度环：测速 + PI + 一阶超前校正 ==================
  一、环路结构
      速度环 50ms 一拍 -> 输出 CurRefL/CurRefR（mA） -> 20kHz 电流环跟踪 -> PWM
      两轮各一套控制器，积分器各自独立，一个轮子受阻不会拖另一个。

  二、被控对象
      电流环带宽 331Hz，远高于速度环 0.3Hz 量级，可当理想电流源看：
          i 指令 -> 实际电流，增益 1
      机械部分（实测 τm=0.2s、Ce_out=0.008395V/rpm、Ra=2.15Ω）：
          n(s)/i(s) = A/s，  A = Ra/(τm·Ce_out) = 1.280 rpm/(s·mA)
      即“多给 1mA 就多 1.28rpm/s 的加速度”，积分型对象。

  三、为什么加一阶超前
      积分型对象的开环相位是 -180°，本来就不缺相位；问题在于 50ms 采样
      + 测速窗平均 + 一拍计算延迟，这几项把相位往下压了约 60°。
      PI 的零点 ωz = Ki/Kp = 2.40rad/s(0.382Hz) 离穿越频率 0.355Hz 太近，
      超前峰值没落在刀刃上，实测 PM 只有 31.6°、超调 19.8%。
      串一阶超前把穿越频率抬到 0.61Hz，PM 回到 58.5°，超调降到 13% 量级。

  四、校正器参数
      H(s) = (alpha·T·s + 1) / (T·s + 1)，alpha = 2.5，T = 0.4s
      零点 1/(alpha·T)=0.159Hz，极点 1/T=0.398Hz，高频增益 2.5 倍
      Tustin 离散（Ts=0.05s）：
          a0=0.85  a1=-0.75  b0=2.05  b1=-1.95
          y[n] = (b0·u[n] + b1·u[n-1] - a1·y[n-1]) / a0
               = 2.4118·u[n] - 2.2941·u[n-1] + 0.8824·y[n-1]
      Q12：B0=9879、B1=-9397、A1=3614；稳态增益 (9879-9397)/(4096-3614)=1.000

  五、为什么 PI 和校正器合并实现，而不是串一个独立的校正器
      校正器串在 MyPID 后面时，瞬时增益 2.41 倍：PI 输出顶到 1200mA，
      校正器要输出 2890mA 被裁回 1200，而 MyPID 认为“没饱和”，积分继续
      爬，反向时退不回来（就是 0->1400rpm 冲到 1501rpm 那个老问题）。
      合并后只在末端限一次幅，饱和判据同时看 u 和 y，同向才冻结积分。

  六、输出限幅
      ±CL_REF_MAX(1200mA)，与电流环指令上限一致。

  七、代价（要知道）
      - 测速量化 1LSB=2.94rpm 被放大 2.5 倍，电流指令抖动约 9mA
      - 增益裕度由 22dB 降到 17dB，比纯 PI 紧
      - 再往上加 alpha 收益迅速变小，alpha=3 只多降 2 个点，GM 掉到 13dB
  ========================================================================*/
#define SL_Q			12						//速度环系数的定点小数位数
#define SL_KP_Q12		5000					//Kp，Q12，单位mA/rpm
#define SL_KI_Q12		600						//Ki*Ts，Q12，单位mA/rpm每拍
#define SL_OUT_MAX		CL_REF_MAX				//输出上限，即电流环指令上限，mA

/*一阶超前校正的离散系数，Q12；改 alpha/T 后按文件头第四节重算*/
#define SL_LEAD_B0_Q12	9879					//+2.4118，u[n]系数
#define SL_LEAD_B1_Q12	(-9397)					//-2.2941，u[n-1]系数
#define SL_LEAD_A1_Q12	3614					//+0.8824，y[n-1]系数

#define SL_FILT_SHIFT	3						//前馈用转速的平滑系数，1/8，即τ=8ms


volatile int16_t SpdActL, SpdActR;			//实测转速，输出轴rpm（1LSB=1rpm），50ms刷新
volatile int16_t SpdRefL, SpdRefR;
volatile int32_t SpdFiltL, SpdFiltR;		//平滑后的转速，Q4（1/16 rpm），给反电动势前馈
volatile uint8_t SpdLoopEn;					//1=速度环运行，输出写电流环目标；0=不干预

/*PI + 超前校正的状态，两轮各一份*/
typedef struct
{
	int32_t Integ;			//PI 积分器，mA
	int32_t U1;				//上一拍 PI 输出（已限幅），mA
	int32_t Y1;				//上一拍校正器输出（已限幅），mA
} SpdCtrl_t;

static SpdCtrl_t CtrlSpdL, CtrlSpdR;

/**
  * 函    数：控制器状态清零
  * 参    数：c 控制器状态
  * 返 回 值：无
  * 说    明：积分器与校正器的两个历史值都要清，否则上一轮的残留会
  *           直接经校正器推一个电流出去
  */
static void SpdCtrl_Reset(SpdCtrl_t *c)
{
	c->Integ = 0;
	c->U1 = 0;
	c->Y1 = 0;
}

/**
  * 函    数：一拍 PI + 一阶超前
  * 参    数：c 控制器状态；Ref 目标转速rpm；Act 实测转速rpm
  * 返 回 值：电流指令mA，已限幅到±SL_OUT_MAX
  * 说    明：u = Kp·e + Integ，y = 校正器(u)，末端限幅一次；
  *           输出顶住且误差还在往同方向推时冻结积分，防止退饱和迟滞
  */
static int16_t SpdCtrl_Step(SpdCtrl_t *c, int16_t Ref, int16_t Act)
{
	int32_t e = (int32_t)Ref - (int32_t)Act;
	int32_t u, y;
	uint8_t Sat = 0;						//0=没饱和，1=顶上限，2=顶下限

	u = ((SL_KP_Q12 * e) >> SL_Q) + c->Integ;
	if (u > SL_OUT_MAX)			{u = SL_OUT_MAX;	Sat = 1;}
	else if (u < -SL_OUT_MAX)	{u = -SL_OUT_MAX;	Sat = 2;}

	/*校正器用限幅后的 u，历史值也用限幅后的，内部状态才不会发散*/
	y = (SL_LEAD_B0_Q12 * u + SL_LEAD_B1_Q12 * c->U1
	     + SL_LEAD_A1_Q12 * c->Y1) >> SL_Q;
	if (y > SL_OUT_MAX)			{y = SL_OUT_MAX;	Sat = 1;}
	else if (y < -SL_OUT_MAX)	{y = -SL_OUT_MAX;	Sat = 2;}

	/*条件积分：只要有一个环节顶住且误差同向，就不累加*/
	if (!((Sat == 1 && e > 0) || (Sat == 2 && e < 0)))
	{
		c->Integ += (SL_KI_Q12 * e) >> SL_Q;
		if (c->Integ > SL_OUT_MAX)			c->Integ = SL_OUT_MAX;
		else if (c->Integ < -SL_OUT_MAX)	c->Integ = -SL_OUT_MAX;
	}

	c->U1 = u;
	c->Y1 = y;

	return (int16_t)y;
}

/**
  * 函    数：测速模块初始化
  * 参    数：无
  * 返 回 值：无
  * 说    明：清变量与控制器状态；上电后第一拍测速就会写入真实值
  */
void SpeedLoop_Init(void)
{
	SpdCtrl_Reset(&CtrlSpdL);
	SpdCtrl_Reset(&CtrlSpdR);

	SpdLoopEn = 0;
	SpdRefL = 0;
	SpdRefR = 0;
	SpdActL = 0;
	SpdActR = 0;
	SpdFiltL = 0;
	SpdFiltR = 0;
}

/**
  * 函    数：速度环使能/关闭
  * 参    数：En 1=速度环接管电流指令，0=放手（电流指令由主循环按键给出）
  * 返 回 值：无
  * 说    明：0->1 的瞬间清积分与校正器历史，并把平滑转速锚到当前实测值，
  *           否则上次残留的积分或校正器状态会直接推一个电流出去
  */
void SpeedLoop_SetEnable(uint8_t En)
{
	if (En)
	{
		if (!SpdLoopEn)
		{
			SpdCtrl_Reset(&CtrlSpdL);
			SpdCtrl_Reset(&CtrlSpdR);
			SpdFiltL = (int32_t)SpdActL << 4;
			SpdFiltR = (int32_t)SpdActR << 4;
			SpdLoopEn = 1;
		}
	}
	else
	{
		SpdLoopEn = 0;
	}
}

/**
  * 函    数：转速换算节拍，每50ms一次
  * 参    数：EncL / EncR 编码器这段时间的增量（计数）
  * 返 回 值：无
  * 说    明：只更新转速，不碰电流指令
  */
void SpeedRPM_Update(int16_t EncL, int16_t EncR)
{
	SpdActL = (int16_t)(((int32_t)EncL * SL_ENC_TO_RPM_Q12) >> SL_Q);
	SpdActR = (int16_t)(((int32_t)EncR * SL_ENC_TO_RPM_Q12) >> SL_Q);
}

/**
  * 函    数：速度环节拍，每50ms一次
  * 参    数：EncL / EncR 编码器这段时间的增量（计数）
  * 返 回 值：无
  * 说    明：先由增量算出转速，再做 PI + 一阶超前；
  *           使能时输出直接写电流环目标 CurRefL/CurRefR（mA），
  *           不使能时不写，让主循环的按键指令照常生效
  */
void SpeedLoop_Update(int16_t EncL, int16_t EncR)
{
	SpeedRPM_Update(EncL, EncR);

	if (SpdLoopEn)
	{
		CurRefL = SpdCtrl_Step(&CtrlSpdL, SpdRefL, SpdActL);
		CurRefR = SpdCtrl_Step(&CtrlSpdR, SpdRefR, SpdActR);
	}
}

/**
  * 函    数：转速平滑，每1ms一次
  * 参    数：无
  * 返 回 值：无
  * 说    明：一阶低通，把50ms的台阶摊开，供20kHz电流环算反电动势前馈
  */
void SpeedLoop_FilterTick(void)
{
	SpdFiltL += (((int32_t)SpdActL << 4) - SpdFiltL) >> SL_FILT_SHIFT;
	SpdFiltR += (((int32_t)SpdActR << 4) - SpdFiltR) >> SL_FILT_SHIFT;
}
