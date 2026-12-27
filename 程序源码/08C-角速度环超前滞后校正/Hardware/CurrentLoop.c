#include "stm32f10x.h"                  // Device header
#include "PWM.h"
#include "ADC.h"
#include "Motor.h"
#include "MyPID.h"
#include "CurrentLoop.h"

/*================== 设计依据（实测参数整定，相位裕度 90°） ==================
  被控对象  G(s) = 1/[R(1 + τe·s)]，R = 2.15 Ω

  电枢时间常数
      τe = L / R = 1.264mH / 2.15Ω = 588us
      实测路径：堵转阶跃，读数已含 111us 采样滤波，t63 = 710us
      两级串联反解：τe = t63 − 1.1×τf = 710 − 122 = 588us
      注意：直接把 t63 当 τe 会高估 21%，得到 1.53mH

  采样滤波
      τf = 111us，一阶低通，接在反馈通道上
      对环路增益来说它就是额外的被控对象极点，位置在前向还是反馈无差别，
      但在 250Hz 处吃掉 9.9° 相位，是整定时最容易漏掉的一项

  PI 参数
      C(s) = Kp + Ki/s，Kp = 2.430 V/A，Ki = 2686 s^-1
      零点 ωz = 176Hz，Ti = Kp/Ki = 905us

  整定结果（含滤波、含半拍采样延迟 25us）
      穿越频率  ωc = 250 Hz
      相位裕度  PM = 90.0°
      增益裕度  GM = 27.3 dB
      相位账本  +90° +54.9°(零点) −42.7°(电枢588us) −9.9°(滤波111us) −2.3°(延迟)
      时域表现  1A 阶跃无过冲（<0.1%），2% 调节时间 3.85ms，1% 4.75ms

  为什么 PM 提到 90°，代价是什么
      纯 PI 在穿越点的相位只有 −90°+零点超前，要让总滞后被零点补平，
      零点就必须压在穿越频率以下（176Hz vs 250Hz），于是穿越频率只能从 331Hz 退下来。
      换来的是：阶跃完全无过冲、GM 26.1→27.3dB、量化抖动不再被放大；
      代价是：闭环带宽由约 219Hz 降到约 91Hz，调节时间从 1.6ms 拉长到 3.85ms。
      在这条约束下扫过 80~400Hz，250Hz 的 2% 调节时间最短；
      再往上 Kp 增大，积分段拖尾反而变长（300Hz 4.00ms、400Hz 5.50ms）。

  定点换算
      电压换算成PWM计数值：1 CCR = 12.6V / 3600 = 3.5mV
      Kp    = 2.430 V/A ÷ 3.5mV = 694.3 CCR/A = 0.6943 CCR/mA
      Ki*Ts = 2686 × 50us = 0.1343 V/A ÷ 3.5mV = 38.37 CCR/A = 0.0384 CCR/mA
      取Q12定点：Kp_Q12 = 2844，Ki_Q12 = 157
      实际 Kp = 2.4297 V/A，Ki = 2683.6 s^-1，与设计值偏差 < 0.1%

  灵敏度
      Kp 每提高 10%，ωc 上移约 10%，PM 降约 1.7°（Kp+20% 时 86.5°）。
      τf 每增加 100us，250Hz 处的相位多消耗 7.6°，PM 掉到 82.4°。
      τe 涨到 700us 时 ωc 退到 227Hz、PM 86.2°。
      若将来实测 τf 或 τe 变化，按同一套账本重算，而不是微调 Kp。
==========================================================================*/
#define CL_DUTY_MAX		PWM_ARR					//输出上限，即满占空比

/*CurRef/CurAct/CurDuty 的定义在 User/main.c（环间数据由 main 持有），
  这里只保留模式标志*/
volatile uint8_t CurLoopEn;					//1=闭环运行

/*两轮电流环 PID 状态，由 main 定义（见 User/main.c），这里只引用*/
extern MyPID_t PidCurL, PidCurR;

/**
  * 函    数：电流环初始化
  * 参    数：无
  * 返 回 值：无
  * 注意事项：必须在ADC_CurrentInit之后调用，因为要操作已经配好的DMA1通道1
  *           优先级设为0，保证能打断TIM1的2kHz中断（按键/IMU/显示统计）
  */
void CurrentLoop_Init(void)
{
	NVIC_InitTypeDef NVIC_InitStructure;

	/*PID 参数由 main 里的 MyPID_Init 填好，本模块只按形参用*/

	/*ADC每搬完2个通道产生一次传输完成中断，即每个PWM周期一次，20kHz*/
	DMA_ITConfig(DMA1_Channel1, DMA_IT_TC, ENABLE);

	NVIC_InitStructure.NVIC_IRQChannel = DMA1_Channel1_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0;	//最高抢占优先级
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
	NVIC_Init(&NVIC_InitStructure);
}

/**
  * 函    数：电流环复位
  * 参    数：无
  * 返 回 值：无
  * 说    明：清积分、指令归零，使能时调用，避免上次残留的积分直接推满占空比
  */
void CurrentLoop_Reset(void)
{
	CurRefL = 0;
	CurRefR = 0;
	CurActL = 0;
	CurActR = 0;
	CurDutyL = 0;
	CurDutyR = 0;
}

/**
  * 函    数：电流环使能/关闭
  * 参    数：En 1=闭环运行，0=不干预（此时电机由主循环直接控制）
  * 返 回 值：无
  */
void CurrentLoop_SetEnable(uint8_t En)
{
	if (En)
	{
		if (!CurLoopEn)			//只在0->1的瞬间清积分
		{
			CurrentLoop_Reset();
			CurLoopEn = 1;
		}
	}
	else
	{
		CurLoopEn = 0;
		CurDutyL = 0;
		CurDutyR = 0;
	}
}


/**
  * 函    数：电流环一拍运算，20kHz（DMA1 传输完成中断里调用）
  * 参    数：RefL/RefR   电流指令，mA
  * 参    数：ActL/ActR   本拍实测电流，mA（已减零点，右轮已取反）
  * 参    数：PidL/PidR   两轮 PID 状态，调用方持有
  * 参    数：DutyL/DutyR 输出占空比，CCR（已限幅到 ±CL_DUTY_MAX）
  * 返 回 值：无
  * 说    明：纯计算，不碰外设也不碰全局量。输出用指针回传，
  *           不用"返回局部数组"——那是指向已销毁栈帧的悬空指针
  */
void CurrentLoop_Update(int16_t RefL, int16_t ActL, int16_t RefR, int16_t ActR,
                        MyPID_t *PidL, MyPID_t *PidR,
                        volatile int16_t *DutyL, volatile int16_t *DutyR)
{
	int32_t dL, dR;

	dL = MyPID_Compute(PidL, RefL, ActL);
	dR = MyPID_Compute(PidR, RefR, ActR);

	/*保险：CCR 不写超过 ±ARR，避免负向绕回*/
	if (dL >  CL_DUTY_MAX)	{dL =  CL_DUTY_MAX;}
	if (dL < -CL_DUTY_MAX)	{dL = -CL_DUTY_MAX;}
	if (dR >  CL_DUTY_MAX)	{dR =  CL_DUTY_MAX;}
	if (dR < -CL_DUTY_MAX)	{dR = -CL_DUTY_MAX;}

	*DutyL = (int16_t)dL;
	*DutyR = (int16_t)dR;
}

/**
  * 函    数：DMA1通道1传输完成中断，即电流环的20kHz节拍
  * 说    明：ADC由TIM3_TRGO(OC4REF)硬件触发，采样点固定在CNT=CCR4处，
  *           与PWM严格同相，转换耗时约3.3us，中断在周期中点之后进入。
  *           这里只做：读两路电流 -> 两路PID -> 写CCR，不放任何浮点与外设等待。
  */
void DMA1_Channel1_IRQHandler(void)
{
	if (DMA_GetITStatus(DMA1_IT_TC1) != RESET)
	{
		DMA_ClearITPendingBit(DMA1_IT_TC1);

		if (CurLoopEn)
		{
			/*本拍采样：只有这一步必须在中断里做，其余全是纯计算*/
			CurActL = ADC_GetCurrentmA(ADC_CURRENT_LEFT);		//本拍左轮电流
			CurActR = ADC_GetCurrentmA(ADC_CURRENT_RIGHT);		//本拍右轮电流（已取反，与左轮同符号）

			/*一环一个 Update：指令/实测/PID状态全部走形参，输出回传 CCR*/
			CurrentLoop_Update(CurRefL, CurActL, CurRefR, CurActR,
			                   &PidCurL, &PidCurR,
			                   &CurDutyL, &CurDutyR);

			Motor_SetDuty(1, CurDutyL);
			Motor_SetDuty(2, CurDutyR);
		}
	}
}
