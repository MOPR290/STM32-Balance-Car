#include "MyPID.h"
#include "Balance.h"

/*==============================================================================
  05 角度环 AngleLoop_Update + 角速度环 RateLoop_Update：逐位保持 05 原始实现
  08C 在角速度环 PID 输出之后串入：
      滞后(最大滞后 0.05Hz，高频 0.10935) → 超前(2.5Hz +55°，高频 10.059)
  两级都采用 Tustin 单状态一阶网络，系数用 Q24（int64 状态）实现。
  角度环提供“角度扫频”的外环：θref(±10°) → ωref，把车体稳在参考角附近；
  角速度环及其后的超前-滞后校正共同决定电流指令。
==============================================================================*/

/*---------------- 角度环 P（与 05 原实现逐位一致） ----------------*/
int16_t AngleLoop_Update(int16_t ThetaRef, int16_t ThetaAct, MyPID_t *Pid)
{
	int32_t u;
	int32_t D = 0;

	u  = Pid->KpQ * ((int32_t)ThetaRef - (int32_t)ThetaAct);

	if (Pid->FirstRun)
	{
		Pid->FirstRun = 0;
	}
	else
	{
		D = ((int32_t)ThetaAct - Pid->LastAct) * Pid->KdQ;
	}
	Pid->LastAct = ThetaAct;

	u -= D;
	u >>= Pid->QBits;

	if (u >  BAL_RATE_MAX)	{u =  BAL_RATE_MAX;}
	if (u < -BAL_RATE_MAX)	{u = -BAL_RATE_MAX;}

	return (int16_t)u;
}

/*==============================================================================
  08C：角速度环输出串联超前-滞后校正

  设计（连续域，两级直流增益均为 1）：
      超前：fz=0.788247Hz，fp=7.928987Hz，fz上的最大超前 +55°@2.5Hz
            α=10.0590136，Tz=201.910ms，Tp=20.0725ms
      滞后：高频增益 1/β=0.1093547，最大滞后 53.40°@0.05Hz
            fz=0.151200Hz，fp=0.0165344Hz
            Tzero=1052.613ms，Tpole=9625.681ms
      串联：2.5Hz 净超前约 +51.92°，4Hz 总增益约 0.505（≤1.1），
            高频总增益 1.1，1.5~3Hz 总增益约 0.232~0.403。

  离散：
      一阶网络 C(s) = g∞ + (1-g∞)/(1+s*T)，T 为极点时间常数。
      Tustin 单状态：
          Y[k] = Y[k-1] + A*(x[k]+x[k-1]) - 2A*Y[k-1]
          A = 1/(1 + 2*T/Ts)，Ts=1ms
      输出 u = g∞*x + (1-g∞)*Y。

  位宽：
      滞后极点 9.626s 时 A≈5.19e-5，Q12 的 A 只有 0.21，无法表示；
      这里统一用 Q24、int64 状态。低通稳态 2A 与 A 的整数关系保持精确。
      输入已由 PidRate 的 OutMaxQ 限在 ±1200mA 附近，Q24 乘积仍在 int64 内。
  顺序：先滞后后超前（线性可交换）；与 07 一样，最终在 RateLoop_Update
        末尾再限幅 ±BAL_CUR_MAX。
==============================================================================*/
#define CORR_Q				24
#define LEAD_A_Q24			407757LL		//A=1/(1+2Tp/Ts)，Tp=20.072544ms
#define LEAD_OMB_Q24		815514LL		//1-B=2A，低通稳态精确为 x
#define LEAD_GHF_Q24		168762244LL		//g∞=Tz/Tp=10.0590136
#define LEAD_GDL_Q24		(-151985028LL)	//1-g∞=-9.0590136
#define LAG_A_Q24			871LL			//A=1/(1+2Tpole/Ts)，Tpole=9.625681s
#define LAG_OMB_Q24			1742LL		//1-B=2A
#define LAG_GHF_Q24			1834667LL		//g∞=1/β=0.1093547
#define LAG_GDL_Q24			14942549LL		//1-g∞=0.8906453

static int64_t  LeadY;			//超前级内部低通状态，Q24
static int32_t  LeadLastX;		//超前级上一拍输入，mA
static int64_t  LagY;			//滞后级内部低通状态，Q24
static int32_t  LagLastX;		//滞后级上一拍输入，mA

/**
  * 函    数：一阶超前校正，1ms 一拍
  * 参    数：x     角速度 PI 输出，mA
  * 参    数：Reset 1=清状态（K1 使能后的首拍）
  * 返 回 值：校正后的电流指令，mA，未限幅
  */
static int32_t Lead_Update(int32_t x, uint8_t Reset)
{
	int64_t u;

	if (Reset)	{LeadY = 0; LeadLastX = 0;}

	LeadY += (LEAD_A_Q24 * ((int64_t)x + (int64_t)LeadLastX))
	         - ((LEAD_OMB_Q24 * LeadY) >> CORR_Q);
	LeadLastX = x;
	u = (LEAD_GHF_Q24 * (int64_t)x + LEAD_GDL_Q24 * (LeadY >> CORR_Q)) >> CORR_Q;

	return (int32_t)u;
}

/**
  * 函    数：一阶滞后校正，1ms 一拍
  * 参    数：x     角速度 PI 输出，mA
  * 参    数：Reset 1=清状态
  * 返 回 值：校正后的电流指令，mA，未限幅
  */
static int32_t Lag_Update(int32_t x, uint8_t Reset)
{
	int64_t u;

	if (Reset)	{LagY = 0; LagLastX = 0;}

	LagY += (LAG_A_Q24 * ((int64_t)x + (int64_t)LagLastX))
	        - ((LAG_OMB_Q24 * LagY) >> CORR_Q);
	LagLastX = x;
	u = (LAG_GHF_Q24 * (int64_t)x + LAG_GDL_Q24 * (LagY >> CORR_Q)) >> CORR_Q;

	return (int32_t)u;
}

/*==============================================================================
  05 角速度环 RateLoop_Update：逐位保持 05-直立环与速度环 的原始实现

  · 1ms 一拍，输入 ωref / ω（陀螺 LSB），输出电流指令 mA
  · 误差取 (实测 - 目标)：对象负增益（电流>0 → 车轮前推 → GX 变小）
  · 实现上 Ref/Act 对调交给通用 MyPID_Compute，积分/限幅/抗饱和全部复用；
    对调后 D 项会打在目标上，调用前临时置 KdQ=0 屏蔽，改由本函数对实测
    求一拍差分，符号取正：GX 增大（往前倒得更快）→ 给正电流把车轮前送
  · KdQ 由 PidRate 决定（本工程 Kd=0，仍保留 05 的差分支路）
  · 08C：PID 输出后依次串入一阶滞后、一阶超前校正，再限幅
==============================================================================*/

int16_t RateLoop_Update(int16_t RateRef, int16_t RateAct, MyPID_t *Pid)
{
	static int32_t LastAct;				//上一拍的实测角速度，本环只有这一个实例
	static uint8_t Started;				//上电首拍还没有历史值可比，不出微分
	uint8_t First = Pid->FirstRun;		//必须在 MyPID_Compute 之前读，它会把标志清掉
	int32_t KdQ = Pid->KdQ;
	int32_t u;

	Pid->KdQ = 0;						//对调后 D 会打在目标上，先屏蔽，改由下面自己对实测求差分
	u = MyPID_Compute(Pid, RateAct, RateRef);
	Pid->KdQ = KdQ;

	if (First || !Started)	{Started = 1;}
	else					{u += (((int32_t)RateAct - LastAct) * KdQ) >> Pid->QBits;}
	LastAct = RateAct;

	u = Lag_Update(u, First);			//低频滞后：0.10935 高频增益，最大滞后 0.05Hz
	u = Lead_Update(u, First);			//超前：2.5Hz 最大 +55°，高频 10.059

	if (u >  BAL_CUR_MAX)	{u =  BAL_CUR_MAX;}
	if (u < -BAL_CUR_MAX)	{u = -BAL_CUR_MAX;}

	return (int16_t)u;
}

/**
  * 函    数：转向环（两轮差速环）PI，50ms 一拍
  * 参    数：DifRef 目标差速，rpm（左轮−右轮；本工程固定为 0）
  * 参    数：DifAct 实测差速，rpm（SpdActL − SpdActR）
  * 参    数：Pid    差模电流 PI 状态，调用方持有
  * 返 回 值：差模电流 ΔI，mA，已按 Pid->OutMaxQ 限幅
  * 说    明：ΔI 加左轮、减右轮：ΔI>0 → 左轮电流大 → 左轮快 → 车向右转。
  *           对象是正增益，所以和直立角速度环相反，误差按 (目标-实测)
  *           直接用 MyPID_Compute；不要照搬 RateLoop_Update 的对调。
  *           反馈来自 50ms 一次编码器增量（1 计数≈2.94rpm），不用陀螺 GZ，
  *           因此不受陀螺零偏影响。
  */
int16_t TurnLoop_Update(int16_t DifRef, int16_t DifAct, MyPID_t *Pid)
{
	return (int16_t)MyPID_Compute(Pid, DifRef, DifAct);
}
