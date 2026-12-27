#include "MyPID.h"
#include "Balance.h"

/*==============================================================================
  05 角度环 AngleLoop_Update + 角速度环 RateLoop_Update：逐位保持 05 原始实现
  08B 做 ±10° 角度扫频：NCO 给 θref，经角度环生成 ωref，再送角速度环；
  回传给上位机的是 ωref 与 RateLoop_Update 的电流输出，用以测角速度 PI 相位滞后。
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
  05 角速度环 RateLoop_Update：逐位保持 05-直立环与速度环 的原始实现

  · 1ms 一拍，输入 ωref / ω（陀螺 LSB），输出电流指令 mA
  · 误差取 (实测 - 目标)：对象负增益（电流>0 → 车轮前推 → GX 变小）
  · 实现上 Ref/Act 对调交给通用 MyPID_Compute，积分/限幅/抗饱和全部复用；
    对调后 D 项会打在目标上，调用前临时置 KdQ=0 屏蔽，改由本函数对实测
    求一拍差分，符号取正：GX 增大（往前倒得更快）→ 给正电流把车轮前送
  · KdQ 由 PidRate 决定（本工程 Kd=0，仍保留 05 的差分支路）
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
