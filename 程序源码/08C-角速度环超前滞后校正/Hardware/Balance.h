#ifndef __BALANCE_H
#define __BALANCE_H

#include <stdint.h>
#include "MyPID.h"

/*==============================================================================
  被测控制器：05 角速度环，08C 在其 PID 输出后串入超前-滞后校正

  本项目（08C）基于 08 的角度扫频，保留 05 的角度环与角速度环两级，并在角速度环
  输出后加入一阶滞后 + 一阶超前串联校正，让车在扫频时被角度环稳在 ±10° 参考角附近：
      角度环  1ms：θref - θ --P--> 目标角速度 ωref（陀螺LSB，±BAL_RATE_MAX）
      角速度环 1ms：ω - ωref --PI--> 滞后校正 --> 超前校正 --> 电流指令（mA，±BAL_CUR_MAX）
      θref 由 Sweep.c 的 NCO 正弦给出（角度 LSB，当前默认/上限 10.0°）；
      θ 是 Att_Pitch16（扣 BAL_MECH_CENTER 后），ω 是 Att_GyroRaw（陀螺 LSB）。
  回传给上位机的 REF 是角度环输出 ωref、ACT 是 ω，因此测的是包含校正环节的角速度环。

  05 原参数（main.c 里 MyPID_Init 填）：
      Kp = 339 (Q12) → 0.08276 mA/陀螺LSB（1 LSB = 8.75 mdps）
      Ki = 3   (Q12) → 每 1ms 积分
      Kd = 0，OutMax = ±1200mA，QBits = 12

  极性：
      本环对象是负增益（电流>0 → 车轮前推 → 车体后仰 → GX 变小），
      所以误差取 (实测-目标) 才是负反馈。实现上把 Ref/Act 对调后交给
      MyPID_Compute：它的 E = Ref-Act 正好等于 (RateAct-RateRef)，积分、
      限幅、抗饱和全部复用。对调后它的 D 项变成对"目标"微分，故调用前
      临时把 KdQ 置 0 屏蔽，再由本函数对 RateAct 求一拍差分（符号取正）。
==============================================================================*/

/* 实测角与陀螺必须同乘一个符号；本板两者前倾时同为负，取 +1 保持一致 */
#define BAL_TH_SIGN			(+1)

/* 机械中值：按实际车体设置（当前 0）；扣掉后物理直立处 θ=0 */
#define BAL_MECH_CENTER		0

/* 角速度环输出限幅 ±1200mA */
#define BAL_CUR_MAX			1200

/* 角度环输出（目标角速度）限幅 ±10286 陀螺LSB = ±90.0°/s（与 05 一致） */
#define BAL_RATE_MAX		10286

/* 倒地判定 40°（角度LSB）：扫频采集期间 |θ| 超过即中止本轮并停机 */
#define BAL_FALL_LSB		7282

/*---------------- 转向环（两轮差速环，50ms） ----------------
  直立回路的共模电流只管前后平衡；转向环单独给差模电流：
      DifAct = 左轮 rpm − 右轮 rpm（来自编码器，不用陀螺 GZ）
      目标固定 0，即让两轮转速保持相同，避免陀螺零偏带来的自转
  差模电流 ΔI 加左轮、减右轮，和直立环的共模电流互不干扰。 */
#define BAL_TURN_CUR_MAX	600		/* 差模电流限幅 ±600mA */

/*---------------- 对外状态（ISR 写、主循环读） ----------------*/
extern volatile int16_t BalTheta;		/* 本拍实测俯仰角，角度LSB（前倾为正，已扣机械中值） */
extern volatile int16_t BalThetaRef;	/* 本拍目标俯仰角，角度LSB（NCO 正弦，±10°内） */
extern volatile int16_t BalRateRef;		/* 本拍目标角速度，陀螺LSB（角度环输出） */
extern volatile int16_t BalCurCmd;		/* 本拍电流指令，mA（角速度环输出） */
extern volatile int16_t BalTurnCmd;		/* 本拍差模电流 ΔI，mA（转向环输出，50ms刷新） */

/* 角度环 P，1ms 一拍：返回目标角速度 ωref（陀螺LSB，已限幅 ±BAL_RATE_MAX）
   与 05 原实现逐位一致：ωref = Kp·(θref-θ) - Kd·(θ-θ_last)，只用 KpQ/KdQ/QBits，
   KdQ=0 时退化为纯 P。 */
int16_t AngleLoop_Update(int16_t ThetaRef, int16_t ThetaAct, MyPID_t *Pid);

/* 角速度环 PI + 08C 滞后/超前校正，1ms 一拍：返回电流指令 mA（已限幅 ±BAL_CUR_MAX） */
int16_t RateLoop_Update(int16_t RateRef, int16_t RateAct, MyPID_t *Pid);

/* 转向环（两轮差速环）PI，50ms 一拍：返回差模电流 ΔI（mA，已限幅）。
   DifRef/DifAct 单位 rpm，左轮−右轮；对象正增益，误差取 (目标-实测) */
int16_t TurnLoop_Update(int16_t DifRef, int16_t DifAct, MyPID_t *Pid);

#endif
