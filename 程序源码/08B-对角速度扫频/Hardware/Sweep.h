#ifndef __SWEEP_H
#define __SWEEP_H

#include <stdint.h>

/*============== 08B 角速度环 PI 相位滞后：角度扫频激励与数据回传 ==============
  上位机（PC）通过 USART1 发 ASCII 指令：
      [sweep,F_mHz,AMP_x10,SETTLE_ms,CAP_ms]   开始一轮（AMP_x10 单位 0.1°，限 1..100）
      [sweep,stop]                             结束扫频，平滑回 0°（保持控制）
      [sweep,off]                              紧急停机（同 K1 关闭）
  固件侧流程（配合 User/main.c）：角度扫频 + 角度环稳车
      · NCO 正弦给出目标俯仰角 θref（角度 LSB，±10.0°硬限幅）
      · 05 原样角度环 AngleLoop_Update(θref, θact, &PidAng) → ωref（陀螺 LSB）
      · 05 原样角速度环 RateLoop_Update(ωref, ωact, &PidRate) → 电流指令
      · 前 SETTLE_ms 只建立；后 CAP_ms 把 ωref、电流指令 BalCurCmd 按 50Hz 流回传；
        REF=ωref（角速度 PI 输入，陀螺 LSB），ACT=BalCurCmd（PI 输出，mA）
      · CAP_ms 结束：停止回传、保留点间载波；收到 stop：幅度平滑回 0°并继续平衡；
        倾角超 40°或轮速超过当前停机阈值：中止并由主循环撤电流、短路制动
      · 连续多频点：第一个点结束后 NCO 相位保持、继续以最后频率输出，
        下一条 [sweep,...] 直接换频不重置相位；点间无数据回传，控制不掉使能。
        若 SWEEP_HOLD_TIMEOUT_MS 内没有下一点，幅度平滑降到 0，回到空闲 0°。
  二进制帧（6 字节，小端）：
      80|seq7  refL refH  actL actH  chk
      chk = (80|seq7) ^ refL ^ refH ^ actL ^ actH
  50Hz 由 20 个 1ms 拍取均值得到（20ms 盒式滤波）：REF 与 ACT 走同一个均值器，
  在相位差中抵消；每 10 帧 60B 突发入发送环。
  9600 波特率预算：6B×50Hz = 300B/s（31%），BLE 透传约 15 个通知/s。
  ========================================================================*/

/* 模块状态（只用 getter 读取，避免主循环与中断同时改） */
uint8_t  Sweep_IsIdle(void);		/* 1=没有待收尾频点（点间可能仍有连续载波，
									   此时 θref 尚未回 0，属连续扫频过程） */
uint8_t  Sweep_IsRunning(void);		/* 1=NCO 与角度环/角速度环正在跑（TIM1 1ms 里用） */
uint8_t  Sweep_AbortReason(void);	/* 0=正常结束 1=倾角超限 2=轮速超限 */
void     Sweep_Release(void);		/* K1/紧急停机：清状态、撤载波、幅度立即归 0 */
void     Sweep_AckDone(void);		/* 正常点收尾：DONE→IDLE，保留点间连续载波 */

/* 参数合法性（F_mHz 1000..20000 即 1..20Hz（最低1Hz避免低频大摆幅）、
   AMP_x10 1..100 即角度幅值 0.1..10.0°、
   SETTLE 10..30000ms、CAP 200..60000ms 且为 20ms 整数倍） */
uint8_t  Sweep_ParamOk(int32_t FreqMHz, int32_t AmpX10, int32_t SettleMs, int32_t CapMs);

/* 启动一轮扫频（由主循环完成开电流环、K1 使能；本函数不清 PID 积分）。
   若已在连续扫描的段间载波里，保留 NCO 相位只换频；空闲时从 0°相位起步 */
void     Sweep_Start(int32_t FreqMHz, int32_t AmpX10, int32_t SettleMs, int32_t CapMs);

/* 1ms 中断里调用顺序：
     thetaRef = Sweep_NextRef();                            // 推进 NCO，取本拍 θref（角度LSB）
     rateRef  = AngleLoop_Update(thetaRef, theta, &PidAng); // 05 角度环原样
     BalCurCmd= RateLoop_Update(rateRef, gyro, &PidRate);   // 05 角速度环原样
     Sweep_Tick1ms(rateRef, BalCurCmd);                     // 计时/降采样/发帧（ch1=PI输出电流） */
int16_t  Sweep_NextRef(void);		/* 返回本拍 θref（角度 LSB；完全空闲时=0） */
void     Sweep_Tick1ms(int16_t Ref, int16_t Act);

void     Sweep_Stop(void);			/* [sweep,stop]：结束本轮，幅度平滑到 0°；
									   保留控制使能与点间载波，不紧急停机 */
void     Sweep_Abort(uint8_t Reason);	/* 保护：RUN → ABORT，记录原因（1=倾角、2=轮速） */

int32_t  Sweep_GetFreqMHz(void);
int32_t  Sweep_GetElapsedMs(void);
int32_t  Sweep_GetTotalMs(void);
uint32_t Sweep_GetFrames(void);
uint32_t Sweep_GetDrops(void);

#endif
