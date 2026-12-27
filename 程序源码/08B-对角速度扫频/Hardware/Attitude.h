#ifndef __ATTITUDE_H
#define __ATTITUDE_H

#include <stdint.h>

/*==============================================================================
  俯仰角解算模块（纯整数定点，无浮点、无 FPU 依赖）

  本工程只保留扫频测量所需的姿态融合链：
      LSM6DS3_ReadAxes()  2kHz → Att_FilterAxes() 六轴低通 τ=2ms
      → Att_Update()      1kHz → Att_Pitch16 / Att_GyroRaw

  角度单位统一为 int16 定点：
      -32768 ↔ -180.0°，0 ↔ 0°，32767 ↔ +179.99°
      1 LSB = 360/65536 = 0.0054932°

  算法：
      ① 加速度计角度：MyAtan2(前向分量, 竖直分量)，静态准、动态抖
      ② 陀螺仪角度：以上一拍融合角为锚点 + 本拍角速度增量，动态准、会漂
      ③ 互补滤波：自适应权重，冲击越大越压低加速度计权重
==============================================================================*/

/*---------------- 轴映射 ----------------
  本板实测：直立静止 AZ≈+16384、AY≈0；前倾时 AY 为负、GX 为负。
  俯仰角速度轴：X；前向加速度轴：Y；竖直加速度轴：Z */
#define ATT_ACC_FWD_AXIS	1
#define ATT_ACC_UP_AXIS		2
#define ATT_GYRO_AXIS		0

#define ATT_ACC_FWD_SIGN	(+1)
#define ATT_ACC_UP_SIGN		(+1)
#define ATT_GYRO_SIGN		(+1)	/* 必须与前向分量同号 */

/* 解算节拍：Att_Update 在 1ms 分频里调用 */
#define ATT_DT_US			1000

/*---------------- IMU 前置一阶低通（2kHz 采样，六轴各自独立） ----------------
  α = 500us/(2000us+500us) = 0.2，取 51/256 ≈ 0.19922（τ≈2.01ms）
  状态量放大 2^6 保精度，避免小差值被截断成 0 */
#define ATT_LPF_ALPHA_NUM	51
#define ATT_LPF_ALPHA_DEN	256
#define ATT_LPF_STATE_SHIFT	6

/* 陀螺增量系数：inc(1000x 角度单位) = GyroRaw × 15929 / 10000
   1 LSB = 8.75 mdps，1ms 转过 8.75e-6°；1 个 16 位角度单位 = 5.493164e-3°
   → 增量 = 1.59289e-3 × 1000 = 1.5929 → 15929/10000（相对误差 6e-6） */
#define ATT_GYRO_INC_NUM	15929
#define ATT_GYRO_INC_DEN	10000

/* 互补滤波基准权重：静止时加速度计占比 = ATT_ALPHA_BASE/1000 = 3% */
#define ATT_ALPHA_BASE		30

/* 陀螺仪零偏校准：1kHz 下 1000 点 = 1 秒。只校准陀螺，加速度计不校准。 */
#define ATT_GYRO_CAL_SAMPLES	1000

/*---------------- 对外变量（ISR 写入、主循环读取） ----------------*/
extern volatile int16_t Att_Pitch16;		/* 互补滤波融合角（对外主输出） */
extern volatile int16_t Att_GyroRaw;		/* 本拍俯仰轴角速度，已减陀螺零偏并乘符号 */
extern volatile uint8_t Att_GyroCalibFlag;	/* 1=正在做陀螺零偏校准，必须保持静止 */
extern volatile uint16_t Att_GyroCalibCnt;	/* 校准进度 0..ATT_GYRO_CAL_SAMPLES */
extern volatile int16_t Att_GyroOffset[3];	/* 陀螺三轴零偏（陀螺LSB），加速度计无校准 */
extern volatile int16_t Att_AccFlt[3];		/* 低通后的加速度三轴，2kHz 刷新 */
extern volatile int16_t Att_GyroFlt[3];		/* 低通后的陀螺三轴，2kHz 刷新 */

/*---------------- 接口 ----------------*/
void Att_Init(void);

/* 启动陀螺仪三轴零偏校准（1 秒，期间车体保持静止）。
   只改 Att_GyroOffset，不触碰加速度计；加速计按要求不做零偏校准。 */
void Att_StartGyroCalib(void);

/* 2kHz 调用：六轴各做一次一阶低通（τ=2ms） */
void Att_FilterAxes(const volatile int16_t *Acc, const volatile int16_t *Gyro);

/* 1kHz 调用（TIM1 中断 1ms 分频分支）：俯仰角解算 */
void Att_Update(const volatile int16_t *Acc, const volatile int16_t *Gyro);

/* 角度转 0.1° 整数（OLED 显示用），32767 → 1799 */
int16_t Att_ToDeg10(int16_t Angle);

#endif
