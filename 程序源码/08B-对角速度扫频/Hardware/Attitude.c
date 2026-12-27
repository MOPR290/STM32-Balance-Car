#include "stm32f10x.h"                  // Device header
#include "Attitude.h"
#include "MyMath.h"

/*==============================================================================
  俯仰角解算：加速度计 + 陀螺仪互补滤波（纯整数）

  数据流：
      LSM6DS3_ReadAxes()          2kHz
            │  Acc[3] / Gyro[3] 原始值
            ▼
      Att_FilterAxes()            2kHz，六轴各一阶低通 τ=2ms
            │  Att_AccFlt[3] / Att_GyroFlt[3]
            ▼
      Att_Update()                1kHz（2kHz 中断里 2 分频，取最新滤波结果）
            ├─ 乘符号                   → Fwd32 / Up32 / Gyro32
            ├─ MyAtan2(Fwd32, Up32)     → Acc16     加速度计角
            ├─ 上一拍融合角 + 本拍增量  → Gyro16    陀螺角
            └─ α 加权互补               → Att_Pitch16 融合角（主输出）
==============================================================================*/

/*---------------- 对外变量 ----------------*/
volatile int16_t Att_Pitch16;		/* 融合角，对外主输出 */
volatile int16_t Att_GyroRaw;		/* 本拍角速度，已减陀螺零偏并乘符号 */
volatile uint8_t Att_GyroCalibFlag;	/* 1=正在校准陀螺 */
volatile uint16_t Att_GyroCalibCnt;	/* 校准进度 */
volatile int16_t Att_GyroOffset[3];	/* 陀螺三轴零偏；加速度计不做校准 */
volatile int16_t Att_AccFlt[3];		/* 低通后的加速度三轴 */
volatile int16_t Att_GyroFlt[3];	/* 低通后的陀螺三轴 */

/*---------------- 模块内部状态 ----------------*/
static int32_t Att_Merged1000x;		/* 融合角的 1000 倍精度累加器 */
static uint8_t Att_GyroInited;		/* 0=还没锚定，下一拍用加速度计角起步 */
static int32_t Att_LpfQ[6];			/* 六轴低通状态，Q6（放大64倍保精度） */
static uint8_t Att_LpfInited;		/* 0=滤波器还没预置，首次用原始值起步 */
static int32_t Att_GyroCalSum[3];	/* 校准累加和（陀螺三轴） */

/**
  * 函    数：俯仰角解算模块初始化
  * 说    明：必须在 LSM6DS3_Init 之后、TIM1 中断使能之前调用
  */
void Att_Init(void)
{
	Att_Pitch16 = 0;
	Att_GyroRaw = 0;
	Att_GyroCalibFlag = 0;
	Att_GyroCalibCnt = 0;
	Att_GyroOffset[0] = 0;
	Att_GyroOffset[1] = 0;
	Att_GyroOffset[2] = 0;
	Att_GyroCalSum[0] = 0;
	Att_GyroCalSum[1] = 0;
	Att_GyroCalSum[2] = 0;
	Att_AccFlt[0] = 0;
	Att_AccFlt[1] = 0;
	Att_AccFlt[2] = 0;
	Att_GyroFlt[0] = 0;
	Att_GyroFlt[1] = 0;
	Att_GyroFlt[2] = 0;

	Att_Merged1000x = 0;
	Att_GyroInited = 0;

	Att_LpfQ[0] = 0;
	Att_LpfQ[1] = 0;
	Att_LpfQ[2] = 0;
	Att_LpfQ[3] = 0;
	Att_LpfQ[4] = 0;
	Att_LpfQ[5] = 0;
	Att_LpfInited = 0;
}

/**
  * 函    数：启动陀螺仪零偏校准
  * 说    明：只校准陀螺三轴，不动加速度计。1kHz 下 1000 点 = 1s；
  *           期间请保持车体静止。完成时 Att_GyroOffset[] 更新，
  *           Att_GyroCalibFlag 自动清零，下一拍重新用加速度计锚定角度。
  */
void Att_StartGyroCalib(void)
{
	__disable_irq();
	Att_GyroCalSum[0] = 0;
	Att_GyroCalSum[1] = 0;
	Att_GyroCalSum[2] = 0;
	Att_GyroCalibCnt = 0;
	Att_GyroCalibFlag = 1;
	__enable_irq();
}

/**
  * 函    数：单轴一阶低通，一拍
  * 参    数：In    本拍输入（原始值）
  * 参    数：Out   输出（滤波后）
  * 参    数：State 该轴的状态量，Q6
  */
static void Att_LpfTick(const volatile int16_t *In, volatile int16_t *Out, int32_t *State)
{
	int32_t Diff = ((int32_t)(*In) << ATT_LPF_STATE_SHIFT) - *State;

	*State += (Diff * ATT_LPF_ALPHA_NUM) >> 8;			//8 = log2(ATT_LPF_ALPHA_DEN)
	*Out = (int16_t)(*State >> ATT_LPF_STATE_SHIFT);
}

/**
  * 函    数：IMU 六轴一阶低通，2kHz 调用
  * 说    明：首次调用把状态预置成本拍原始值，上电第一帧输出就等于原始值
  */
void Att_FilterAxes(const volatile int16_t *Acc, const volatile int16_t *Gyro)
{
	uint8_t i;

	if (!Att_LpfInited)
	{
		for (i = 0; i < 3; i ++)
		{
			Att_LpfQ[i]     = (int32_t)Acc[i]  << ATT_LPF_STATE_SHIFT;
			Att_LpfQ[i + 3] = (int32_t)Gyro[i] << ATT_LPF_STATE_SHIFT;
			Att_AccFlt[i]   = Acc[i];
			Att_GyroFlt[i]  = Gyro[i];
		}
		Att_LpfInited = 1;
		return;
	}

	for (i = 0; i < 3; i ++)
	{
		Att_LpfTick(&Acc[i],  &Att_AccFlt[i],  &Att_LpfQ[i]);
		Att_LpfTick(&Gyro[i], &Att_GyroFlt[i], &Att_LpfQ[i + 3]);
	}
}

/**
  * 函    数：俯仰角解算，1kHz 调用
  * 参    数：Acc  加速度三轴低通值（Att_AccFlt）
  * 参    数：Gyro 陀螺三轴低通值（Att_GyroFlt）
  * 注意事项：在 TIM1 中断里执行，不做任何阻塞操作
  */
void Att_Update(const volatile int16_t *Acc, const volatile int16_t *Gyro)
{
	int32_t Fwd32;
	int32_t Up32;
	int32_t Gyro32;
	int32_t Inc1000x;
	int32_t Gyro1000x;
	int32_t Alpha;
	int32_t Merged;
	int16_t Acc16;
	int16_t Gyro16;
	static int32_t FwdAbsWindow[50] = {0};
	static int32_t FwdAbsWindowIdx = 0;
	static int32_t FwdAbsSlidingAvg = 0;	//最近的平均加速度
	int32_t Fwd32Abs;
	int32_t FwdAbsDrift;					//当前加速度与最近平均之差，体现冲击大小

	/*---------------- 陀螺仪零偏校准（只校准陀螺，不校加速度计） ----------------*/
	if (Att_GyroCalibFlag)
	{
		Att_GyroCalSum[0] += Gyro[0];
		Att_GyroCalSum[1] += Gyro[1];
		Att_GyroCalSum[2] += Gyro[2];
		Att_GyroCalibCnt ++;
		if (Att_GyroCalibCnt >= ATT_GYRO_CAL_SAMPLES)
		{
			Att_GyroOffset[0] = (int16_t)(Att_GyroCalSum[0] / ATT_GYRO_CAL_SAMPLES);
			Att_GyroOffset[1] = (int16_t)(Att_GyroCalSum[1] / ATT_GYRO_CAL_SAMPLES);
			Att_GyroOffset[2] = (int16_t)(Att_GyroCalSum[2] / ATT_GYRO_CAL_SAMPLES);
			Att_GyroCalSum[0] = 0;
			Att_GyroCalSum[1] = 0;
			Att_GyroCalSum[2] = 0;
			Att_GyroCalibCnt = 0;
			Att_GyroCalibFlag = 0;
			Att_GyroInited = 0;			//下一拍用加速度计重新锚定，避免旧角度残留
		}
	}

	/*---------------- ① 乘符号 ----------------*/
	/*用 int32 中转再限幅：极端姿态下会超出 int16，直接截断会翻转符号*/
	Fwd32  = (int32_t)ATT_ACC_FWD_SIGN * (int32_t)Acc[ATT_ACC_FWD_AXIS];
	Up32   = (int32_t)ATT_ACC_UP_SIGN  * (int32_t)Acc[ATT_ACC_UP_AXIS];
	Gyro32 = (int32_t)ATT_GYRO_SIGN    * ((int32_t)Gyro[ATT_GYRO_AXIS] - (int32_t)Att_GyroOffset[ATT_GYRO_AXIS]);

	Fwd32  = MyClamp(Fwd32, 32767);
	Up32   = MyClamp(Up32, 32767);
	Gyro32 = MyClamp(Gyro32, 32767);
	Att_GyroRaw = (int16_t)Gyro32;

	/*---------------- ② 加速度计角度 ----------------*/
	Acc16 = MyAtan2((int16_t)Fwd32, (int16_t)Up32);

	/*---------------- ③ 陀螺角：上一拍融合角 + 本拍增量 ----------------*/
	if (!Att_GyroInited)
	{
		Att_Merged1000x = (int32_t)Acc16 * 1000;
		Att_GyroInited = 1;
	}

	Inc1000x = (Gyro32 * ATT_GYRO_INC_NUM) / ATT_GYRO_INC_DEN;
	Gyro1000x = Att_Merged1000x + Inc1000x;
	Gyro1000x = MyClamp(Gyro1000x, 32767000);
	Gyro16 = (int16_t)(Gyro1000x / 1000);

	/*---------------- ④ 自适应权重 ----------------*/
	/*压制加速度计的振动和冲击*/
	Fwd32Abs = Fwd32 > 0 ? Fwd32 : -Fwd32;
	FwdAbsWindow[FwdAbsWindowIdx] = Fwd32Abs;
	FwdAbsWindowIdx ++;
	if (FwdAbsWindowIdx > 49)	{FwdAbsWindowIdx = 0;}
	for (uint8_t i = 0; i < 50; i ++)
	{
		FwdAbsSlidingAvg += FwdAbsWindow[i];
	}
	FwdAbsSlidingAvg /= 50;
	FwdAbsDrift = Fwd32Abs - FwdAbsSlidingAvg > 0 ? Fwd32Abs - FwdAbsSlidingAvg
	                                              : FwdAbsSlidingAvg - Fwd32Abs;
	Alpha = (ATT_ALPHA_BASE * 1000) / (1000 + 2 * FwdAbsDrift);
	if (Alpha < 1)	{Alpha = 1;}
	FwdAbsSlidingAvg = 0;

	/*---------------- ⑤ 互补滤波 ----------------*/
	Merged = Alpha * (int32_t)Acc16 + (1000 - Alpha) * (int32_t)Gyro16;
	Merged = MyClamp(Merged, 32767000);

	Att_Merged1000x = Merged;
	Att_Pitch16 = (int16_t)(Merged / 1000);
}

/**
  * 函    数：角度转 0.1° 整数
  */
int16_t Att_ToDeg10(int16_t Angle)
{
	return (int16_t)(((int32_t)Angle * 1800) / 32768);
}
