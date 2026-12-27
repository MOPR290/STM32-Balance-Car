#include "stm32f10x.h"                  // Device header
#include "OLED.h"
#include "Timer.h"
#include "Motor.h"
#include "Serial.h"
#include "LSM6DS3.h"
#include "ADC.h"
#include "CurrentLoop.h"
#include "Attitude.h"
#include "Balance.h"
#include "Encoder.h"
#include "Key.h"
#include "Sweep.h"

/*==============================================================================
  项目 08B-角速度环 PI 相位滞后测量（±10° 角度扫频 + K2 陀螺校准）

  上电后两轮短路制动、电流环关闭。按 K1（PB10）才启动控制：
      · 空闲时用 05 角度环把 θref 固定 0°，车体被角度环/角速度环稳在物理直立；
      · 再按一次 K1 或收到 [sweep,off] 立即停机（短路制动）。
  控制使能后按串口 [sweep,...] 做 ±10° 角度扫频（保持角度环稳车）：
      NCO 生成目标俯仰角 θref（角度 LSB）→ 05 原样角度环 AngleLoop_Update
      → 目标角速度 ωref（陀螺 LSB，送角速度环 PI 的输入）
      → 05 原样角速度环 RateLoop_Update → 电流指令 BalCurCmd（PI 输出）。
      串口数据流的两个通道改为：
          ch0 = 角速度指令 ωref（角度环输出，角速度 PI 的输入）
          ch1 = 电流指令 BalCurCmd（角速度 PI 的输出，mA）
      上位机对 -ωref 与 BalCurCmd 做鉴相，记录角速度 PI 控制器引入的相位滞后。
      转向环 TurnLoop_Update 用两轮编码器转速差（目标 0rpm）→ 差模电流，
      与共模电流并联合成左右轮指令；转向不用陀螺 GZ，无陀螺零偏慢自转。
  陀螺仪校准：
      · 控制关闭时按 K2（PB11）：只校准陀螺三轴零偏 1s，期间必须静止；
      · 加速度计不做校准（按用户要求），仍参与俯仰互补滤波/倒地判断。
      回传给上位机的 REF=ωref、ACT=BalCurCmd；上位机记录 -ωref 到电流指令的相位滞后。
  安全保护（沿用 08）：
      · |俯仰角| > 40° 立即停机并回 [sweep,abort]；
      · 任一轮实测转速超过 SPD_LIMIT_RPM 立即停机并回 [sweep,abort]。
  多频点连续：一个频点采完后 NCO 相位保持并继续按最后频率输出，
  下一条 [sweep,...] 直接换频，不重置控制环/不清积分；点间无数据回传。
  长时间没有下一点时，幅度平滑降到 0，回到空闲 0°。
  串口指令：
      [sweep,F_mHz,AMP_x10,SETTLE_ms,CAP_ms]   启动/继续一个频点（需 K1 已使能；AMP_x10 单位 0.1°）
      [sweep,stop]                             结束扫频，平滑回空闲 0°（保持控制）
      [sweep,off]                              紧急停机（同 K1 关闭）
==============================================================================*/

/*---------------- 公共状态（中断与主循环共享） ----------------*/
uint8_t IMUOK;								//1=LSM6DS3 初始化成功
uint8_t Tick1ms;							//2kHz 中断 2 分频计数
volatile int16_t AccRaw[3], GyroRaw[3];		//IMU 原始三轴（ISR 写、显示读）
volatile uint16_t ISRTime;					//TIM1 ISR 占用时间（us）
volatile uint8_t ISRError;					//TIM1 ISR 超时标志

/*---------------- 控制使能（K1 写、1ms 控制读） ----------------*/
volatile uint8_t CtrlEn;					//1=控制运行，0=停机短路制动
volatile uint8_t FallStop;					//1=ISR 检测到俯仰超限
volatile uint8_t SpeedStop;					//1=ISR 检测到轮速超限

/*---------------- 电流环（20kHz，DMA 中断里跑） ----------------*/
volatile int16_t CurRefL, CurRefR;			//电流指令，mA（共模+差模合成后）
volatile int16_t CurActL, CurActR;			//本拍实测电流，mA
volatile int16_t CurDutyL, CurDutyR;		//本拍输出，CCR
MyPID_t PidCurL, PidCurR;					//两轮电流环 PID 状态（DMA 中断里用）

/*---------------- 角度环/角速度环/转向环 ----------------*/
volatile int16_t BalTheta;					//实测俯仰角（已扣机械中值），角度LSB
volatile int16_t BalThetaRef;				//本拍目标俯仰角 θref，角度LSB（空闲=0°）
volatile int16_t BalRateRef;				//本拍目标角速度 ωref，陀螺LSB
volatile int16_t BalCurCmd;					//本拍共模电流指令，mA（角速度环输出）
volatile int16_t BalTurnCmd;				//本拍差模电流 ΔI，mA（转向环输出，50ms刷新）
static MyPID_t PidAng;						//角度环 P 参数（只用于空闲平衡）
static MyPID_t PidRate;						//角速度环 PI 参数（被测环）
static MyPID_t PidTurn;						//转向环 PI 参数

/*---------------- 编码器测速（50ms，TIM1 1ms 分频） ----------------
  左轮 TIM2（PA0/PA1）、右轮 TIM4（PB6/PB7）。
  50ms 读一次增量；1 计数 = 2.93993 输出轴 rpm，Q12 = 12042。
  只用编码器转速做转向差速反馈和测速保护，不用陀螺 GZ。 */
#define SPD_PERIOD_MS		50
#define ENC_TO_RPM_Q12		12042		//60/(44×0.05×9.27666)×4096
#define SPD_LIMIT_RPM		500			//任一轮 |rpm| 超过即停机（用户实际值）
volatile int16_t EncL, EncR;			//最近一次 50ms 编码器增量
volatile int16_t SpdActL, SpdActR;		//最近一次 50ms 实测输出轴转速，rpm
volatile uint8_t EncDiv;				//1ms → 50ms 分频计数

/*---------------- 收尾：撤驱动（短路制动） ----------------*/
static void Sweep_DriveOff(void)
{
	CurRefL = 0;
	CurRefR = 0;
	CurrentLoop_SetEnable(0);				//关 20kHz 电流环，主循环拿回控制权
	Motor_SetDuty(1, 0);					//显式写 0：两个下桥臂导通，绕组短接
	Motor_SetDuty(2, 0);
}

/*---------------- K1 停机 / 紧急停机 / 保护停机 ----------------*/
static void Control_Stop(void)
{
	CtrlEn = 0;								//先停控制，ISR 不再写电流指令
	Sweep_Release();						//撤点间载波、清状态
	Sweep_DriveOff();						//关电流环 + 两轮短路制动

	BalThetaRef = 0;
	BalRateRef  = 0;
	BalCurCmd   = 0;
	BalTurnCmd  = 0;
	SpdActL = 0;
	SpdActR = 0;
}

/*---------------- K1 启动控制 ----------------*/
static void Control_Start(void)
{
	/*三个控制环/电流环的积分和历史值全部清零，避免重新使能那一拍踢一脚*/
	MyPID_Reset(&PidAng);
	MyPID_Reset(&PidRate);
	MyPID_Reset(&PidTurn);
	MyPID_Reset(&PidCurL);
	MyPID_Reset(&PidCurR);

	Sweep_Release();						//确保从空闲 0°起步（相位/幅度复位）

	/*丢掉使能前累计的编码器计数，并从下一拍重新开始一个完整 50ms 测速窗*/
	(void)Encoder_Get(1);
	(void)Encoder_Get(2);
	EncL = 0;
	EncR = 0;
	EncDiv = 0;
	SpdActL = 0;
	SpdActR = 0;
	BalTurnCmd = 0;

	CurRefL = 0;
	CurRefR = 0;
	CurrentLoop_SetEnable(1);				//电流环接管，先零电流待命
	CtrlEn = 1;								//本拍之后 1ms 控制开始运行
}

int main(void)
{
	uint8_t LastResult = 0;					//0=无结果 1=DONE 2=ABORT/FALL 3=OVERSPEED

	OLED_Init();							//OLED 状态页
	Key_Init();								//K1/K2 按键（K1=PB10，K2=PB11）
	IMUOK = LSM6DS3_Init();					//LSM6DS3 初始化，返回1表示ID校验通过
	Att_Init();								//姿态解算初始化（必须在 TIM1 使能之前）

	Motor_Init();							//电机初始化：PWM_Init（TIM3 20kHz）、上电短路制动
	ADC_CurrentInit();						//电流采样初始化，依赖 TIM3 的 TRGO
	CurrentLoop_Init();						//电流环初始化：DMA1 通道1 传输完成中断（20kHz）
	Encoder_Init();							//左/右轮编码器：TIM2 / TIM4 编码器模式

	/*电流环与三个控制环参数：角度/角速度环取 05，转向环取 05/07C 的编码器差速版 */
	MyPID_Init(&PidCurL,  2844,  157,  0,    3600, 12);		//左轮电流环 PI，PM=90°
	MyPID_Init(&PidCurR,  2844,  157,  0,    3600, 12);		//右轮电流环 PI，PM=90°
	MyPID_Init(&PidAng,   20000, 0,    0,    BAL_RATE_MAX,  12);	//角度环 P，akp=4.883（只用于空闲）
	MyPID_Init(&PidRate,  339,   3,    0,    BAL_CUR_MAX,   12);	//角速度环 PI（被测环）
	MyPID_Init(&PidTurn,  10000,  8000, 0,    BAL_TURN_CUR_MAX, 12);	//转向环 PI，tkp=0.610 tki=0.488，50ms

	Serial_Init();							//USART1（PA9/PA10）9600，回执与数据流
	Timer_Init();							//TIM1 2kHz 中断（放最后，保证前面都就绪）

	while (1)
	{
		uint8_t KeyNum;
		int32_t SwF, SwA, SwSet, SwCap;
		uint8_t SwMode;

		/*---------------- 俯仰超限 / 轮速超限收尾（ISR 已把 CtrlEn 清 0） ----------------*/
		if (FallStop || SpeedStop)
		{
			uint8_t SwAbort = Sweep_AbortReason();
			uint8_t SwHad   = (uint8_t)(!Sweep_IsIdle());
			uint8_t IsOver  = (uint8_t)(SpeedStop && !FallStop);
			FallStop  = 0;
			SpeedStop = 0;
			Control_Stop();
			LastResult = IsOver ? 3 : 2;
			if (SwHad || SwAbort)	{Serial_Printf("[sweep,abort]\r\n");}
		}

		/*---------------- K1 启停 / K2 陀螺仪校准 ----------------
		   K2 只在控制关闭时有效；校准只校陀螺三轴，加速度计不校准。 */
		KeyNum = Key_GetNum();
		if (KeyNum == 2)
		{
			if (!CtrlEn && IMUOK && !Att_GyroCalibFlag)
			{
				Att_StartGyroCalib();
				LastResult = 0;
			}
		}
		else if (KeyNum == 1)
		{
			if (CtrlEn)
			{
				Control_Stop();
				LastResult = 0;
			}
			else if (IMUOK && !Att_GyroCalibFlag)	//校准中禁止启动
			{
				Control_Start();
				LastResult = 0;
			}
		}

		/*---------------- 频点正常结束/异常结束 ----------------*/
		if (!Sweep_IsIdle() && !Sweep_IsRunning())
		{
			if (Sweep_AbortReason())
			{
				Control_Stop();
				LastResult = 2;
				Serial_Printf("[sweep,abort]\r\n");
			}
			else
			{
				Sweep_AckDone();					//只回 IDLE；NCO 点间载波保持
				LastResult = 1;
				Serial_Printf("[sweep,done]\r\n");	//控制保持使能，下一频点可继续
			}
		}

		/*---------------- [sweep,...] 指令处理 ----------------*/
		if (Serial_GetSweepCmd(&SwF, &SwA, &SwSet, &SwCap, &SwMode))
		{
			if (SwMode == 1)						//[sweep,stop]：结束扫频，回空闲 0°
			{
				Sweep_Stop();
				LastResult = 0;
				Serial_Printf("[sweep,stop]\r\n");
			}
			else if (SwMode == 3)					//[sweep,off]：紧急停机
			{
				Control_Stop();
				LastResult = 0;
				Serial_Printf("[sweep,off]\r\n");
			}
			else if (SwMode == 0 && Sweep_ParamOk(SwF, SwA, SwSet, SwCap))
			{
				if (!CtrlEn)
				{
					Serial_Printf("[sweep,nok1]\r\n");	//必须先按 K1 使能
				}
				else
				{
					Serial_Printf("[sweep,start]\r\n");	//先回执，再置 RUN
					Sweep_Start(SwF, SwA, SwSet, SwCap);	//保留相位/控制，不清 PID
					LastResult = 0;
				}
			}
			else
			{
				Serial_Printf("[sweep,err]\r\n");
			}
		}

		/*---------------- OLED 状态页 ----------------*/
		OLED_Clear();
		OLED_Printf(0, 0, OLED_6X8, "08B PI Lag");
		if (Sweep_IsRunning())
		{
			OLED_Printf(0,  8, OLED_6X8, "RUN  %5ldmHz", (long)Sweep_GetFreqMHz());
			OLED_Printf(0, 16, OLED_6X8, "T%6ld/%6ldms", (long)Sweep_GetElapsedMs(), (long)Sweep_GetTotalMs());
			OLED_Printf(0, 24, OLED_6X8, "Ref%+06d I%+06d", BalRateRef, BalCurCmd);
			OLED_Printf(0, 32, OLED_6X8, "Ang%+05d ThR%+05d", Att_ToDeg10(BalTheta), Att_ToDeg10(BalThetaRef));
			OLED_Printf(0, 40, OLED_6X8, "SpdL%+05d SpdR%+05d", SpdActL, SpdActR);
			OLED_Printf(0, 48, OLED_6X8, "Frm%6ld Drop%4ld", (long)Sweep_GetFrames(), (long)Sweep_GetDrops());
		}
		else
		{
			if (Att_GyroCalibFlag)
			{
				OLED_Printf(0,  8, OLED_6X8, "GYRO CAL...");
				OLED_Printf(0, 16, OLED_6X8, "Cal%4d/1000", Att_GyroCalibCnt);
			}
			else
			{
				if (CtrlEn)		{OLED_Printf(0,  8, OLED_6X8, "ARMED K1:STOP");}
				else			{OLED_Printf(0,  8, OLED_6X8, "IDLE  K1:START");}

				if (LastResult == 1)		{OLED_Printf(0, 16, OLED_6X8, "LAST: DONE");}
				else if (LastResult == 2)	{OLED_Printf(0, 16, OLED_6X8, "LAST: ABORT/FALL");}
				else if (LastResult == 3)	{OLED_Printf(0, 16, OLED_6X8, "LAST: OVERSPEED");}
				else if (CtrlEn)			{OLED_Printf(0, 16, OLED_6X8, "ThRef = 0.0 deg");}
				else						{OLED_Printf(0, 16, OLED_6X8, "K1:Start K2:Cal");}
			}

			OLED_Printf(0, 24, OLED_6X8, "Ang%+05d ThR%+05d", Att_ToDeg10(BalTheta), Att_ToDeg10(BalThetaRef));
			OLED_Printf(0, 32, OLED_6X8, "Cur%+05d Trn%+05d", BalCurCmd, BalTurnCmd);
			OLED_Printf(0, 40, OLED_6X8, "SpdL%+05d SpdR%+05d", SpdActL, SpdActR);
			OLED_Printf(0, 48, OLED_6X8, "Frm%6ld Drop%4ld", (long)Sweep_GetFrames(), (long)Sweep_GetDrops());
		}

		if (!IMUOK)	{OLED_Printf(0, 56, OLED_6X8, "IMU NOT FOUND %02X", LSM6DS3_WhoAmI);}
		else if (Att_GyroCalibFlag)	{OLED_Printf(0, 56, OLED_6X8, "Hold still: gyro cal");}
		else		{OLED_Printf(0, 56, OLED_6X8, "PC: BLE 9600");}

		OLED_Update();
	}
}

void TIM1_UP_IRQHandler(void)
{
	uint8_t Do1ms;

	if (TIM_GetITStatus(TIM1, TIM_IT_Update) == SET)
	{
		/*定时中断函数 500us 自动执行一次（2kHz）*/
		TIM_ClearITPendingBit(TIM1, TIM_IT_Update);

		/*---------------- 2kHz 段：IMU 读取 + 每轴一阶低通 ----------------*/
		if (IMUOK)
		{
			LSM6DS3_ReadAxes(AccRaw, GyroRaw);
			Att_FilterAxes(AccRaw, GyroRaw);
		}

		/*---------------- 2 分频：以下全部为 1ms 节拍 ----------------*/
		Do1ms = 0;
		Tick1ms ++;
		if (Tick1ms >= 2)
		{
			Tick1ms = 0;
			Do1ms = 1;
		}

		if (Do1ms)
		{
			Key_Tick();						//按键每 20ms 采样一次，进主循环读键码

			if (IMUOK)
			{
				/*姿态解算：吃 2kHz 低通后的最新值，积分步长按 1ms 算；
				   K2 陀螺校准也是在这个 1ms 节拍里累加陀螺三轴*/
				Att_Update(Att_AccFlt, Att_GyroFlt);
			}

			/*---------------- 50ms：编码器测速 + 差速转向环 + 测速保护 ----------------*/
			EncDiv ++;
			if (EncDiv >= SPD_PERIOD_MS)
			{
				int32_t RPM_L, RPM_R;

				EncDiv = 0;
				EncL = Encoder_Get(1);		//左轮，TIM2；读取后清零
				EncR = Encoder_Get(2);		//右轮，TIM4；读取后清零

				/* 1 计数 = 2.93993 rpm；Q12 定点，+2048 做四舍五入 */
				RPM_L = ((int32_t)EncL * ENC_TO_RPM_Q12 + 2048) >> 12;
				RPM_R = ((int32_t)EncR * ENC_TO_RPM_Q12 + 2048) >> 12;
				if (RPM_L >  32767)	{RPM_L =  32767;}
				if (RPM_L < -32768)	{RPM_L = -32768;}
				if (RPM_R >  32767)	{RPM_R =  32767;}
				if (RPM_R < -32768)	{RPM_R = -32768;}
				SpdActL = (int16_t)RPM_L;
				SpdActR = (int16_t)RPM_R;

				if (CtrlEn)
				{
					/* 任一轮超过 SPD_LIMIT_RPM：立刻撤控制，主循环停机并回 abort */
					if (SpdActL > SPD_LIMIT_RPM || SpdActL < -SPD_LIMIT_RPM ||
					    SpdActR > SPD_LIMIT_RPM || SpdActR < -SPD_LIMIT_RPM)
					{
						SpeedStop = 1;
						CtrlEn = 0;
						BalTurnCmd = 0;
						BalCurCmd = 0;
						CurRefL = 0;
						CurRefR = 0;
						if (Sweep_IsRunning())	{Sweep_Abort(2);}
					}
					else
					{
						/* 转向环目标 0rpm；差动 ΔI 加左轮、减右轮，不用陀螺 GZ */
						BalTurnCmd = TurnLoop_Update(0,
						                             (int16_t)((int32_t)SpdActL - (int32_t)SpdActR),
						                             &PidTurn);
					}
				}
			}

			/*---------------- 1ms 控制：角度扫频 → 角速度环 + 转向差模 ----------------*/
			{
				int32_t th   = (int32_t)BAL_TH_SIGN * (int32_t)Att_Pitch16 - BAL_MECH_CENTER;
				int16_t gyro = (int16_t)((int32_t)BAL_TH_SIGN * (int32_t)Att_GyroRaw);

				BalTheta = (int16_t)th;

				if (CtrlEn)
				{
					if (th > BAL_FALL_LSB || th < -BAL_FALL_LSB)
					{
						/*倒地保护：立刻关控制，由主循环撤驱动并回 abort*/
						FallStop = 1;
						CtrlEn = 0;
						if (Sweep_IsRunning())	{Sweep_Abort(1);}
						BalThetaRef = 0;
						BalRateRef  = 0;
						BalCurCmd   = 0;
						BalTurnCmd  = 0;
						CurRefL = 0;
						CurRefR = 0;
					}
					else
					{
						/* 始终用角度环：空闲 θref=0；扫频/点间载波由 NCO 给 θref。
						   角度环输出 BalRateRef 是角速度 PI 的输入（ωref）。 */
						BalThetaRef = Sweep_NextRef();
						BalRateRef  = AngleLoop_Update(BalThetaRef, BalTheta, &PidAng);
						BalCurCmd = RateLoop_Update(BalRateRef, gyro, &PidRate);
						if (BalCurCmd >  BAL_CUR_MAX)	{BalCurCmd =  BAL_CUR_MAX;}
						if (BalCurCmd < -BAL_CUR_MAX)	{BalCurCmd = -BAL_CUR_MAX;}

						/*共模（前后平衡）+ 差模（编码器差速转向）并联合成，单轮再钳到 ±1200mA*/
						{
							int32_t curL = (int32_t)BalCurCmd + (int32_t)BalTurnCmd;
							int32_t curR = (int32_t)BalCurCmd - (int32_t)BalTurnCmd;

							if (curL >  CL_REF_MAX)	{curL =  CL_REF_MAX;}
							if (curL < -CL_REF_MAX)	{curL = -CL_REF_MAX;}
							if (curR >  CL_REF_MAX)	{curR =  CL_REF_MAX;}
							if (curR < -CL_REF_MAX)	{curR = -CL_REF_MAX;}
							CurRefL = (int16_t)curL;
							CurRefR = (int16_t)curR;
						}

						/* 数据流通道：ch0=ωref（PI输入），ch1=BalCurCmd（PI输出） */
						if (Sweep_IsRunning())	{Sweep_Tick1ms(BalRateRef, BalCurCmd);}
					}
				}
				else
				{
					BalThetaRef = 0;				//停机：角度指令 0，电流指令 0
					BalRateRef  = 0;
					BalCurCmd   = 0;
					BalTurnCmd  = 0;
					CurRefL = 0;
					CurRefR = 0;
				}
			}
		}	/*1ms 节拍结束*/

		/*退出前再次检查标志位：若已置1，说明本次ISR执行时间超过了500us，发生了中断重叠*/
		if (TIM_GetITStatus(TIM1, TIM_IT_Update) == SET)
		{
			ISRError = 1;
			TIM_ClearITPendingBit(TIM1, TIM_IT_Update);
		}

		/*退出前读取计数器的值，此值即ISR占用时间（TIM1计数时钟1MHz，1个计数=1us）*/
		ISRTime = TIM_GetCounter(TIM1);
	}
}
