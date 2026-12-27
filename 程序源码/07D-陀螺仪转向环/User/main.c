#include "stm32f10x.h"                  // Device header
#include <stdio.h>                      // printf：已在 Serial.c 重定向到 USART1
#include <string.h>                     // strcmp/strcpy：滑块名称映射用
#include "Delay.h"
#include "OLED.h"
#include "LED.h"
#include "Timer.h"
#include "Key.h"
#include "Motor.h"
#include "Encoder.h"
#include "Serial.h"
#include "BlueSerial.h"
#include "LSM6DS3.h"
#include "ADC.h"
#include "CurrentLoop.h"
#include "SpeedLoop.h"
#include "Attitude.h"
#include "Balance.h"
#include "LC.h"						//LC 二进制协议（雷达侧 ESP32 下发速度/转向）

/*OLED和LED测试*/
/*下载此段程序后，OLED屏幕上会显示一些测试内容，STM32板载的LED会以1s为周期闪烁*/
/*本次仅测试非阻塞按键与OLED显示，此段用#if 0屏蔽，保留备查*/
#if 0
int main(void)
{
	/*模块初始化*/
	OLED_Init();	//OLED初始化
	LED_Init();		//LED初始化，此LED为STM32板载连接在PC13端口的LED
	
	/*显示测试字符串*/
	/*此OLED模块与STM32入门教程中的OLED模块不一样，不能通用*/
	/*OLED模块教程，可以参考链接：https://www.bilibili.com/video/BV1EN41177Pc*/
	OLED_Printf(0, 0, OLED_8X16, "Hello World!");	//8X16字体
	OLED_Printf(0, 16, OLED_6X8, "Hello World!");	//6X8字体
	
	/*调用OLED功能函数后，必须调用OLED_Update，否则OLED将不会收到任何数据*/
	OLED_Update();
	
	while (1)
	{
		LED_ON();			//LED点亮
		Delay_ms(500);		//延时500ms
		LED_OFF();			//LED熄灭
		Delay_ms(500);		//延时500ms
		LED_Turn();			//LED亮灭状态取反
		Delay_ms(500);		//延时500ms
		LED_Turn();			//LED亮灭状态取反
		Delay_ms(500);		//延时500ms
	}
}
#endif

/*分级菜单：主界面、电磁时间常数测量、反电动势系数测量、电流零点校准、电流闭环*/
/*按键引脚：K1-PB10，K2-PB11，K3-PA5，K4-PA4*/
/*IMU引脚：CS-PA15，SCK-PB3，MISO-PB4，MOSI-PB5，INT1-PB0，SCx-PB1*/
/*电流采样：PA2-左电机，PA3-右电机，由TIM3_TRGO在PWM周期中点触发，DMA搬运*/
/*菜单结构：K1进入Te Test（堵转测电磁时间常数），K2进入Ce Test（测反电动势系数）*/
/*          K3进入Current Ctrl（电流闭环，两轮同步给一条指令），K4进入电流零点校准*/
/*          （K2原为Speed Ctrl：速度环串电流环，速度环输出即两轮各自的电流目标）*/
/*电流环跑在DMA1通道1传输完成中断里，20kHz，与PWM同一节拍；TIM1中断跑2kHz，其中1ms节拍由2分频得到*/
/*Te/Ce测试界面用K2、K3加减左轮占空比，K4保存并返回主界面；测试期间右轮始终保持短路制动*/
/*IMU按2kHz读取，每次突发读12字节约70us；六轴各做时间常数2ms的一阶低通后再交给姿态解算*/
/*DS:Ce=Ea/(n*减速比)，Ea=Ua-Ia*Ra，Ra取额定2.15Ω；n为输出轴rpm，乘减速比换成转子rpm*/
/*    Te:一阶系统i(t)=Iss*(1-e^(-t/τ))，电流升到稳态63.2%所用的时间就是τ=L/R*/

/*==============================================================================
  07D-陀螺仪转向环（最终版）

  控制结构（由内到外）：
      · 电流环   20kHz PI
      · 角速度环 1ms PI，输出经 1.32Hz/−45° 滞后 + 0.5Hz/60° 超前校正
      · 角度环   1ms P
      · 速度环   50ms PI，输出经 1ms 低通（τ=16ms）后限幅 ±10°
      · 位置环   50ms PD，与速度环输出并联后限幅 ±10°
      · 转向环   1ms PI，Z轴偏航角速度反馈，目标 ±200.0°/s，差动电流 ±600mA
  采样与通信：IMU 2kHz 采样、2ms 一阶低通，姿态解算 1kHz；OLED 直立页显示
             俯仰、偏航、电流和转速；支持蓝牙 [pid,名称,数值] 调参。
  安全：|θ|>40° 倒地保护；低速且车轮超速时车被拿起保护；停机短路制动。
  自校准：低速 |速度指令|<100rpm 时，机械中值在 ±2° 内扰动观察自校准。
  极性：前倾为正、前进为正、电流正为车轮前转；前倾→负 ωref→正电流→回正；
        右转→正 ΔI→左轮快、右轮慢。
  角度约定：-32768~32767 ↔ -180~+180°，1 LSB=360/65536=0.0054932°；
            显示与串口用 0.1° 整数（Att_ToDeg10）。
  偏航约定：内部 0.1°/s 整数（deg10/s），右转为正；OLED 显示 °/s 一位小数。
==============================================================================*/

/*---------------- 菜单状态 ----------------*/
#define MENU_MAIN	0			//上电初始界面
#define MENU_TC		1			//电磁时间常数测量，堵转，20kHz阶跃响应
#define MENU_SPD_CTRL		2	//速度电流双闭环
#define MENU_CAL	3			//电流零点校准
#define MENU_CUR_CTRL		4			//电流闭环控制，两轮共用一条指令
#define MENU_ATT			5			//俯仰角解算：三路角度观测 + 零偏标定，不驱动电机
#define MENU_BAL			6			//直立环 + 速度环串级，驱动电机

/*---------------- 车被拿起保护 ----------------*/
#define PICKUP_CMD_RPM		100		//速度指令绝对值小于此值才启用保护
#define PICKUP_SPD_RPM		1000		//任一车轮实测转速绝对值大于此值即判断为被拿起/飞车

/*---------------- 机械中值自动校准（扰动观察） ----------------*/
#define MECH_CAL_CENTER_LIMIT_LSB	364		//±2° = 2×65536/360 ≈ 364 角度LSB
#define MECH_CAL_CMD_MAX_RPM		100		//仅低速 |速度指令|<100rpm 时校准
#define MECH_CAL_SETTLE_SAMPLES		20		//每次扰动后先等 20×50ms=1s
#define MECH_CAL_WIN_SAMPLES		20		//观察 20×50ms=1s 的 |速度误差| 平均
#define MECH_CAL_STEP_LSB			18		//初始扰动步长 0.1°
#define MECH_CAL_STEP_MIN_LSB		2		//最小步长 ≈0.011°
#define MECH_CAL_EPS_SUM			4		//平均误差变化小于 0.2rpm 视为无变化
#define MECH_CAL_MIN_COST_SUM		10		//平均误差 ≤0.5rpm 视为已足够小，暂停扰动

/*---------------- 测量用常量 ----------------*/
#define VBAT_V			12.6f		//供电电压，按占空比折算电枢平均电压
#define ENC_CPR			44.0f		//编码器磁铁转一圈的计数值
#define ENC_PERIOD_S	0.05f		//编码器读取周期，50ms
#define GEAR_RATIO		9.27666f	//减速比
#define ENC_TO_RPM		(60.0f / (ENC_CPR * ENC_PERIOD_S * GEAR_RATIO))	//每50ms计数值换算成输出轴rpm

uint8_t KeyNum;
int8_t PWML, PWMR;					//左右电机PWM设定值，范围-100~100，0为短路制动
volatile int8_t TestPWM;			//测试界面的左轮占空比，0~TEST_PWM_MAX
volatile uint8_t MenuState;			//当前菜单状态
volatile float CeSaved = 0.001055f;		//已保存的反电动势系数，单位V/rpm（按转子转速），-1表示未测出
volatile int16_t TeSaved = EMF_TE_US_L;	//已保存的左轮电磁时间常数，单位us
volatile int16_t TeLive = -1;			//本轮测出的电磁时间常数，单位us
volatile int16_t IssLive;				//本轮阶跃响应的稳态电流，单位mA
int32_t TeAvg = -1;					//多轮平滑用的中间值，-1表示还没起步
volatile float CeLive = -1.0f;		//本次测量的实时反电动势系数
float CeSum;						//累加和，用于多点平均
uint16_t CeCnt;					//累加次数

volatile int16_t EncL, EncR;			//编码器50ms增量，左TIM2、右TIM4
uint8_t EncDiv;						//编码器读取分频计数，50ms取一次
#define SER_PERIOD_MS	25			//示波帧发送节拍，25ms=40Hz；9600下一帧21字节占21.88ms，占87.5%，余量3.1ms
uint8_t SerDiv;						//示波帧发送分频计数，1ms中断里累加，满25ms发一次
uint8_t Tick1ms;					//2kHz中断里分频出1ms节拍的计数，0/1
uint8_t IMUOK;
uint8_t AttCalStep = 0;						//姿态页校准进度：0=下一次按K1校陀螺，1=下一次按K1校加速度计
uint8_t AttRawView = 1;						//姿态页显示模式：0=角度页，1=原始三轴页，K2切换
											//当前处于轴/量程核对阶段，默认进原始值页；核对完改回 0
volatile int16_t AccRaw[3], GyroRaw[3];		//ISR写入、主循环读取，必须加volatile

/*==============================================================================
  四环的输入/输出变量与 PID 状态，全部在本文件定义，模块里不再藏静态实例。
  每个环的更新函数只吃形参、吐返回值，模块之间不通过全局量耦合。
==============================================================================*/
/*---- 电流环（20kHz，DMA 中断里跑）----*/
volatile int16_t CurRefL, CurRefR;			//电流指令，mA（角速度环写）
volatile int16_t CurActL, CurActR;			//本拍实测电流，mA
volatile int16_t CurDutyL, CurDutyR;		//本拍输出，CCR
volatile int16_t CurFfL, CurFfR;			//角速度误差前馈，CCR（直接叠加到两路CCR，即平均CCR）

/*---- 角速度误差前馈自适应（5ms 采样并每 5ms 更新系数，见 RateFf_Update）----*/
#define AFF_SAMPLE_DIV	5		//采样分频：1ms 节拍 / 5 = 5ms 采一次角速度
#define AFF_WIN_LEN		1		//评估窗口长度：1 点 = 5ms，即 Kff 每 5ms 更新一次
#define AFF_WARM_WIN	200		//使能后预热窗口数：200 × 5ms = 1s，只统计不评估
#define AFF_KFF_MAX		500		//前馈系数上限，0.01CCR/dps（=5.00）
#define AFF_KFF_STEP	50		//初始试探步长，0.01CCR/dps（=0.50）
#define AFF_KFF_STEP_MIN 10		//反向衰减后的最小步长，0.01CCR/dps（=0.10）
#define AFF_ERR_EPS		57		//0.5°/s 死区（角速度陀螺LSB，1LSB=8.75mdps）
#define AFF_CCR_MAX		1800	//前馈输出限幅 ±1800CCR，给电流环PI留半量程
static int16_t AffKff;				//当前前馈系数，0.01CCR/dps（0~500，初始0）
static int16_t AffStep;				//当前试探步长，0.01CCR/dps（反向时减半，最小10）
static int16_t AffBestKff;			//本轮基准（最优）系数
static int16_t AffBestErr;			//基准系数对应的窗口最大误差，角速度陀螺LSB
static int16_t AffWinMax;			//本窗口内最大 |ωact-ωref|，角速度陀螺LSB
static int8_t  AffDir;				//试探方向 +1/-1
static uint8_t AffWinCnt;			//窗口内样本计数
static uint8_t AffWarm;				//使能后丢弃的预热窗口数
static uint8_t AffInited;			//1=已记录基准误差
static uint8_t AffDiv;				//5ms 采样分频计数（1ms 节拍累加）
MyPID_t PidCurL, PidCurR;				//两轮电流环 PID 状态（CurrentLoop 中断里要用，不能 static）

/*---- 角度环 P（1ms，TIM1 中断里跑）：θref - θ --> ωref ----*/
volatile int16_t BalTheta;					//实测融合角，角度LSB（前倾为正，已扣机械中值）
volatile int16_t BalThetaRef;				//目标俯仰角，角度LSB（速度环出、低通+限幅后）
volatile int16_t BalRateRef;				//目标角速度，陀螺LSB（角度环输出）
static MyPID_t PidAng;						//角度环 P 参数（数值在 main 里 MyPID_Init 填）
/*---- 角速度环 PI（1ms，TIM1 中断里跑）：ωref - ω --> 电流指令 ----*/
volatile int16_t BalCurCmd;					//电流指令，mA（角速度环输出，直立环的最终输出）
static MyPID_t PidRate;						//角速度环 PI 参数

/*---- 速度环（50ms，TIM1 中断里跑）----*/
static MyPID_t PidSpd;						//速度环 PI 状态
static int16_t SpdCmdRaw;					//速度环原始输出，角度LSB，50ms刷新
static int32_t SpdCmdQ4;					//倾角指令低通累加器，Q4，1ms刷新

/*---- 位置环 PD（50ms，TIM1 中断里跑）：位置误差(mm) --> 倾角指令 ----*/
volatile int32_t PosErr_um;					//位置误差累加器，µm（1LSB=1µm，正=落后于目标）
static MyPID_t PidPos;						//位置环 PD 状态
static int16_t PosCmdRaw;					//位置环输出，角度LSB，50ms刷新

/*---- 转向环（偏航角速度环，1ms，TIM1 中断里跑）：目标/实测偏航角速度 --> 差动电流 ----*/
volatile int16_t BalYawRef;					//目标偏航角速度，0.1°/s（右摇杆，右转为正）
volatile int16_t BalYawAct;					//实测偏航角速度，0.1°/s（GZ 换算，右转为正）
volatile int16_t BalYawCmd;					//差动电流，mA（转向环输出，加左轮减右轮）
static uint8_t LcOwned;						//1=当前速度/转向目标由 LC 指令驱动（掉线超时后回零）
static volatile int16_t BalSpdAct;				//实测车速 rpm（左右轮平均 + IMU 切向修正，50ms 刷新，LC 遥测用）
volatile uint8_t BalLift;						//1=车被拿起保护触发并已停机
volatile int16_t BalMechCenter = BAL_MECH_CENTER;	//运行时机械中值，角度LSB，初值 BAL_MECH_CENTER

/*---- 机械中值自动校准状态（扰动观察）----*/
static int16_t MechBestCenter = BAL_MECH_CENTER;	//当前找到的最优机械中值
static int32_t MechBestCostSum;					//最优值对应的1s |速度误差| 累加和
static int32_t MechCostSum;						//当前观察窗内的 |速度误差| 累加和
static volatile int16_t MechLastCostAvg;		//最近一次1s平均 |速度误差|，rpm
static int16_t MechStep = MECH_CAL_STEP_LSB;	//当前扰动步长，角度LSB
static int8_t  MechDir = 1;						//当前扰动方向 +1/-1
static uint8_t MechInited;						//1=已建立基线
static uint8_t MechPhase;						//0=建立阶段，1=观察阶段
static uint8_t MechPhaseCnt;					//当前阶段已过50ms拍数
static MyPID_t PidYaw;						//转向环 PI 参数
static void MechCal_Stop(void);				//机械中值校准状态复位（实现见后）
volatile uint16_t ISRTime;					//ISR退出时的TIM1计数值，即ISR占用时间（us）
volatile uint8_t ISRError;					//ISR超时标志，1表示本次ISR执行超过1ms
volatile uint16_t CurSampleBuf_L[100],CurSampleBuf_R[100];
volatile uint8_t CurSampleIdx;
volatile float CurAvg_L, CurAvg_R;				//100点滑动平均后的电流值，单位A
volatile uint16_t CurAvgRaw_L, CurAvgRaw_R;		//100点滑动平均后的ADC原始值，用于零点校准
volatile int16_t CurInst_L, CurInst_R;			//瞬时电流值，单位mA，已减去运行时零点（右轮已取反）
int32_t CurSum_L, CurSum_R;						//滑动累加和，100×4095=409500，int32足够

/**
  * 函    数：电流滑动平均缓冲区复位
  * 参    数：无
  * 返 回 值：无
  * 说    明：用当前ADC读数把100点缓冲区填满，并把累加和置为对应值，
  *           这样从第一个中断开始滑动平均就是有效值，不必等100ms收敛
  */
void CurAvg_Reset(void)
{
	uint16_t RawL = ADC_GetRaw(ADC_CURRENT_LEFT);		//当前左电机ADC原始值
	uint16_t RawR = ADC_GetRaw(ADC_CURRENT_RIGHT);		//当前右电机ADC原始值
	uint8_t i;

	for (i = 0; i < 100; i ++)
	{
		CurSampleBuf_L[i] = RawL;						//缓冲区全部填成当前值
		CurSampleBuf_R[i] = RawR;
	}
	CurSum_L = (int32_t)RawL * 100;						//累加和与填满后的缓冲区一致
	CurSum_R = (int32_t)RawR * 100;
	CurSampleIdx = 0;									//下一次从第0个位置开始替换

	CurAvgRaw_L = RawL;
	CurAvgRaw_R = RawR;
	CurAvg_L = ADC_RawToCurrentA(ADC_CURRENT_LEFT,  CurAvgRaw_L);		//A，已减零点，右轮已取反
	CurAvg_R = ADC_RawToCurrentA(ADC_CURRENT_RIGHT, CurAvgRaw_R);
	CurInst_L = ADC_RawToCurrentmA(ADC_CURRENT_LEFT,  RawL);			//mA，已减零点
	CurInst_R = ADC_RawToCurrentmA(ADC_CURRENT_RIGHT, RawR);
}

/**
  * 函    数：在OLED指定行显示一个定点角度
  * 参    数：Y      行坐标（0/8/16/.../56）
  * 参    数：Label  定宽标签，建议6字符，如 "Pitch "
  * 参    数：Angle16 16位定点角度（-32768~32767 ↔ -180~180°）
  * 返 回 值：无
  * 说    明：显示到 0.1°，带正负号；先取绝对值再拆整数/小数位，
  *           避免 C 的负数取模得到 "-0.5" 被印成 "0.5"
  */
static void Att_ShowAngle(uint8_t Y, char *Label, int16_t Angle16)
{
	int16_t Deg10 = Att_ToDeg10(Angle16);
	char Sign = (Deg10 < 0) ? '-' : '+';
	int16_t Mag = (Deg10 < 0) ? (int16_t)(-Deg10) : Deg10;

	OLED_Printf(0, Y, OLED_6X8, "%s%c%02d.%01d", Label, Sign, Mag / 10, Mag % 10);
}

/**
  * 函    数：在OLED指定位置显示一个偏航角速度
  * 参    数：X      列坐标（像素，6x8字体每字符6px）
  * 参    数：Y      行坐标（0/8/16/.../56）
  * 参    数：Yaw10  偏航角速度，单位0.1°/s
  * 返 回 值：无
  * 说    明：输出 "+012.0" 这种 6 字符定宽格式，单位 °/s 由调用方补。
  *           先取绝对值再拆整数/小数位，避免 -0.5 被印成 "0.5"。
  */
static void Yaw_ShowDps(uint8_t X, uint8_t Y, int16_t Yaw10)
{
	char Sign = (Yaw10 < 0) ? '-' : '+';
	int16_t Mag = (Yaw10 < 0) ? (int16_t)(-Yaw10) : Yaw10;

	OLED_Printf(X, Y, OLED_6X8, "%c%03d.%01d", Sign, Mag / 10, Mag % 10);
}

/**
  * 函    数：进入指定菜单
  * 参    数：State 目标菜单
  * 返 回 值：无
  * 说    明：进入测量界面时把占空比归零、累加器清空，保证界面显示从0重新开始
  */
void Menu_Enter(uint8_t State)
{
	MenuState = State;
	TestPWM = 0;
	CeSum = 0.0f;  CeCnt = 0;  CeLive = -1.0f;
	TeLive = -1;   IssLive = 0;  TeAvg = -1;

	if (State == MENU_CUR_CTRL || State == MENU_SPD_CTRL || State == MENU_BAL)
	{
		/*先清指令再使能：CurRef 是全局量，上一页退出时可能是满幅值，
		  若先使能再清，中间那几微秒 20kHz 电流环会照着旧指令出力*/
		CurRefL = 0;
		CurRefR = 0;
		CurrentLoop_SetEnable(1);		//进入即接管电机，零电流制动
	}
	else
	{
		CurrentLoop_SetEnable(0);		//其余界面由主循环直接给占空比

		/*短路制动：电流环关闭后不再写 CCR，若不清零，电机就会保持上一页
		  最后的占空比继续转。姿态页绝不允许带转，主界面/校准页同理*/
		Motor_SetDuty(1, 0);
		Motor_SetDuty(2, 0);
	}

	/*速度界面：速度给定归零后由速度环接管电流指令；其余界面放手*/
	if (State == MENU_SPD_CTRL)
	{
		SpdRefL = 0;
		SpdRefR = 0;
		SpeedLoop_SetEnable(1);
	}
	else
	{
		SpeedLoop_SetEnable(0);
	}

	/*姿态界面：两段校准的进度从"先陀螺"重新开始，避免上次退出时停在第二段*/
	if (State == MENU_ATT)
	{
		AttCalStep = 0;
	}

	/*直立界面：进页面先停机，速度给定归零，等 K1 手动使能。
	   绝不自动起转——上电就闭环、车还拿在手里，是最容易出事的一种做法*/
	if (State == MENU_BAL)
	{
		SpdRefL = 0;
		SpdRefR = 0;
		BalYawRef = 0;						//转向目标也归零，避免上一页残留的摇杆值
		Balance_SetEnable(0, &PidSpd, &PidYaw);
		BalLift = 0;
		MechCal_Stop();
	}
}

/**
  * 函    数：返回主界面
  * 参    数：无
  * 返 回 值：无
  * 说    明：占空比归零即短路制动，PWML在下一轮主循环被刷成0
  */
void Menu_Quit(void)
{
	Balance_SetEnable(0, &PidSpd, &PidYaw);	//先撤直立环，它会以1kHz持续写电流指令
	SpeedLoop_SetEnable(0);				//再撤速度环，否则它会在电流环关掉后继续写指令
	CurrentLoop_SetEnable(0);			//再关电流环，主循环才拿回电机控制权
	TestPWM = 0;

	/*关电流环只是停止写 CCR，硬件仍保持上一次的值，必须显式清零才是短路制动*/
	Motor_SetDuty(1, 0);
	Motor_SetDuty(2, 0);

	Att_CalibFlag = 0;					//中止未完成的姿态零偏标定，下次进来重新开始
	Att_CalibKind = ATT_CAL_NONE;		//中止时把"正在校哪一步"一起清掉

	MenuState = MENU_MAIN;
}

int main(void)
{
	/*模块初始化*/
	OLED_Init();			//OLED初始化
	Key_Init();				//非阻塞式按键初始化

	IMUOK = LSM6DS3_Init();	//LSM6DS3初始化，返回1表示ID校验通过
	Att_Init();				//姿态解算初始化：清零偏/清融合累加器，必须在TIM1使能之前

	Motor_Init();			//电机初始化，内含PWM_Init，TIM3跑20kHz并输出ADC触发用的TRGO
	                        //上电即处于短路制动态
	Encoder_Init();			//编码器初始化：左TIM2(PA0/PA1)、右TIM4(PB6/PB7)

	ADC_CurrentInit();		//电流采样初始化，依赖TIM3的TRGO，必须在Motor_Init之后
	CurrentLoop_Init();		//电流环初始化：给DMA1通道1开传输完成中断（20kHz），必须在ADC之后
	CurrentLoop_SetEMF(CeSaved, GEAR_RATIO);	//反电动势前馈系数（已停用，函数体为空）
	SpeedLoop_Init();		//速度页的速度环初始化：测速变量、两轮PI积分器清零
	Balance_Init();			//直立环初始化：默认停机，必须在Timer之前

	/*========== PID 参数（Q12，当前 07D 代码） ==========
	  电流环  Kp=2844,  KiTs=157,   输出 ±3600CCR
	  位置环  Kp=3000,  Kd=10500,   输出 ±1820（±10°）
	  速度环  Kp=72000, KiTs=712,   输出 ±1820（±10°）
	  角度环  Kp=18000,             输出 ±BAL_RATE_MAX（±90°/s）
	  角速度环 Kp=113,  KiTs=1,     输出 ±1200mA
	  转向环  Kp=819,   KiTs=8,     输出 ±600mA
	  Q12 原码；改参数时同步修改本表与下方 MyPID_Init。
	========================================================================*/
	MyPID_Init(&PidCurL,  2844,  157,  0,    3600, 12);			//左轮电流环 PI
	MyPID_Init(&PidCurR,  2844,  157,  0,    3600, 12);			//右轮电流环 PI
	MyPID_Init(&PidAng,   18000, 0,    0,    BAL_RATE_MAX,  12);	//角度环 P
	MyPID_Init(&PidRate,  113,   1,    0,    BAL_CUR_MAX,   12);	//角速度环 PI
	MyPID_Init(&PidYaw,   819,   8,    0,    BAL_YAW_CUR_MAX, 12);	//转向环 PI
	MyPID_Init(&PidSpd,   72000, 1024,  00,    BAL_SPD_OUT_MAX, 12);	//速度环 PI（±10°）
	MyPID_Init(&PidPos,   3000,   0,    10500, BAL_SPD_OUT_MAX, 12);	//位置环 PD（±10°）
	Serial_Init();			//USART1（PA9/PA10）9600，示波帧走TXE中断，可收摇杆包
	LC_Init();				//LC 接收状态机清零（雷达侧 ESP32 下发速度/转向）
	CurAvg_Reset();			//滑动平均缓冲区用当前读数填满，避免上电后100ms内平均值偏小

	Timer_Init();			//定时器初始化，1ms定时中断一次（放在最后，保证前面模块都就绪）

	while (1)
	{
		LC_Service();				//把待发的 LC 回执交给串口（上一帧没发完就下一圈再试）
		OLED_Clear();				//先清显存，避免上一次的长字符串留下残影

		KeyNum = Key_GetNum();		//获取键码，松手瞬间返回一次

		/*---------------- 上位机改目标转速/转向（两种格式都收） ----------------*/
		/*格式二（先查，精度高）：串口助手直接发数字，行尾\r\n
		  "100\r\n" 就是目标100rpm，分辨率1rpm、无死区、不乘9
		格式一（后查，兼容手机App）：[joystick,LH,LV,RH,RV]，LV/RH是±100百分比
		直立页例外：摇杆只改目标速度与转向，**不切界面**——一切界面 BalEn 就被清零，
		          车会直接拍地。LV 满量程映射到 ±MAX_SPEED_RPM（±450rpm），
		          RH 满量程映射到 ±BAL_YAW_SPD_MAX（±200.0°/s 偏航角速度）。
		其余界面收到指令仍会切进速度界面并使能速度环；
		注意这会打断正在进行的零点校准，校准期间别连上位机*/
		{
			/*在线调参，两种包都收，数值都是物理值×1000：
			  [pid,akp,1213]            本项目原来的写法
			  [slider,BalKp,1213]       参考工程上位机滑块的写法
			  必须排在摇杆解析之前：非调参包本函数不消费，留给 Serial_GetJoystick，
			  反过来先调摇杆解析就会把调参包当"未知标签"吃掉*/
			char PidName[12];			//要装下 "SpeedKp"，6字节会被截断
			int32_t PidVal;
			if (Serial_GetPidCmd(PidName, sizeof(PidName), &PidVal))
			{
				/*蓝牙/串口都走这条：短名 akp/akd/rkp/rki/tkp/tki/vkp/vki 直接用，
				  滑块式长名（参考工程的 BalKp/TurnKp/SpeedKp 之类）先映射成短名*/
				if      (strcmp(PidName, "BalKp")   == 0)	{strcpy(PidName, "akp");}
				else if (strcmp(PidName, "RateKp")  == 0)	{strcpy(PidName, "rkp");}
				else if (strcmp(PidName, "RateKi")  == 0)	{strcpy(PidName, "rki");}
				else if (strcmp(PidName, "TurnKp")  == 0)	{strcpy(PidName, "tkp");}
				else if (strcmp(PidName, "TurnKi")  == 0)	{strcpy(PidName, "tki");}
				else if (strcmp(PidName, "YawKp")   == 0)	{strcpy(PidName, "ykp");}
				else if (strcmp(PidName, "YawKi")   == 0)	{strcpy(PidName, "yki");}
				else if (strcmp(PidName, "SpeedKp") == 0)	{strcpy(PidName, "vkp");}
				else if (strcmp(PidName, "SpeedKi") == 0)	{strcpy(PidName, "vki");}
                else if      (strcmp(PidName, "RateKd")   == 0)	{strcpy(PidName, "rkd");}
                else if (strcmp(PidName, "BalKd")    == 0)	{strcpy(PidName, "akd");}
                else if (strcmp(PidName, "PositionKp") == 0)	{strcpy(PidName, "poskp");}
                else if (strcmp(PidName, "PositionKd") == 0)	{strcpy(PidName, "poskd");}
				Balance_SetGain(PidName, PidVal, &PidAng, &PidRate, &PidYaw, &PidSpd, &PidPos);
			}
		}
		{
			int16_t CmdSpd, CmdYaw;
			if (Serial_GetRpm(&CmdSpd))				//格式二：裸数字直接就是rpm
			{
				if (MenuState != MENU_SPD_CTRL)
				{
					Menu_Enter(MENU_SPD_CTRL);		//内部会把SpdRef清零并使能速度环
				}
				SpdRefL = CmdSpd;					//清零之后再写，顺序不能颠倒
				SpdRefR = CmdSpd;					//两轮同速前进/后退
			}
			/*格式一：左摇杆 LV 出 CmdSpd（rpm），右摇杆 RH 出 CmdYaw
			  （0.1°/s 偏航角速度目标，右转为正）。转向量只喂给直立页的转向环；
			  速度页没有转向环，它靠 SpeedLoop 给两轮各算一条电流，不做差速*/
			if (Serial_GetJoystick(&CmdSpd, &CmdYaw))
			{
				if (MenuState == MENU_BAL)
				{
					/*直立模式：摇杆直接当目标速度，不切界面。
					  Serial_GetJoystick 已按 ±100→±MAX_SPEED_RPM 换算过，两页同一个上限，
					  这里原样用，不再按比例缩放。
					  死区已在 Serial_GetJoystick 里做过（JOY_DEADZONE），这里不重复*/
					SpdRefL = CmdSpd;
					SpdRefR = CmdSpd;

					/*右摇杆已经在 Serial 里换成 ±BAL_YAW_SPD_MAX，这里直接当偏航目标。
					  回中时 CmdYaw=0，转向环把偏航角速度拉回 0，车走直线*/
					BalYawRef = CmdYaw;
				}
				else
				{
					if (MenuState != MENU_SPD_CTRL)
					{
						Menu_Enter(MENU_SPD_CTRL);
					}
					SpdRefL = CmdSpd;
					SpdRefR = CmdSpd;
					BalYawRef = 0;					//离开直立页后不让转向目标留着
				}
			}

			/*超时保护：SER_CMD_TIMEOUT_MS=0时Serial_CmdExpired()恒返回0，这段等于不存在
			  改成非0后，串口停止发指令超过该时间就把目标转速归零，防失控。
			  直立页也要管：摇杆推着车跑、手机掉线时目标速度必须自己回零*/
			if ((MenuState == MENU_SPD_CTRL || MenuState == MENU_BAL) && Serial_CmdExpired())
			{
				SpdRefL = 0;
				SpdRefR = 0;
				BalYawRef = 0;			//掉线后也不能保持转向，偏航目标一起回中
			}
		}

		/*---------------- LC 二进制协议（雷达侧 ESP32 → STM32） ----------------*/
		/*只在直立页且直立环已运行时接管：速度轴 ±100 → ±400rpm（1.361m/s），
		  转向轴 ±100 → ±57.3°/s（右转为正），并原样回类型 3 回执。
		  未使能时不接管也不回执，上位机侧显示“等待双端零速确认”*/
		{
			int8_t LcSpd, LcTurn;
			uint32_t LcSeq;
			if (LC_TakeCmd(&LcSpd, &LcTurn, &LcSeq))
			{
				if (MenuState == MENU_BAL && BalEn)
				{
					SpdRefL = (int16_t)((int32_t)LcSpd * LC_SPD_FULL_RPM / 100);
					SpdRefR = SpdRefL;
					BalYawRef = (int16_t)((int32_t)LcTurn * LC_YAW_FULL_DEG10 / 100);
					LC_SendReply(LcSeq, LcSpd, LcTurn);
					LcOwned = 1;
				}
			}
			if (LcOwned && !LC_IsActive())
			{
				/*超过 LC_ACTIVE_MS 没收到有效 CMD（A 板/无线掉线）：目标回零，防止保持最后指令*/
				if (MenuState == MENU_BAL && BalEn)
				{
					SpdRefL = 0;
					SpdRefR = 0;
					BalYawRef = 0;
				}
				LcOwned = 0;
			}
		}

		/*---------------- LC 遥测：把实测车速/偏航/俯仰发回上位机网页 ----------------*/
		/*只在直立页已使能且 LC 活跃时发（kind=6，10Hz 内部节流）；发的是编码器+IMU 的
		  实测值，不是下发的目标值*/
		if (MenuState == MENU_BAL && BalEn && LC_IsActive())
		{
			LC_SendTelemetry((int16_t)((int32_t)BalSpdAct * 10), BalYawAct,
			                 (int16_t)(Att_ToDeg10(BalTheta) * 10),
			                 (uint8_t)((BalEn ? 1 : 0) | (BalFall ? 2 : 0)));
		}

		/*---------------- 按键处理：只处理当前菜单对应的按键 ----------------*/
		switch (MenuState)
		{
			case MENU_MAIN:
				if (KeyNum == 1)	//K1：进入直立环（主用界面）
				{
					Menu_Enter(MENU_BAL);
				}
				else if (KeyNum == 2)	//K2：进入俯仰角解算界面
				{
					Menu_Enter(MENU_ATT);
				}
				else if (KeyNum == 3)	//K3：进入速度控制
				{
					Menu_Enter(MENU_SPD_CTRL);
				}
				else if (KeyNum == 4)	//K4：进入电流零点校准
				{
					Menu_Enter(MENU_CAL);
				}
				break;
			case MENU_SPD_CTRL:
				/*K2/K3手动改速 = 退出上位机接管，之后串口指令的超时保护不再清零*/
				if (KeyNum == 2 || KeyNum == 3)	{Serial_CmdRelease();}
				if (KeyNum == 1)	//K1：转电流闭环页（测电流环用）
				{
					Menu_Enter(MENU_CUR_CTRL);
				}
                if (KeyNum == 2)	//K2：速度指令加10
				{
					if (SpdRefL < MAX_SPEED_RPM && SpdRefR < MAX_SPEED_RPM) {SpdRefL += 10;SpdRefR += 10;}
					else {SpdRefL = MAX_SPEED_RPM;SpdRefR = MAX_SPEED_RPM;}
				}
				else if (KeyNum == 3)	//K3：速度指令减10
				{
					if (SpdRefL > -MAX_SPEED_RPM && SpdRefR > -MAX_SPEED_RPM) {SpdRefL -= 10;SpdRefR -= 10;}
					else {SpdRefL = -MAX_SPEED_RPM;SpdRefR = -MAX_SPEED_RPM;}
				}
				else if (KeyNum == 4)	//K4：退出
				{
					Menu_Quit();
				}
				break;

			case MENU_BAL:
				if (KeyNum == 1)	//K1：启停
				{
					if (BalEn)
					{
						Balance_SetEnable(0, &PidSpd, &PidYaw);	//停止：清指令并短路制动
						MechCal_Stop();
						PosErr_um = 0;								//位置基准重新归零，下次启动不从旧误差起算
						PosCmdRaw = 0;
					}
					else if (IMUOK)
					{
						Balance_SetEnable(1, &PidSpd, &PidYaw);	//启动：清速度/转向积分、清指令后闭环
						BalLift = 0;
						MechCal_Stop();
						MyPID_Reset(&PidRate);						//角速度环积分也要清，否则一使能就踢一脚
						MyPID_Reset(&PidAng);
						MyPID_Reset(&PidPos);						//位置环首拍不出假微分
						PosErr_um = 0;
						PosCmdRaw = 0;
					}
				}
				else if (KeyNum == 2)	//K2：目标速度 +10rpm
				{
					/*按键调速 = 退出上位机接管，否则串口一超时就把刚调的值清零
					  （SER_CMD_TIMEOUT_MS 关着时这句无副作用）*/
					Serial_CmdRelease();
					if (SpdRefL < MAX_SPEED_RPM)	{SpdRefL += 10;}
					else							{SpdRefL  = MAX_SPEED_RPM;}
					SpdRefR = SpdRefL;
				}
				else if (KeyNum == 3)	//K3：目标速度 -10rpm
				{
					Serial_CmdRelease();
					if (SpdRefL > -MAX_SPEED_RPM)	{SpdRefL -= 10;}
					else							{SpdRefL  = -MAX_SPEED_RPM;}
					SpdRefR = SpdRefL;
				}
				else if (KeyNum == 4)	//K4：返回
				{
					Menu_Quit();
				}
				break;

			case MENU_CUR_CTRL:
				if (KeyNum == 2)	//K2：电流指令加100mA（两轮同步，保持两轮一条指令）
				{
					if (CurRefL < CL_REF_MAX - CL_REF_STEP) {CurRefL += CL_REF_STEP;CurRefR += CL_REF_STEP;}
					else {CurRefL = CL_REF_MAX;CurRefR = CL_REF_MAX;}
				}
				else if (KeyNum == 3)	//K3：电流指令减100mA
				{
					if (CurRefL > -CL_REF_MAX + CL_REF_STEP) {CurRefL -= CL_REF_STEP;CurRefR -= CL_REF_STEP;}
					else {CurRefL = -CL_REF_MAX;CurRefR = -CL_REF_MAX;}
				}
				else if (KeyNum == 4)	//K4：退出
				{
					Menu_Quit();
				}
				break;

			case MENU_CAL:
				if (KeyNum == 2)		//K2：把当前100点平均当作零电流基准
				{
					ADC_SetZero(ADC_CURRENT_LEFT,  CurAvgRaw_L);
					ADC_SetZero(ADC_CURRENT_RIGHT, CurAvgRaw_R);
				}
				else if (KeyNum == 4)	//K4：返回
				{
					Menu_Quit();
				}
				break;

			case MENU_ATT:
				/*两段校准：第一次按 K1 只校陀螺（与姿态无关，静止不转即可），
				  第二次按 K1 只校加速度计（须把车摆成物理直立）。
				  校准进行中不接受 K1，避免半路把采样重来；要中止按 K4 返回主界面*/
				if (KeyNum == 1 && !Att_CalibFlag)
				{
					if (AttCalStep == 0)
					{
						Att_StartCalib(ATT_CAL_GYRO);
						AttCalStep = 1;				//下一次 K1 做加速度计
					}
					else
					{
						Att_StartCalib(ATT_CAL_ACC);
						AttCalStep = 0;				//两步都做完了，下次重新从陀螺开始
					}
				}
				else if (KeyNum == 2)	//K2：角度页 / 原始三轴页 切换
				{
					AttRawView = !AttRawView;
				}
				else if (KeyNum == 4)	//K4：返回主界面
				{
					Menu_Quit();
				}
				break;
		}

		/*---------------- 输出：只有测量界面才给占空比，其余一律制动 ----------------*/
		/*电流/速度控制界面例外：CCR由20kHz的电流环中断每拍直接写，主循环不得再写，否则会互抢*/
		if (MenuState == MENU_CUR_CTRL || MenuState == MENU_SPD_CTRL || MenuState == MENU_BAL)
		{
			PWML = 0;				//仅同步变量，不参与输出
			PWMR = 0;
		}
		else if (MenuState == MENU_TC)
		{
			PWML = 0;				//Te Test由测量流程直接写CCR，主循环不得再覆盖
			PWMR = 0;
		}

		/*---------------- 电磁时间常数测量：每轮约30ms，连续重复 ----------------*/
		/*思路：先短路制动让电流归零 -> 在同一个20kHz采样拍上施加阶跃并开始记录
		        -> 录满10ms（200点）后由TC_Analyze求63.2%上升时间 -> 立刻制动，进入下一轮
		  注意：这是堵转测量，测试期间必须把轮子按住，否则反电动势会把电流压下去*/
		/*---------------- 显示 ----------------*/
		if (MenuState == MENU_MAIN)
		{
			OLED_Printf(0, 0,  OLED_8X16, "Balance Car v1.0");
			OLED_Printf(0, 16, OLED_6X8,  "9k6 40Hz IMU 2k");	//版本标记：串口波特率、示波帧率、IMU采样率
			OLED_Printf(0, 24, OLED_6X8,  "K1:Balance");
			OLED_Printf(0, 32, OLED_6X8,  "K2:Att K3:Speed");
			OLED_Printf(0, 40, OLED_6X8,  "K4: Current Cal");

			/*已保存的电机参数，-1表示还没测出*/
			if (TeSaved > 0) {OLED_Printf(0, 48, OLED_6X8, "Te=%4d us", TeSaved);}
			else             {OLED_Printf(0, 48, OLED_6X8, "Te=-1");}
			if (CeSaved > 0.0f) {OLED_Printf(0, 56, OLED_6X8, "Ce=%.6f", CeSaved);}
			else                {OLED_Printf(0, 56, OLED_6X8, "Ce=-1");}
		}
		else if (MenuState == MENU_SPD_CTRL)
		{
			/*Ref/Act单位rpm，Cur是速度环本拍写下的电流环目标，mA*/
			OLED_Printf(0,  0, OLED_6X8, "Speed Ctrl");
			OLED_Printf(0,  8, OLED_6X8, "RefRPM :L%+05d R%+05d", SpdRefL, SpdRefR);
			OLED_Printf(0, 16, OLED_6X8, "ActRPM :L%+05d R%+05d", SpdActL, SpdActR);
			OLED_Printf(0, 24, OLED_6X8, "L%+ 5dmA R%+ 5dmA", CurRefL, CurRefR);
			OLED_Printf(0, 32, OLED_6X8, "L%5.2fV R%5.2fV", CurDutyL/3600.0f*12.6f, CurDutyR/3600.0f*12.6f);
			OLED_Printf(0, 40, OLED_6X8, "ISR %03dus Err %d", ISRTime, ISRError);
			OLED_Printf(0, 48, OLED_6X8, "K2:+50 K3:-50");
			OLED_Printf(0, 56, OLED_6X8, "K4:Quit");
		}
		else if (MenuState == MENU_CUR_CTRL)
		{
			/*CurRefL/R、CurAct单位mA，CurDuty是20kHz电流环本拍写入的CCR*/
			OLED_Printf(0,  0, OLED_6X8, "Current Ctrl");
			OLED_Printf(0, 24, OLED_6X8, "L%+ 5dmA R%+ 5dmA", CurRefL, CurRefR);
			OLED_Printf(0, 16, OLED_6X8, "L%+ 5dmA R%+ 5dmA", CurActL, CurActR);
			OLED_Printf(0, 24, OLED_6X8, "FF    :L%+05d R%+05d", CurFfL, CurFfR);
			OLED_Printf(0, 32, OLED_6X8, "CCR   :L%+05d R%+05d", CurDutyL, CurDutyR);
			OLED_Printf(0, 40, OLED_6X8, "ISR %03dus Err %d", ISRTime, ISRError);
			OLED_Printf(0, 48, OLED_6X8, "K2:+100 K3:-100");	
			OLED_Printf(0, 56, OLED_6X8, "K4:Quit");
		}
		else if (MenuState == MENU_BAL)
		{
			/*状态 + 架构标记：四级串级（速度/位置/角度/角速度）+ 转向并联支路
			  + 1ms 陀螺转向环。增益全部靠蓝牙回读，屏幕让位给实测数据。*/
			if (BalEn)			{OLED_Printf(0, 0, OLED_6X8, "RUN  GyroYaw");}
			else if (BalLift)	{OLED_Printf(0, 0, OLED_6X8, "LIFT GyroYaw");}
			else if (BalFall)	{OLED_Printf(0, 0, OLED_6X8, "FALL GyroYaw");}
			else				{OLED_Printf(0, 0, OLED_6X8, "STOP GyroYaw");}

			/*实测融合角，目标俯仰角，单位0.1°*/
			OLED_Printf(0, 8, OLED_6X8, "Pitch%+05d Act%+05d",
			            Att_ToDeg10(Att_Pitch16), Att_ToDeg10(BalThetaRef));

			/*目标/实测偏航角速度，单位°/s（内部0.1°/s，显示成一位小数）
			  格式：Yaw+012.0/+011.9d/s，目标在前、实测在后*/
			OLED_Printf(0,  16, OLED_6X8, "Yaw");
			Yaw_ShowDps(24, 16, BalYawRef);
			OLED_Printf(60, 16, OLED_6X8, "/");
			Yaw_ShowDps(66, 16, BalYawAct);
			OLED_Printf(102,16, OLED_6X8, "d/s");

			/*共模电流（直立环）与差动电流（转向环），mA*/
			OLED_Printf(0, 24, OLED_6X8, "I%+05d YI%+05d", BalCurCmd, BalYawCmd);
			OLED_Printf(0, 32, OLED_6X8, "Spd%+04d Act%+04d", SpdRefL, SpdActL);

			/*ESP32 链路状态：OK=500ms 内收到过有效 CMD，--=没收到；
			  R=收到的 CMD 帧数，T=已发出的类型 3 回执数（两数都涨说明双向通）*/
			OLED_Printf(0, 40, OLED_6X8, "ESP32 %s R%04u T%04u",
			            LC_IsActive() ? "OK" : "--", LC_GetRxCount(), LC_GetTxCount());

			/*角速度误差前馈：Kff 当前系数（0.01CCR/dps，0~5.00 显示 d.dd），FF 本拍前馈量（CCR）*/
			OLED_Printf(0, 48, OLED_6X8, "Kf%d.%02d FF%+05d", AffKff / 100, AffKff % 100, CurFfL);

			/*机械中值自动校准：当前中值(0.01°) + 最近1s平均|速度误差|(rpm)*/
			{
				int32_t m   = (int32_t)BalMechCenter;
				int32_t ma  = (m < 0) ? -m : m;
				int32_t m100 = (ma * 36000 + 32768) / 65536;		//角度LSB → 0.01°
				OLED_Printf(0, 56, OLED_6X8, "Mch%c%02d.%02d E%03d",
				            (m < 0) ? '-' : '+', (int)(m100 / 100), (int)(m100 % 100),
				            MechLastCostAvg);
			}
		}
		else if (MenuState == MENU_ATT)
		{
			/*先取一份快照：2kHz中断在后台改这三个轴，逐行读可能出现同一屏内
			  三行来自不同采样拍。对"看哪个轴在感受重力"这个用途，快照已足够*/
			int16_t AX = AccRaw[0], AY = AccRaw[1], AZ = AccRaw[2];
			int16_t GX = GyroRaw[0], GY = GyroRaw[1], GZ = GyroRaw[2];

			if (!IMUOK)
			{
				/*ID 不对时把读到的值打出来：00=SPI没通  FF=片选/接线问题  69=正常*/
				OLED_Printf(0, 0,  OLED_6X8, "Attitude 2kHz");
				OLED_Printf(0, 16, OLED_6X8, "IMU NOT FOUND");
				OLED_Printf(0, 24, OLED_6X8, "WHO_AM_I=%02X", LSM6DS3_WhoAmI);
			}
			else if (AttRawView)
			{
				/*原始三轴页：加速度单位 0.061mg（静止1g≈16393），陀螺 8.75mdps
				  判读方法：
				    · 直立静止时哪个轴≈+16393 → 那个轴就是竖直轴（Z 轴竖直向上时 AZ≈+16393）
				    · 前后倾斜时哪个轴在变     → 那个轴就是前向轴（应取它做 atan2 的 y）
				    · 绕横轴转动时哪个陀螺在变 → 那个轴就是俯仰角速度轴
				  符号判据：前倾时 AY 与 GX 同时为负（本板实测），经 Attitude.h 的两个
				  SIGN 宏（同为 +1）后仍同号，才能直接互补融合；两者若符号相反，
				  说明轴选反或 SIGN 宏配错。本页是原始值，不随 SIGN 宏变化*/
				OLED_Printf(0, 0,  OLED_6X8, "RAW XYZ  2kHz");
				OLED_Printf(0, 8,  OLED_6X8, "AX%+06d AY%+06d", AX, AY);
				OLED_Printf(0, 16, OLED_6X8, "AZ%+06d", AZ);
				OLED_Printf(0, 24, OLED_6X8, "GX%+06d GY%+06d", GX, GY);
				OLED_Printf(0, 32, OLED_6X8, "GZ%+06d", GZ);

				/*融合角同屏，便于把原始值和角度对照起来看*/
				Att_ShowAngle(40, "Pitch ", Att_Pitch16);

				/*两个加速度零偏：若直立校准过，[1] 应接近 0；
				  若 [1] 是个上万的大负数，说明校准姿态下竖直轴并不等于 1g*/
				OLED_Printf(0, 48, OLED_6X8, "OfsA %+05d%+05d", Att_Offset[0], Att_Offset[1]);
			}
			else
			{
				/*角度页：三路角度同屏对照，方便判断哪一路不对
				  Pitch = 融合输出；Acc = 加速度计单次；Gyro = 陀螺单拍增量积分
				  正常现象：静止时三路应基本重合，晃动时 Acc 抖、Gyro 平滑、Pitch 跟 Gyro*/
				OLED_Printf(0, 0, OLED_6X8, "Attitude 2kHz");

				Att_ShowAngle(8,  "Pitch ", Att_Pitch16);
				Att_ShowAngle(16, "Acc   ", Att_Acc16);
				Att_ShowAngle(24, "Gyro  ", Att_Gyro16);

				/*原始角速度，单位LSB（1LSB=8.75mdps）。看它是否为0，可判断零偏标定是否有效*/
				OLED_Printf(0, 32, OLED_6X8, "Graw  %+06d", Att_GyroRaw);

				/*零偏：前向加速度、竖直加速度、俯仰陀螺、偏航陀螺。
				  竖直轴的理想值是1g=16393，但这里存的是"实测减1g"，所以接近0才正常；
				  末尾 Y 是 GZ 零偏（07D 新增），转向环靠它消掉慢自转*/
				OLED_Printf(0, 40, OLED_6X8, "Ofs %+05d%+05d", Att_Offset[0], Att_Offset[1]);
				OLED_Printf(0, 48, OLED_6X8, "OfsG%+05d Y%+05d", Att_Offset[2], Att_OffsetYaw);
			}

			if (Att_CalibFlag && Att_CalibKind == ATT_CAL_GYRO)
			{
				OLED_Printf(0, 56, OLED_6X8, "CAL-G%4d/1000", Att_CalibCnt);
			}
			else if (Att_CalibFlag)
			{
				OLED_Printf(0, 56, OLED_6X8, "CAL-A%4d/1000", Att_CalibCnt);
			}
			else if (AttRawView)
			{
				OLED_Printf(0, 56, OLED_6X8, (AttCalStep == 0) ? "K1:CAL-G K2:Ang" : "K1:CAL-A K2:Ang");
			}
			else
			{
				OLED_Printf(0, 56, OLED_6X8, (AttCalStep == 0) ? "K1:CAL-G K2:Raw" : "K1:CAL-A K2:Raw");
			}
		}
		else	/*MENU_CAL*/
		{
			OLED_Printf(0, 0,  OLED_6X8, "Current Cal");
			OLED_Printf(0, 8,  OLED_6X8, "ISR %03dus Err %d", ISRTime, ISRError);
			OLED_Printf(0, 16, OLED_6X8, "AVG%+5.2f%+5.2f A", CurAvg_L, CurAvg_R);
			OLED_Printf(0, 24, OLED_6X8, "DEV%+03d%+03d",
			            ADC_RawToDeltaLSB(ADC_CURRENT_LEFT,  CurAvgRaw_L),
			            ADC_RawToDeltaLSB(ADC_CURRENT_RIGHT, CurAvgRaw_R));
			OLED_Printf(0, 32, OLED_6X8, "ZRO%04d %04d", ADC_CurrentZero[ADC_CURRENT_LEFT], ADC_CurrentZero[ADC_CURRENT_RIGHT]);
			OLED_Printf(0, 48, OLED_6X8, "K2:Set Zero");
			OLED_Printf(0, 56, OLED_6X8, "K4:Save And Quit");
		}

		/*示波帧三列：实际俯仰角(0.01°)、BalYawAct(0.1°/s)、左轮实际电流(mA)
		  LC 活跃时串口让给 LC 回执（9600 带宽不够两者共存），示波帧暂停*/
		if (!LC_IsActive())
		{
			printf("[plot,%d,%d,%d]", Att_ToDeg10(BalTheta)*10, BalYawAct, CurActL);
		}

		/*OLED更新*/
		OLED_Update();
	}
}

/**
  * 函    数：角速度误差前馈复位
  * 参    数：无
  * 返 回 值：无
  * 说    明：停机时调用，系数回到初值 0，清空窗口与试探状态，
  *           下次使能从零重新试错；同时清两路前馈 CCR，避免停机后残留在电流环输出上
  */
static void RateFf_Reset(void)
{
	AffKff     = 0;
	AffStep    = AFF_KFF_STEP;
	AffBestKff = 0;
	AffBestErr = 0;
	AffWinMax  = 0;
	AffDir     = 1;
	AffWinCnt  = 0;
	AffWarm    = AFF_WARM_WIN;
	AffInited  = 0;
	AffDiv     = 0;
	CurFfL     = 0;
	CurFfR     = 0;
}

/**
  * 函    数：角速度误差前馈自适应，5ms 采样并更新一拍
  * 参    数：RateRef 目标俯仰角速度，陀螺LSB
  * 参    数：RateAct 实测俯仰角速度，陀螺LSB
  * 返 回 值：无，直接写 CurFfL / CurFfR（CCR）
  * 说    明：平均 CCR += Kff × (ωact − ωref)，ω 换算成 dps（1陀螺LSB = 8.75mdps）。
  *           Kff ∈ [0,5.00] CCR/dps（内部 0.01 单位 0~500），使能时从 0 开始，由小车自己试错：
  *           每 5ms 采一次角速度，直接用本样本 |ωact − ωref| 评估，Kff 每 5ms 更新一次：
  *             误差比基准小 → 接受当前系数，沿原方向继续步进；
  *             误差比基准大 → 回退到基准系数并反向，步长减半（最小0.10）；
  *             落在 ±0.5°/s 死区内 → 保持并继续同方向试探；
  *           到 0 或 5.00 边界就折返。使能后预热 1s（AFF_WARM_WIN 个 5ms 窗口）只统计不评估，等车体站稳。
  */
static void RateFf_Update(int16_t RateRef, int16_t RateAct)
{
	int32_t Err = (int32_t)RateAct - (int32_t)RateRef;
	int32_t Mag = (Err < 0) ? -Err : Err;
	int32_t Ff;
	int32_t Next;

	if (Err >  10286)	{Err =  10286;}		//±90°/s 钳位（同 BAL_RATE_MAX），保证下面乘法不溢出
	if (Err < -10286)	{Err = -10286;}

	if (Mag > AffWinMax)	{AffWinMax = (int16_t)Mag;}

	AffWinCnt ++;
	if (AffWinCnt >= AFF_WIN_LEN)
	{
		AffWinCnt = 0;
		if (!AffInited)
		{
			if (AffWarm > 0)
			{
				AffWarm --;				//预热窗口：只清最大值，不评估
			}
			else
			{
				AffInited  = 1;
				AffBestErr = AffWinMax;	//Kff=0 时的基准误差
				AffBestKff = AffKff;
				AffDir     = 1;
				AffKff     = AffStep;	//第一次试探：+20
			}
		}
		else
		{
			if (AffWinMax + AFF_ERR_EPS < AffBestErr)
			{
				AffBestErr = AffWinMax;	//变好：接受当前系数
				AffBestKff = AffKff;
			}
			else if (AffWinMax > AffBestErr + AFF_ERR_EPS)
			{
				AffKff = AffBestKff;	//变差：回退到基准系数
				AffDir = (int8_t)(-AffDir);
				AffStep = AffStep / 2;	//步长减半，越试越细
				if (AffStep < AFF_KFF_STEP_MIN)	{AffStep = AFF_KFF_STEP_MIN;}
			}
			/*下一步试探；到 0 或 360 边界就折返*/
			Next = (int32_t)AffKff + (int32_t)AffDir * AffStep;
			if (Next > AFF_KFF_MAX || Next < 0)
			{
				AffDir = (int8_t)(-AffDir);
				Next = (int32_t)AffKff + (int32_t)AffDir * AffStep;
				if (Next > AFF_KFF_MAX)	{Next = AFF_KFF_MAX;}
				if (Next < 0)			{Next = 0;}
			}
			AffKff = (int16_t)Next;
		}
		AffWinMax = 0;
	}

	/*Kff(0.01CCR/dps) × Err(陀螺LSB) × 7/800 dps/LSB ÷ 100 → CCR*/
	Ff = ((int32_t)AffKff * Err * 7) / 80000;
	if (Ff >  AFF_CCR_MAX)	{Ff =  AFF_CCR_MAX;}
	if (Ff < -AFF_CCR_MAX)	{Ff = -AFF_CCR_MAX;}
	CurFfL = (int16_t)Ff;
	CurFfR = (int16_t)Ff;
}

/**
  * 函    数：机械中值自动校准停止/复位
  * 说    明：离开低速校准条件或停机时调用。若已有基线，把当前机械中值回退到
  *           已找到的最优值，避免把未观察完的试探值留在车上；校准状态清零。
  *           下一轮低速时重新建立基线。机械中值本身（最优值）保留。
  */
static void MechCal_Stop(void)
{
	if (MechInited)	{BalMechCenter = MechBestCenter;}
	MechInited   = 0;
	MechPhase    = 0;
	MechPhaseCnt = 0;
	MechCostSum  = 0;
	MechDir      = 1;
	MechStep     = MECH_CAL_STEP_LSB;
}

/**
  * 函    数：施加下一步扰动
  * 说    明：在 BAL_MECH_CENTER 的 ±2° 范围内步进；到边界就折返。
  */
static void MechCal_ApplyStep(void)
{
	int32_t next = (int32_t)BalMechCenter + (int32_t)MechDir * (int32_t)MechStep;
	int32_t minc = (int32_t)BAL_MECH_CENTER - MECH_CAL_CENTER_LIMIT_LSB;
	int32_t maxc = (int32_t)BAL_MECH_CENTER + MECH_CAL_CENTER_LIMIT_LSB;

	if (next > maxc || next < minc)
	{
		MechDir = (int8_t)(-MechDir);
		next = (int32_t)BalMechCenter + (int32_t)MechDir * (int32_t)MechStep;
		if (next > maxc)	{next = maxc;}
		if (next < minc)	{next = minc;}
	}

	BalMechCenter = (int16_t)next;
}

/**
  * 函    数：机械中值扰动观察，每50ms调用一次
  * 参    数：refRpm  速度指令平均值，rpm
  * 参    数：actRpm  速度环实测车速（已做IMU切向修正），rpm
  * 说    明：只在 |refRpm|<100rpm 时运行。
  *           每次改变机械中值后先等 1s（20×50ms）让环路建立，再用 1s 窗口
  *           累加 20 个 50ms 的 |refRpm-actRpm|，用其累加和做扰动观察：
  *             变好 → 接受当前中值，沿原方向继续；
  *             变差 → 回退到最优中值，反向并步长减半（最小2LSB）；
  *             在死区内 → 保持当前并继续同方向试探。
  *           实际比较用20拍累加和（等价于平均值），MechLastCostAvg 仅用于显示。
  */
static void MechCal_Tick(int16_t refRpm, int16_t actRpm)
{
	int32_t err;
	int32_t cost;

	if (refRpm >= MECH_CAL_CMD_MAX_RPM || refRpm <= -MECH_CAL_CMD_MAX_RPM)
	{
		MechCal_Stop();
		return;
	}

	if (MechPhase == 0)
	{
		MechPhaseCnt ++;
		if (MechPhaseCnt >= MECH_CAL_SETTLE_SAMPLES)
		{
			MechPhase = 1;
			MechPhaseCnt = 0;
			MechCostSum = 0;
		}
		return;
	}

	err = (int32_t)refRpm - (int32_t)actRpm;
	if (err < 0)	{err = -err;}
	MechCostSum += err;
	MechPhaseCnt ++;
	if (MechPhaseCnt < MECH_CAL_WIN_SAMPLES)	{return;}

	cost = MechCostSum;
	MechLastCostAvg = (int16_t)((cost + MECH_CAL_WIN_SAMPLES / 2) / MECH_CAL_WIN_SAMPLES);

	/*若误差已经很小（例如静止/离地、或已经接近最优），不再扰动，避免
	  在代价平坦时把中值一路推到 ±2° 边界。*/
	if (cost <= MECH_CAL_MIN_COST_SUM)
	{
		MechInited       = 1;
		MechBestCostSum  = cost;
		MechBestCenter   = BalMechCenter;
		MechPhase        = 0;
		MechPhaseCnt     = 0;
		MechCostSum      = 0;
		return;
	}

	if (!MechInited)
	{
		MechInited   = 1;
		MechBestCostSum = cost;
		MechBestCenter  = BalMechCenter;
		MechDir      = 1;
	}
	else if (cost + MECH_CAL_EPS_SUM < MechBestCostSum)
	{
		MechBestCostSum = cost;				//变好：接受当前中值
		MechBestCenter  = BalMechCenter;
	}
	else if (cost > MechBestCostSum + MECH_CAL_EPS_SUM)
	{
		BalMechCenter = MechBestCenter;		//变差：回退并反向
		MechDir = (int8_t)(-MechDir);
		MechStep = MechStep / 2;
		if (MechStep < MECH_CAL_STEP_MIN_LSB)	{MechStep = MECH_CAL_STEP_MIN_LSB;}
	}

	MechCal_ApplyStep();
	MechPhase    = 0;
	MechPhaseCnt = 0;
	MechCostSum  = 0;
}

void TIM1_UP_IRQHandler(void)
{
	uint8_t Do1ms;

	if (TIM_GetITStatus(TIM1, TIM_IT_Update) == SET)
	{
		/*定时中断函数500us自动执行一次（2kHz）*/
		/*进入中断后立刻清标志位，这样退出前再查标志，就能判断ISR是否执行超时*/
		TIM_ClearITPendingBit(TIM1, TIM_IT_Update);

		/*---------------- 2kHz 段：IMU 读取 + 每轴一阶低通 ----------------*/
		/*一次突发读12字节，含片选开销约70us，占500us周期的14%；
		  20kHz电流环抢占优先级更高，SPI传到一半也能被它打断，不影响PWM节拍*/
		if (IMUOK)			//IMU初始化成功才读取，避免对空总线发SPI
		{
			LSM6DS3_ReadAxes(AccRaw, GyroRaw);

			/*六轴各做一次 τ=2ms 的一阶低通：压制2kHz采样带内的传感器噪声，
			  再把结果以1kHz交给姿态解算，等效于2倍过采样后降采样，
			  解算和所有控制环的周期保持不变*/
			Att_FilterAxes(AccRaw, GyroRaw);
		}

		/*---------------- 2分频：以下全部保持原来的 1ms 节拍 ----------------*/
		Do1ms = 0;
		Tick1ms ++;
		if (Tick1ms >= 2)
		{
			Tick1ms = 0;
			Do1ms = 1;
		}

		if (Do1ms)
		{
			Key_Tick();			//调用按键模块的Tick函数，内部20ms采样一次
			Serial_CmdTick();	//上位机指令保持计时，SER_CMD_TIMEOUT_MS=0时是空函数（无代码）
			LC_Tick();			//LC 链路活跃计时递减（1ms）

			/*转速平滑：50ms的实测转速是阶梯量，1ms一次的一阶平滑把它摊开，
			  供20kHz电流环算反电动势前馈（时间常数8ms，远快于速度环）*/
			SpeedLoop_FilterTick();

			/*反电动势测速：每1ms用本拍电流和当前CCR算一次，结果存 EmfSpdL/EmfSpdR*/
			GetSpeed_FromEMF(1, CurInst_L);
			GetSpeed_FromEMF(2, CurInst_R);

			if (IMUOK)
			{
				/*姿态解算：减零偏 → 加速度计 atan2 → 陀螺单拍增量 → 自适应互补滤波
				  吃的是2kHz低通后的最新值，但积分步长仍是1ms（陀螺增量系数按1ms算），
				  所以本函数必须留在1ms分支里，挪到2kHz分支会把角度增量翻倍
				  纯整数约8~10us，1ms预算内余量充足*/
				Att_Update(Att_AccFlt, Att_GyroFlt);
			}

			/*偏航角速度：Att_YawRaw 是已减零偏的 GZ（陀螺LSB，右转为负），
			  这里换成 0.1°/s 并翻成"右转为正"，供 1ms 转向环和 OLED 使用。
			  换算只做整数乘除，不引入浮点；即使 IMU 未就绪也只是读到 0*/
			BalYawAct = YawRate_FromGyro(Att_YawRaw);

			/*直立环 1ms：四环里最内三段一次跑完
			  速度环指令低通 → 角度环 P（θ→ωref）→ 角速度环 PI（ω→电流）
			  角速度吃 Att_GyroRaw（就是 OLED 上的 GX），两路先乘 BAL_TH_SIGN 统一极性*/
			{
				int32_t th   = (int32_t)BAL_TH_SIGN * (int32_t)Att_Pitch16 - (int32_t)BalMechCenter;
				int16_t gyro = (int16_t)((int32_t)BAL_TH_SIGN * (int32_t)Att_GyroRaw);

				BalTheta = (int16_t)th;

				if (BalEn)
				{
					/*倒地保护：倾角超过 ±40° 直接停机，否则电机会拖着车满地跑*/
					if (th > BAL_FALL_LSB || th < -BAL_FALL_LSB)
					{
						BalFall = 1;
						Balance_SetEnable(0, &PidSpd, &PidYaw);
						PosErr_um = 0;
						PosCmdRaw = 0;
					}
					else
					{
						/*速度环输出为正=希望前倾加速，所以这里不取反；
						  低通把 50ms 一跳的台阶平滑成 τ=16ms 的斜坡*/
						BalThetaRef = PitchRef_Filter(SpdCmdRaw, &SpdCmdQ4);

						/*角度环：前倾过头（θ>θref）时给出负的目标角速度，即"往回转"*/
						BalRateRef  = AngleLoop_Update(BalThetaRef, BalTheta, &PidAng);

						/*角速度环：GX 比目标更负时输出正电流，把车轮往前送
						  （本环对象是负增益，误差在函数里取了反）*/
						BalCurCmd   = RateLoop_Update(BalRateRef, gyro, &PidRate);

						if (BalCurCmd >  BAL_CUR_MAX)	{BalCurCmd =  BAL_CUR_MAX;}
						if (BalCurCmd < -BAL_CUR_MAX)	{BalCurCmd = -BAL_CUR_MAX;}

						/*转向环 1ms：偏航角速度误差 --> 差动电流 ΔI。
						  反馈是刚换算好的 BalYawAct，不再用 50ms 的编码器差速；
						  目标为 0 时把车拉回"不转"，目标为正时向右转*/
						BalYawCmd = YawLoop_Update(BalYawRef, BalYawAct, &PidYaw);

						/*转向环并联合成：直立环给"共模"电流（两轮同向，管前后平衡），
						  转向环给"差模"电流（左加右减，管左右转向），互不干扰。
						  合成后单独钳位：否则平衡大电流叠加转向大电流，
						  单轮会冲到 BalCurCmd+BalYawCmd=1800mA，超出电流环的整定范围*/
						{
							int32_t curL = (int32_t)BalCurCmd + (int32_t)BalYawCmd;
							int32_t curR = (int32_t)BalCurCmd - (int32_t)BalYawCmd;

							if (curL >  CL_REF_MAX)	{curL =  CL_REF_MAX;}
							if (curL < -CL_REF_MAX)	{curL = -CL_REF_MAX;}
							if (curR >  CL_REF_MAX)	{curR =  CL_REF_MAX;}
							if (curR < -CL_REF_MAX)	{curR = -CL_REF_MAX;}

							CurRefL = (int16_t)curL;
							CurRefR = (int16_t)curR;
						}
					}
				}
				else
				{
					BalCurCmd  = 0;
					BalRateRef = 0;
					BalYawCmd  = 0;			//停机时差动电流必须是 0，否则转向环状态残留
					RateFf_Reset();		//停机时前馈系数与输出一起清零，下次使能从0试错
				}
			}

			/*角速度误差前馈：1ms 节拍再 5 分频，即 5ms 采一次角速度，
			  每个样本都按 |ωact − ωref| 自调一次 Kff（Kff 每 5ms 更新）；
			  误差用角速度环同一路 gyro（BAL_TH_SIGN×Att_GyroRaw）减 BalRateRef；
			  前馈量直接写 CurFfL/R，叠加到两路 CCR（即平均 CCR）*/
			if (BalEn)
			{
				AffDiv ++;
				if (AffDiv >= AFF_SAMPLE_DIV)
				{
					AffDiv = 0;
					RateFf_Update(BalRateRef, (int16_t)((int32_t)BAL_TH_SIGN * (int32_t)Att_GyroRaw));
				}
			}

			/*电流采样与100点滑动平均：1kHz进入一次，每次替换CurSampleIdx位置上最旧的样本，
			  用“加新值、减旧值”的方式维护累加和，避免每次都循环100次求和*/
			{
				uint16_t RawL = ADC_GetRaw(ADC_CURRENT_LEFT);	//DMA已在20kHz后台刷新，这里直接取最新值
				uint16_t RawR = ADC_GetRaw(ADC_CURRENT_RIGHT);

				CurSum_L += (int32_t)RawL - (int32_t)CurSampleBuf_L[CurSampleIdx];	//先减掉将被覆盖的旧样本
				CurSum_R += (int32_t)RawR - (int32_t)CurSampleBuf_R[CurSampleIdx];
				CurSampleBuf_L[CurSampleIdx] = RawL;			//再把新样本填进去
				CurSampleBuf_R[CurSampleIdx] = RawR;

				/*瞬时电流：直接用本次读到的原始值换算，反映的是当前这一个采样点*/
				CurInst_L = ADC_RawToCurrentmA(ADC_CURRENT_LEFT,  RawL);
				CurInst_R = ADC_RawToCurrentmA(ADC_CURRENT_RIGHT, RawR);		//右轮已在ADC层取反

				CurAvgRaw_L = (uint16_t)(CurSum_L / 100);		//100点平均值，仍为ADC原始值
				CurAvgRaw_R = (uint16_t)(CurSum_R / 100);

				/*换算成电流单位A：1LSB=1.6113mA，零点取可校准的运行时零点，右轮取反*/
				CurAvg_L = ADC_RawToCurrentA(ADC_CURRENT_LEFT,  CurAvgRaw_L);
				CurAvg_R = ADC_RawToCurrentA(ADC_CURRENT_RIGHT, CurAvgRaw_R);

				CurSampleIdx ++;								//环形缓冲区指针后移
				if (CurSampleIdx >= 100) {CurSampleIdx = 0;}	//到尾部回到开头
			}

			/*示波帧已从本中断里撤掉，改由主循环末尾的 printf 发（见 while 结尾）：
			  USART1 只留一条发送通道，中断不再碰数据寄存器，否则 printf 的阻塞发送
			  会和中断的逐字节发送交叠成乱码。Serial_SendScope 函数保留，
			  将来要恢复"中断发帧"再把它接回来*/

			/*编码器：每50ms取一次增量，50ms/次足够测速，1kHz里不必每拍都读*/
			EncDiv ++;
			if (EncDiv >= 50)
			{
				EncDiv = 0;
				EncL = Encoder_Get(1);			//左电机，TIM2
				EncR = Encoder_Get(2);			//右电机，TIM4

				/*速度环：测速后做PI，输出直接写电流环目标；不使能时只测速*/
				SpeedLoop_Update(EncL, EncR);

				/*车被拿起/飞车保护：速度指令很小但车轮转速却很高，立即停机。
				  使用 50ms 刷新后的 SpdActL/R；任一车轮超限都触发。*/
				if (BalEn)
				{
					int16_t spdRefAvg = (int16_t)(((int32_t)SpdRefL + (int32_t)SpdRefR) / 2);

					if (spdRefAvg > -PICKUP_CMD_RPM && spdRefAvg < PICKUP_CMD_RPM &&
					    (SpdActL > PICKUP_SPD_RPM || SpdActL < -PICKUP_SPD_RPM ||
					     SpdActR > PICKUP_SPD_RPM || SpdActR < -PICKUP_SPD_RPM))
					{
						BalLift = 1;
						Balance_SetEnable(0, &PidSpd, &PidYaw);
						PosErr_um = 0;
						PosCmdRaw = 0;
					}
				}

				/*直立页：速度环的输出不是电流而是倾角指令，走另一条路
				  两者互斥——直立页里 SpeedLoop 是关的，速度页里 BalEn 是 0*/
				if (BalEn)
				{
					int16_t spdRefAvg = (int16_t)(((int32_t)SpdRefL + SpdRefR) / 2);
					int16_t spdActAvg = (int16_t)(((int32_t)SpdActL + SpdActR) / 2);
					int16_t spdGyro   = (int16_t)((int32_t)BAL_TH_SIGN * (int32_t)Att_GyroRaw);
					int32_t leanSum;

					/*轮速修正：IMU 距轮轴 8.4cm，车体俯仰时 IMU 的切向速度 ω·r
					  会算进轮速，真实车速 = 编码器轮速 + ω·r。
					  前倾为正时 ω>0，修正量为正，直接相加；
					  修正后的值与位置误差共用，位移积分也按真实车速走*/
					spdActAvg = (int16_t)((int32_t)spdActAvg +
					                      (((int32_t)spdGyro * BAL_SPD_OMEGA_R_Q16) >> 16));
					BalSpdAct = spdActAvg;		//留一份给主循环的 LC 遥测帧（实测车速）

					/*位置误差：直接累加"目标位移-实际位移"的增量，不做双累加器
					  1rpm 在 50ms 内走 π×65mm/60×0.05 = 170.17µm，Q10 定标*/
					PosErr_um += ((int32_t)(spdRefAvg - spdActAvg) * POS_UM_PER_RPM_Q10) >> 10;
					if (PosErr_um >  POSERR_LIMIT_UM)	{PosErr_um =  POSERR_LIMIT_UM;}
					if (PosErr_um < -POSERR_LIMIT_UM)	{PosErr_um = -POSERR_LIMIT_UM;}

					SpdCmdRaw = SpeedLoop_PitchUpdate(spdRefAvg, spdActAvg, &PidSpd);
					PosCmdRaw = PositionLoop_Update(PosErr_um / 1000, &PidPos);

					/*并联叠加：位置环只补"慢漂移"，与速度环共用同一个倾角指令上限*/
					leanSum = (int32_t)SpdCmdRaw + (int32_t)PosCmdRaw;
					if (leanSum >  BAL_SPD_OUT_MAX)	{leanSum =  BAL_SPD_OUT_MAX;}
					if (leanSum < -BAL_SPD_OUT_MAX)	{leanSum = -BAL_SPD_OUT_MAX;}
					SpdCmdRaw = (int16_t)leanSum;

					/*转向环已搬到 1ms 分支：反馈量是 GZ 偏航角速度，不再用这里的
					  50ms 编码器差速。50ms 分支只负责速度/位置/轮速修正*/

					/*角速度误差前馈已搬到 1ms 分支内做 5ms 分频采样（见 1ms 分支上方），
					  这样 Kff 每 5ms 就能按当前样本角速度误差更新一次*/

					/*机械中值扰动观察：只看低速时的 |速度误差| 1s平均*/
					MechCal_Tick(spdRefAvg, spdActAvg);
				}
				else
				{
					MechCal_Stop();
				}

			}
		}	/*1ms 节拍结束*/

		/*退出前再次检查标志位：若已置1，说明本次ISR执行时间超过了500us，发生了中断重叠*/
		if (TIM_GetITStatus(TIM1, TIM_IT_Update) == SET)
		{
			ISRError = 1;							//标记中断重叠
			TIM_ClearITPendingBit(TIM1, TIM_IT_Update);	//清标志，避免中断连续触发导致主函数饿死
		}

		/*退出前读取计数器的值，此值即ISR占用时间（TIM1计数时钟1MHz，1个计数=1us）*/
		/*注意该值包含中断响应延迟，比实际代码耗时要大1~2us；周期500us，读数应远小于500*/
		ISRTime = TIM_GetCounter(TIM1);
	}
}
