#include "stm32f10x.h"                  // Device header
#include "LC.h"
#include "Serial.h"

/*LC 接收状态机：等 'L' → 等 'C' → 收满 12 字节 → 校验 */
#define LC_ST_IDLE		0
#define LC_ST_GOT_L		1
#define LC_ST_DATA		2

static uint8_t Lc_State;
static uint8_t Lc_Buf[LC_FRAME_LEN];
static uint8_t Lc_Used;

/*最新一帧有效 CMD（中断写、主循环取）*/
static volatile uint8_t Lc_CmdFlag;
static volatile uint32_t Lc_CmdSeq;
static volatile int8_t Lc_CmdSpeed;
static volatile int8_t Lc_CmdTurn;

/*待发回执（LC_SendReply 置位，LC_Service 在主循环里重试发送）*/
static volatile uint8_t Lc_ReplyPending;
static volatile uint32_t Lc_ReplySeq;
static volatile int8_t Lc_ReplySpeed;
static volatile int8_t Lc_ReplyTurn;

/*最近一次有效 CMD 的剩余活跃时间：LC_Tick 每 1ms 递减，>0 表示链路活跃*/
static volatile uint16_t Lc_ActiveTimer;

/*链路计数：收到的有效 CMD 帧数 / 已发出的类型 3 回执数（OLED 显示用）*/
static volatile uint16_t Lc_RxCount;
static volatile uint16_t Lc_TxCount;

/*遥测节流计时：LC_SendTelemetry 发成功后置 LC_TELEM_MS，LC_Tick 每 1ms 递减*/
static volatile uint16_t Lc_TelemTimer;

/**
  * 函    数：CRC-16/CCITT-FALSE（init 0xFFFF，poly 0x1021，不反射）
  * 说    明：与上位机 binascii.crc_hqx(buf, 0xffff) 及 ESP32 link.h 的 crc16 一致
  */
static uint16_t LC_Crc16(const uint8_t *p, uint8_t n)
{
	uint16_t Crc = 0xFFFF;
	uint8_t i;
	while (n --)
	{
		Crc ^= (uint16_t)(*p ++) << 8;
		for (i = 0; i < 8; i ++)
		{
			if (Crc & 0x8000)	{Crc = (uint16_t)((Crc << 1) ^ 0x1021);}
			else				{Crc = (uint16_t)(Crc << 1);}
		}
	}
	return Crc;
}

/**
  * 函    数：帧合法性检查（与 ESP32 link.h 的 valid() 一致）
  * 说    明：kind 1..4 要求 b[9]==0 且 speed/turn ∈ [-100,100]；
  *           kind=5(ODOM) 载荷格式不同，只校 CRC
  */
static uint8_t LC_Valid(const uint8_t *b)
{
	int8_t Speed, Turn;
	uint16_t Crc;

	if (b[0] != 'L' || b[1] != 'C')	{return 0;}
	if (b[2] < 1 || b[2] > 5)		{return 0;}
	if (b[2] <= 4)
	{
		Speed = (int8_t)b[7];
		Turn  = (int8_t)b[8];
		if (b[9] != 0)						{return 0;}
		if (Speed < -100 || Speed > 100)	{return 0;}
		if (Turn < -100 || Turn > 100)		{return 0;}
	}
	Crc = LC_Crc16(b, 10);
	return (b[10] == (uint8_t)Crc && b[11] == (uint8_t)(Crc >> 8));
}

/**
  * 函    数：LC 模块初始化
  */
void LC_Init(void)
{
	Lc_State = LC_ST_IDLE;
	Lc_Used = 0;
	Lc_CmdFlag = 0;
	Lc_ReplyPending = 0;
	Lc_ActiveTimer = 0;
	Lc_RxCount = 0;
	Lc_TxCount = 0;
	Lc_TelemTimer = 0;
}

/**
  * 函    数：接收一个字节（USART1 中断里调用）
  * 返 回 值：1=该字节已被 LC 状态机消费；0=不是 LC 帧，交回 ASCII 状态机
  * 说    明：'L' 后面不是 'C' 时，已收的 'L' 丢弃、当前字节交回 ASCII。
  *           串口上正常只有 ESP32 的 LC 帧，这条回退路径只在文本里出现 "Lx" 时走
  */
uint8_t LC_FeedByte(uint8_t ch)
{
	int8_t Speed, Turn;

	switch (Lc_State)
	{
		case LC_ST_IDLE:
			if (ch == 'L')
			{
				Lc_State = LC_ST_GOT_L;
				return 1;
			}
			return 0;

		case LC_ST_GOT_L:
			if (ch == 'C')
			{
				Lc_Buf[0] = 'L';
				Lc_Buf[1] = 'C';
				Lc_Used = 2;
				Lc_State = LC_ST_DATA;
				return 1;
			}
			if (ch == 'L')	{return 1;}			/*连续 'L'，继续等 'C'*/
			Lc_State = LC_ST_IDLE;
			return 0;							/*不是 LC 帧头，当前字节交回 ASCII*/

		case LC_ST_DATA:
			Lc_Buf[Lc_Used ++] = ch;
			if (Lc_Used < LC_FRAME_LEN)	{return 1;}
			Lc_State = LC_ST_IDLE;
			if (!LC_Valid(Lc_Buf))		{return 1;}

			Speed = (int8_t)Lc_Buf[7];
			Turn  = (int8_t)Lc_Buf[8];
			if (Lc_Buf[2] == LC_KIND_CMD)
			{
				Lc_CmdSeq = (uint32_t)Lc_Buf[3] | ((uint32_t)Lc_Buf[4] << 8) |
				            ((uint32_t)Lc_Buf[5] << 16) | ((uint32_t)Lc_Buf[6] << 24);
				Lc_CmdSpeed = Speed;
				Lc_CmdTurn = Turn;
				Lc_CmdFlag = 1;
				Lc_ActiveTimer = LC_ACTIVE_MS;		/*刷新链路活跃计时*/
				Lc_RxCount ++;
			}
			else if (Lc_Buf[2] == LC_KIND_TIMEOUT)
			{
				/*A 板报告租约超时：按零速指令交给主循环，并把活跃计时清零*/
				Lc_CmdSeq = (uint32_t)Lc_Buf[3] | ((uint32_t)Lc_Buf[4] << 8) |
				            ((uint32_t)Lc_Buf[5] << 16) | ((uint32_t)Lc_Buf[6] << 24);
				Lc_CmdSpeed = 0;
				Lc_CmdTurn = 0;
				Lc_CmdFlag = 1;
				Lc_ActiveTimer = 0;
			}
			/*kind=2/3/5 不是给 STM32 的指令，忽略*/
			return 1;
	}
	return 0;
}

/**
  * 函    数：主循环取最新一帧有效 CMD
  * 返 回 值：1=取到并已清标志，0=没有新指令
  */
uint8_t LC_TakeCmd(int8_t *Speed, int8_t *Turn, uint32_t *Seq)
{
	if (!Lc_CmdFlag)	{return 0;}
	__disable_irq();
	*Speed = Lc_CmdSpeed;
	*Turn = Lc_CmdTurn;
	*Seq = Lc_CmdSeq;
	Lc_CmdFlag = 0;
	__enable_irq();
	return 1;
}

/**
  * 函    数：登记一帧类型 3 回执（原样回 seq/speed/turn），由 LC_Service 负责发出
  */
void LC_SendReply(uint32_t Seq, int8_t Speed, int8_t Turn)
{
	Lc_ReplySeq = Seq;
	Lc_ReplySpeed = Speed;
	Lc_ReplyTurn = Turn;
	Lc_ReplyPending = 1;
}

/**
  * 函    数：主循环每圈调用，把待发回执拼帧交给串口
  * 说    明：串口上一帧（示波帧）还没发完时 Serial_SendRaw 返回 0，下一圈再试
  */
void LC_Service(void)
{
	uint8_t Frame[LC_FRAME_LEN];
	uint16_t Crc;

	if (!Lc_ReplyPending)	{return;}

	Frame[0] = 'L';
	Frame[1] = 'C';
	Frame[2] = LC_KIND_REPLY;
	Frame[3] = (uint8_t)(Lc_ReplySeq);
	Frame[4] = (uint8_t)(Lc_ReplySeq >> 8);
	Frame[5] = (uint8_t)(Lc_ReplySeq >> 16);
	Frame[6] = (uint8_t)(Lc_ReplySeq >> 24);
	Frame[7] = (uint8_t)Lc_ReplySpeed;
	Frame[8] = (uint8_t)Lc_ReplyTurn;
	Frame[9] = 0;
	Crc = LC_Crc16(Frame, 10);
	Frame[10] = (uint8_t)Crc;
	Frame[11] = (uint8_t)(Crc >> 8);

	if (Serial_SendRaw(Frame, LC_FRAME_LEN))
	{
		Lc_ReplyPending = 0;
		Lc_TxCount ++;
	}
}

/**
  * 函    数：链路活跃查询，1=最近 LC_ACTIVE_MS 内收到过有效 CMD
  */
uint8_t LC_IsActive(void)
{
	return (Lc_ActiveTimer > 0);
}

/**
  * 函    数：取收到的有效 CMD 帧数（OLED 显示用）
  */
uint16_t LC_GetRxCount(void)
{
	return Lc_RxCount;
}

/**
  * 函    数：取已发出的类型 3 回执数（OLED 显示用）
  */
uint16_t LC_GetTxCount(void)
{
	return Lc_TxCount;
}

/**
  * 函    数：发送一帧 kind=6 实测遥测（STM32 → 上位机网页）
  * 说    明：100ms 节流；串口上一帧没发完时 Serial_SendRaw 返回 0，本次不置计时器，
  *           下一圈主循环再试，避免与回执/示波帧争抢发到一半
  */
void LC_SendTelemetry(int16_t SpdX10, int16_t YawX10, int16_t PitchX10, uint8_t Flags)
{
	uint8_t Frame[LC_FRAME_LEN];
	uint16_t Crc;

	if (Lc_TelemTimer)	{return;}

	Frame[0] = 'L';
	Frame[1] = 'C';
	Frame[2] = LC_KIND_TELEM;
	Frame[3] = (uint8_t)(SpdX10);
	Frame[4] = (uint8_t)((uint16_t)SpdX10 >> 8);
	Frame[5] = (uint8_t)(YawX10);
	Frame[6] = (uint8_t)((uint16_t)YawX10 >> 8);
	Frame[7] = (uint8_t)(PitchX10);
	Frame[8] = (uint8_t)((uint16_t)PitchX10 >> 8);
	Frame[9] = Flags;
	Crc = LC_Crc16(Frame, 10);
	Frame[10] = (uint8_t)Crc;
	Frame[11] = (uint8_t)(Crc >> 8);

	if (Serial_SendRaw(Frame, LC_FRAME_LEN))
	{
		Lc_TelemTimer = LC_TELEM_MS;
	}
}

/**
  * 函    数：1ms 节拍（TIM1 中断里调用）
  */
void LC_Tick(void)
{
	if (Lc_ActiveTimer > 0)	{Lc_ActiveTimer --;}
	if (Lc_TelemTimer > 0)	{Lc_TelemTimer --;}
}
