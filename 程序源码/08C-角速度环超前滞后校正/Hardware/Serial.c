#include "stm32f10x.h"                  // Device header
#include "Serial.h"
#include <stdio.h>
#include <stdarg.h>
#include <string.h>

/*二进制发送环形缓冲（扫频 50Hz×6B=300B/s、每 10 帧 60B 突发）：生产者是 TIM1 中断里的
  Sweep_Tick1ms，消费者是 USART1 中断；两个中断抢占优先级同为 1，互相不会抢占，
  单写单读无需关中断。Head 只在字节全部写完后再前移，USART 中断看到的永远是完整帧。*/
#define SER_TX_RING_SIZE	1024
#define SER_TX_RING_MASK	(SER_TX_RING_SIZE - 1)
static volatile uint8_t  Serial_TxRing[SER_TX_RING_SIZE];
static volatile uint16_t Serial_TxRingHead;
static volatile uint16_t Serial_TxRingTail;

/*接收：'[' 开头、']' 结尾，中间内容原样存进 RxPacket；
  RxFlag=1 表示攒够一整包，等主循环取走；取走前不再接收新包，避免半包覆盖*/
char Serial_RxPacket[SER_RX_PKT_LEN];
volatile uint8_t Serial_RxFlag;

/**
  * 函    数：串口初始化
  * 参    数：无
  * 返 回 值：无
  */
void Serial_Init(void)
{
	/*开启时钟*/
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE);	//开启USART1的时钟
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);	//开启GPIOA的时钟

	/*GPIO初始化*/
	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &GPIO_InitStructure);					//PA9 复用推挽输出

	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &GPIO_InitStructure);					//PA10 上拉输入

	/*USART初始化*/
	USART_InitTypeDef USART_InitStructure;
	USART_InitStructure.USART_BaudRate = SER_BAUD;			//9600，8N1
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
	USART_InitStructure.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;
	USART_InitStructure.USART_Parity = USART_Parity_No;
	USART_InitStructure.USART_StopBits = USART_StopBits_1;
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;
	USART_Init(USART1, &USART_InitStructure);

	/*接收中断*/
	USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);

	/*NVIC中断分组*/
	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);

	/*NVIC配置*/
	NVIC_InitTypeDef NVIC_InitStructure;
	NVIC_InitStructure.NVIC_IRQChannel = USART1_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
	NVIC_Init(&NVIC_InitStructure);

	/*USART使能*/
	USART_Cmd(USART1, ENABLE);

	/*上电握手串：能看到这一行，说明 PA9 接线、COM 口、9600 波特率都对*/
	Serial_Printf("BOOT %d bps\r\n", (int)SER_BAUD);
	Serial_Printf("CMD: [sweep,FmHz,AmpX10,SetMs,CapMs] / [sweep,stop] / [sweep,off]\r\n");
}

/**
  * 函    数：串口发送一个字节（阻塞）
  * 说    明：若发送环里还有扫频数据没发完，先等它清空，避免两路数据交叠成乱码；
  *           带超时上限，万一中断侧卡住也不能把主循环死在这里
  */
void Serial_SendByte(uint8_t Byte)
{
	uint32_t Guard = 4000000;								//最大约0.3s
	while ((Serial_TxRingHead != Serial_TxRingTail) && -- Guard);
	if (Guard == 0)											//超时：放弃环内剩余字节
	{
		Serial_TxRingTail = Serial_TxRingHead;
		USART_ITConfig(USART1, USART_IT_TXE, DISABLE);
	}

	/* 关键次序：环形缓冲“空”只表示最后一个字节已经写进 USART->DR，
	   并不表示 DR 已经搬走。若此时立刻 USART_SendData 会把那个字节覆盖掉
	   （典型现象就是二进制流最后一帧缺校验字节，紧接着的是文本回执）。
	   所以写新字节前必须先等 TXE=1（DR 空）。 */
	while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);
	USART_SendData(USART1, Byte);
	while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);
}

/**
  * 函    数：串口发送一个字符串
  */
void Serial_SendString(char *String)
{
	uint8_t i;
	for (i = 0; String[i] != '\0'; i ++)
	{
		Serial_SendByte(String[i]);
	}
}

/**
  * 函    数：二进制发送（非阻塞，环形缓冲）
  * 参    数：Data 待发数据首地址；Len 字节数（1~255）
  * 返 回 值：1=已全部拷入发送环并打开 TXE，0=环空位不足，本帧未入队
  * 说    明：可在 TIM1 中断里调用。拷完字节后才前移 Head，USART 中断不会读到半帧
  */
uint8_t Serial_SendBinary(const uint8_t *Data, uint8_t Len)
{
	uint16_t Head = Serial_TxRingHead;
	uint16_t Free = (uint16_t)((Serial_TxRingTail - Head - 1) & SER_TX_RING_MASK);
	uint8_t i;

	if (Free < Len)		{return 0;}
	for (i = 0; i < Len; i ++)
	{
		Serial_TxRing[(uint16_t)((Head + i) & SER_TX_RING_MASK)] = Data[i];
	}
	Serial_TxRingHead = (uint16_t)((Head + Len) & SER_TX_RING_MASK);
	USART_ITConfig(USART1, USART_IT_TXE, ENABLE);
	return 1;
}

/*前置声明：Serial_ParseInt 定义在文件后面，这里先用*/
static char *Serial_ParseInt(char *s, int32_t *Out);

/**
  * 函    数：解析扫频指令包 [sweep,...]
  * 参    数：FreqMHz / AmpX10 / SettleMs / CapMs 启动参数输出
  * 参    数：Mode 0=启动参数，1=stop（回空闲0°），2=格式非法，3=off（紧急停机）
  * 返 回 值：1=消费了一个 sweep 包，0=不是 sweep 包（不消费）
  * 说    明：确认是 sweep 标签后立刻清 Serial_RxFlag，格式错也不会堵住后面的包；
  *           数值只做语法解析，范围由 Sweep_ParamOk 在主循环里判
  */
uint8_t Serial_GetSweepCmd(int32_t *FreqMHz, int32_t *AmpX10,
                           int32_t *SettleMs, int32_t *CapMs, uint8_t *Mode)
{
	char Line[SER_RX_PKT_LEN];
	char *Tag, *p;
	int32_t v;
	uint8_t i;

	if (!Serial_RxFlag)								{return 0;}

	__disable_irq();
	for (i = 0; i < SER_RX_PKT_LEN; i ++)	{Line[i] = Serial_RxPacket[i];}
	Line[SER_RX_PKT_LEN - 1] = '\0';
	__enable_irq();

	Tag = strtok(Line, ",");
	if (Tag == NULL || strcmp(Tag, "sweep") != 0)	{return 0;}	//不是 sweep 包
	Serial_RxFlag = 0;											//确认后立即消费

	p = strtok(NULL, ",");
	if (p == NULL)									{*Mode = 2; return 1;}
	if (strcmp(p, "stop") == 0)						{*Mode = 1; return 1;}
	if (strcmp(p, "off") == 0)						{*Mode = 3; return 1;}
	if (!Serial_ParseInt(p, &v))					{*Mode = 2; return 1;}
	*FreqMHz = v;

	p = strtok(NULL, ",");
	if (p == NULL || !Serial_ParseInt(p, &v))		{*Mode = 2; return 1;}
	*AmpX10 = v;

	p = strtok(NULL, ",");
	if (p == NULL || !Serial_ParseInt(p, &v))		{*Mode = 2; return 1;}
	*SettleMs = v;

	p = strtok(NULL, ",");
	if (p == NULL || !Serial_ParseInt(p, &v))		{*Mode = 2; return 1;}
	*CapMs = v;

	*Mode = 0;
	return 1;
}

/**
  * 函    数：从字符串里解析一个十进制整数（内部使用）
  * 参    数：s 待解析字符串；Out 解析结果
  * 返 回 值：解析结束后的下一个字符位置，没找到数字则返回0
  */
static char *Serial_ParseInt(char *s, int32_t *Out)
{
	int32_t Value = 0;
	int8_t Sign = 1;
	uint8_t Any = 0;

	while (*s == ' ' || *s == '\t')	{s ++;}				//跳过前导空白
	if (*s == '-')					{Sign = -1; s ++;}		//负号
	else if (*s == '+')				{s ++;}					//正号
	while (*s >= '0' && *s <= '9')							//逐位累加
	{
		if (Value < 1000000)								//防超长数字撑爆int32
		{
			Value = Value * 10 + (*s - '0');
		}
		s ++;
		Any = 1;
	}
	if (!Any)	{return 0;}									//一个数字都没有，判为非法
	if (Value > 100000)	{Value = 100000;}					//CapMs 可到 60000，先夹一次
	*Out = Value * Sign;
	return s;
}

/**
  * 函    数：使用printf需要重定向的底层函数
  */
int fputc(int ch, FILE *f)
{
	Serial_SendByte(ch);
	return ch;
}

/**
  * 函    数：自己封装的 printf 函数
  */
void Serial_Printf(char *format, ...)
{
	char String[100];
	va_list arg;
	va_start(arg, format);
	vsprintf(String, format, arg);
	va_end(arg);
	Serial_SendString(String);
}

/**
  * 函    数：USART1中断函数
  * 说    明：TXE 从发送环逐字节搬出；RXNE 收 [ ... ] 指令包
  */
void USART1_IRQHandler(void)
{
	static uint8_t RxState = 0;			//0=等包头，1=收包内数据
	static uint8_t pRxPacket = 0;		//包内写指针

	/*发送：DR空就搬下一个字节，环空就关TXE中断（否则会一直空转占CPU）*/
	if (USART_GetITStatus(USART1, USART_IT_TXE) == SET)
	{
		if (Serial_TxRingTail != Serial_TxRingHead)
		{
			USART_SendData(USART1, Serial_TxRing[Serial_TxRingTail]);
			Serial_TxRingTail = (uint16_t)((Serial_TxRingTail + 1) & SER_TX_RING_MASK);
		}
		if (Serial_TxRingTail == Serial_TxRingHead)
		{
			USART_ITConfig(USART1, USART_IT_TXE, DISABLE);
		}
	}

	/*接收：'[' 开头、']' 结尾*/
	if (USART_GetITStatus(USART1, USART_IT_RXNE) == SET)
	{
		uint8_t ch = USART_ReceiveData(USART1);

		if (RxState == 0)
		{
			if (ch == '[' && Serial_RxFlag == 0)
			{
				RxState = 1;
				pRxPacket = 0;
			}
		}
		else
		{
			if (ch == ']')									//收到包尾
			{
				RxState = 0;
				Serial_RxPacket[pRxPacket] = '\0';
				Serial_RxFlag = 1;
			}
			else if (pRxPacket < SER_RX_PKT_LEN - 1)			//留1字节给结束符
			{
				Serial_RxPacket[pRxPacket ++] = (char)ch;
			}
			else											//超长包整包丢弃，等下一个'['重新对齐
			{
				RxState = 0;
				pRxPacket = 0;
			}
		}

		USART_ClearITPendingBit(USART1, USART_IT_RXNE);
	}
}
