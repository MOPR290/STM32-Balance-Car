#include "stm32f10x.h"                  // Device header
#include "Serial.h"
#include "SpeedLoop.h"					//用MAX_SPEED_RPM做上位机指令限幅
#include <stdio.h>
#include <stdarg.h>
#include <string.h>

uint8_t Serial_RxData;		//最近收到的单个字节，供Serial_GetRxData查询（BlueSerial风格）

/*示波帧文本缓冲：存一帧"[plot,300,-800]"，最长约20字节，SER_TX_LEN=64留余量*/
static uint8_t Serial_TxFrame[SER_TX_LEN];

/*发送进度：TxIdx<TxLen表示还有字节没写完，TXE中断按这个进度逐个往外搬
  不用DMA！DMA1只有一个控制器，ADC电流采样占用通道1（High优先级、20kHz循环），
  串口通道4被它长期压着，一旦卡在EN位，所有帧都会被"上一帧未发完"的判断丢光，
  表现就是发一帧之后彻底静默。9600下每字节1.04ms一个TXE中断，开销可忽略*/
static volatile uint8_t Serial_TxLen;		//本帧总字节数
static volatile uint8_t Serial_TxIdx;		//已写入DR的字节数

/*接收：效仿BlueSerial的状态机，'['开头、']'结尾，中间内容原样存进RxPacket
  RxFlag=1表示攒够一整包、等主循环取走；取走前不再接收新包，避免半包覆盖*/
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
	GPIO_Init(GPIOA, &GPIO_InitStructure);					//将PA9引脚初始化为复用推挽输出
	
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &GPIO_InitStructure);					//将PA10引脚初始化为上拉输入
	
	/*USART初始化*/
	USART_InitTypeDef USART_InitStructure;					//定义结构体变量
	USART_InitStructure.USART_BaudRate = SER_BAUD;			//波特率9600，8N1：960字节/s（蓝牙模块默认值）
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;	//硬件流控制，不需要rdwareFlowControl_None;
	USART_InitStructure.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;	//模式，发送模式和接收模式均选择ode_Rx;
	USART_InitStructure.USART_Parity = USART_Parity_No;     //奇偶校验，不需要
	USART_InitStructure.USART_StopBits = USART_StopBits_1;  //停止位，选择1位
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;		//字长，选择8位8b;
	USART_Init(USART1, &USART_InitStructure);               //将结构体变量交给USART_Init，配置USART1

	/*发送不用DMA：TXE中断逐字节搬，见Serial_SendScope
	  DMA1整块留给ADC电流采样（通道1，20kHz循环），两边彻底不共享*/
	
	/*中断输出配置*/
	USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);			//开启串口接收数据的中断
	
	/*NVIC中断分组*/
	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);			//配置NVIC为分组2
	
	/*NVIC配置*/
	NVIC_InitTypeDef NVIC_InitStructure;					//定义结构体变量
	NVIC_InitStructure.NVIC_IRQChannel = USART1_IRQn;       //选择配置NVIC的USART1线
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;         //指定NVIC线路使能
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;		//指定NVIC线路的抢占优先级为1;
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;      //指定NVIC线路的响应优先级为1
	NVIC_Init(&NVIC_InitStructure);                         //将结构体变量交给NVIC_Init，配置NVIC外设
	
	/*USART使能*/
	USART_Cmd(USART1, ENABLE);								//使能USART1，串口开始运行

	/*上电握手串：串口助手能看到这一行，说明PA9接线、COM口、波特率都对，
	  剩下的问题只在示波帧；看不到这一行就先去查接线/波特率/有没有真的把新固件烧进去*/
	Serial_Printf("BOOT %d bps\r\n", (int)SER_BAUD);
}

/**
  * 函    数：串口发送一个字节
  * 参    数：Byte 要发送的一个字节
  * 返 回 值：无
  */
void Serial_SendByte(uint8_t Byte)
{
	/*若有一帧示波数据正由TXE中断发送，先等它发完，避免两路数据交叠成乱码
	  带超时上限：万一中断侧卡住，也不能把主循环死在这里，
	  否则整机表现为"屏幕定住、什么都不响应"，比丢一个字节难查得多*/
	uint32_t Guard = 200000;
	while ((Serial_TxIdx < Serial_TxLen) && -- Guard);
	if (Guard == 0)													//超时就放弃剩下半帧
	{
		Serial_TxLen = 0;
		Serial_TxIdx = 0;
		USART_ITConfig(USART1, USART_IT_TXE, DISABLE);
	}

	USART_SendData(USART1, Byte);		//将字节数据写入数据寄存器，写入后USART自动生成时序波形
	while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);	//等待发送完成
	/*下次写入数据寄存器会自动清除发送完成标志位，故此循环后，无需清除标志位*/
}

/**
  * 函    数：串口发送一个数组
  * 参    数：Array 要发送数组的首地址
  * 参    数：Length 要发送数组的长度
  * 返 回 值：无
  */
void Serial_SendArray(uint8_t *Array, uint16_t Length)
{
	uint16_t i;
	for (i = 0; i < Length; i ++)		//遍历数组
	{
		Serial_SendByte(Array[i]);		//依次调用Serial_SendByte发送每个字节数据
	}
}

/**
  * 函    数：串口发送一个字符串
  * 参    数：String 要发送字符串的首地址
  * 返 回 值：无
  */
void Serial_SendString(char *String)
{
	uint8_t i;
	for (i = 0; String[i] != '\0'; i ++)//遍历字符数组（字符串），遇到字符串结束标志位后停止
	{
		Serial_SendByte(String[i]);		//依次调用Serial_SendByte发送每个字节数据
	}
}

/**
  * 函    数：次方函数（内部使用）
  * 返 回 值：返回值等于X的Y次方
  */
uint32_t Serial_Pow(uint32_t X, uint32_t Y)
{
	uint32_t Result = 1;	//设置结果初值为1
	while (Y --)			//执行Y次
	{
		Result *= X;		//将X累乘到结果
	}
	return Result;
}

/**
  * 函    数：串口发送数字
  * 参    数：Number 要发送的数字，范围：0~4294967295
  * 参    数：Length 要发送数字的长度，范围：0~10
  * 返 回 值：无
  */
void Serial_SendNumber(uint32_t Number, uint8_t Length)
{
	uint8_t i;
	for (i = 0; i < Length; i ++)		//根据数字长度遍历数字的每一位
	{
		Serial_SendByte(Number / Serial_Pow(10, Length - i - 1) % 10 + '0');	//依次调用Serial_SendByte发送每位数字
	}
}

/**
  * 函    数：把一个整数按十进制写进缓冲区（内部使用，替代sprintf）
  * 参    数：p 写入位置；Value 待写整数，范围±30000
  * 返 回 值：写完后的下一个位置
  * 说    明：在1kHz中断里调用sprintf有风险——它和主循环OLED_Printf共用的
  *           是同一套printf内部状态，中断打断主循环的vsprintf会让两边都错乱；
  *           自己写几行更快、可重入，也省掉链接库的几十字节
  */
static uint8_t *Serial_PutInt(uint8_t *p, int32_t Value)
{
	char Tmp[6];
	uint8_t n = 0;
	uint32_t u;

	if (Value < 0)					//补负号，取绝对值（先转uint32，避免-32768取反溢出）
	{
		*p ++ = '-';
		u = (uint32_t)(-Value);
	}
	else
	{
		u = (uint32_t)Value;
	}
	do								//从低位到高位依次取数字
	{
		Tmp[n ++] = (char)('0' + u % 10);
		u /= 10;
	} while (u);
	while (n)						//倒序写出
	{
		*p ++ = Tmp[-- n];
	}
	return p;
}

/**
  * 函    数：发送一帧示波数据（效仿倒立摆/BlueSerial的格式）
  * 参    数：Speed   实际转速，单位rpm，int16定点数，1LSB=1rpm
  * 参    数：Current 实际电流，单位mA，int16定点数，1LSB=1mA
  * 返 回 值：无
  * 说    明：帧形如 [plot,300,-800]\r\n
  *           方括号包头包尾、逗号分隔、标签plot打头，与BlueSerial的数据包一致；
  *           结尾必须带\r\n：串口助手和手机App都是"收到换行才刷新一行"，
  *           之前没有换行，BOOT那句带\r\n所以看得见，[plot,...]全被憋在缓冲区里，
  *           表现就是"上电看到BOOT之后就再没消息"；
  *           帧长15~19字节，9600下线上耗时15.6~19.8ms，30ms一拍占52~66%
  *           发送由TXE中断逐字节完成，本函数只负责拼帧并把进度置0，
  *           立刻返回，不阻塞1kHz中断；上一帧还没发完就丢本帧
  * 返 回 值：1=本帧已启动发送，0=上一帧还没发完、本帧被丢弃
  */
uint8_t Serial_SendScope(int16_t Speed, int16_t Current)
{
	uint8_t *p;
	uint8_t Len;

	if (Serial_TxIdx < Serial_TxLen)	{return 0;}		//上一帧还在发，丢掉本帧

	/*手工拼帧：缓冲64字节，最长一帧19字节，不会溢出*/
	p = Serial_TxFrame;
	*p ++ = '[';	*p ++ = 'p';	*p ++ = 'l';	*p ++ = 'o';
	*p ++ = 't';	*p ++ = ',';
	p = Serial_PutInt(p, Speed);							//第一列：转速 rpm
	*p ++ = ',';
	p = Serial_PutInt(p, Current);							//第二列：电流 mA
	*p ++ = ']';
	*p ++ = '\r';
	*p ++ = '\n';
	Len = (uint8_t)(p - Serial_TxFrame);

	/*先置进度再置长度：反过来会在两者不一致的瞬间让中断发出多余的字节*/
	Serial_TxIdx = 0;
	Serial_TxLen = Len;
	USART_ITConfig(USART1, USART_IT_TXE, ENABLE);			//开TXE中断，中断里立刻开始送第一个字节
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
	else if (*s == '+')				{s ++;}					//正号，可省
	while (*s >= '0' && *s <= '9')							//逐位累加
	{
		if (Value < 100000)									//超过10万就不再累加，防止超长数字撑爆int32
		{
			Value = Value * 10 + (*s - '0');
		}
		s ++;
		Any = 1;
	}
	if (!Any)	{return 0;}									//一个数字都没有，判为非法
	if (Value > 30000)	{Value = 30000;}					//先夹一次，后面的限幅会再收到±MAX_SPEED_RPM
	*Out = Value * Sign;
	return s;
}

/**
  * 函    数：解析蓝牙摇杆包，取出前后方向的目标转速
  * 参    数：SpdRef 解析出的目标转速，单位rpm，两轮通用
  * 返 回 值：1表示收到摇杆包并已写入，0表示没有摇杆包（或标签不是joystick）
  * 说    明：包格式照搬05-转向环工程：[joystick,LH,LV,RH,RV]
  *           LH/RH/RV 本工程不用（没有转向环），只取LV做前后速度
  *           LV范围±100，线性映射到±MAX_SPEED_RPM，绝对值<JOY_DEADZONE视为回中
  */
uint8_t Serial_GetJoystick(int16_t *SpdRef)
{
	char Line[SER_RX_PKT_LEN];
	char *Tag, *p;
	int32_t LV;
	uint8_t i;

	if (!Serial_RxFlag)	{return 0;}			//中断还没攒够一整包

	/*先整包拷出来再解析：中断随时可能写新包，拷贝期间关中断，
	  40字节只需几十个周期，不会影响电流环*/
	__disable_irq();
	for (i = 0; i < SER_RX_PKT_LEN; i ++)	{Line[i] = Serial_RxPacket[i];}
	Line[SER_RX_PKT_LEN - 1] = '\0';
	Serial_RxFlag = 0;
	__enable_irq();

	Tag = strtok(Line, ",");				//第一段是标签
	if (Tag == NULL)						{return 0;}
	if (strcmp(Tag, "joystick") != 0)		{return 0;}		//key/slider/plot等一律忽略

	if (strtok(NULL, ",") == NULL)			{return 0;}		//跳过LH
	p = strtok(NULL, ",");									//取LV
	if (p == NULL)							{return 0;}
	if (!Serial_ParseInt(p, &LV))			{return 0;}		//一个数字都没有，判为非法

	if (LV >  100)	{LV =  100;}							//摇杆量程±100
	if (LV < -100)	{LV = -100;}
	if (LV > -JOY_DEADZONE && LV < JOY_DEADZONE)	{LV = 0;}	//回中死区，防止松手后爬行

	*SpdRef = (int16_t)(LV * MAX_SPEED_RPM / 100);			//±100 → ±MAX_SPEED_RPM，纯整数运算
	return 1;
}

/**
  * 函    数：使用printf需要重定向的底层函数
  * 参    数：保持原始格式即可，无需变动
  * 返 回 值：保持原始格式即可，无需变动
  */
int fputc(int ch, FILE *f)
{
	Serial_SendByte(ch);			//将printf的底层重定向到自己的发送字节函数
	return ch;
}

/**
  * 函    数：自己封装的prinf函数
  * 参    数：format 格式化字符串
  * 参    数：... 可变的参数列表
  * 返 回 值：无
  */
void Serial_Printf(char *format, ...)
{
	char String[100];				//定义字符数组
	va_list arg;					//定义可变参数列表数据类型的变量arg
	va_start(arg, format);			//从format开始，接收参数列表到arg变量
	vsprintf(String, format, arg);	//使用vsprintf打印格式化字符串和参数列表到字符数组中
	va_end(arg);					//结束变量arg
	Serial_SendString(String);		//串口发送字符数组（字符串）
}

/**
  * 函    数：获取串口接收标志位
  * 参    数：无
  * 返 回 值：串口接收标志位，范围：0~1，接收到数据后，标志位置1，读取后标志位自动清零
  */
uint8_t Serial_GetRxFlag(void)
{
	if (Serial_RxFlag == 1)			//如果标志位为1
	{
		Serial_RxFlag = 0;
		return 1;					//则返回1，并自动清零标志位
	}
	return 0;						//如果标志位为0，则返回0
}

/**
  * 函    数：获取串口接收的数据
  * 参    数：无
  * 返 回 值：接收的数据，范围：0~255
  */
uint8_t Serial_GetRxData(void)
{
	return Serial_RxData;			//返回接收的数据变量
}

/**
  * 函    数：USART1中断函数
  * 参    数：无
  * 返 回 值：无
  * 注意事项：此函数为中断函数，无需调用，中断触发后自动执行
  *           函数名为预留的指定名称，可以从启动文件复制
  *           请确保函数名正确，不能有任何差异，否则中断函数将不能进入
  */
void USART1_IRQHandler(void)
{
	static uint8_t RxState = 0;			//0=等包头，1=收包内数据
	static uint8_t pRxPacket = 0;		//包内写指针

	/*发送：DR空就搬下一个字节，搬到帧尾就关TXE中断（否则会一直空转占CPU）
	  9600下每个字节1.04ms一次，开销远小于1%*/
	if (USART_GetITStatus(USART1, USART_IT_TXE) == SET)
	{
		if (Serial_TxIdx < Serial_TxLen)
		{
			USART_SendData(USART1, Serial_TxFrame[Serial_TxIdx ++]);
		}
		else
		{
			USART_ITConfig(USART1, USART_IT_TXE, DISABLE);		//一帧传完，停掉发送中断
		}
	}

	if (USART_GetITStatus(USART1, USART_IT_RXNE) == SET)		//判断是否是USART1的接收事件触发的中断
	{
		uint8_t ch = USART_ReceiveData(USART1);					//读取数据寄存器，存放在接收的数据变量
		Serial_RxData = ch;

		/*状态机，与BlueSerial完全一致：'['开头、']'结尾，中间内容原样存入RxPacket
		  RxFlag=1时不再接新包，让主循环先把上一包取走，避免半包被覆盖*/
		if (RxState == 0)
		{
			if (ch == '[' && Serial_RxFlag == 0)
			{
				RxState = 1;									//进入收包状态
				pRxPacket = 0;									//写指针归零
			}
		}
		else
		{
			if (ch == ']')										//收到包尾
			{
				RxState = 0;									//状态归0，等下一个包头
				Serial_RxPacket[pRxPacket] = '\0';				//补字符串结束符
				Serial_RxFlag = 1;								//标记有一整包待解析
			}
			else if (pRxPacket < SER_RX_PKT_LEN - 1)			//留1字节给结束符
			{
				Serial_RxPacket[pRxPacket ++] = (char)ch;		//存包内数据
			}
			else												//超长包整包丢弃，等下一个'['重新对齐
			{
				RxState = 0;
				pRxPacket = 0;
			}
		}

		USART_ClearITPendingBit(USART1, USART_IT_RXNE);			//清除USART1的RXNE标志位
																//读取数据寄存器会自动清除此标志位
																//如果已经读取了数据寄存器，也可以不执行此代码
	}
}
