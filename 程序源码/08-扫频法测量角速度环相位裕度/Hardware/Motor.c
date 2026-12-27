#include "stm32f10x.h"                  // Device header
#include "PWM.h"
#include "Motor.h"

/**
  * 函    数：直流电机初始化
  * 参    数：无
  * 返 回 值：无
  */
void Motor_Init(void)
{
	/*开启时钟*/
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);	//开启GPIOB的时钟

	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_12 | GPIO_Pin_13 | GPIO_Pin_14 | GPIO_Pin_15;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOB, &GPIO_InitStructure);					//PB12~PB15 推挽输出

	PWM_Init();												//初始化直流电机的底层PWM

	/*上电即进入短路制动：TB6612 的 IN1=IN2=H 使两个下桥臂同时导通，电机绕组被短接*/
	GPIO_SetBits(GPIOB, GPIO_Pin_12 | GPIO_Pin_13 | GPIO_Pin_14 | GPIO_Pin_15);
}

/**
  * 函    数：直流电机设置占空比（计数值入口）
  * 参    数：n    指定左电机还是右电机，范围：1（左电机），2（右电机）
  * 参    数：Duty 要写入的PWM计数值，范围：-PWM_ARR~PWM_ARR（负数为反转），0为短路制动
  * 说    明：电流环以20kHz直接写CCR，用它不需要经过百分比换算
  */
void Motor_SetDuty(uint8_t n, int16_t Duty)
{
	if (n == 1)			//指定左电机
	{
		if (Duty > 0)							//正转
		{
			GPIO_SetBits(GPIOB, GPIO_Pin_12);
			GPIO_ResetBits(GPIOB, GPIO_Pin_13);
			PWM_SetCompare1((uint16_t)Duty);
		}
		else if (Duty < 0)					//反转
		{
			GPIO_ResetBits(GPIOB, GPIO_Pin_12);
			GPIO_SetBits(GPIOB, GPIO_Pin_13);
			PWM_SetCompare1((uint16_t)(-Duty));
		}
		else								//为0：短路制动
		{
			GPIO_SetBits(GPIOB, GPIO_Pin_12);
			GPIO_SetBits(GPIOB, GPIO_Pin_13);
			PWM_SetCompare1(0);
		}
	}
	else if (n == 2)	//指定右电机
	{
		if (Duty > 0)							//正转
		{
			GPIO_SetBits(GPIOB, GPIO_Pin_14);
			GPIO_ResetBits(GPIOB, GPIO_Pin_15);
			PWM_SetCompare2((uint16_t)Duty);
		}
		else if (Duty < 0)					//反转
		{
			GPIO_ResetBits(GPIOB, GPIO_Pin_14);
			GPIO_SetBits(GPIOB, GPIO_Pin_15);
			PWM_SetCompare2((uint16_t)(-Duty));
		}
		else								//为0：短路制动
		{
			GPIO_SetBits(GPIOB, GPIO_Pin_14);
			GPIO_SetBits(GPIOB, GPIO_Pin_15);
			PWM_SetCompare2(0);
		}
	}
}
