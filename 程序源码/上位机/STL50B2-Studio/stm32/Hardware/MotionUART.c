#include "MotionUART.h"
#include "Motor.h"
#include "Control.h"

#define SONAR_NEAR_MM 200
#define SONAR_FRESH_MS 150U

volatile uint32_t firmware_millis;
static volatile int32_t sonar_distance = -1;
static volatile uint32_t sonar_timestamp;

uint8_t TrialDistanceClear(void)
{
    return sonar_distance >= SONAR_NEAR_MM &&
           firmware_millis - sonar_timestamp < SONAR_FRESH_MS;
}

uint32_t MotionUART_Millis(void)
{
    return firmware_millis;
}

uint8_t MotionUART_Enabled(void)
{
    return upright_trial_result == 1;
}

void MotionUART_Trip(void)
{
    Motor_Disable();
}

void TIM4_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM4, TIM_IT_CC1) == RESET) return;
    TIM_ClearITPendingBit(TIM4, TIM_IT_CC1);
    /* Reschedule from the previous edge, including a late interrupt. */
    do {
        TIM4->CCR1 = (uint16_t)(TIM4->CCR1 + 1000U);
        ++firmware_millis;
    } while ((int16_t)(TIM4->CNT - TIM4->CCR1) >= 0);
    UprightTrialTick(firmware_millis);
}

void MotionUART_ReportDistance(int32_t millimeters)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    sonar_distance = millimeters;
    sonar_timestamp = firmware_millis;
    __set_PRIMASK(mask);
}

void MotionUART_Init(void)
{
    GPIO_InitTypeDef gpio;
    TIM_TimeBaseInitTypeDef timer;
    RCC_ClocksTypeDef clocks;
    USART_InitTypeDef serial;
    NVIC_InitTypeDef irq;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4 | RCC_APB1Periph_USART2, ENABLE);
    RCC_GetClocksFreq(&clocks);
    uint32_t timer_clock = clocks.PCLK1_Frequency;
    if (clocks.PCLK1_Frequency != clocks.HCLK_Frequency) timer_clock *= 2;
    TIM_TimeBaseStructInit(&timer);
    timer.TIM_Prescaler = timer_clock / 1000000 - 1;
    TIM_TimeBaseInit(TIM4, &timer);
    TIM_SetCompare1(TIM4, 1000);
    TIM_ClearITPendingBit(TIM4, TIM_IT_CC1);
    TIM_ITConfig(TIM4, TIM_IT_CC1, ENABLE);

    irq.NVIC_IRQChannel = TIM4_IRQn;
    irq.NVIC_IRQChannelPreemptionPriority = 0;
    irq.NVIC_IRQChannelSubPriority = 0;
    irq.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&irq);
    TIM_Cmd(TIM4, ENABLE);

    gpio.GPIO_Speed = GPIO_Speed_2MHz;
    gpio.GPIO_Pin = GPIO_Pin_2;
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOA, &gpio);
    gpio.GPIO_Pin = GPIO_Pin_3;
    gpio.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(GPIOA, &gpio);

    USART_StructInit(&serial);
    serial.USART_BaudRate = 115200;
    USART_Init(USART2, &serial);
    irq.NVIC_IRQChannel = USART2_IRQn;
    irq.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_Init(&irq);
    USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);
    USART_Cmd(USART2, ENABLE);
}
