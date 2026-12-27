#ifndef MOTION_UART_H
#define MOTION_UART_H

#include "stm32f10x.h"

void MotionUART_Init(void);
uint8_t TrialDistanceClear(void);
uint8_t MotionUART_Enabled(void);
void MotionUART_Trip(void);
uint32_t MotionUART_Millis(void);
void MotionUART_ReportDistance(int32_t millimeters);

#endif
