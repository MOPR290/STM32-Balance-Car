#ifndef __CURRENTLOOP_H
#define __CURRENTLOOP_H

#include <stdint.h>
#include "MyPID.h"

/*电流环采样频率 = PWM频率 = 20kHz*/
/*ADC由TIM3_TRGO(OC4REF)硬件触发，DMA传输完成中断里跑PI，软件不参与定时*/
#define CL_TS_US			50			//采样周期，50us

/*电流指令范围，单位mA*/
/*上限取1200mA：TB6612连续电流1.2A，JGA25-370额定0.45A/堵转1.3A，ADC量程±3.3A*/
/*若换成大电流驱动板，改这里即可，PI增益与量程无关*/
#define CL_REF_MAX			1200		//指令上限

/*电流指令（两轮各一条，正值=正转），单位mA，由扫频主循环/角速度环写，20kHz中断只读*/
extern volatile int16_t CurRefL, CurRefR;
/*本拍实际电流，单位mA，取自20kHz采样点*/
extern volatile int16_t CurActL, CurActR;
/*本拍PI输出的PWM计数值，范围 -PWM_ARR~PWM_ARR*/
extern volatile int16_t CurDutyL, CurDutyR;
/*1=闭环运行（电机由电流环独占控制），0=不干预（主循环直接控制电机）*/
extern volatile uint8_t CurLoopEn;

/*必须在ADC_CurrentInit之后调用：需要给DMA1通道1开传输完成中断*/
void CurrentLoop_Init(void);

/*================== 20kHz 一拍（DMA 中断里调用） ==================
  纯计算：两路 PI -> 输出限幅。
  不读 ADC、不写 CCR，执行完由调用方写电机。
  指令、实测值、PID 状态全部走形参，模块内不碰任何全局量，
  这样同一份代码可以脱离硬件做单元测试。*/
void CurrentLoop_Update(int16_t RefL, int16_t ActL, int16_t RefR, int16_t ActR,
                        MyPID_t *PidL, MyPID_t *PidR,
                        volatile int16_t *DutyL, volatile int16_t *DutyR);
void CurrentLoop_SetEnable(uint8_t En);
void CurrentLoop_Reset(void);

#endif
