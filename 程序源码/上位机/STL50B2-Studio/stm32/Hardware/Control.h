#ifndef __CONTROL_H
#define __CONTROL_H
#include <stdint.h>
void Control_StartPolling(void);
int Vertical(float med, float angle, float gyro);
void TrialPowerInit(void);
void UprightTrialSave(void);
void UprightTrialExportPoll(void);
void UprightTrialTick(uint32_t now);
extern volatile uint32_t upright_trial_result;
#endif
