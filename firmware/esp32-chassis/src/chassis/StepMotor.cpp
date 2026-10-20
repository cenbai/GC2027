#include "StepMotor.h"

// TODO(drive-layer): 本文件由驱动层实现替换（桩）。
void StepMotor_Init(void) {}
void StepMotor_Enable(bool) {}
bool StepMotor_IsEnabled(void) { return false; }
void StepMotor_SetTarget(uint8_t, float) {}
void StepMotor_SetTargets(const float *) {}
void StepMotor_StopNow(void) {}
void StepMotor_RequestPositions(void) {}
bool StepMotor_GetNewPositions(int32_t *) { return false; }
void StepMotor_OnZdtEvent(const zdt_event_t *) {}
