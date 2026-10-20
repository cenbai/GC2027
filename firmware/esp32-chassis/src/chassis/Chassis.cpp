#include "Chassis.h"

#include "Chassis_Config.h"

// TODO(motion-core): 本文件由运动核心实现替换（桩：保证骨架构建通过）。
bool Chassis_Init(void) { return true; }
void Chassis_SetSpeed(float, float, float) {}
void Chassis_SetHeading(float) {}
void Chassis_Stop(void) {}
bool Chassis_IsMoving(void) { return false; }
float Chassis_Heading(void) { return 0.0f; }
bool Chassis_MoveOnce(float, float, float) { return true; }
bool Chassis_MoveTo(int32_t, int32_t, uint16_t) { return true; }
bool Chassis_MoveBody(int32_t, int32_t, uint16_t) { return true; }
bool Chassis_TurnTo(float) { return true; }
bool Chassis_TurnBy(float) { return true; }
bool Chassis_AlignRing(chassis_align_result_t *) { return true; }
void Chassis_RequestStop(void) {}
bool Chassis_StopRequested(void) { return false; }
void Chassis_ClearStopRequest(void) {}
bool Chassis_AlignSetParam(uint8_t, float) { return true; }
