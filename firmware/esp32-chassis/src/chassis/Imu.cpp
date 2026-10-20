#include "Imu.h"

// TODO(drive-layer): 本文件由驱动层实现替换（桩）。
bool Imu_Init(void) { return true; }
float Imu_YawRad(void) { return 0.0f; }
float Imu_RateDps(void) { return 0.0f; }
bool Imu_Ok(void) { return false; }
bool Imu_CalibrateGyro(void) { return true; }
void Imu_SetScale(float) {}
float Imu_GetScale(void) { return 1.0f; }
