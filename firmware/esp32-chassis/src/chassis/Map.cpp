#include "Map.h"

// TODO(io-pose): 本文件由接口层实现替换（桩）。
bool Map_Init(void) { return true; }
void Map_Calibrate(float, float) {}
void Map_CalibrateHeading(float, float, float) {}
void Map_Pose(float *x, float *y, float *h) { if (x) *x = 0.0f; if (y) *y = 0.0f; if (h) *h = 0.0f; }
float Map_HeadingDeg(void) { return 0.0f; }
bool Map_Calibrated(void) { return false; }
bool Map_RadarOrigin(float *x, float *y) { if (x) *x = 0.0f; if (y) *y = 0.0f; return false; }
bool Map_RadarToField(int32_t, int32_t, int32_t *x, int32_t *y) { if (x) *x = 0; if (y) *y = 0; return false; }
