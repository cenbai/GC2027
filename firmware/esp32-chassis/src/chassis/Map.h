#ifndef CHASSIS_MAP_H
#define CHASSIS_MAP_H

#include <stdbool.h>
#include <stdint.h>

// ══ 场地系位姿：里程计积分 + 标定 + 坐标换算 ══════════════════════════
// 与参考队的区别：参考队不建全局位姿；我们必须有——桥的运行时规划器要读 /status 位姿。
// 定位只用于「规划输入 + 状态上报」，不进入底盘控制环（动作按距离/角度执行）。
// 积分：车体系增量（Mecanum）用实测航向旋到场地系累加；航向 = 基准 - IMU 积分角。
// 标定（0x06）：把"此刻位姿"定义为给定值，是唯一的位姿重锚入口。

bool  Map_Init(void);          // 播种默认位姿（启停区1/朝西）+ 启动 20ms 位姿积分任务

// 0x06 两参数：只锚位置（航向基准不变）。
// 航向基准（yaw↔场地方向映射）的写入点只允许两处：
//   Map_Init（开机播种）与 Map_CalibrateHeading（0x06 带航向 = 整机 odom 重置）。
// Map_Calibrate 只做位置/odom 重置，不动航向基准；其他任何路径不得改航向基准。
void  Map_Calibrate(float x_mm, float y_mm);
// 0x06 三参数：锚位置 + 航向基准（把当前车头方向定义为 heading_deg）。
void  Map_CalibrateHeading(float x_mm, float y_mm, float heading_deg);

void  Map_Pose(float *x_mm, float *y_mm, float *heading_deg);
float Map_HeadingDeg(void);    // 场地视觉角：0=东 90=南
bool  Map_Calibrated(void);

// ── 雷达外参换算（radar_obst 专用；位置/场地坐标只在本文件换算）──
// 雷达在场地系的安装位置（mm）。
bool Map_RadarOrigin(float *x_mm, float *y_mm);
// 雷达原始点（ang 0.01°、dist mm）→ 场地系坐标（mm）。
bool Map_RadarToField(int32_t ang_cdeg, int32_t dist_mm, int32_t *fx_mm, int32_t *fy_mm);

#endif // CHASSIS_MAP_H
