#ifndef CHASSIS_MAP_H
#define CHASSIS_MAP_H

#include <stdbool.h>
#include <stdint.h>

// ══ 场地系位姿：里程计积分 + 标定 + 坐标换算 ══════════════════════════
// 与参考队的区别：参考队不建全局位姿；我们必须有——桥的运行时规划器要读 /status 位姿。
// 定位只用于「规划输入 + 状态上报」，不进入底盘控制环（动作按距离/角度执行）。
// 积分：车体系增量（Mecanum）用实测航向旋到场地系累加；航向 = 基准 - IMU 积分角。
// 位姿重锚点：0x06（人工标定/搬车后）+ 0x16 站点视觉重锚（每站成功精定位后把位姿重播种
// 到该站标称；见 Map_Calibrate）+ **站点事务**（到站按三环真值纠航向后落基准）。
// 航向基准写点 = Map_Init / 0x06 带航向 / 站点事务（三者之外不得改）。

bool  Map_Init(void);          // 播种默认位姿（启停区1/朝西）+ 启动 20ms 位姿积分任务

// 0x06 两参数：只锚位置（航向基准不变）。
// 航向基准（yaw↔场地方向映射）的写入点只允许两处：
//   Map_Init（开机播种）与 Map_CalibrateHeading（0x06 带航向 = 整机 odom 重置）。
// Map_Calibrate 只做位置/odom 重置，不动航向基准；其他任何路径不得改航向基准。
void  Map_Calibrate(float x_mm, float y_mm);
// 0x06 三参数：锚位置 + 航向基准（把当前车头方向定义为 heading_deg）。
void  Map_CalibrateHeading(float x_mm, float y_mm, float heading_deg);

// ── 站点目标站号（0x1A 到站写、0x16 消费；用户 2026-10-26 裁决为“硬重锚”语义）──
// 0x1A 正常到站后记录目标站号（隐式触发，无协议改动）；0x16 成功后用它查站点标称位姿并
// 调 Map_Calibrate 把 Map 位姿/odom 重播种到该站标称（每站残差清零，不再逐轮累计）。
void  Map_NoteStationTarget(uint8_t sid);
void  Map_ClearStationTarget(void);
int   Map_StationTarget(void);          // -1 = 无（未正常到站 / 已被运动命令或 0x06 清掉）

// 0x17 站点三环航向量测：把视觉测得的绝对航向喂给 KF（航向唯一量测），不改变位姿/基准。
bool  Map_NoteStationHeading(float heading_deg);

// 只读诊断（主机测试/孪生/0x18 日志）：KF 后验航向与陀螺零偏残差。
void  Map_KF_HeadingEstimate(float *heading_deg, float *bias_dps);

// KF 航向一致性诊断（1 自由度 NEES = ν²/P_θθ，理论期望 1）：只读，不作判据。
// 返回 NAN 表示 KF 未就绪/P 退化。量测精度标定靠它——不做"NEES 超限停车"这类动作。
float Map_KF_HeadingNeES(float heading_deg);

void  Map_Pose(float *x_mm, float *y_mm, float *heading_deg);
float Map_HeadingDeg(void);    // 场地视觉角：0=东 90=南
bool  Map_Calibrated(void);

// ── 雷达外参换算（radar_obst 专用；位置/场地坐标只在本文件换算）──
// 雷达在场地系的安装位置（mm）。
bool Map_RadarOrigin(float *x_mm, float *y_mm);
// 雷达原始点（ang 0.01°、dist mm）→ 场地系坐标（mm）。
bool Map_RadarToField(int32_t ang_cdeg, int32_t dist_mm, int32_t *fx_mm, int32_t *fy_mm);

#endif // CHASSIS_MAP_H
