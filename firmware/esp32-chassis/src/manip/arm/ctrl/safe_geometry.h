#ifndef MANIP_ARM_CTRL_SAFE_GEOMETRY_H
#define MANIP_ARM_CTRL_SAFE_GEOMETRY_H

// ── safe_geometry：底盘安全地图（**ctrl 私有**，纯几何，只判不发）──────
// 本模块只回答几何安全问题："这个转臂角 + 这个伸缩读数 + 这个下降深度，
// 会不会碰到直的底盘边？" 它不接收 arm_state_t，因此不判校准/维护态/故障/
// 离线/停止未确认——那些是器件安全（device 层）的职责。
//
// ⚠ 依赖边界（树状，不得越层）：本头只允许 ctrl/ 目录内的实现文件包含。
//   外部（scan / align / task / arm 门面）一律只能经 ctrl.h 走 ctrl 的入口；
//   ctrl 对外只暴露 ctrl.h 一个面，几何判据与器件判据都在它背后。
//
// ⚠⚠ 坐标/单位语义（改本文件前必读）：
//   · lower_mm（下降深度）：升降零点在**上端定位块**（收拢极限）。
//     **数值增大 = 下降 = 离开零点**。⇒ "更深" = 数值更大；"更浅" = 数值更小。
//   · retract_mm（收回读数）：伸缩轴零点在**伸长端机械限位**。
//     **数值增大 = 缩回 = 离开零点**。⇒ 数值越大 = 伸得越短 = 末端越靠近转轴。
//   · rotate_cmd_deg：转臂舵机的**命令角**（该路无位置反馈，不是实测机械角）。
//   · 两轴共同点：顶在零点＝持续堵转，必须留正余量。
//
// ── 地图来源：2026-10-18 实机逐点实测（用户现场给定）──────────────────
//   · 扫掠包络表：(转臂角 ψ → 允许的最大收回读数)。收回读数**超过**该角度的
//     包络值 ⇒ 末端在**底盘投影区内**（再深就压到底盘），只允许浅降。
//     表覆盖 [90,230]，区间内线性插值；表在 safe_geometry.cpp。
//     [90,115] 段只有 90°（实测"底盘外最低安全位"）与 115°（底盘对角/角点）两个锚点，
//     按线性插值取；未测角段（<90 或 >230）一律按底盘投影区内处理。
//   · 深度上限两档：底盘投影区内 72mm；底盘投影区外 170mm。
//   · 未测角段（ψ<115 或 ψ>230）：没有实测包络 ⇒ 一律按底盘投影区内处理。
//     实测依据：ψ=0° 时全伸出（收回读数 0.11mm）仍在底盘上方，最低安全位 71.24mm。
//   ⚠ 旧实现用"一条直边 + 反算法向距离 38.891mm"的模型，已按实测改为查表：
//     包络直接来自实测数据，不再反算形状、不再假设只有一条边。
//   ⚠ "以前跑通过"不构成安全依据，只有这张实测表与两档深度是判据。

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    ARM_GEO_OK = 0,
    ARM_GEO_SWEEP_ENVELOPE,   // 收回读数超出该角度的安全包络（末端在底盘投影区内）
    ARM_GEO_DEPTH_LIMIT,      // 下降深度超过该构型上限（底盘投影内 72 / 底盘外 170）
} arm_geo_result_t;

// 该转臂角下允许的最大收回读数（底盘投影边界）。
// 返回 <=0 = 该角段没有实测包络（模型不适用 ⇒ 一律当作底盘投影区内）。
float safe_geometry_envelope_mm(float rotate_cmd_deg);

// 一段转臂角 [lo,hi] 上最紧的包络（区间内最小值）；与实测区间无交集返回 0。
float safe_geometry_envelope_over_range(float lo_deg, float hi_deg);

// 该构型是否在底盘投影区内：有实测包络且收回读数超过它 ⇒ 在内。
// 未测角段 / 非法值一律按"在内"处理（保守）。
bool safe_geometry_lift_over_chassis(float rotate_cmd_deg, float retract_mm);

// 该构型允许的最大下降深度（mm，按"下降深度"语义：数值大＝更深）。
float safe_geometry_depth_cap_mm(float rotate_cmd_deg, float retract_mm);

// 位姿是否在地图内。返回 true = 可以下发；否则 false 且 *why 给出原因。
// 只做几何判定；调用方负责在此前完成器件安全判定。
bool safe_geometry_check_pose(float lower_mm, float retract_mm, float rotate_cmd_deg,
                              arm_geo_result_t *why);

#ifdef __cplusplus
}
#endif

#endif
