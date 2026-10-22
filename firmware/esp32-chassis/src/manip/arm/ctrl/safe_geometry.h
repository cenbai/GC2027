#ifndef MANIP_ARM_CTRL_SAFE_GEOMETRY_H
#define MANIP_ARM_CTRL_SAFE_GEOMETRY_H

// ── safe_geometry：底盘安全地图（ctrl 私有，纯几何，只判不发）──────────────
// 职责：回答"这个转臂角 + 这个伸缩读数 + 这个下降深度会不会碰到直的底盘边"。
//       不接收 arm_state_t，不判校准/维护态/离线（那些是 device 的器件安全职责）。
// 单位：mm 与度；转臂角是舵机命令角（该路无位置反馈）。
// 依赖：config/manip.h 的实测深度上限/包络适用下限。
// 禁止：本头只允许 ctrl/ 目录内的实现文件 include；外部几何判定一律走 ctrl.h 的
//       ctrl_geometry_ok / ctrl_sweep_geometry_ok。
//
// ⚠⚠ 坐标/单位语义（改本文件前必读）：
//   · lower_mm（下降深度）：升降零点在**上端定位块**（收拢极限）。
//     **数值增大 = 下降 = 离开零点**。⇒ "更深" = 数值更大。
//   · retract_mm（收回读数）：伸缩轴零点在**伸长端机械限位**。
//     **数值增大 = 缩回 = 离开零点**。⇒ 数值越大 = 伸得越短 = 末端越靠近转轴。
//   · rotate_cmd_deg：转臂舵机的**命令角**（不是实测机械角）。
//   · 两轴共同点：顶在零点＝持续堵转，必须留正余量。
//
// ── 地图来源：实机逐点实测（用户现场给定，2026-10-18）──────────────────
//   · 扫掠包络表：(转臂角 ψ → 允许的最大收回读数)。收回读数**超过**该角度的
//     包络值 ⇒ 末端在**底盘投影区内**（再深就压到底盘），只允许浅降。
//     表覆盖 [90,230]，区间内线性插值；表在 safe_geometry.cpp。
//   · 深度上限两档：底盘投影区内 72mm；投影区外 170mm。
//   · 未测角段（ψ<90 或 ψ>230）：没有实测包络 ⇒ 一律按底盘投影区内处理。
//   ⚠ "以前跑通过"不构成安全依据：只有这张实测表与两档深度是判据；换车/换场地
//     必须重新实测。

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
