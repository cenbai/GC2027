#ifndef MANIP_ARM_CTRL_SAFE_GEOMETRY_H
#define MANIP_ARM_CTRL_SAFE_GEOMETRY_H

// ── safe_geometry：底盘安全地图（**ctrl 私有**，纯几何，只判不发）──────
// 本模块**只回答几何安全问题**："这个转臂角 + 这个伸缩读数 + 这个下降深度，
// 会不会碰到直边底盘？" 它**不接收 arm_state_t**，因此不判校准/维护态/故障/
// 离线/停止未确认——那些是器件安全（device 层）的职责。
//
// ⚠ 依赖边界（树状依赖，不得越层）：本头**只允许 ctrl/ 目录内的实现文件包含**。
//   外部（scan / align / task / arm 门面）一律只能经 ctrl.h 走 ctrl 的入口；
//   ctrl 对外只暴露 ctrl.h 一个面，几何判据与器件判据都在它背后。
//   历史问题：曾把 safe.h 暴露给 scan 直接调用，导致"scanner 也拥有安全判定权"，
//   依赖图从树变成网，谁负责哪一层变得不可判定。
//
// 这样切分的理由：地图是纯函数 ⇒ 可穷举测试、可被 ctrl 在任意入口复用，
// 不会因为"机构当前可不可信"而改变几何结论。地图变化也不必先造合法 arm_state_t。
//
// ⚠⚠ 坐标/单位语义（改本文件前必读；本仓库已因缺此声明被误读两次）：
//   · lower_mm（下降深度）：升降轴零点在**上端定位块**（收拢极限）。
//     **数值增大 = 下降 = 离开零点**。⇒ "更深/更低" = 数值更大；
//     "更浅/更高" = 数值更小。禁止用"上/下""高/低"描述深度数值差。
//   · retract_mm（收回读数）：伸缩轴零点在**伸长端机械限位**。
//     **数值增大 = 缩回 = 离开零点**。⇒ 数值越大 = 伸得越短 = 末端越靠近转轴。
//   · rotate_cmd_deg：转臂舵机的**命令角**（该路无位置反馈，不是实测机械角）。
//   · 两轴共同点：顶在零点＝持续堵转（升降 1692~1860mA、伸缩 1141mA），必须留正余量。
//
// 实测来源：用户 2026-10-15 现场给定（见 config/manip.h 常量注释与手绘图）。
// ⚠ "以前跑通过"不构成安全依据（历史 r=21.91 扫描 / r=71.65 取放都动过，
//   但只有实测包络与深度上限才是判据）。

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    ARM_GEO_OK = 0,
    ARM_GEO_SWEEP_ENVELOPE,   // 收回读数超出该角的安全包络 Rm(ψ)
    ARM_GEO_DEPTH_LIMIT,      // 下降深度超过该角段/该构型的实测上限
} arm_geo_result_t;

// ── 底盘安全包络（转臂角 → 允许的最大收回读数）──────────────────────
// Rm(ψ) = ARM_SAFE_EDGE_PERP_MM / cos(ψ − ARM_SAFE_EDGE_PSI0_DEG)
//   ψ=140°/230° ⇒ 55.0mm（实测临界点）；
//   ψ=185°     ⇒ 38.891mm（最紧，= 55·cos45°）。
// 语义：**上限** —— retract_mm > Rm(ψ) ⇒ 末端进入底盘投影区，
//   此时不允许深下降（否则压到底盘），必须先让升降抬到护栏之上。
// 区间 [ARM_SAFE_EDGE_PSI_LO_DEG, HI] 之外该直线模型不成立 ⇒ 返回 0。
float safe_geometry_edge_radius_mm(float rotate_cmd_deg);

// 一段扫掠 [lo,hi] 上最紧的 Rm：
//   区间覆盖 185° ⇒ 取 185°（该处最小）；否则取离 185° 较近的那个端点。
// 返回 0 = 该区间与实测包络无交集（本模型不适用，不构成约束）。
float safe_geometry_edge_radius_over_range(float lo_deg, float hi_deg);

// ── 下降深度分档（2026-10-15 用户定案，两个数各管一段，不可互换）──────
//   · 底盘投影区内（θ<90 无条件；其余角段 r>Rm 时）⇒ 最深 ARM_SAFE_DEPTH_CHASSIS_MM
//     即 ARM_LIFT_PSI_GUARD_COUNTS（105mm）——这是"会不会压到底盘"的限制。
//   · [140,230] 且 r<=Rm（末端在底盘外）⇒ 最深 ARM_SAFE_DEPTH_SCAN_WINDOW_MM
//     即 ARM_LIFT_GROUND_CONTACT_COUNTS（144.81mm）——视觉采集工作高度。
//   ⇒ 144.81mm > 105mm 表示扫描窗口内允许下降得**更深**，不是"位置更高"。
// 底盘投影区判定：θ<90 一律算；[140,230] 内 r>Rm 也算；90<θ<140 与 θ>230
//   在 r>Rm 时算（此时用靠内一侧的临界 Rm 外推）。
bool safe_geometry_lift_over_chassis(float rotate_cmd_deg, float retract_mm);

// 位姿是否在地图内。返回 true = 可以下发；否则 false 且 *why 给出原因。
// 只做几何判定；调用方负责在此前完成器件安全判定。
bool safe_geometry_check_pose(float lower_mm, float retract_mm, float rotate_cmd_deg,
                         arm_geo_result_t *why);

// 该角段允许的最大下降深度（mm，按"下降深度"语义：数值大＝更深）。
float safe_geometry_depth_cap_mm(float rotate_cmd_deg, float retract_mm);

#ifdef __cplusplus
}
#endif

#endif