#ifndef CHASSIS_CHASSIS_FALLBACK_H
#define CHASSIS_CHASSIS_FALLBACK_H

#include <stdbool.h>
#include <stdint.h>

#include "Chassis_Avoid.h"   // avoid_route_t（站点行驶序列：唯一选路决策者是 Avoid）

// ══ 保底跑图：消费 Avoid 的站点行驶序列 → 逐节点 MOVE_TO + 到站 TURN_TO ══
// 分工（用户 2026-10-29 裁决）：
//   · **"走哪条路"的唯一决策者是 Avoid**：3×3 节点图（每轴走廊中线 {350,1200,2050}）
//     + 雷达点 → 节点序列；雷达点也只有 Avoid 消费（chassis/Chassis_Avoid_Radar.cpp）。
//   · 本模块只回答"怎么用最简单的方式执行这条序列"：
//       端点吸附支路（停靠位 (2250,150)/(2250,2250) 不在节点上 ⇒ 进出各一段直线到出站口节点）
//       → 相邻节点之间一段轴对齐 MOVE_TO → 到站 TURN_TO。
// 因此本模块不做：选路、通道、BFS、障碍判据、可行性分级、逐段抽样、雷达点参与裁定。
// 保底能否绕开障碍 = Avoid 的节点序列决定；本模块只负责走得又直又省。
// 安全来自结构（节点连线轴对齐 + 走廊常量余量 50mm），不来自运行时护栏（规范 §一.2/§一.3）。
// 依赖：Chassis_Avoid_NodeXY（节点坐标）、Chassis_MoveTo / Chassis_TurnTo（执行端）。

#define CHASSIS_FB_MAX_ACTION   8       // 端点支路 2 + 最多 4 段节点间 + 到站转向 1
#define CHASSIS_FB_NODE_SNAP_MM 40.0f   // 端点到节点距离 > 此值 ⇒ 补一段支路（停靠位 283mm 必补）

typedef enum {
    CHASSIS_FB_TURN = 0,   // Chassis_TurnTo(heading_deg)
    CHASSIS_FB_MOVE = 1    // Chassis_MoveTo(x_mm,y_mm,speed_mm_s)
} chassis_fb_action_type_t;

typedef struct {
    uint8_t  type;           // chassis_fb_action_type_t
    float    heading_deg;    // TURN: 绝对航向
    float    x_mm, y_mm;     // MOVE: 场地系目标点
    uint16_t speed_mm_s;     // MOVE: 速度上限
} chassis_fb_action_t;

typedef struct {
    uint8_t  n_action;
    chassis_fb_action_t action[CHASSIS_FB_MAX_ACTION];
} chassis_fb_plan_t;

// 规划：位姿 + 目标站点位姿 + **Avoid 给的节点序列** → 动作表 + 到站转向。
// seq 为相邻节点构成的链（Avoid 保证）；不阻塞、无堆、确定性；入参非法（NaN/NULL/空序列）返回 false。
// goal_no_spin=1（原料/暂存站上不得原地转）⇒ 到站转向插在**最后一个 MOVE 之前**：
// 车在最后一个节点（有足够旋转域）先转到站点航向，再平移进站，到站零转身。
bool Chassis_Fallback_Plan(float sx_mm, float sy_mm, float sh_deg,
                           float gx_mm, float gy_mm, float gh_deg,
                           uint16_t speed_mm_s, uint8_t goal_no_spin,
                           const avoid_route_t *seq, chassis_fb_plan_t *out);

// 执行：按动作顺序调用 Chassis_TurnTo/Chassis_MoveTo。
// 返回 0=全部完成；1=被 STOP/传感器无数据中止（由调用方如实上报，不伪造 ARRIVED）。
int Chassis_Fallback_Run(const chassis_fb_plan_t *plan);

#endif // CHASSIS_CHASSIS_FALLBACK_H