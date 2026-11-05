#ifndef CHASSIS_CHASSIS_FALLBACK_H
#define CHASSIS_CHASSIS_FALLBACK_H

#include <stdbool.h>
#include <stdint.h>

#include "Chassis_Avoid.h"   // avoid_route_t（站点行驶序列：唯一选路决策者是 Avoid）

// ══ 保底跑图：消费 Avoid 的站点行驶序列 → 沿车头轴正/倒直行 + 节点处转向 ══
// 分工（用户 2026-10-29 裁决选路归属；2026-11-06 裁决"站间全量直行"）：
//   · **"走哪条路"的唯一决策者是 Avoid**：3×3 节点图（每轴走廊中线 {350,1200,2050}）
//     + 雷达点 → 节点序列，并已按轴向约束选好（原料/暂存站不得换向、到站沿站点航向轴进入）；
//   · 本模块只回答"怎么用最简单的方式执行这条序列"：
//       起点支路（停靠位不在节点上 ⇒ 站内到位位移，保持航向）
//       → 每段：在节点上转到该段的车头轴上（相邻段不同轴 ⇒ 正好 90°，最短方向由
//          Chassis_TurnTo 的 ±180 误差自然给出）→ 沿车头轴正向或倒车直行
//       → 终点支路（同上）。**到站航向由计划直接给出、不再有"到站后 TURN_TO"**：
//          停靠位就在节点上的站（二维码/原料/粗加工/暂存）由最后一段的车头航向 = 站点航向给出；
//          停靠位不在节点上的站（启停区出入口）允许在末节点转到站定航向后才走站内到位位移。
// 因此本模块不做：选路、通道、BFS、障碍判据、可行性分级、逐段抽样、雷达点参与裁定。
// 站内事务（启停区出入口、原料区工作位位移、0x16 像素伺服、离站纠偏）不属于站间直行口径，
// 仍按原样执行（支路保持航向平移）。
// 安全来自结构（节点连线轴对齐 + 走廊常量余量 50mm），不来自运行时护栏（规范 §一.2/§一.3）。
// 依赖：Chassis_Avoid_NodeXY（节点坐标）、Chassis_MoveTo / Chassis_TurnTo（执行端）。

#define CHASSIS_FB_MAX_ACTION   18      // 起点支路 1 + 最多 8 段 ×（转向 + 直行） + 终点支路 1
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

// 规划：位姿 + 目标站点位姿（含站点航向）+ Avoid 给的节点序列 → 动作表。
// 航向口径：同轴段不转身、不同轴段差 90°；停靠位在节点上时最后一段的车头航向 = 站点航向
//   （到站时车头已是站点航向，不在站上补转；原料/暂存站禁止原地转）；停靠位不在节点上
//   （启停区）时末节点那一次转向是站外节点上的转身，合法。
// seq 为相邻节点构成的链（Avoid 保证）；不阻塞、无堆、确定性；入参非法（NaN/NULL/空序列/
//   最后一段与站点航向轴不一致）返回 false。
bool Chassis_Fallback_Plan(float sx_mm, float sy_mm, float sh_deg,
                           float gx_mm, float gy_mm, float gh_deg,
                           uint16_t speed_mm_s,
                           const avoid_route_t *seq, chassis_fb_plan_t *out);

// 执行：按动作顺序调用 Chassis_TurnTo/Chassis_MoveTo。
// 返回 0=全部完成；1=被 STOP/传感器无数据中止（由调用方如实上报，不伪造 ARRIVED）。
int Chassis_Fallback_Run(const chassis_fb_plan_t *plan);

#endif // CHASSIS_CHASSIS_FALLBACK_H
