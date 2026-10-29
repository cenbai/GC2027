#ifndef CHASSIS_CHASSIS_FALLBACK_H
#define CHASSIS_CHASSIS_FALLBACK_H

#include <stdbool.h>
#include <stdint.h>

// ══ 保底跑图：固定走廊路网 → 轴对齐 MOVE_TO + 到站 TURN_TO ══
// 场地是常量（2400×2400、四个 450×450 块固定、400mm 走廊），站点坐标全部落在走廊线上，
// 所以"从哪儿到哪儿"是一次性算死的几何，不在车上选路、不在车上验证：
//   · 走廊线 = 两轴共用 {350, 1200, 2050}（三条走廊中心线）；
//   · 沿任一条线走轴对齐段，横向余量是**常量 50mm**（车 300 占 150；块边 550/1000-1400/1850、
//     墙 0/2400 都留 50mm）；
//   · 站点坐标本身就在这些线上 ⇒ 任意两站之间 = 吸附到线上 + 一个 L（先 x 后 y）；
//   · 启停区停靠位 (2250,150)/(2250,2250) **不在走廊线上**，而且贴墙：停靠线 x=2250 是
//     沿墙车道，绝不能当"最后一段进场"——否则车沿墙一路冲向场角，过冲即滑出场边
//     （2026-10-29 实测：回站 arr=(2267,2267)）。所以**进出启停区一律走各自的出站口**：
//     停靠位 ↔ 出站口 = **一段直线**（常量表 s_dock；出站口取 planner.DOCK_EDGES 最后一段的
//     终点 (2050,350)/(2050,2050)，与桥原先"发车先 MOVE 出站口"那一步完全同一条），
//     出站口本身是走廊网格节点，再接到 L 上。
// 因此本模块不做：选路、通道、BFS、障碍判据、可行性分级、逐段抽样、雷达点参与裁定。
// "不可行"只有一种含义 = 入参非法（NaN）。安全来自结构（轴对齐 + 常量线），
// 不来自运行时护栏（规范 §一.2/§一.3）。
// 依赖：Chassis_MoveTo / Chassis_TurnTo（执行端）。

#define CHASSIS_FB_MAX_ACTION 8

// 走廊线坐标（场地系 mm；由固定四角块几何与 Chassis_Route 站点表推导，唯一来源）
#define CHASSIS_FB_LINE0_MM   350.0f
#define CHASSIS_FB_LINE1_MM  1200.0f
#define CHASSIS_FB_LINE2_MM  2050.0f

// 启停区停靠位 ↔ 出站口（一段直线；出站口 = 桥 planner.DOCK_EDGES 最后一段的终点）
#define CHASSIS_FB_DOCK_N     2
typedef struct {
    float dock_x_mm, dock_y_mm;    // 停靠位（车心）
    float gate_x_mm, gate_y_mm;    // 出站口（走廊网格节点）
} chassis_fb_dock_t;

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

// 规划：起点位姿 + 目标站点位姿 → 吸附 + 一个 L 的轴对齐动作表 + 到站转向。
// 不阻塞、无堆、确定性（同一输入逐位一致）；只有入参非法（NaN/NULL）返回 false。
bool Chassis_Fallback_Plan(float sx_mm, float sy_mm, float sh_deg,
                           float gx_mm, float gy_mm, float gh_deg,
                           uint16_t speed_mm_s, chassis_fb_plan_t *out);

// 执行：按动作顺序调用 Chassis_TurnTo/Chassis_MoveTo。
// 返回 0=全部完成；1=被 STOP/传感器无数据中止（由调用方如实上报，不伪造 ARRIVED）。
int Chassis_Fallback_Run(const chassis_fb_plan_t *plan);

#endif // CHASSIS_CHASSIS_FALLBACK_H
