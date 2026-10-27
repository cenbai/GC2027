#ifndef CHASSIS_CHASSIS_FALLBACK_H
#define CHASSIS_CHASSIS_FALLBACK_H

#include <stdbool.h>
#include <stdint.h>

#include "Chassis_Avoid.h"

// ══ 保底跑图：承接 Avoid 的可通行通道，输出最简单的逐段动作 ══
// 职责：不经过 Route 的站点模板折线，不生成 C2，不做窗口/tail/speed_eff；
//   只把 Avoid 通道骨架转成 **TURN_TO(绝对航向) + MOVE_TO(场地坐标、保持航向)**。
// 边界：路径只能来自 Avoid 通道；转向点必须不在中央十字区；MoveTo 直线段按
//   Avoid 的 300x300 方形可通行判据逐 50mm 抽检；不可行如实返回。
// 禁止：候选/评分/绕行/重试/运行时安全网；不改 Avoid/Route/Path 的规划语义。

#define CHASSIS_FB_MAX_ACTION 32
#define CHASSIS_FB_MAX_PT     AVOID_CH_MAX_PT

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
    bool     feasible;
    uint8_t  reason;         // 1=入参 2=通道无解 3=无安全转向点 4=线段不可通行 5=动作超限
    uint8_t  n_action;
    chassis_fb_action_t action[CHASSIS_FB_MAX_ACTION];
} chassis_fb_plan_t;

// 规划：起点位姿 + 目标站点位姿 + Avoid 通道 → 逐段动作。
// 不执行、不阻塞、无堆；同一输入逐位一致。
bool Chassis_Fallback_Plan(float sx_mm, float sy_mm, float sh_deg,
                           float gx_mm, float gy_mm, float gh_deg,
                           const avoid_channel_t *channel,
                           const avoid_obst_t *obs, uint8_t n_obs,
                           uint16_t speed_mm_s, chassis_fb_plan_t *out);

// 执行：按动作顺序调用 Chassis_TurnTo/Chassis_MoveTo。
// 返回 0=全部完成；1=被 STOP/传感器故障中止（由调用方如实上报，不伪造 ARRIVED）。
int Chassis_Fallback_Run(const chassis_fb_plan_t *plan);

#endif // CHASSIS_CHASSIS_FALLBACK_H
