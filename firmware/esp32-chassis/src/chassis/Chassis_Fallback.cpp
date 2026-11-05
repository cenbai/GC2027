// ══ 保底跑图：把 Avoid 的节点序列展开成"节点转向 + 沿车头轴正/倒直行" ══
// 职责与契约见 Chassis_Fallback.h。实现只有三步：
//   起点支路（站内到位位移，保持航向）→ 逐段 [节点处转向] + [沿车头轴正/倒直行] → 终点支路。
// 为什么不需要更多：节点连线全是轴对齐段，车头对到该段的轴上后，正向或倒车都是直行；
// 到站航向由最后一段直接给出（站点航向 = 最后一段的车头航向），不再有"到站后转身"。
// 禁止：选路/候选/评分/可行性分级/逐段抽样/雷达点参与/重试/安全网。

#include "Chassis_Fallback.h"

#include <Arduino.h>
#include <math.h>

#include "Chassis.h"
#include "Chassis_Config.h"

static float fb_wrap180(float d) {
    while (d > 180.0f) d -= 360.0f;
    while (d <= -180.0f) d += 360.0f;
    return d;
}

// 轴对齐段方向 → 车头航向（正向参考）：0=东 90=南 180=西 270=北
static float fb_dir_heading(float dx, float dy) {
    if (fabsf(dx) >= fabsf(dy)) return (dx >= 0.0f) ? 0.0f : 180.0f;
    return (dy >= 0.0f) ? 90.0f : 270.0f;
}

// 航向是否沿场地 x 轴（0/180）
static bool fb_heading_is_x(float h_deg) {
    const float r = h_deg * 0.017453292519943295f;
    return fabsf(cosf(r)) >= fabsf(sinf(r));
}

// 段是否沿场地 x 轴
static bool fb_leg_is_x(float dx, float dy) { return fabsf(dx) >= fabsf(dy); }

// 追加一次转向（绝对航向；目的点/速度字段清零，避免误用）
static void fb_push_turn(chassis_fb_plan_t *p, float heading_deg) {
    if (p->n_action >= CHASSIS_FB_MAX_ACTION) return;
    chassis_fb_action_t *a = &p->action[p->n_action];
    a->type = CHASSIS_FB_TURN;
    a->heading_deg = heading_deg;
    a->x_mm = 0.0f;
    a->y_mm = 0.0f;
    a->speed_mm_s = 0;
    ++p->n_action;
}

// 追加一段 MOVE（位移 < 0.5mm 直接跳过，避免空动作）
static void fb_push_move(chassis_fb_plan_t *p, float x, float y, uint16_t spd,
                         float *px, float *py) {
    if (p->n_action >= CHASSIS_FB_MAX_ACTION) return;
    if (hypotf(x - *px, y - *py) < 0.5f) return;
    p->action[p->n_action].type = CHASSIS_FB_MOVE;
    p->action[p->n_action].x_mm = x;
    p->action[p->n_action].y_mm = y;
    p->action[p->n_action].speed_mm_s = spd;
    p->action[p->n_action].heading_deg = 0.0f;
    ++p->n_action;
    *px = x;
    *py = y;
}

bool Chassis_Fallback_Plan(float sx_mm, float sy_mm, float sh_deg,
                           float gx_mm, float gy_mm, float gh_deg,
                           uint16_t speed_mm_s,
                           const avoid_route_t *seq, chassis_fb_plan_t *out) {
    if (!out) return false;
    if (!seq || seq->n == 0 || seq->n > AVOID_ROUTE_MAX_NODE || seq->reason != AVOID_OK) return false;
    if (!isfinite(sx_mm) || !isfinite(sy_mm) || !isfinite(sh_deg) ||
        !isfinite(gx_mm) || !isfinite(gy_mm) || !isfinite(gh_deg)) return false;

    out->n_action = 0;
    const uint16_t spd = (speed_mm_s > 0) ? speed_mm_s : (uint16_t)PATH_SPEED_DEFAULT_MM_S;

    const uint8_t n = seq->n;
    float nx[AVOID_ROUTE_MAX_NODE], ny[AVOID_ROUTE_MAX_NODE];
    for (uint8_t i = 0; i < n; ++i) {
        if (!Chassis_Avoid_NodeXY(seq->node[i], &nx[i], &ny[i])) return false;
    }

    // ── 每段的车头航向 ────────────────────────────────────────────────
    // 约束：最后一段的车头航向 = 站点航向（到站不转身）；相邻两段同轴 ⇒ 航向不变，
    // 不同轴 ⇒ 正好差 90°（节点上最短转向）。倒车不改变航向，只改变该段的正/倒。
    float h[AVOID_ROUTE_MAX_NODE];
    bool  ax[AVOID_ROUTE_MAX_NODE];     // true = 沿场地 x 轴
    for (uint8_t i = 0; i + 1 < n; ++i) {
        const float dx = nx[i + 1] - nx[i];
        const float dy = ny[i + 1] - ny[i];
        if (fabsf(dx) > 0.5f && fabsf(dy) > 0.5f) return false;   // 非轴对齐段（契约外）
        ax[i] = fb_leg_is_x(dx, dy);
    }
    // 停靠位在不在末节点上：在 ⇒ 到站航向必须由最后一段直接给出（原料/暂存站上不得原地转）；
    // 不在（启停区出入口）⇒ 允许在末节点转向后再走站内到位位移（该节点不是站点）。
    const bool goal_on_node = (hypotf(gx_mm - nx[n - 1], gy_mm - ny[n - 1]) <= CHASSIS_FB_NODE_SNAP_MM);
    if (n >= 2) {
        const bool axis_match = (fb_heading_is_x(gh_deg) == ax[n - 2]);
        if (goal_on_node && !axis_match) return false;            // 停靠位在节点上：最后一段必须沿站定航向轴
        uint8_t j = (uint8_t)(n - 2);                             // 尾段共线组的首段
        while (j > 0 && ax[j - 1] == ax[j]) --j;
        h[n - 2] = axis_match ? gh_deg
                              : fb_dir_heading(nx[n - 1] - nx[n - 2], ny[n - 1] - ny[n - 2]);
        for (int i = (int)n - 3; i >= (int)j; --i) h[i] = h[i + 1];
        for (uint8_t i = 0; i < j; ++i) {
            const float dir = fb_dir_heading(nx[i + 1] - nx[i], ny[i + 1] - ny[i]);
            if (i == 0) {
                // 起点段：首段轴与当前车头轴一致时保持当前航向（不转身，可倒车）；
                // 不一致才在首节点转向（该节点允许转由选路保证）。
                h[0] = (fb_heading_is_x(sh_deg) == ax[0]) ? sh_deg : dir;
            } else {
                h[i] = (ax[i] == ax[i - 1]) ? h[i - 1] : dir;
            }
        }
    }

    // ── 展开：起点支路 → 逐段（转向 + 直行） → 终点支路 ──────────────
    float px = sx_mm, py = sy_mm;
    if (hypotf(nx[0] - px, ny[0] - py) > CHASSIS_FB_NODE_SNAP_MM) {
        fb_push_move(out, nx[0], ny[0], spd, &px, &py);   // 站内到位位移：保持当前航向
    }
    float cur_h = sh_deg;
    if (n == 1) {
        // 起终点同节点（无节点腿）：停靠位在节点上 ⇒ 只能"本来就在站定航向上"；
        // 停靠位不在节点上（启停区）⇒ 允许在这里（末节点 = 站外节点）转向后走站内支路。
        if (goal_on_node) {
            if (fabsf(fb_wrap180(gh_deg - cur_h)) > 0.5f) return false;
        } else if (fabsf(fb_wrap180(gh_deg - cur_h)) > 0.5f) {
            fb_push_turn(out, gh_deg);
            cur_h = gh_deg;
        }
    } else {
        for (uint8_t i = 0; i + 1 < n; ++i) {
            if (fabsf(fb_wrap180(h[i] - cur_h)) > 0.5f) {
                fb_push_turn(out, h[i]);
                cur_h = h[i];
            }
            fb_push_move(out, nx[i + 1], ny[i + 1], spd, &px, &py);
        }
    }
    // 终点支路（停靠位不在末节点上：启停区出入口）：先在该节点转到站定航向后，再走站内到位位移。
    if (!goal_on_node) {
        if (fabsf(fb_wrap180(gh_deg - cur_h)) > 0.5f) {
            fb_push_turn(out, gh_deg);
            cur_h = gh_deg;
        }
        fb_push_move(out, gx_mm, gy_mm, spd, &px, &py);
    }
    return true;
}

// 执行：按动作顺序调用 TurnTo/MoveTo。
// 返回 0=全部完成；1=被 STOP/传感器无数据中止；2=动作表非法（由调用方如实上报）。
int Chassis_Fallback_Run(const chassis_fb_plan_t *plan) {
    if (!plan) return 2;
    for (uint8_t i = 0; i < plan->n_action; ++i) {
        const chassis_fb_action_t *a = &plan->action[i];
        if (a->type == CHASSIS_FB_TURN) {
            if (!Chassis_TurnTo(a->heading_deg)) return 1;
        } else if (a->type == CHASSIS_FB_MOVE) {
            if (!Chassis_MoveTo((int32_t)lroundf(a->x_mm), (int32_t)lroundf(a->y_mm),
                                a->speed_mm_s)) {
                return 1;
            }
        } else {
            return 2;
        }
    }
    return 0;
}
