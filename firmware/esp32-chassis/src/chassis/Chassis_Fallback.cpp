// ══ 保底跑图：Avoid 通道 → 最简单逐段动作（MOVE_TO / TURN_TO）══
// 不经过 Route 模板折线、不生成 C2、不做窗口/tail；只保证"能沿 Avoid 给的路走到站"。
// 转向只在最终站点做（且不得在中央十字区）；中途保持航向直接平移。

#include "Chassis_Fallback.h"

#include <math.h>

#include "Chassis.h"
#include "Chassis_Config.h"
#include "Chassis_Path.h"

static float fb_wrap180(float d) {
    while (d > 180.0f) d -= 360.0f;
    while (d <= -180.0f) d += 360.0f;
    return d;
}

static bool fb_same_point(float ax, float ay, float bx, float by) {
    return hypotf(ax - bx, ay - by) < 0.5f;
}

// 直线段按 50mm 抽检 Avoid 的 300x300 方形可通行判据（通道骨架之间不得切角）。
static bool fb_line_ok(float ax, float ay, float bx, float by,
                       const avoid_obst_t *obs, uint8_t n_obs) {
    const float d = hypotf(bx - ax, by - ay);
    int n = (int)ceilf(d / 50.0f);
    if (n < 1) n = 1;
    for (int i = 0; i <= n; ++i) {
        const float t = (float)i / (float)n;
        if (!Chassis_Avoid_PointPassable(ax + (bx - ax) * t, ay + (by - ay) * t,
                                         obs, n_obs)) {
            return false;
        }
    }
    return true;
}

bool Chassis_Fallback_Plan(float sx_mm, float sy_mm, float sh_deg,
                           float gx_mm, float gy_mm, float gh_deg,
                           const avoid_channel_t *channel,
                           const avoid_obst_t *obs, uint8_t n_obs,
                           uint16_t speed_mm_s, chassis_fb_plan_t *out) {
    if (!out || !channel || channel->n < 2 || channel->n > AVOID_CH_MAX_PT) return false;
    if (!isfinite(sx_mm) || !isfinite(sy_mm) || !isfinite(sh_deg) ||
        !isfinite(gx_mm) || !isfinite(gy_mm) || !isfinite(gh_deg)) return false;
    if (!obs) n_obs = 0;
    if (n_obs > 16) n_obs = 16;

    out->feasible = false;
    out->reason = 1;
    out->n_action = 0;

    const uint16_t spd = (speed_mm_s > 0) ? speed_mm_s : (uint16_t)PATH_SPEED_DEFAULT_MM_S;

    float px = sx_mm, py = sy_mm;
    // 通道骨架逐点 MOVE_TO（保持航向）；重复点跳过。
    for (uint8_t i = 0; i < channel->n; ++i) {
        const float qx = channel->pt[i].x_mm;
        const float qy = channel->pt[i].y_mm;
        if (fb_same_point(px, py, qx, qy)) continue;
        if (out->n_action >= CHASSIS_FB_MAX_ACTION - 1u) { out->reason = 5; return false; }
        if (!fb_line_ok(px, py, qx, qy, obs, n_obs)) { out->reason = 4; return false; }
        // 直线段按当前航向逐 50mm 复核静态边朝向余量（外廊 25mm / 十字侧 0；Path 唯一口径）。
        {
            const float d = hypotf(qx - px, qy - py);
            int n = (int)ceilf(d / 50.0f);
            if (n < 1) n = 1;
            for (int k = 0; k <= n; ++k) {
                const float t = (float)k / (float)n;
                const float x = px + (qx - px) * t;
                const float y = py + (qy - py) * t;
                if (Chassis_Path_StaticClearMm(x, y, sh_deg) < 0.0f) {
                    out->reason = 4;
                    return false;
                }
            }
        }
        out->action[out->n_action].type = CHASSIS_FB_MOVE;
        out->action[out->n_action].x_mm = qx;
        out->action[out->n_action].y_mm = qy;
        out->action[out->n_action].speed_mm_s = spd;
        out->action[out->n_action].heading_deg = 0.0f;
        ++out->n_action;
        px = qx;
        py = qy;
    }

    // 通道末点未必等于站点坐标：补最后一小段。
    if (!fb_same_point(px, py, gx_mm, gy_mm)) {
        if (out->n_action >= CHASSIS_FB_MAX_ACTION - 1u) { out->reason = 5; return false; }
        if (!fb_line_ok(px, py, gx_mm, gy_mm, obs, n_obs)) { out->reason = 4; return false; }
        {
            const float d = hypotf(gx_mm - px, gy_mm - py);
            int n = (int)ceilf(d / 50.0f);
            if (n < 1) n = 1;
            for (int k = 0; k <= n; ++k) {
                const float t = (float)k / (float)n;
                const float x = px + (gx_mm - px) * t;
                const float y = py + (gy_mm - py) * t;
                if (Chassis_Path_StaticClearMm(x, y, sh_deg) < 0.0f) {
                    out->reason = 4;
                    return false;
                }
            }
        }
        out->action[out->n_action].type = CHASSIS_FB_MOVE;
        out->action[out->n_action].x_mm = gx_mm;
        out->action[out->n_action].y_mm = gy_mm;
        out->action[out->n_action].speed_mm_s = spd;
        out->action[out->n_action].heading_deg = 0.0f;
        ++out->n_action;
        px = gx_mm;
        py = gy_mm;
    }

    // 到站航向：只在终点站转，且不得在中央十字区。
    if (fabsf(fb_wrap180(gh_deg - sh_deg)) > 0.5f) {
        if (Chassis_Path_InCrossZone(px, py)) { out->reason = 3; return false; }
        if (Chassis_Path_StaticRotMargin(px, py) < 0.0f) { out->reason = 3; return false; }
        if (out->n_action >= CHASSIS_FB_MAX_ACTION) { out->reason = 5; return false; }
        out->action[out->n_action].type = CHASSIS_FB_TURN;
        out->action[out->n_action].heading_deg = gh_deg;
        out->action[out->n_action].x_mm = px;
        out->action[out->n_action].y_mm = py;
        out->action[out->n_action].speed_mm_s = 0;
        ++out->n_action;
    }

    out->feasible = true;
    out->reason = 0;
    return true;
}

int Chassis_Fallback_Run(const chassis_fb_plan_t *plan) {
    if (!plan || !plan->feasible) return 2;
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
