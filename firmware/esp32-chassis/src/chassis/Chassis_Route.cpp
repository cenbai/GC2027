// Chassis_Route.cpp — 通道内具体路径（C 变体：90° 通道模板 + 180° 站端 pivot）
//
// 职责与契约见 Chassis_Route.h。只回答"在 Avoid 给的通道里具体怎么走"：
//   1) 站点表（唯一来源；桥 params.py 同值）；
//   2) 预计算通道模板（每对站点一条具体折线腿序列，来源于 temp 原型 C 的实测解）；
//   3) 180°（原料<->粗加工）用严格单路 pivot：站端 320mm 转向段 + x=1200 直行，
//      不做外带绕行；90° 段用通道模板；
//   4) 模板/回退路径逐点逐段用 Avoid 的可通行判据校验（通道内、不穿障碍），
//      不可行则回退到"通道骨架折线"（仍只沿通道），全部不可行如实失败。
// 禁止：节点图/节点索引、雷达封点/断路/BFS 选路、C2/窗口/tail/扫掠复核（Path 的职责）。
// 纯逻辑：无堆/无 STL/无动态内存/无状态机。
#include "Chassis_Route.h"

#include <math.h>
#include <string.h>

// ── 站点表（唯一来源；桥 app/params.py 的 STATION_POS_MM / STATION_ARRIVAL_HEADING_DEG 同值）──
static const route_station_t ROUTE_ST[ROUTE_ST_COUNT] = {
    {2250.0f,  150.0f, 180.0f},   // 0 启停区1
    {2250.0f, 2250.0f, 180.0f},   // 1 启停区2
    {2200.0f, 1200.0f,  90.0f},   // 2 二维码
    {1200.0f,  180.0f, 180.0f},   // 3 原料区
    {1200.0f, 2050.0f,   0.0f},   // 4 粗加工
    { 350.0f, 1200.0f,  90.0f},   // 5 暂存区
};

bool Chassis_Route_Station(uint8_t station_id, route_station_t *out) {
    if (!out || station_id >= (uint8_t)ROUTE_ST_COUNT) return false;
    *out = ROUTE_ST[station_id];
    return true;
}

bool Chassis_Route_NearestStation(float x_mm, float y_mm, uint8_t *station_id) {
    if (!station_id || !isfinite(x_mm) || !isfinite(y_mm)) return false;
    int best = 0;
    double best_d = 1.0e30;
    for (int i = 0; i < (int)ROUTE_ST_COUNT; ++i) {
        const double dx = (double)ROUTE_ST[i].x_mm - (double)x_mm;
        const double dy = (double)ROUTE_ST[i].y_mm - (double)y_mm;
        const double d = dx * dx + dy * dy;
        if (d < best_d - 1.0e-9) { best_d = d; best = i; }
    }
    *station_id = (uint8_t)best;
    return true;
}

// ── 预计算通道模板（C 变体；来源于 temp 原型实测解，全部在可通行区内）──
typedef struct {
    uint8_t n_wp;
    struct { float x_mm, y_mm; } wp[CHASSIS_PATH_MAX_WP];
    float end_h_deg;                 // NAN = 保持上一腿航向
} route_tpl_leg_t;
typedef struct {
    uint8_t from, to;
    uint8_t n_leg;
    route_tpl_leg_t leg[ROUTE_MAX_LEG];
} route_tpl_t;

static const route_tpl_t ROUTE_TPL[] = {
    // 启停区1 -> 二维码（90°：东外廊通道模板）
    {ROUTE_ST_DOCK1, ROUTE_ST_QR, 1, {
        {2, {{2125.0f, 625.0f}, {2200.0f, 1200.0f}}, 90.0f},
    }},
    // 启停区2 -> 二维码
    {ROUTE_ST_DOCK2, ROUTE_ST_QR, 1, {
        {2, {{2125.0f, 1675.0f}, {2200.0f, 1200.0f}}, 90.0f},
    }},
    // 二维码 -> 原料区（90°）
    {ROUTE_ST_QR, ROUTE_ST_RAW, 1, {
        {2, {{2025.0f, 275.0f}, {1200.0f, 180.0f}}, 180.0f},
    }},
    // 原料区 -> 粗加工（180°：严格单路 pivot，站端 320mm 转向段 + x=1200 直行）
    {ROUTE_ST_RAW, ROUTE_ST_ROUGH, 2, {
        {1, {{1200.0f, 500.0f}}, 0.0f},
        {1, {{1200.0f, 2050.0f}}, NAN},
    }},
    // 粗加工 -> 暂存区（90°）
    {ROUTE_ST_ROUGH, ROUTE_ST_TEMP, 1, {
        {2, {{275.0f, 2125.0f}, {350.0f, 1200.0f}}, 90.0f},
    }},
    // 暂存区 -> 原料区（90°）
    {ROUTE_ST_TEMP, ROUTE_ST_RAW, 1, {
        {2, {{275.0f, 275.0f}, {1200.0f, 180.0f}}, 180.0f},
    }},
    // 暂存区 -> 启停区1（90°，末段到站航向 180）
    {ROUTE_ST_TEMP, ROUTE_ST_DOCK1, 1, {
        {2, {{275.0f, 275.0f}, {2250.0f, 150.0f}}, 180.0f},
    }},
    // 暂存区 -> 启停区2
    {ROUTE_ST_TEMP, ROUTE_ST_DOCK2, 1, {
        {2, {{275.0f, 2025.0f}, {2250.0f, 2250.0f}}, 180.0f},
    }},
};

// 逐点/逐段通道校验：返回 false = 越出可通行区/穿障碍（不做几何裁剪，交给回退）。
static bool route_path_passable(float sx, float sy, const route_path_t *rp,
                                const avoid_obst_t *obs, uint8_t n_obs) {
    float lx = sx, ly = sy;
    for (uint8_t L = 0; L < rp->n_leg; ++L) {
        const route_leg_t *leg = &rp->leg[L];
        for (uint8_t k = 0; k < leg->n_wp; ++k) {
            float px = leg->wp[k].x_mm, py = leg->wp[k].y_mm;
            const float dx = px - lx, dy = py - ly;
            const float len = sqrtf(dx * dx + dy * dy);
            const int n = (int)(len / 50.0f) + 1;
            for (int s = 0; s <= n; ++s) {
                const float t = (float)s / (float)n;
                if (!Chassis_Avoid_PointPassable(lx + dx * t, ly + dy * t, obs, n_obs)) return false;
            }
            lx = px; ly = py;
        }
    }
    return true;
}

// 1 点腿补共线名义中点（Path 契约：腿 ≥2 点；0x0C 语义同样不带 1 点腿）
static void route_pad_one_point_legs(route_path_t *rp, float sx, float sy) {
    float lx = sx, ly = sy;
    for (uint8_t L = 0; L < rp->n_leg; ++L) {
        route_leg_t *leg = &rp->leg[L];
        if (leg->n_wp == 1 && leg->n_wp < CHASSIS_PATH_MAX_WP) {
            const float ex = leg->wp[0].x_mm, ey = leg->wp[0].y_mm;
            leg->wp[1] = leg->wp[0];
            leg->wp[0].x_mm = 0.5f * (lx + ex);
            leg->wp[0].y_mm = 0.5f * (ly + ey);
            leg->n_wp = 2;
        }
        lx = leg->wp[leg->n_wp - 1].x_mm;
        ly = leg->wp[leg->n_wp - 1].y_mm;
    }
}

static float route_path_len(float sx, float sy, const route_path_t *rp) {
    float lx = sx, ly = sy, total = 0.0f;
    for (uint8_t L = 0; L < rp->n_leg; ++L) {
        for (uint8_t k = 0; k < rp->leg[L].n_wp; ++k) {
            const float dx = rp->leg[L].wp[k].x_mm - lx;
            const float dy = rp->leg[L].wp[k].y_mm - ly;
            total += sqrtf(dx * dx + dy * dy);
            lx = rp->leg[L].wp[k].x_mm;
            ly = rp->leg[L].wp[k].y_mm;
        }
    }
    return total;
}

// 回退：沿 Avoid 通道骨架生成折线腿（只沿通道，不改走哪条路；拐点拆腿使每腿≈直线）
static bool route_build_from_channel(uint8_t to_station_id, float sx, float sy,
                                     const avoid_channel_t *ch,
                                     const avoid_obst_t *obs, uint8_t n_obs,
                                     uint16_t speed, route_path_t *out) {
    route_station_t st;
    if (!Chassis_Route_Station(to_station_id, &st)) return false;
    // 通道点（跳过起点与站点附近的点；末点强制为站点坐标）
    chassis_wp_t pts[AVOID_CH_MAX_PT + 1];
    int n = 0;
    for (uint8_t i = 1; i < ch->n; ++i) {
        const float x = ch->pt[i].x_mm, y = ch->pt[i].y_mm;
        if (hypotf(x - sx, y - sy) < 10.0f) continue;
        if (hypotf(x - st.x_mm, y - st.y_mm) < 10.0f) continue;
        pts[n].x_mm = x; pts[n].y_mm = y; ++n;
    }
    pts[n].x_mm = st.x_mm; pts[n].y_mm = st.y_mm; ++n;

    // 找拐点（相邻两段方向夹角 > 20°）：在拐点处断腿，保证每腿接近直线（Path 的 G1 前提）
    float px = sx, py = sy;
    int leg_start = 0;
    uint8_t legs = 0;
    int i = 0;
    while (i < n) {
        // 当前腿终点候选：本腿内最后一个点；若中途出现拐点则在该拐点前的点收腿
        int end_i = i;
        for (int k = i; k + 1 < n && (k - leg_start) < (CHASSIS_PATH_MAX_WP - 1); ++k) {
            const float ax = pts[k].x_mm - px, ay = pts[k].y_mm - py;
            const float bx = pts[k + 1].x_mm - pts[k].x_mm, by = pts[k + 1].y_mm - pts[k].y_mm;
            const float la = sqrtf(ax * ax + ay * ay), lb = sqrtf(bx * bx + by * by);
            if (la > 1.0f && lb > 1.0f) {
                const float dot = (ax * bx + ay * by) / (la * lb);
                if (dot < 0.9397f) {   // cos(20deg)：拐点
                    end_i = k;
                    break;
                }
            }
            end_i = k + 1;
        }
        if (legs >= ROUTE_MAX_LEG) { out->reason = 2; return false; }
        route_leg_t *leg = &out->leg[legs];
        memset(leg, 0, sizeof(*leg));
        const int take = end_i - i + 1;
        leg->n_wp = (uint8_t)take;
        for (int k = 0; k < take; ++k) leg->wp[k] = pts[i + k];
        leg->speed_mm_s = speed;
        leg->end_h_deg = (end_i >= n - 1) ? st.heading_deg : NAN;
        ++legs;
        px = pts[end_i].x_mm;
        py = pts[end_i].y_mm;
        leg_start = end_i + 1;
        i = end_i + 1;
    }
    out->n_leg = legs;
    out->feasible = true;
    out->reason = 0;
    out->total_len_mm = route_path_len(sx, sy, out);
    return true;
}

bool Chassis_Route_Build(uint8_t from_station_id, uint8_t to_station_id,
                         float sx_mm, float sy_mm, float sh_deg,
                         const avoid_channel_t *channel,
                         const avoid_obst_t *obs, uint8_t n_obs,
                         uint16_t speed_mm_s, route_path_t *out) {
    if (!out) return false;
    memset(out, 0, sizeof(*out));
    out->reason = 1;
    (void)sh_deg;
    route_station_t st_from, st_to;
    if (!Chassis_Route_Station(from_station_id, &st_from)) return false;
    if (!Chassis_Route_Station(to_station_id, &st_to)) return false;
    if (!isfinite(sx_mm) || !isfinite(sy_mm) || !isfinite(sh_deg)) return false;
    if (obs == NULL) n_obs = 0;
    if (n_obs > 16) return false;

    // 已在站内：0 腿（到站航向由 main 的既有 TurnTo 补齐；不伪造路径）
    if (hypotf(sx_mm - st_to.x_mm, sy_mm - st_to.y_mm) <= ROUTE_STATION_OK_MM) {
        out->feasible = true;
        out->reason = 0;
        out->n_leg = 0;
        out->total_len_mm = 0.0f;
        return true;
    }
    if (!channel || channel->n < 2 || channel->reason != AVOID_OK) {
        out->reason = 3;
        return false;
    }

    // ① 预计算模板（按 from/to 对；逐点逐段通道校验失败则回退）
    for (size_t t = 0; t < sizeof(ROUTE_TPL) / sizeof(ROUTE_TPL[0]); ++t) {
        const route_tpl_t *tpl = &ROUTE_TPL[t];
        if (tpl->from != from_station_id || tpl->to != to_station_id) continue;
        memset(out, 0, sizeof(*out));
        out->reason = 1;
        out->n_leg = tpl->n_leg;
        for (uint8_t L = 0; L < tpl->n_leg; ++L) {
            route_leg_t *leg = &out->leg[L];
            memset(leg, 0, sizeof(*leg));
            leg->n_wp = tpl->leg[L].n_wp;
            for (uint8_t k = 0; k < leg->n_wp; ++k) {
                leg->wp[k].x_mm = tpl->leg[L].wp[k].x_mm;
                leg->wp[k].y_mm = tpl->leg[L].wp[k].y_mm;
            }
            leg->end_h_deg = tpl->leg[L].end_h_deg;
            leg->speed_mm_s = speed_mm_s;
        }
        route_pad_one_point_legs(out, sx_mm, sy_mm);
        if (route_path_passable(sx_mm, sy_mm, out, obs, n_obs)) {
            out->feasible = true;
            out->reason = 0;
            out->total_len_mm = route_path_len(sx_mm, sy_mm, out);
            return true;
        }
        // 模板被雷达/临时障碍挡住：回退到通道骨架（仍只沿通道）
        break;
    }

    // ② 回退：通道骨架折线
    memset(out, 0, sizeof(*out));
    out->reason = 4;
    if (!route_build_from_channel(to_station_id, sx_mm, sy_mm, channel, obs, n_obs,
                                  speed_mm_s, out)) {
        return false;
    }
    route_pad_one_point_legs(out, sx_mm, sy_mm);
    if (!route_path_passable(sx_mm, sy_mm, out, obs, n_obs)) {
        memset(out, 0, sizeof(*out));
        out->reason = 4;
        return false;
    }
    return true;
}
