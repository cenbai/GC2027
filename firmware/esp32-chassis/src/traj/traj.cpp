#include "traj.h"

#include <math.h>
#include <string.h>

// ── 轨迹编译器实现 ─────────────────────────────────────────────
// 编译分四步：
//   1) 点位 → 段（长度/方向）+ 拐角参数（切线长、有效半径、弧长、拐角速度）
//   2) 相位骨架：每段一个 LINE，每个拐角一个 ARC
//   3) 沿相位链做前向/后向速度可行性传播（加速够不够、减速够不够）
//   4) 每个 LINE 按起止速度算梯形/三角形剖面；ARC 定速
// 编译只做纯算术，不读全局宏、不碰硬件；执行器只按时间查表。

#define TRAJ_RAD2DEG  57.2957795f
#define TRAJ_DEG2RAD  0.01745329252f

static float wrap180(float a)
{
    while (a > 180.0f) a -= 360.0f;
    while (a < -180.0f) a += 360.0f;
    return a;
}

static float clampf(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static float maxf(float a, float b) { return (a > b) ? a : b; }

// LINE 相位时间剖面：已知长度与起止速度，求加速/匀速/减速三段。
// 长度不够加速到 vcap 时退化成三角形；边界速度已由速度传播保证可行。
static void line_time_profile(traj_phase_t *ph, float vcap, const traj_cfg_t *cfg)
{
    const float len = ph->len_mm;
    const float v0 = ph->v0_mm_s;
    const float v1 = ph->v1_mm_s;
    const float aa = cfg->a_acc_mm_s2;
    const float ad = cfg->a_dec_mm_s2;

    float vpk = vcap;
    if (vpk < v0) vpk = v0;
    if (vpk < v1) vpk = v1;

    float d_acc = (vpk * vpk - v0 * v0) / (2.0f * aa);
    float d_dec = (vpk * vpk - v1 * v1) / (2.0f * ad);
    if (d_acc < 0.0f) d_acc = 0.0f;
    if (d_dec < 0.0f) d_dec = 0.0f;

    if (d_acc + d_dec > len) {
        // 三角形：解 (vp²−v0²)/(2a) + (vp²−v1²)/(2d) = len
        const float num = 2.0f * len + (v0 * v0) / aa + (v1 * v1) / ad;
        const float den = 1.0f / aa + 1.0f / ad;
        const float vp2 = num / den;
        vpk = (vp2 > 0.0f) ? sqrtf(vp2) : maxf(v0, v1);
        if (vpk > vcap) vpk = vcap;
        if (vpk < maxf(v0, v1)) vpk = maxf(v0, v1);
    }

    ph->v_cruise_mm_s = vpk;
    ph->t_acc_s = (vpk > v0) ? (vpk - v0) / aa : 0.0f;
    ph->t_dec_s = (vpk > v1) ? (vpk - v1) / ad : 0.0f;

    float d_acc2 = (vpk * vpk - v0 * v0) / (2.0f * aa);
    float d_dec2 = (vpk * vpk - v1 * v1) / (2.0f * ad);
    if (d_acc2 < 0.0f) d_acc2 = 0.0f;
    if (d_dec2 < 0.0f) d_dec2 = 0.0f;
    float d_cr = len - d_acc2 - d_dec2;
    if (d_cr < 0.0f) d_cr = 0.0f;
    ph->t_cr_s = (vpk > 0.1f) ? d_cr / vpk : 0.0f;
}

bool traj_build(traj_plan_t *p, const traj_wp_t *wps, uint8_t n,
                const traj_cfg_t *cfg, float sx, float sy,
                bool heading_known, float heading_start_deg)
{
    if (p == NULL || wps == NULL || cfg == NULL) return false;
    if (n < 1 || n > TRAJ_MAX_WP) return false;
    if (cfg->v_max_mm_s <= 0.0f || cfg->a_acc_mm_s2 <= 0.0f ||
        cfg->a_dec_mm_s2 <= 0.0f || cfg->a_lat_mm_s2 <= 0.0f ||
        cfg->w_max_deg_s <= 0.0f || cfg->corner_radius_mm <= 0.0f) return false;

    memset(p, 0, sizeof(*p));
    p->n_wp = n;
    memcpy(p->wp, wps, (size_t)n * sizeof(traj_wp_t));

    // ── 1) 段与拐角 ─────────────────────────────────────────
    float L[TRAJ_MAX_WP], H[TRAJ_MAX_WP];          // 段长、段方向
    bool  has_arc[TRAJ_MAX_WP];
    float t_tan[TRAJ_MAX_WP];                       // 切线长（拐角前后各退 t）
    float arc_len[TRAJ_MAX_WP];                     // 圆弧长
    float v_corner[TRAJ_MAX_WP];                    // 拐角速度
    float dH[TRAJ_MAX_WP];

    memset(has_arc, 0, sizeof(has_arc));
    memset(t_tan, 0, sizeof(t_tan));
    memset(arc_len, 0, sizeof(arc_len));
    memset(v_corner, 0, sizeof(v_corner));
    memset(dH, 0, sizeof(dH));

    float px = sx, py = sy;
    for (uint8_t i = 0; i < n; i++) {
        const float dx = (float)wps[i].x_mm - px;
        const float dy = (float)wps[i].y_mm - py;
        L[i] = sqrtf(dx * dx + dy * dy);
        if (L[i] < 1.0f) return false;              // 重复点：应由调用方去掉
        H[i] = atan2f(dy, dx) * TRAJ_RAD2DEG;       // 0=+x，90=+y
        px = (float)wps[i].x_mm;
        py = (float)wps[i].y_mm;
    }

    const float wrad = cfg->w_max_deg_s * TRAJ_DEG2RAD;
    for (uint8_t i = 0; i + 1 < n; i++) {
        if (wps[i].flags & TRAJ_WP_STOP) continue;  // 站点停车，不需要圆弧
        const float dh = wrap180(H[i + 1] - H[i]);
        if (fabsf(dh) < cfg->turn_threshold_deg) continue;

        const float half = fabsf(dh) * 0.5f * TRAJ_DEG2RAD;
        float t = cfg->corner_radius_mm * tanf(half);
        const float tmax = 0.45f * ((L[i] < L[i + 1]) ? L[i] : L[i + 1]);
        if (t > tmax) t = tmax;
        if (t < 1.0f) continue;

        const float reff = t / tanf(half);
        float vc = sqrtf(cfg->a_lat_mm_s2 * reff);  // 横向加速度上限
        const float vw = wrad * reff;               // 航向角速度上限
        if (vw < vc) vc = vw;
        if (vc > cfg->v_max_mm_s) vc = cfg->v_max_mm_s;
        if (wps[i].speed_cap_mm_s && vc > (float)wps[i].speed_cap_mm_s)
            vc = (float)wps[i].speed_cap_mm_s;
        if (i > 0 && wps[i - 1].speed_cap_mm_s && vc > (float)wps[i - 1].speed_cap_mm_s)
            vc = (float)wps[i - 1].speed_cap_mm_s;
        if (vc < 5.0f) continue;                    // 速度太低不值得插圆弧

        has_arc[i] = true;
        t_tan[i] = t;
        arc_len[i] = reff * fabsf(dh) * TRAJ_DEG2RAD;
        v_corner[i] = vc;
        dH[i] = dh;
    }

    // ── 2) 相位骨架 ─────────────────────────────────────────
    // 直线段 i：长度扣掉两端切线长；拐角 i：插一个 ARC。
    float Ls[TRAJ_MAX_WP];
    float caps[TRAJ_MAX_PH];                        // 各相位速度上限
    uint8_t nph = 0;

    // 起点原地转向：车头当前朝向与首段方向不一致时，先转到位再起步。
    if (heading_known) {
        const float dh0 = wrap180(H[0] - heading_start_deg);
        if (fabsf(dh0) >= cfg->turn_threshold_deg) {
            traj_phase_t *pt = &p->ph[nph];
            memset(pt, 0, sizeof(*pt));
            pt->kind = TRAJ_PH_TURN;
            pt->h0_deg = heading_start_deg;
            pt->h1_deg = H[0];
            pt->d_head_deg = dh0;
            pt->v0_mm_s = pt->v1_mm_s = 0.0f;
            caps[nph] = 0.0f;
            nph++;
        }
    }

    for (uint8_t i = 0; i < n; i++) {
        const float head_off = (i > 0 && has_arc[i - 1]) ? t_tan[i - 1] : 0.0f;
        const float tail_off = (i + 1 < n && has_arc[i]) ? t_tan[i] : 0.0f;
        Ls[i] = L[i] - head_off - tail_off;
        if (Ls[i] < 0.5f) return false;             // 切线长把段吃光：参数不合理

        traj_phase_t *ph = &p->ph[nph];
        memset(ph, 0, sizeof(*ph));
        ph->kind = TRAJ_PH_LINE;
        ph->len_mm = Ls[i];
        ph->h0_deg = ph->h1_deg = H[i];
        ph->d_head_deg = 0.0f;
        // 出口速度（目标）：拐角→拐角速度；站点/末点→0；其余→巡航（可行性由下一步修正）
        float vend;
        if (i + 1 == n) vend = 0.0f;
        else if (has_arc[i]) vend = v_corner[i];
        else if (wps[i].flags & TRAJ_WP_STOP) vend = 0.0f;
        else vend = wps[i].speed_cap_mm_s ? (float)wps[i].speed_cap_mm_s : cfg->v_max_mm_s;
        ph->v1_mm_s = vend;

        float cap = cfg->v_max_mm_s;
        if (wps[i].speed_cap_mm_s && cap > (float)wps[i].speed_cap_mm_s)
            cap = (float)wps[i].speed_cap_mm_s;
        caps[nph] = cap;
        nph++;

        // 站点停稳后若下一段方向不同：原地转向（站间连续、站点允许停转）。
        if (i + 1 < n && (wps[i].flags & TRAJ_WP_STOP)) {
            const float dh_s = wrap180(H[i + 1] - H[i]);
            if (fabsf(dh_s) >= cfg->turn_threshold_deg) {
                traj_phase_t *pt = &p->ph[nph];
                memset(pt, 0, sizeof(*pt));
                pt->kind = TRAJ_PH_TURN;
                pt->h0_deg = H[i];
                pt->h1_deg = H[i + 1];
                pt->d_head_deg = dh_s;
                pt->v0_mm_s = pt->v1_mm_s = 0.0f;
                caps[nph] = 0.0f;
                nph++;
            }
        }

        if (i + 1 < n && has_arc[i]) {
            traj_phase_t *pa = &p->ph[nph];
            memset(pa, 0, sizeof(*pa));
            pa->kind = TRAJ_PH_ARC;
            pa->len_mm = arc_len[i];
            pa->h0_deg = H[i];
            pa->h1_deg = H[i + 1];
            pa->d_head_deg = dH[i];
            pa->v0_mm_s = pa->v1_mm_s = pa->v_cruise_mm_s = v_corner[i];
            caps[nph] = v_corner[i];
            nph++;
        }
    }
    p->n_ph = nph;

    // ── 3) 边界速度前向/后向传播 ────────────────────────────
    // 边界 k 是第 k 个相位的起点；最后一个相位终点=0。
    float bnd[TRAJ_MAX_PH + 1];
    bnd[0] = 0.0f;
    for (uint8_t k = 0; k < nph; k++) bnd[k + 1] = p->ph[k].v1_mm_s;
    bnd[nph] = 0.0f;

    for (uint8_t iter = 0; iter < 6; iter++) {
        // 前向：加速能力
        for (uint8_t k = 0; k < nph; k++) {
            const float len = p->ph[k].len_mm;
            if (p->ph[k].kind == TRAJ_PH_TURN) {
                bnd[k] = bnd[k + 1] = 0.0f;
            } else if (p->ph[k].kind == TRAJ_PH_ARC) {
                const float v = (bnd[k] < bnd[k + 1]) ? bnd[k] : bnd[k + 1];
                bnd[k] = bnd[k + 1] = v;
            } else {
                const float reach = sqrtf(bnd[k] * bnd[k] + 2.0f * cfg->a_acc_mm_s2 * len);
                if (bnd[k + 1] > reach) bnd[k + 1] = reach;
                if (bnd[k + 1] > caps[k]) bnd[k + 1] = caps[k];
            }
        }
        // 后向：减速能力
        for (int k = (int)nph - 1; k >= 0; k--) {
            const float len = p->ph[k].len_mm;
            if (p->ph[k].kind == TRAJ_PH_TURN) {
                bnd[k] = bnd[k + 1] = 0.0f;
            } else if (p->ph[k].kind == TRAJ_PH_ARC) {
                const float v = (bnd[k] < bnd[k + 1]) ? bnd[k] : bnd[k + 1];
                bnd[k] = bnd[k + 1] = v;
            } else {
                const float reach = sqrtf(bnd[k + 1] * bnd[k + 1] + 2.0f * cfg->a_dec_mm_s2 * len);
                if (bnd[k] > reach) bnd[k] = reach;
                if (bnd[k] > caps[k]) bnd[k] = caps[k];
            }
        }
    }

    // ── 4) 时间参数化 ──────────────────────────────────────
    float t = 0.0f;
    uint8_t li = 0;   // 当前是第几个 LINE（对应第几个点位）
    for (uint8_t k = 0; k < nph; k++) {
        traj_phase_t *ph = &p->ph[k];
        ph->t0_s = t;
        ph->v0_mm_s = bnd[k];
        ph->v1_mm_s = bnd[k + 1];

        if (ph->kind == TRAJ_PH_TURN) {
            ph->t_acc_s = ph->t_cr_s = ph->t_dec_s = 0.0f;
            ph->t_ramp_s = fabsf(ph->d_head_deg) / cfg->w_max_deg_s;
            const float settle = (cfg->turn_settle_s > 0.0f) ? cfg->turn_settle_s : 0.0f;
            ph->t1_s = t + ph->t_ramp_s + settle;
        } else if (ph->kind == TRAJ_PH_LINE) {
            line_time_profile(ph, caps[k], cfg);
            ph->t1_s = t + ph->t_acc_s + ph->t_cr_s + ph->t_dec_s;
        } else {
            const float v = ph->v0_mm_s;
            if (v < 1.0f) return false;
            ph->t_acc_s = ph->t_cr_s = ph->t_dec_s = 0.0f;
            ph->t1_s = t + ph->len_mm / v;
        }
        t = ph->t1_s;
        if (ph->kind == TRAJ_PH_LINE) p->arrive_s[li++] = t;
    }
    p->total_s = t;

    // ── 5) 相位起点几何累加（名义位姿查询用；执行不依赖它）──
    float gx = sx, gy = sy;
    for (uint8_t k = 0; k < nph; k++) {
        traj_phase_t *ph = &p->ph[k];
        ph->x0_mm = gx;
        ph->y0_mm = gy;
        if (ph->kind == TRAJ_PH_LINE) {
            const float hr = ph->h0_deg * TRAJ_DEG2RAD;
            gx += ph->len_mm * cosf(hr);
            gy += ph->len_mm * sinf(hr);
        } else if (ph->kind == TRAJ_PH_ARC) {
            const float dr = ph->d_head_deg * TRAJ_DEG2RAD;
            const float hr0 = ph->h0_deg * TRAJ_DEG2RAD;
            const float hr1 = ph->h1_deg * TRAJ_DEG2RAD;
            const float r = (fabsf(dr) > 1e-6f) ? (ph->len_mm / dr) : 0.0f;
            gx += r * (sinf(hr1) - sinf(hr0));
            gy += -r * (cosf(hr1) - cosf(hr0));
        }
    }

    p->built = true;
    return true;
}

// LINE 相位内已走过的距离（按时间剖面积分）
static float line_distance_at(const traj_phase_t *ph, float tau)
{
    if (tau <= 0.0f) return 0.0f;
    const float v0 = ph->v0_mm_s;
    const float vc = ph->v_cruise_mm_s;
    const float v1 = ph->v1_mm_s;
    const float tacc = ph->t_acc_s, tcr = ph->t_cr_s, tdec = ph->t_dec_s;
    const float aacc = (tacc > 1e-6f) ? (vc - v0) / tacc : 0.0f;
    const float adec = (tdec > 1e-6f) ? (vc - v1) / tdec : 0.0f;
    if (tau <= tacc) return v0 * tau + 0.5f * aacc * tau * tau;
    float s = v0 * tacc + 0.5f * aacc * tacc * tacc;
    if (tau <= tacc + tcr) return s + vc * (tau - tacc);
    s += vc * tcr;
    float td = tau - tacc - tcr;
    if (td > tdec) td = tdec;
    return s + vc * td - 0.5f * adec * td * td;
}

void traj_pose_at(const traj_plan_t *p, float t_s, float *x_mm, float *y_mm,
                  float *heading_deg)
{
    if (x_mm) *x_mm = 0.0f;
    if (y_mm) *y_mm = 0.0f;
    if (heading_deg) *heading_deg = 0.0f;
    if (p == NULL || !p->built || p->n_ph == 0) return;

    const traj_phase_t *ph = &p->ph[p->n_ph - 1];
    float tt = t_s;
    if (tt < 0.0f) tt = 0.0f;
    if (tt > p->total_s) tt = p->total_s;

    for (uint8_t k = 0; k < p->n_ph; k++) {
        if (tt < p->ph[k].t1_s) { ph = &p->ph[k]; break; }
    }
    const float tau = tt - ph->t0_s;

    if (ph->kind == TRAJ_PH_LINE) {
        const float hr = ph->h0_deg * TRAJ_DEG2RAD;
        const float s = line_distance_at(ph, tau);
        if (x_mm) *x_mm = ph->x0_mm + s * cosf(hr);
        if (y_mm) *y_mm = ph->y0_mm + s * sinf(hr);
        if (heading_deg) *heading_deg = ph->h0_deg;
        return;
    }
    if (ph->kind == TRAJ_PH_ARC) {
        const float dur = ph->t1_s - ph->t0_s;
        const float r = (dur > 0.0f) ? clampf(tau / dur, 0.0f, 1.0f) : 1.0f;
        const float dr = ph->d_head_deg * TRAJ_DEG2RAD;
        const float hr0 = ph->h0_deg * TRAJ_DEG2RAD;
        const float hr = hr0 + dr * r;
        const float rad = (fabsf(dr) > 1e-6f) ? (ph->len_mm / dr) : 0.0f;
        if (x_mm) *x_mm = ph->x0_mm + rad * (sinf(hr) - sinf(hr0));
        if (y_mm) *y_mm = ph->y0_mm - rad * (cosf(hr) - cosf(hr0));
        if (heading_deg) *heading_deg = ph->h0_deg + ph->d_head_deg * r;
        return;
    }
    // TURN：位置不变（航向按名义斜坡，settle 段保持目标）
    const float dur = (ph->t_ramp_s > 1e-6f) ? ph->t_ramp_s : (ph->t1_s - ph->t0_s);
    const float r = (dur > 0.0f) ? clampf(tau / dur, 0.0f, 1.0f) : 1.0f;
    if (x_mm) *x_mm = ph->x0_mm;
    if (y_mm) *y_mm = ph->y0_mm;
    if (heading_deg) *heading_deg = ph->h0_deg + ph->d_head_deg * r;
}

void traj_at(const traj_plan_t *p, float t_s, traj_out_t *out)
{
    if (out == NULL) return;
    out->v_mm_s = 0.0f;
    out->heading_deg = 0.0f;
    out->heading_rate_deg_s = 0.0f;
    out->done = true;
    if (p == NULL || !p->built || p->n_ph == 0) return;

    const traj_phase_t *last = &p->ph[p->n_ph - 1];
    if (t_s >= p->total_s) {
        out->heading_deg = last->h1_deg;
        return;
    }
    if (t_s < 0.0f) t_s = 0.0f;

    const traj_phase_t *ph = last;
    for (uint8_t k = 0; k < p->n_ph; k++) {
        if (t_s < p->ph[k].t1_s) { ph = &p->ph[k]; break; }
    }
    const float tau = t_s - ph->t0_s;
    out->done = false;

    if (ph->kind == TRAJ_PH_TURN || ph->kind == TRAJ_PH_ARC) {
        const float dur = ph->t1_s - ph->t0_s;
        float r = (dur > 0.0f) ? clampf(tau / dur, 0.0f, 1.0f) : 1.0f;
        float rate_dur = dur;
        if (ph->kind == TRAJ_PH_TURN && ph->t_ramp_s > 1e-6f) {
            // 名义斜坡结束后保持目标角（settle 段），避免 P 环尾巴把下一段截短
            r = clampf(tau / ph->t_ramp_s, 0.0f, 1.0f);
            rate_dur = ph->t_ramp_s;
        }
        out->v_mm_s = (ph->kind == TRAJ_PH_TURN) ? 0.0f : ph->v0_mm_s;
        out->heading_deg = ph->h0_deg + ph->d_head_deg * r;
        if (ph->kind == TRAJ_PH_TURN) {
            // settle 段（r=1 之后）不再有参考角速度：执行器据此判断"转向还没收完"
            out->heading_rate_deg_s =
                (tau < ph->t_ramp_s) ? (ph->d_head_deg / ph->t_ramp_s) : 0.0f;
        } else {
            out->heading_rate_deg_s = (rate_dur > 0.0f) ? ph->d_head_deg / rate_dur : 0.0f;
        }
        return;
    }

    // LINE：加速 / 匀速 / 减速
    float v;
    if (tau < ph->t_acc_s) {
        v = ph->v0_mm_s + (ph->v_cruise_mm_s - ph->v0_mm_s) * (tau / ph->t_acc_s);
    } else if (tau < ph->t_acc_s + ph->t_cr_s) {
        v = ph->v_cruise_mm_s;
    } else {
        const float td = tau - ph->t_acc_s - ph->t_cr_s;
        v = ph->v_cruise_mm_s -
            (ph->v_cruise_mm_s - ph->v1_mm_s) * (td / ((ph->t_dec_s > 0.0f) ? ph->t_dec_s : 1.0f));
    }
    out->v_mm_s = clampf(v, 0.0f, ph->v_cruise_mm_s);
    out->heading_deg = ph->h0_deg;
}

void traj_field_to_body(float vx_f, float vy_f, float heading_meas_deg,
                        int32_t *vx_body, int32_t *vy_body)
{
    // 车体 +X 沿车头 heading，+Y 指向车体左（y-down 系为 (sin h, -cos h)）。
    // 反解：vx_b = v·X = vx·cos + vy·sin；vy_b = v·Y = vx·sin − vy·cos。
    const float h = heading_meas_deg * TRAJ_DEG2RAD;
    const float c = cosf(h), s = sinf(h);
    if (vx_body) *vx_body = (int32_t)lroundf(vx_f * c + vy_f * s);
    if (vy_body) *vy_body = (int32_t)lroundf(vx_f * s - vy_f * c);
}