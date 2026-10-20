// ══ 连续路径：点位序列 → 时间参数化执行序列（一条腿）══════════════════════
// 职责：把规划器给的场地系折线编译成「时间 → (世界系速度, 参考航向, 参考航向速率)」：
//   几何 = 直线段 + 拐角相切圆弧（PATH_CORNER_R_MM）+ 腿起点原地转向（可选）；
//   速度 = 直线段梯形/三角剖面 + 圆弧恒速；腿内不停车，腿末速度归零。
// 坐标/单位：场地系 x 右、y 下；heading = 车头场地视觉角（0=东 90=南 180=西 270=北）；
//   mm / mm·s⁻¹ / deg / deg·s⁻¹ / s。航向内部连续未 wrap 累加，只在输出时 wrap。
// 依赖：Chassis_Config.h（参数唯一来源）+ math.h；不依赖 Arduino/FreeRTOS/Map，可主机编译。
// 禁止：全局状态/状态机、读位姿或里程计反馈、按位置判到位。本模块只编译计划，执行在 Chassis.cpp。

#include "Chassis_Path.h"

#include <math.h>

#include "Chassis_Config.h"

// ── 编译流水线 ───────────────────────────────────────────────────────────
// 1) 折线 → 段长 + 段方向：段方向按相邻差累加，得到连续未 wrap 的航向
//    （避免 179→−179 的跳变把圆弧方向算反）；
// 2) 内点拐角 → 半径 r=min(PATH_CORNER_R_MM, 0.5·前段长, 0.5·后段长)、
//    切线长 T=r·tan(|θ|/2)、圆弧长 r·|θ|；|θ|<PATH_COLLINEAR_DEG 视为共线不插弧；
// 3) 相邻直段放不下两端切线时，等比缩短两端切线长（半径同步缩小）；缩到 0 仍放不下
//    ⇒ 几何上无法成弧，Build 返回 false；
// 4) 拐角节点速度上限 vc=min(speed_cap, √(PATH_LAT_ACC_MM_S2·r), PATH_W_MAX_DPS·r)，
//    再沿直线做前向（加速能力）/后向（减速能力）可达性传播，得到每个节点的最终速度；
//    圆弧恒速 = 拐角节点速度，直线两端速度 = 相邻节点速度，腿起点/腿末节点速度 0；
// 5) 每段直线按 (v0, v1, L) 求梯形/三角剖面，圆弧按恒速求时长，相位表按时间累加。
// 执行端只按时间查表（Chassis_Path_At），不做位姿反馈与到位判定。

// 数值零容差（几何退化判据，不是可调物理参数；物理参数见 Chassis_Config.h）。
static const float PATH_DEG2RAD    = 0.017453292519943295f;
static const float PATH_RAD2DEG    = 57.29577951308232f;
static const float PATH_EPS_LEN_MM = 0.5f;     // 段长 ≤ 此值视为点位重合（退化输入）
static const float PATH_EPS_TAN_MM = 1.0e-3f;  // 切线长 ≤ 此值视为放不下圆弧
static const float PATH_EPS_V_MM_S = 1.0f;     // 拐角恒速 ≤ 此值视为无法成弧

// ── 编译中间量 ──────────────────────────────────────────────────────────
typedef struct {
    float len_mm;   // 段长
    float dir_deg;  // 段方向（atan2 原始值，用于相邻差）
    float h_deg;    // 段方向累加后的连续航向（未 wrap）
} path_seg_t;

typedef struct {
    float th_deg;      // 转角（带符号，连续未 wrap）
    float t_mm;        // 切线长 T = r·tan(|θ|/2)
    float r_mm;        // 有效圆弧半径
    float arc_len_mm;  // 圆弧长 r·|θ|
    float vc_mm_s;     // 拐角限速上限
    bool  has_arc;     // |θ| ≥ PATH_COLLINEAR_DEG 时为 true
} path_corner_t;

// 相位字段清零（失败/未用相位的取值确定，不对旧值做假设）。
static void path_phase_zero(chassis_path_phase_t *ph) {
    ph->kind = (uint8_t)CHASSIS_PH_LINE;
    ph->t0_s = 0.0f;
    ph->t1_s = 0.0f;
    ph->h0_deg = 0.0f;
    ph->h1_deg = 0.0f;
    ph->heading_rate_dps = 0.0f;
    ph->v_peak = 0.0f;
    ph->t_ramp_s = 0.0f;
    ph->t_acc_s = 0.0f;
    ph->t_cruise_s = 0.0f;
    ph->t_dec_s = 0.0f;
    ph->v0 = 0.0f;
    ph->v1 = 0.0f;
}

static float path_clamp01(float u) {
    return (u < 0.0f) ? 0.0f : ((u > 1.0f) ? 1.0f : u);
}

// 直线相位内部时间剖面：已知可用长 len_mm、边界速度 v0/v1、速度上限 vmax，
// 求峰值速度 vp 与加速/匀速/减速三段时长（相位相对时长）。
//   加速位移 d_acc=(vp²−v0²)/(2a)，减速位移 d_dec=(vp²−v1²)/(2d)；
//   · 梯形：d_acc+d_dec ≤ len ⇒ vp=vmax，中间匀速段走 len−d_acc−d_dec；
//   · 三角：放不下 ⇒ 令 d_acc+d_dec=len 解 vp：
//       vp²·(1/(2a)+1/(2d)) = len + v0²/(2a) + v1²/(2d)
//       ⇒ vp² = (2·len + v0²/a + v1²/d) / (1/a + 1/d)。
//   边界速度已由节点速度传播保证可达，所以解出的 vp 必 ≥ max(v0,v1)；
//   下面的 vmin 钳位只吸收浮点残差。
static void path_line_profile(chassis_path_phase_t *ph, float len_mm,
                              float v0, float v1, float vmax) {
    const float aa = (float)PATH_ACC_MM_S2;
    const float ad = (float)PATH_DEC_MM_S2;

    float vp = vmax;
    if (vp < v0) vp = v0;
    if (vp < v1) vp = v1;

    float d_acc = (vp > v0) ? (vp * vp - v0 * v0) / (2.0f * aa) : 0.0f;
    float d_dec = (vp > v1) ? (vp * vp - v1 * v1) / (2.0f * ad) : 0.0f;
    if (d_acc + d_dec > len_mm) {
        const float vp2 = (2.0f * len_mm + v0 * v0 / aa + v1 * v1 / ad) /
                          (1.0f / aa + 1.0f / ad);
        vp = (vp2 > 0.0f) ? sqrtf(vp2) : 0.0f;
        const float vmin = (v0 > v1) ? v0 : v1;
        if (vp < vmin) vp = vmin;
        if (vp > vmax) vp = vmax;
        d_acc = (vp > v0) ? (vp * vp - v0 * v0) / (2.0f * aa) : 0.0f;
        d_dec = (vp > v1) ? (vp * vp - v1 * v1) / (2.0f * ad) : 0.0f;
        if (d_acc > len_mm) d_acc = len_mm;
        if (d_acc + d_dec > len_mm) d_dec = len_mm - d_acc;
    }

    float d_cruise = len_mm - d_acc - d_dec;
    if (d_cruise < 0.0f) d_cruise = 0.0f;

    ph->v0 = v0;
    ph->v1 = v1;
    ph->v_peak = vp;
    ph->t_acc_s = (vp > v0) ? (vp - v0) / aa : 0.0f;
    ph->t_cruise_s = (vp > 0.0f) ? d_cruise / vp : 0.0f;
    ph->t_dec_s = (vp > v1) ? (vp - v1) / ad : 0.0f;
}

bool Chassis_Path_Build(chassis_path_t *plan, const chassis_wp_t *wps, uint8_t n,
                        float speed_cap_mm_s, float sx_mm, float sy_mm, float sh_deg) {
    if (!plan) return false;
    plan->n_wp = 0;
    plan->n_ph = 0;
    plan->total_s = 0.0f;
    plan->built = false;
    for (uint8_t k = 0; k < CHASSIS_PATH_MAX_PH; ++k) path_phase_zero(&plan->ph[k]);

    if (!wps || n == 0 || n > CHASSIS_PATH_MAX_WP) return false;
    if (!isfinite(sx_mm) || !isfinite(sy_mm) || !isfinite(sh_deg)) return false;

    const float vmax = (speed_cap_mm_s > 0.0f) ? speed_cap_mm_s
                                               : (float)PATH_SPEED_DEFAULT_MM_S;

    // ── 1) 折线 → 段长/段方向（航向连续未 wrap 累加）─────────────────
    path_seg_t seg[CHASSIS_PATH_MAX_WP];
    float px = sx_mm, py = sy_mm;
    for (uint8_t i = 0; i < n; ++i) {
        if (!isfinite(wps[i].x_mm) || !isfinite(wps[i].y_mm)) return false;
        const float dx = wps[i].x_mm - px;
        const float dy = wps[i].y_mm - py;
        const float len = sqrtf(dx * dx + dy * dy);
        if (!(len > PATH_EPS_LEN_MM)) return false;   // 点重合/段长 0：退化输入
        seg[i].len_mm = len;
        seg[i].dir_deg = atan2f(dy, dx) * PATH_RAD2DEG;
        seg[i].h_deg = (i == 0)
            ? seg[i].dir_deg
            : (seg[i - 1].h_deg + Chassis_Path_Wrap180(seg[i].dir_deg - seg[i - 1].dir_deg));
        px = wps[i].x_mm;
        py = wps[i].y_mm;
    }

    // ── 2) 内点拐角：半径/切线长/圆弧长/拐角限速上限 ──────────────────
    path_corner_t corner[CHASSIS_PATH_MAX_WP];   // 只有 n−1 个有效（j=0..n−2）
    for (uint8_t j = 0; j + 1 < n; ++j) {
        corner[j].th_deg = Chassis_Path_Wrap180(seg[j + 1].h_deg - seg[j].h_deg);
        corner[j].t_mm = 0.0f;
        corner[j].r_mm = 0.0f;
        corner[j].arc_len_mm = 0.0f;
        corner[j].vc_mm_s = 0.0f;
        corner[j].has_arc = false;

        const float a_th = fabsf(corner[j].th_deg);
        if (a_th < (float)PATH_COLLINEAR_DEG) continue;   // 共线：不插弧，也不减速

        float r = (float)PATH_CORNER_R_MM;
        const float half_prev = 0.5f * seg[j].len_mm;
        const float half_next = 0.5f * seg[j + 1].len_mm;
        if (r > half_prev) r = half_prev;
        if (r > half_next) r = half_next;
        corner[j].has_arc = true;
        corner[j].r_mm = r;
        corner[j].t_mm = r * tanf(0.5f * a_th * PATH_DEG2RAD);
        corner[j].arc_len_mm = r * a_th * PATH_DEG2RAD;
    }

    // ── 3) 切线长×2 不超过直段可用长：放不下时等比缩短两端切线（半径同步缩小）──
    for (uint8_t pass = 0; pass <= n; ++pass) {
        bool shrunk = false;
        for (uint8_t i = 0; i < n; ++i) {
            const float tl = (i > 0) ? corner[i - 1].t_mm : 0.0f;
            const float tr = (i + 1 < n) ? corner[i].t_mm : 0.0f;
            const float over = tl + tr - seg[i].len_mm;
            if (over <= 0.0f) continue;
            const float sum = tl + tr;
            const float keep = (sum > 0.0f) ? (seg[i].len_mm / sum) : 0.0f;
            if (i > 0) corner[i - 1].t_mm = tl * keep;
            if (i + 1 < n) corner[i].t_mm = tr * keep;
            shrunk = true;
        }
        if (!shrunk) break;   // 所有直段都已容纳两端切线（确定性收敛，非运行时上限）
    }

    float line_len[CHASSIS_PATH_MAX_WP];
    for (uint8_t i = 0; i < n; ++i) {
        const float tl = (i > 0) ? corner[i - 1].t_mm : 0.0f;
        const float tr = (i + 1 < n) ? corner[i].t_mm : 0.0f;
        const float len = seg[i].len_mm - tl - tr;
        if (len < -PATH_EPS_TAN_MM) return false;   // 缩不进去：相邻直段太短，无法成弧
        line_len[i] = (len > 0.0f) ? len : 0.0f;
    }
    for (uint8_t j = 0; j + 1 < n; ++j) {
        if (!corner[j].has_arc) continue;
        const float a_th = fabsf(corner[j].th_deg);
        const float tan_half = tanf(0.5f * a_th * PATH_DEG2RAD);
        if (!(corner[j].t_mm > PATH_EPS_TAN_MM) || !(tan_half > 0.0f)) return false;
        const float r = corner[j].t_mm / tan_half;
        const float vc_lat = sqrtf((float)PATH_LAT_ACC_MM_S2 * r);
        const float vc_yaw = (float)PATH_W_MAX_DPS * PATH_DEG2RAD * r;
        float vc = (vc_lat < vc_yaw) ? vc_lat : vc_yaw;
        if (vc > vmax) vc = vmax;
        if (!(vc > PATH_EPS_V_MM_S)) return false;   // 半径/限速太小：无法成弧
        corner[j].r_mm = r;
        corner[j].arc_len_mm = r * a_th * PATH_DEG2RAD;
        corner[j].vc_mm_s = vc;
    }

    // ── 4) 拐角节点速度 + 前向/后向可达性传播 ────────────────────────
    // 节点链：node[0]=腿起点（0）、node[i+1]=第 i 个拐角的速度、node[n]=腿末（0）。
    // 直线 i 从 node[i] 走到 node[i+1]；圆弧 i 是 node[i+1] 处的恒速节点。
    // 传播只压低节点速度（不抬高），因此圆弧/共线节点的初值就是上限。
    float node[CHASSIS_PATH_MAX_WP + 1];
    node[0] = 0.0f;
    node[n] = 0.0f;
    for (uint8_t j = 0; j + 1 < n; ++j)
        node[j + 1] = corner[j].has_arc ? corner[j].vc_mm_s : vmax;

    for (uint8_t pass = 0; pass <= n; ++pass) {
        for (uint8_t i = 0; i < n; ++i) {          // 前向：加速能力
            const float reach = sqrtf(node[i] * node[i] +
                                      2.0f * (float)PATH_ACC_MM_S2 * line_len[i]);
            if (node[i + 1] > reach) node[i + 1] = reach;
        }
        for (int i = (int)n - 1; i >= 0; --i) {    // 后向：减速能力
            const float reach = sqrtf(node[i + 1] * node[i + 1] +
                                      2.0f * (float)PATH_DEC_MM_S2 * line_len[i]);
            if (node[i] > reach) node[i] = reach;
        }
    }
    for (uint8_t j = 0; j + 1 < n; ++j) {
        if (corner[j].has_arc && !(node[j + 1] > PATH_EPS_V_MM_S)) return false;
    }

    // ── 5) 相位表 ────────────────────────────────────────────────────
    uint8_t nph = 0;
    float t_s = 0.0f;

    // 起步原地转向：与首段方向差按最短方向转（PATH_TURN_DPS），转完原地保持
    // PATH_TURN_SETTLE_MS（计划窗；settle 段航向速率输出 0）。
    const float dh0 = Chassis_Path_Wrap180(seg[0].h_deg - sh_deg);
    if (fabsf(dh0) > (float)PATH_TURN_MIN_DEG) {
        if (nph >= CHASSIS_PATH_MAX_PH) return false;
        chassis_path_phase_t *ph = &plan->ph[nph++];
        const float ramp_s = fabsf(dh0) / (float)PATH_TURN_DPS;
        ph->kind = (uint8_t)CHASSIS_PH_TURN;
        ph->t0_s = t_s;
        ph->h0_deg = sh_deg;
        ph->h1_deg = sh_deg + dh0;
        ph->t_ramp_s = ramp_s;
        ph->heading_rate_dps = (ramp_s > 0.0f) ? (dh0 / ramp_s) : 0.0f;
        t_s += ramp_s + (float)PATH_TURN_SETTLE_MS * 0.001f;
        ph->t1_s = t_s;
    }

    for (uint8_t i = 0; i < n; ++i) {
        // 直线相位：恒向，速度剖面包在相位内
        if (nph >= CHASSIS_PATH_MAX_PH) return false;
        chassis_path_phase_t *ph = &plan->ph[nph++];
        ph->kind = (uint8_t)CHASSIS_PH_LINE;
        ph->t0_s = t_s;
        ph->h0_deg = seg[i].h_deg;
        ph->h1_deg = seg[i].h_deg;
        path_line_profile(ph, line_len[i], node[i], node[i + 1], vmax);
        t_s += ph->t_acc_s + ph->t_cruise_s + ph->t_dec_s;
        ph->t1_s = t_s;

        // 拐角圆弧相位：恒速、航向 h0→h1 线性，时长 = r·|θ| / vc
        if (i + 1 < n && corner[i].has_arc) {
            if (nph >= CHASSIS_PATH_MAX_PH) return false;
            const float v_arc = node[i + 1];
            const float dur_s = corner[i].arc_len_mm / v_arc;
            chassis_path_phase_t *pa = &plan->ph[nph++];
            pa->kind = (uint8_t)CHASSIS_PH_ARC;
            pa->t0_s = t_s;
            pa->h0_deg = seg[i].h_deg;
            pa->h1_deg = seg[i + 1].h_deg;
            pa->v0 = v_arc;
            pa->v1 = v_arc;
            pa->v_peak = v_arc;
            pa->heading_rate_dps = (dur_s > 0.0f)
                ? ((pa->h1_deg - pa->h0_deg) / dur_s) : 0.0f;
            t_s += dur_s;
            pa->t1_s = t_s;
        }
    }

    if (!isfinite(t_s) || t_s < 0.0f) return false;
    plan->n_wp = n;
    plan->n_ph = nph;
    plan->total_s = t_s;
    plan->built = true;
    return true;
}

// 直线相位内 t 时刻的速度（mm/s）：加速段线性升流 → 匀速 → 减速段线性降流。
static float path_line_speed_at(const chassis_path_phase_t *ph, float tau_s) {
    if (tau_s <= 0.0f) return ph->v0;
    if (ph->t_acc_s > 0.0f && tau_s < ph->t_acc_s) {
        const float a = (ph->v_peak - ph->v0) / ph->t_acc_s;
        return ph->v0 + a * tau_s;
    }
    tau_s -= ph->t_acc_s;
    if (tau_s < ph->t_cruise_s) return ph->v_peak;
    tau_s -= ph->t_cruise_s;
    if (ph->t_dec_s > 0.0f && tau_s < ph->t_dec_s) {
        const float d = (ph->v_peak - ph->v1) / ph->t_dec_s;
        return ph->v_peak - d * tau_s;
    }
    return ph->v1;
}

void Chassis_Path_At(const chassis_path_t *plan, float t_s, chassis_path_out_t *out) {
    if (!out) return;
    out->vx_field_mm_s = 0.0f;
    out->vy_field_mm_s = 0.0f;
    out->heading_deg = 0.0f;
    out->heading_rate_dps = 0.0f;
    if (!plan || !plan->built || plan->n_ph == 0) return;

    // 计划结束（含 total_s=0 的退化计划）：速度 0，航向停在末相位终点。
    if (!(plan->total_s > 0.0f) || t_s >= plan->total_s) {
        out->heading_deg = Chassis_Path_Wrap180(plan->ph[plan->n_ph - 1].h1_deg);
        return;
    }
    if (t_s < 0.0f) t_s = 0.0f;

    // 时间 → 相位（相位数 ≤ CHASSIS_PATH_MAX_PH，线性扫描即可）。
    const chassis_path_phase_t *ph = &plan->ph[plan->n_ph - 1];
    for (uint8_t k = 0; k < plan->n_ph; ++k) {
        if (t_s < plan->ph[k].t1_s) { ph = &plan->ph[k]; break; }
    }
    const float tau_s = t_s - ph->t0_s;

    float h_deg = ph->h0_deg;
    float v_mm_s = 0.0f;
    if (ph->kind == (uint8_t)CHASSIS_PH_TURN) {
        // 原地转向：名义斜坡内航向线性变化（角速率 = PATH_TURN_DPS），settle 段保持终点。
        const float ramp_s = ph->t_ramp_s;
        h_deg += (ph->h1_deg - ph->h0_deg) *
                 ((ramp_s > 0.0f) ? path_clamp01(tau_s / ramp_s) : 1.0f);
        out->heading_rate_dps = (tau_s < ramp_s) ? ph->heading_rate_dps : 0.0f;
    } else if (ph->kind == (uint8_t)CHASSIS_PH_ARC) {
        // 拐角圆弧：恒速 + 航向线性过渡。
        const float dur_s = ph->t1_s - ph->t0_s;
        h_deg += (ph->h1_deg - ph->h0_deg) *
                 ((dur_s > 0.0f) ? path_clamp01(tau_s / dur_s) : 1.0f);
        out->heading_rate_dps = ph->heading_rate_dps;
        v_mm_s = ph->v0;
    } else {
        // 直线：恒向，速度按相位内剖面。
        v_mm_s = path_line_speed_at(ph, tau_s);
    }

    if (v_mm_s < 0.0f) v_mm_s = 0.0f;
    const float h_rad = h_deg * PATH_DEG2RAD;
    out->vx_field_mm_s = v_mm_s * cosf(h_rad);
    out->vy_field_mm_s = v_mm_s * sinf(h_rad);
    out->heading_deg = Chassis_Path_Wrap180(h_deg);
}

float Chassis_Path_Duration(const chassis_path_t *plan) {
    return (plan && plan->built) ? plan->total_s : 0.0f;
}
