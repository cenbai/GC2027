// ══ 连续路径：点位序列 → C2 平滑曲线 + 时间参数化计划（一条腿）══════════════
// 职责：把路线层给的场地系折线编译成「时间 → (世界系速度, 参考航向, 参考航向速率, 曲率)」。
// 坐标/单位：场地系 x 右、y 下；heading = 车头场地视觉角（0=东 90=南 180=西 270=北）；
//   mm / mm·s⁻¹ / deg / deg·s⁻¹ / deg·s⁻² / s / 1·mm⁻¹。航向内部连续未 wrap 累加，输出时 wrap。
// 依赖：Chassis_Config.h（参数唯一来源）+ math.h/string.h；不依赖 Arduino/FreeRTOS/Map。
// 禁止：全局状态/状态机、读位姿或里程计反馈、按位置判到位、运行时安全网。只编译计划。

#include "Chassis_Path.h"

#include <math.h>
#include <string.h>

#include "Chassis_Config.h"

// 调试追踪（仅主机侧 -DPTH_TRACE 打开；固件默认无输出）
#ifdef PTH_TRACE
#include <stdio.h>
#define PTH_TRACE_LOG(...) printf(__VA_ARGS__)
#else
#define PTH_TRACE_LOG(...) do {} while (0)
#endif

// ── 设计要点（为什么这样做，见 Chassis_Path.h 头注释与 LANDING_CONTRACT.md）──
// 1) 几何 = 折线 + 内点**κ 连续圆角**。圆角是两段回旋线（κ 从 0 线性升到 κ_pk 再线性降回 0，
//    "三角形 κ 剖面"），斜率 |dκ/ds| = λ（目标 6.5e-5 1/mm²）。为什么不做插值样条：C2 曲线要"过"90° 尖角顶点必须
//    做 S 形反向曲率摆动，实测 |dκ/ds| 超一个量级、峰值 κ≈0.024（R≈41mm，实车不可执行）；
//    圆角切掉 ≤~35mm 正是"最短路径"方向，安全性由路线层用真实编译路径逐拍 OBB 扫掠复核。
//    切点长 T 与 λ 的关系 T ∝ 1/√λ（固定转角下形状按 1/√λ 相似缩放，推导见 path_corner_ref），
//    所以先按目标 λ 算 T_ref，再按相邻直线段可用长**自动加大 λ**（缩短 T）——只在装不下时
//    才让 G1 超标，并由 kappa_slope_max_1_mm2 如实反映。
// 2) 速度 = 时间最优剖面，1/16 mm/s 量化：v² 在网格段内对弧长线性 ⇒ a=(v_{j+1}²−v_j²)/(2ds)，
//    用"前/后向可达性 + floor(sqrt)"传播 ⇒ |a| 严格 ≤ PATH_ACC/DEC、横向 v²κ ≤ PATH_LAT_ACC。
//    段内 v(t) 线性、时长取 2ds/(v_j+v_{j+1}) ⇒ ∫v dt = ds 严格 ⇒ ∫v dt = L（末点精确）。
// 3) 航向 = 与位置解耦的梯形 ω（mecanum 可任意方向平移）：在路线层给的弧长窗口对应的时间
//    区间内走完 Δψ；窗口时长不够时对整腿限速二分（不扩窗：窄区不能扩）。ω 峰值/斜坡用
//    double 反解、斜率目标取 495.5°/s²（合同要求实测 |ω̇| 严格 ≤496，float32 留余量）。

// ── 数值常量（几何/数值容差，不是可调物理参数；物理参数见 Chassis_Config.h）──
static const float  PATH_DEG2RAD     = 0.017453292519943295f;
static const float  PATH_RAD2DEG     = 57.29577951308232f;
static const float  PATH_EPS_LEN_MM  = 0.5f;      // 段长 ≤ 此值视为点位重合（退化输入）
static const float  PATH_EPS_TURN_DEG = 1.0e-3f;  // |转角| < 此值视为共线：不圆角、精确直线
static const float  PATH_TURN_MAX_DEG = CHASSIS_PATH_TURN_MAX_DEG;  // |转角| > 此值 = 折返尖点：不可执行（口径见头文件）
// 圆角/航向的物理参数（PATH_KAPPA_DOT_TARGET/HARD、PATH_W_DOT_TARGET 等）唯一来源在
// Chassis_Config.h；本文件的 static const 只剩数值/几何容差。
static const float  PATH_LAT_ACC_SAFE = 0.98f;    // 横向限速安全系数（抗采样间 κ 峰值）
static const float  PATH_SAMP_MM      = 20.0f;    // 速度剖面弧长网格目标间距
static const float  PATH_MIN_V_MM_S   = 10.0f;    // 限速二分下界（再低没有工程意义）
static const float  PATH_MIN_LEN_MM   = 1.0f;     // 整腿弧长下限（退化输入）
// 速度表量化单位：v_samp 存 v·PATH_V_Q 的整数（uint16），1/16 mm/s 分辨率。
// 为什么量化：保证 |a| 约束在"存下来的数"上严格成立（a=(v²差)/(2ds)），同时 1/16 分辨率
// 让量化损失 <0.03%（1mm/s 分辨率会让直线腿慢 0.2%，比赛时计时不可接受）。
static const float  PATH_V_Q = 16.0f;
static const double PATH_PI_D = 3.14159265358979323846;

// 8 点 Gauss-Legendre（正半轴节点/权重）：圆角位移积分用（被积函数光滑，误差 ~1e-12）
static const double PATH_GL_X[4] = {0.1834346424956498, 0.5255324099163290,
                                    0.7966664774136267, 0.9602898564975363};
static const double PATH_GL_W[4] = {0.3626837833783620, 0.3137066458778873,
                                    0.2223810344533745, 0.1012285362903763};

static float path_clampf(float v, float lo, float hi) {
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

// floor(sqrt(x))，保证 (q+1)² > x ≥ q²（浮点下界不越界）
static uint16_t path_isqrt_floor(float x) {
    if (!(x > 0.0f)) return 0;
    float r = sqrtf(x);
    uint32_t q = (uint32_t)r;
    if (q > 65534u) q = 65534u;
    while (q > 0u && (float)q * (float)q > x) --q;
    while (q < 65534u && (float)(q + 1u) * (float)(q + 1u) <= x) ++q;
    return (uint16_t)q;
}

// ── 航向梯形 ω（时间域，double 计算避免 float32 量化外溢）──────────────────
// 剖面：0 →(斜率 W_DOT) w_pk →(保持) →(斜率 −W_DOT) 0，总时长 dur_s，面积 = 转角。
// dw(t) = ∫₀ᵗ ω dt（°），rate(t) = ω（°/s）。
static double path_trap_dh_d(double dur, double ramp, double wpk, double t) {
    if (!(dur > 0.0) || !(t > 0.0)) return 0.0;
    if (t >= dur) return wpk * (dur - ramp);
    if (t < ramp) return 0.5 * (wpk / ramp) * t * t;
    const double t_cruise_end = dur - ramp;
    if (t <= t_cruise_end) return 0.5 * wpk * ramp + wpk * (t - ramp);
    const double u = dur - t;
    return wpk * (dur - ramp) - 0.5 * (wpk / ramp) * u * u;
}

static double path_trap_rate_d(double dur, double ramp, double wpk, double t) {
    if (!(dur > 0.0) || !(ramp > 0.0) || t <= 0.0 || t >= dur) return 0.0;
    if (t < ramp) return wpk * (t / ramp);
    const double t_cruise_end = dur - ramp;
    if (t <= t_cruise_end) return wpk;
    return wpk * ((dur - t) / ramp);
}

// 带 ω̇ 参数的旋转时长下界（轮加速度预算不足时会下调 ω̇ 重算；公式同 path_rot_duration_d）。
// w_cap_dps = ω 峰值上限（° /s）：物理上限 PATH_ROT_W_MAX_DPS，或调用方给的更严目标。
static double path_rot_duration_cap(double dh_abs_deg, double w_dot_dps2, double w_cap_dps) {
    if (!(dh_abs_deg >= (double)PATH_TURN_MIN_DEG) || !(w_dot_dps2 > 0.0)) return 0.0;
    if (!(w_cap_dps > 0.0)) w_cap_dps = (double)PATH_ROT_W_MAX_DPS;
    const double d_slope = 2.0 * sqrt(dh_abs_deg / w_dot_dps2);
    const double d_cap = dh_abs_deg / w_cap_dps + w_cap_dps / w_dot_dps2;
    return (d_slope > d_cap) ? d_slope : d_cap;
}
static double path_rot_duration_wd(double dh_abs_deg, double w_dot_dps2) {
    return path_rot_duration_cap(dh_abs_deg, w_dot_dps2, (double)PATH_ROT_W_MAX_DPS);
}

// 梯形 ω 最短时长（物理下界：|ω|≤180°/s、|ω̇|≤PATH_W_DOT_TARGET）。route 选窗用该口径；
// 到站腿的跟踪约束（ω_pk≤PATH_ROT_W_TRACK_MAX_DPS）由 route 层逐腿降速实现（见 rt_make_leg）。
float Chassis_Path_RotDurDeg(float dh_abs_deg) {
    const double r = path_rot_duration_wd(fabs((double)dh_abs_deg), (double)PATH_W_DOT_TARGET);
    return (float)(r * 1.002 + 1.0e-5);
}

// 指定 ω 上限的梯形 ω 最短时长（route 的"转角窗长度/转弯腿速度"反解；口径同 RotDurDeg）。
float Chassis_Path_RotDurDegAt(float dh_abs_deg, float w_cap_dps) {
    const double r = path_rot_duration_cap(fabs((double)dh_abs_deg),
                                           (double)PATH_W_DOT_TARGET, (double)w_cap_dps);
    return (float)(r * 1.002 + 1.0e-5);
}

// 带 ω̇ 参数的梯形峰值反解（同 path_trap_peak_d，用于下调 ω̇ 后的场景）。
static double path_trap_peak_wd(double dh_abs_deg, double dur_s, double w_dot_dps2) {
    if (!(w_dot_dps2 > 0.0)) return 0.0;
    double disc = dur_s * dur_s - 4.0 * dh_abs_deg / w_dot_dps2;
    if (!(disc > 0.0)) disc = 0.0;
    const double w = 0.5 * w_dot_dps2 * (dur_s - sqrt(disc));
    return (w > 0.0) ? w : 0.0;
}

// ±180° 方向确定性（Lead 2026-10-25 裁决）：Wrap180 在正好 180° 返回 +180，但 -179.99° 返回
// -179.99 ⇒ 0.01° 的起点航向差会把弯曲方向从北侧翻到南侧。这里把"接近 180°"（≤0.05°）统一
// 固定为 +180°（经北侧）：终点航向误差 ≤0.05°（在 route 0.3° 末航向容差内），弯曲方向确定。
static float path_dh_rot(float h_end, float sh) {
    float dh = Chassis_Path_Wrap180(h_end - sh);
    if (fabsf(fabsf(dh) - 180.0f) <= 0.05f) dh = 180.0f;
    return dh;
}

// ── 圆角参考形状（给定 λ 下的对称三角形 κ 剖面回旋线）────────────────────
// 输入转角 |θ|（rad）与斜率 λ，输出：
//   T：圆角切点长（顶点沿两段直线到切点的距离，两侧相等）；
//   ell：单段回旋线长（圆角总弧长 = 2·ell）；kpk：峰值曲率 = λ·ell = √(θλ)；
//   inset：圆角相对折线（两条射线）的最大偏离 mm（切线内切深度）。
// 形状相似律：固定 θ、令 λ' = αλ ⇒ 全部长度按 1/√α 缩放（角度剖面不变），故 T ∝ 1/√λ，
// 调用方只需按 λ_ref 算一次，之后按 sqrt(λ_ref/λ) 缩放。
static bool path_corner_ref(double th_rad, double lam, double *T_out, double *ell_out,
                            double *kpk_out, double *inset_out) {
    const double a = fabs(th_rad);
    if (!(a > 1e-9) || !(lam > 0.0) || a > (PATH_TURN_MAX_DEG * (double)PATH_DEG2RAD) + 1e-3)
        return false;
    const double ell = sqrt(a / lam);
    const double kpk = lam * ell;
    if (!(ell > 1e-6) || !isfinite(ell)) return false;
    const double lb = 2.0 * ell;
    // θ(s)：s<ell: λs²/2；s≥ell: λ(2·ell·s − s²/2 − ell²)
    // 位移 = ∫(cos θ, sin θ) ds，分两段 8 点 Gauss。
    double dx = 0.0, dy = 0.0;
    for (int half = 0; half < 2; ++half) {
        const double lo = (half == 0) ? 0.0 : ell;
        const double hi = (half == 0) ? ell : lb;
        const double mid = 0.5 * (lo + hi), hw = 0.5 * (hi - lo);
        double sx = 0.0, sy = 0.0;
        for (int i = 0; i < 4; ++i) {
            for (int sg = -1; sg <= 1; sg += 2) {
                const double s = mid + hw * (double)sg * PATH_GL_X[i];
                const double th = (s < ell) ? (0.5 * lam * s * s)
                                            : (lam * (2.0 * ell * s - 0.5 * s * s - ell * ell));
                sx += PATH_GL_W[i] * cos(th);
                sy += PATH_GL_W[i] * sin(th);
            }
        }
        dx += sx * hw;
        dy += sy * hw;
    }
    // 由"曲线终点必须落在出向直线上"解切点长：出向单位向量 = (cos a, sin a)。
    // 位移 = T·(u_in + u_out) ⇒ T = Dy/sin a = Dx/(1+cos a)（两式等价，取数值稳定者）。
    const double st = sin(a), ct = cos(a);
    double T;
    if (st > 1e-6) T = dy / st;
    else T = dx / (1.0 + ct);
    if (!(T > 1e-6) || !isfinite(T)) return false;
    // 内切偏离：曲线到两条射线的最大距离（射线1：入向从 A 起；射线2：出向从顶点 C 起；
    // 顶点 C 在局部系 (T,0)）。位置用 128 步中点积分近似（只作诊断，误差 ≤0.2mm）。
    double inset = 0.0, x = 0.0, y = 0.0;
    const int ns = 128;
    const double hs = lb / (double)ns;
    for (int k = 0; k < ns; ++k) {
        const double s_mid = ((double)k + 0.5) * hs;
        const double th = (s_mid < ell) ? (0.5 * lam * s_mid * s_mid)
                                        : (lam * (2.0 * ell * s_mid - 0.5 * s_mid * s_mid - ell * ell));
        x += cos(th) * hs;
        y += sin(th) * hs;
        const double px = x, py = y;
        const double d1 = (px <= T) ? fabs(py) : hypot(px - T, py);
        const double vx = px - T, vy = py;
        const double proj = vx * ct + vy * st;
        const double d2 = (proj < 0.0) ? hypot(vx, vy) : fabs(-vx * st + vy * ct);
        const double dmin = (d1 < d2) ? d1 : d2;
        if (dmin > inset) inset = dmin;
    }
    *T_out = T;
    *ell_out = ell;
    *kpk_out = kpk;
    *inset_out = inset;
    return true;
}

// ── 速度剖面：量化网格上的前向/后向可达性传播 + 精确时间积分 ─────────────
// vs[j] 存 v·PATH_V_Q 的整数；cap[j] 是节点横向限速上限（来自 |v²κ| ≤ a_lat），vmax_q 是整腿限速。
// 传播用 floor(√(u² + 2Q²·a·ds)) ⇒ 存下来的数满足 (v_{j+1}²−v_j²)/(2ds) ≤ a **严格成立**
// （量化为整数、且只用 floor 降低，不会把约束撑破）。时间：段内 v(t) 线性 ⇒
// ∫v dt = (v_j+v_{j+1})/2·dt = ds 严格守恒，末点因此精确。返回整腿时长（<0 = 失败）。
static float path_fill_profile(uint16_t *vs, float *ts, uint8_t ns, float ds,
                               uint16_t vmax_q, const uint16_t *cap) {
    const float q2 = PATH_V_Q * PATH_V_Q;
    const float acc2 = 2.0f * q2 * (float)PATH_ACC_MM_S2 * ds;   // 前向：u² 增量
    const float dec2 = 2.0f * q2 * (float)PATH_DEC_MM_S2 * ds;
    vs[0] = 0;
    vs[ns] = 0;
    for (uint8_t j = 1; j < ns; ++j)
        vs[j] = (cap[j] < vmax_q) ? cap[j] : vmax_q;

    for (int pass = 0; pass < 6; ++pass) {
        bool changed = false;
        for (uint8_t j = 1; j <= ns; ++j) {                 // 前向：加速能力
            const float r2 = (float)vs[j - 1] * (float)vs[j - 1] + acc2;
            const uint16_t q = path_isqrt_floor(r2);
            if (vs[j] > q) { vs[j] = q; changed = true; }
        }
        vs[0] = 0;
        for (int j = (int)ns - 1; j >= 0; --j) {            // 后向：减速能力
            const float r2 = (float)vs[j + 1] * (float)vs[j + 1] + dec2;
            const uint16_t q = path_isqrt_floor(r2);
            if (vs[j] > q) { vs[j] = q; changed = true; }
        }
        vs[ns] = 0;
        if (!changed) break;
    }

    float t = 0.0f;
    ts[0] = 0.0f;
    for (uint8_t j = 0; j < ns; ++j) {
        const uint32_t sum = (uint32_t)vs[j] + (uint32_t)vs[j + 1];
        if (sum == 0u) return -1.0f;
        t += (2.0f * ds * PATH_V_Q) / (float)sum;            // dt = 2ds/(v_j+v_j+1)
        ts[j + 1] = t;
    }
    return t;
}

// 弧长 s → 时间 t（速度剖面段内可解析反解；用 2rem/(vj+√(vj²+2a·rem)) 避免相消）
static float path_time_of_s(const chassis_path_t *plan, float s) {
    if (!(s > 0.0f)) return 0.0f;
    // 用当前速度剖面的末节点时间（编译期会多次重建剖面；不能用尚未更新的 total_s）
    if (s >= plan->len_mm) return plan->t_samp[plan->n_samp];
    const uint8_t ns = plan->n_samp;
    const float ds = plan->len_mm / (float)ns;
    int j = (int)(s / ds);
    if (j < 0) j = 0;
    if (j >= (int)ns) j = (int)ns - 1;
    const float sj = (float)j * ds;
    const float vj = (float)plan->v_samp[j] * (1.0f / PATH_V_Q);
    const float vj1 = (float)plan->v_samp[j + 1] * (1.0f / PATH_V_Q);
    const float dur = plan->t_samp[j + 1] - plan->t_samp[j];
    const float a = (dur > 1e-9f) ? ((vj1 - vj) / dur) : 0.0f;
    const float rem = s - sj;
    float tau;
    const float disc = vj * vj + 2.0f * a * rem;
    const float root = sqrtf((disc > 0.0f) ? disc : 0.0f);
    if (root + vj > 1e-6f) tau = (2.0f * rem) / (root + vj);
    else tau = (dur > 0.0f) ? dur : 0.0f;
    if (tau < 0.0f) tau = 0.0f;
    if (tau > dur) tau = dur;
    return plan->t_samp[j] + tau;
}

// 时间 t → (速度, 弧长)：段内 v(t) 线性、s(t) 二次 ⇒ 与 path_fill_profile 的构造严格一致。
static void path_sv_of_t(const chassis_path_t *plan, float t, float *v_out, float *s_out) {
    const uint8_t ns = plan->n_samp;
    const float ds = plan->len_mm / (float)ns;
    // 二分定位（t_samp 单调不减；ns ≤ 144）
    int lo = 0, hi = (int)ns - 1;
    while (lo < hi) {
        const int mid = (lo + hi + 1) >> 1;
        if (plan->t_samp[mid] <= t) lo = mid; else hi = mid - 1;
    }
    const int j = lo;
    const float vj = (float)plan->v_samp[j] * (1.0f / PATH_V_Q);
    const float vj1 = (float)plan->v_samp[j + 1] * (1.0f / PATH_V_Q);
    const float dur = plan->t_samp[j + 1] - plan->t_samp[j];
    const float a = (dur > 1e-9f) ? ((vj1 - vj) / dur) : 0.0f;
    float tau = t - plan->t_samp[j];
    if (tau < 0.0f) tau = 0.0f;
    if (tau > dur) tau = dur;
    float v = vj + a * tau;
    if (v < 0.0f) v = 0.0f;
    float s = (float)j * ds + vj * tau + 0.5f * a * tau * tau;
    if (s < 0.0f) s = 0.0f;
    if (s > plan->len_mm) s = plan->len_mm;
    *v_out = v;
    *s_out = s;
}

// 弧长 s → (切向角 deg, 曲率 1/mm)：逐段累加（段数 ≤42）。
static void path_geom_at(const chassis_path_t *plan, float s, float *tan_deg, float *kappa) {
    const float len = plan->len_mm;
    if (!(s > 0.0f)) s = 0.0f;
    if (s > len) s = len;
    float s0 = 0.0f;
    float th = plan->tan_start_deg;
    const uint8_t np = plan->n_piece;
    for (uint8_t i = 0; i < np; ++i) {
        const chassis_path_piece_t *pc = &plan->piece[i];
        const float plen = pc->len_mm;
        if (s <= s0 + plen || i + 1u == np) {
            float d = s - s0;
            if (d < 0.0f) d = 0.0f;
            if (d > plen) d = plen;
            const float k0 = pc->k0_1_mm;
            const float k1 = pc->k1_1_mm;
            const float sig = (plen > 1e-6f) ? ((k1 - k0) / plen) : 0.0f;
            const float dth = k0 * d + 0.5f * sig * d * d;
            th += dth * PATH_RAD2DEG;
            *tan_deg = th;
            *kappa = k0 + sig * d;
            return;
        }
        th += (0.5f * (pc->k0_1_mm + pc->k1_1_mm) * plen) * PATH_RAD2DEG;
        s0 += plen;
    }
    *tan_deg = th;
    *kappa = 0.0f;
}

// ══ 编译主体 ═══════════════════════════════════════════════════════════════
// ── 纯转向腿（原地转，B 阶段 Lead 2026-10-28）：位移恒 0 + 时间域梯形航向剖面 ──────
// 出现在"点位序列与起点重合"（折线长 ≈ 0）且到站航向差 ≥ PATH_TURN_MIN_DEG 的腿上：
//   · 位移恒 0（len_mm = 0、v_samp 全 0）⇒ Chassis_Path_At 只给 v = 0 + 航向/ω；
//   · 航向 = 梯形 ω 在 [0, total_s] 内转完（∫ω dt = Δψ 严格），total_s 由 ω 目标
//     PATH_ROT_W_TURN_TARGET_DPS 反解（ω̇ ≤ PATH_W_DOT_TARGET 仍生效）⇒ 轮加速度需求 |ω̇|·216mm；
//   · 为什么必须显式支持：常规腿是"弧长窗口 + TAtS(s)"，len = 0 时弧长永不前进 ⇒ 航向永远不动。
// 位置由执行端"纯转向分支"（时间域航向 + 零平移）负责；本函数只给计划。
static bool path_build_turn(chassis_path_t *plan, float sh, float end_h) {
    const float dh = path_dh_rot(end_h, sh);          // ±180 方向确定性同全腿口径
    const double dh_abs = fabs((double)dh);
    if (!(dh_abs >= (double)PATH_TURN_MIN_DEG)) return false;
    const double w_dot = (double)PATH_W_DOT_TARGET;
    const double dur = path_rot_duration_cap(dh_abs, w_dot, (double)PATH_ROT_W_TURN_TARGET_DPS);
    if (!(dur > 0.0)) return false;
    const double disc = dur * dur - 4.0 * dh_abs / w_dot;
    const double wpk = (disc > 0.0) ? (0.5 * w_dot * (dur - sqrt(disc))) : (dh_abs / dur);
    const double wramp = wpk / w_dot;
    if (!(wpk > 0.0) || !(wramp > 0.0) || !isfinite(wpk) || !isfinite(wramp)) return false;
    memset(plan, 0, sizeof(*plan));
    plan->built = true;
    plan->n_wp = 2;
    plan->n_piece = 1;
    plan->piece[0].len_mm = 0.0f;
    plan->piece[0].k0_1_mm = 0.0f;
    plan->piece[0].k1_1_mm = 0.0f;
    plan->n_samp = 1;
    plan->t_samp[0] = 0.0f;
    plan->t_samp[1] = (float)dur;
    plan->v_samp[0] = 0u;
    plan->v_samp[1] = 0u;
    plan->total_s = (float)dur;
    plan->len_mm = 0.0f;
    plan->v_scale = 1.0f;
    plan->v_max_mm_s = 0.0f;
    plan->h_start_deg = (float)Chassis_Path_Wrap180(sh);
    plan->h_end_deg = (float)Chassis_Path_Wrap180((float)((double)sh + (double)dh));
    plan->tan_start_deg = (float)sh;      // 位移 0 ⇒ 切向无意义；保持起点航向（执行端零平移）
    plan->rot_t0_s = 0.0f;
    plan->rot_t1_s = (float)dur;
    plan->rot_w_pk_dps = (float)((dh < 0.0f) ? -wpk : wpk);
    plan->rot_w_ramp_s = (float)wramp;
    plan->rot_dh_deg = dh;
    plan->rot_w_dot_dps2 = (float)w_dot;
    plan->wheel_acc_demand_mm_s2 =
        (float)(w_dot * (double)PATH_DEG2RAD * (double)PATH_WHEEL_LEVER_MM);
    plan->wheel_acc_ratio = plan->wheel_acc_demand_mm_s2 / PATH_WHEEL_ACC_MM_S2;
    plan->has_rot = 1u;
    plan->kappa_slope_max_1_mm2 = 0.0f;
    plan->kappa_peak_1_mm = 0.0f;
    plan->max_inset_mm = 0.0f;
    return true;
}

static bool Chassis_Path_BuildTo_(chassis_path_t *plan, const chassis_wp_t *wps, uint8_t n,
                                  float speed_cap_mm_s, float sx_mm, float sy_mm, float sh_deg,
                                  float end_h_deg, float straight_tail_mm,
                                  float w0_frac, float w1_frac) {
    if (!plan) return false;
    memset(plan, 0, sizeof(*plan));
    if (!wps || n == 0 || n > CHASSIS_PATH_MAX_WP) return false;
    if (!isfinite(sx_mm) || !isfinite(sy_mm) || !isfinite(sh_deg)) return false;
    for (uint8_t i = 0; i < n; ++i)
        if (!isfinite(wps[i].x_mm) || !isfinite(wps[i].y_mm)) return false;

    // ── 0) 纯转向腿（原地转）：点位相对起点位移 < CHASSIS_PATH_INPLACE_LEN_MM ──
    // 这是"站端原地转"的编译入口（B 阶段）：位移恒 0、航向在时间域按梯形 ω 转完。
    // 与常规腿互斥（常规腿要求每段长 > 0 且折线长 ≥ PATH_MIN_LEN_MM），故放在几何检查之前。
    {
        float max_disp = 0.0f;
        for (uint8_t i = 0; i < n; ++i) {
            const float dd = sqrtf((wps[i].x_mm - sx_mm) * (wps[i].x_mm - sx_mm) +
                                   (wps[i].y_mm - sy_mm) * (wps[i].y_mm - sy_mm));
            if (dd > max_disp) max_disp = dd;
        }
        if (max_disp < CHASSIS_PATH_INPLACE_LEN_MM) {
            if (!isfinite(end_h_deg)) return false;   // 无到站航向 ⇒ 退化输入（不当原地转）
            return path_build_turn(plan, sh_deg, end_h_deg);
        }
    }

    // ── 1) 折线：节点/段长/段方向/内点转角 ─────────────────────────────────
    float node_x[CHASSIS_PATH_MAX_NODE], node_y[CHASSIS_PATH_MAX_NODE];
    float seg_len[CHASSIS_PATH_MAX_SEG], seg_dir[CHASSIS_PATH_MAX_SEG];
    node_x[0] = sx_mm; node_y[0] = sy_mm;
    for (uint8_t i = 0; i < n; ++i) {
        node_x[i + 1] = wps[i].x_mm;
        node_y[i + 1] = wps[i].y_mm;
    }
    float poly_len = 0.0f;
    for (uint8_t i = 0; i < n; ++i) {
        const float dx = node_x[i + 1] - node_x[i];
        const float dy = node_y[i + 1] - node_y[i];
        const float len = sqrtf(dx * dx + dy * dy);
        if (!(len > PATH_EPS_LEN_MM)) return false;      // 重合点/零长段：退化输入
        seg_len[i] = len;
        seg_dir[i] = atan2f(dy, dx) * PATH_RAD2DEG;
        poly_len += len;
    }
    if (!(poly_len > PATH_MIN_LEN_MM) || !isfinite(poly_len)) return false;

    // 内点转角（有符号、wrap180 后的最短方向）。折返尖点(|θ|→180°)切点长→∞：直接判不可执行。
    float turn_deg[CHASSIS_PATH_MAX_WP];
    for (uint8_t k = 1; k < n; ++k) {
        turn_deg[k] = Chassis_Path_Wrap180(seg_dir[k] - seg_dir[k - 1]);
        if (fabsf(turn_deg[k]) > PATH_TURN_MAX_DEG) return false;
    }

    // tail 段必须是末尾直线：先按折线总长钳位（超过折线长度 = 参数矛盾，如实拒绝）
    float tail_req = straight_tail_mm;
    if (!isfinite(tail_req) || tail_req < 0.0f) tail_req = 0.0f;
    if (tail_req > poly_len) return false;
    if (tail_req > poly_len - 0.1f) tail_req = (poly_len > 0.2f) ? (poly_len - 0.1f) : 0.0f;

    // ── 2) 每个内点：目标 λ_ref 下的参考形状（T_ref/ell_ref/κ_pk_ref/inset_ref）──
    bool  rnd[CHASSIS_PATH_MAX_WP];
    float Tref[CHASSIS_PATH_MAX_WP], ellref[CHASSIS_PATH_MAX_WP];
    float kpkref[CHASSIS_PATH_MAX_WP], insetref[CHASSIS_PATH_MAX_WP];
    float lam[CHASSIS_PATH_MAX_WP];
    memset(rnd, 0, sizeof(rnd));
    for (uint8_t k = 1; k < n; ++k) {
        if (fabsf(turn_deg[k]) < PATH_EPS_TURN_DEG) continue;    // 共线：精确直线，不圆角
        double T = 0.0, ell = 0.0, kpk = 0.0, inset = 0.0;
        if (!path_corner_ref((double)turn_deg[k] * (double)PATH_DEG2RAD,
                             (double)PATH_KAPPA_DOT_TARGET, &T, &ell, &kpk, &inset))
            return false;
        rnd[k] = true;
        Tref[k] = (float)T;
        ellref[k] = (float)ell;
        kpkref[k] = (float)kpk;
        insetref[k] = (float)inset;
        lam[k] = PATH_KAPPA_DOT_TARGET;
    }
    // 由 λ 缩放：T(λ)=T_ref·√(λ_ref/λ)，ell 同比例，κ_pk(λ)=κ_pk_ref·√(λ/λ_ref)
    #define PATH_T_OF(k) (Tref[k] * sqrtf(PATH_KAPPA_DOT_TARGET / lam[k]))
    #define PATH_ELL_OF(k) (ellref[k] * sqrtf(PATH_KAPPA_DOT_TARGET / lam[k]))
    #define PATH_KPK_OF(k) (kpkref[k] * sqrtf(lam[k] / PATH_KAPPA_DOT_TARGET))

    // ── 3) 按相邻直线段可用长自适应加大 λ（缩短圆角），把圆角塞进折线 ─────────
    // gap = 相邻两个圆角（或起点/终点）之间折线长度；占用 = T_prev + T_cur ≤ gap。
    // 末端 gap 还要给 tail 直线留出 tail_req。
    for (int pass = 0; pass < 12; ++pass) {
        bool changed = false;
        int prev = 0;
        float gap = seg_len[0];
        for (uint8_t k = 1; k < n; ++k) {
            if (!rnd[k]) { gap += seg_len[k]; continue; }
            const float tp = rnd[prev] ? PATH_T_OF(prev) : 0.0f;
            const float tk = PATH_T_OF(k);
            const float occ = tp + tk;
            const float avail = gap - 0.02f * gap;       // 留 2% 直线余量（避免两圆角相切退化）
            if (occ > avail && avail > 1e-3f) {
                const float f = occ / avail;             // T ∝ λ^(−1/2) ⇒ λ' = λ·f²
                if (rnd[prev]) lam[prev] *= f * f;
                lam[k] *= f * f;
                changed = true;
            }
            prev = (int)k;
            gap = seg_len[k];
        }
        // 末端：占用 T_last ≤ gap − tail_req
        if (rnd[prev]) {
            const float tl = PATH_T_OF(prev);
            const float avail = gap - tail_req;
            if (tl > avail && avail > 1e-3f) {
                const float f = tl / avail;
                lam[prev] *= f * f;
                changed = true;
            } else if (avail <= 1e-3f) {
                return false;                        // tail 比剩余直线还长：不可执行
            }
        }
        if (!changed) break;
    }
    float lam_max = 0.0f, kpk_max = 0.0f, inset_max = 0.0f;
    for (uint8_t k = 1; k < n; ++k) {
        if (!rnd[k]) continue;
        if (lam[k] > lam_max) lam_max = lam[k];
        const float kp = fabsf(PATH_KPK_OF(k));
        if (kp > kpk_max) kpk_max = kp;
        const float ins = insetref[k] * sqrtf(PATH_KAPPA_DOT_TARGET / lam[k]);
        if (ins > inset_max) inset_max = ins;
    }
    if (lam_max > PATH_KAPPA_DOT_HARD) return false;   // 极端紧凑几何：圆角退化不可执行
    plan->kappa_slope_max_1_mm2 = lam_max;
    plan->kappa_peak_1_mm = kpk_max;
    plan->max_inset_mm = inset_max;

    // ── 4) 发射 piece 表：直线段 + 每圆角两段回旋线（升 κ / 降 κ）─────────────
    uint8_t npi = 0;
    float s_acc = 0.0f;
    plan->tan_start_deg = seg_dir[0];
    int prev = 0;
    float gap = seg_len[0];
    for (uint8_t k = 1; k < n; ++k) {
        if (!rnd[k]) { gap += seg_len[k]; continue; }
        const float tp = rnd[prev] ? PATH_T_OF(prev) : 0.0f;
        const float tk = PATH_T_OF(k);
        float line_len = gap - tp - tk;
        if (line_len < 0.0f) line_len = 0.0f;
        if (line_len > 1e-4f) {
            if (npi >= CHASSIS_PATH_MAX_PIECE) return false;
            chassis_path_piece_t *pc = &plan->piece[npi++];
            pc->len_mm = line_len;
            pc->k0_1_mm = 0.0f;
            pc->k1_1_mm = 0.0f;
            s_acc += line_len;
        }
        const float ell = PATH_ELL_OF(k);
        const float kpk = (turn_deg[k] > 0.0f) ? PATH_KPK_OF(k) : -PATH_KPK_OF(k);
        if (!(ell > 0.0f) || !isfinite(ell) || !isfinite(kpk)) return false;
        if (npi + 2u > CHASSIS_PATH_MAX_PIECE) return false;
        chassis_path_piece_t *p1 = &plan->piece[npi++];
        p1->len_mm = ell; p1->k0_1_mm = 0.0f; p1->k1_1_mm = kpk;
        chassis_path_piece_t *p2 = &plan->piece[npi++];
        p2->len_mm = ell; p2->k0_1_mm = kpk; p2->k1_1_mm = 0.0f;
        s_acc += 2.0f * ell;
        prev = (int)k;
        gap = seg_len[k];
    }
    {
        const float tp = rnd[prev] ? PATH_T_OF(prev) : 0.0f;
        float line_len = gap - tp;
        if (line_len < 0.0f) line_len = 0.0f;
        if (line_len > 1e-4f) {
            if (npi >= CHASSIS_PATH_MAX_PIECE) return false;
            chassis_path_piece_t *pc = &plan->piece[npi++];
            pc->len_mm = line_len;
            pc->k0_1_mm = 0.0f;
            pc->k1_1_mm = 0.0f;
            s_acc += line_len;
        }
    }
    if (npi == 0 || !(s_acc > PATH_MIN_LEN_MM) || !isfinite(s_acc)) return false;
    plan->n_piece = npi;
    plan->len_mm = s_acc;
    const float L = s_acc;
    if (tail_req > L - 0.1f) return false;

    // ── 5) 速度剖面：弧长网格 + 横向限速（邻域最大 |κ|，抗采样间峰值）────────
    float vmax_req = speed_cap_mm_s;
    if (!isfinite(vmax_req) || vmax_req <= 0.0f) vmax_req = (float)PATH_SPEED_DEFAULT_MM_S;
    if (vmax_req < PATH_MIN_V_MM_S) vmax_req = PATH_MIN_V_MM_S;
    if (vmax_req > 4090.0f) vmax_req = 4090.0f;     // v_samp 是 uint16·(1/16mm/s)，防溢出
    uint16_t vmax_q = (uint16_t)floorf(vmax_req * PATH_V_Q);
    if (vmax_q < (uint16_t)(2.0f * PATH_V_Q)) vmax_q = (uint16_t)(2.0f * PATH_V_Q);

    int ns_i = (int)ceilf(L / PATH_SAMP_MM);
    if (ns_i < 16) ns_i = 16;
    if (ns_i > CHASSIS_PATH_MAX_SAMP) ns_i = CHASSIS_PATH_MAX_SAMP;
    const uint8_t ns = (uint8_t)ns_i;
    const float ds = L / (float)ns;
    plan->n_samp = ns;

    uint16_t cap[CHASSIS_PATH_MAX_SAMP + 1];
    for (uint8_t j = 0; j <= ns; ++j) cap[j] = 65535u;
    {
        const float a_lat = PATH_LAT_ACC_SAFE * (float)PATH_LAT_ACC_MM_S2;
        const float q2 = PATH_V_Q * PATH_V_Q;
        // κ 在采样点之间是线性变化的（|dκ/ds| ≤ lam_max）：区间内 κ 的上界 =
        // 两端采样最大值 + lam_max·(采样间隔/2)；这里采样间隔 = ds/2，所以每个节点
        // 用 ±2 个采样点的最大值再补 lam_max·ds/4，得到"邻域内 κ 的严格上界"。
        const float kappa_slack = 0.25f * plan->kappa_slope_max_1_mm2 * ds;
        float kappa_peak = 0.0f;
        for (int m = 0; m <= 2 * (int)ns; ++m) {
            float s = 0.5f * ds * (float)m;
            if (s > L) s = L;
            float tan_tmp = 0.0f, kap = 0.0f;
            path_geom_at(plan, s, &tan_tmp, &kap);
            const float ak = fabsf(kap);
            if (ak > kappa_peak) kappa_peak = ak;
            const float a_ub = ak + kappa_slack;     // 邻域 κ 严格上界
            uint16_t vc = 65535u;
            if (a_ub > 1.0e-6f) {
                float v = sqrtf(q2 * a_lat / a_ub);  // u = Q·v
                if (!(v > PATH_V_Q)) v = PATH_V_Q;
                vc = (v > 65534.0f) ? 65534u : (uint16_t)floorf(v);
            }
            int j0 = (m - 1) / 2;                 // ceil((m-2)/2)
            if (j0 < 0) j0 = 0;
            int j1 = (m + 2) / 2;
            if (j1 > (int)ns) j1 = (int)ns;
            for (int j = j0; j <= j1; ++j)
                if (vc < cap[j]) cap[j] = vc;
        }
        if (kappa_peak > plan->kappa_peak_1_mm) plan->kappa_peak_1_mm = kappa_peak;
    }

    float total = path_fill_profile(plan->v_samp, plan->t_samp, ns, ds, vmax_q, cap);
    if (!(total > 0.0f) || !isfinite(total)) return false;

    // ── 6) 航向：与位置解耦的梯形 ω，窗口 = 路线层给的弧长比例 ───────────────
    float h_end = isfinite(end_h_deg) ? end_h_deg : seg_dir[n - 1];
    plan->h_start_deg = sh_deg;
    plan->h_end_deg = h_end;
    const float dh = path_dh_rot(h_end, sh_deg);
    plan->rot_dh_deg = dh;
    const double dh_abs = fabs((double)dh);
    plan->has_rot = 0u;
    plan->rot_w_dot_dps2 = 0.0f;
    plan->wheel_acc_demand_mm_s2 = 0.0f;
    plan->wheel_acc_ratio = 0.0f;
    if (dh_abs >= (double)PATH_TURN_MIN_DEG) {
        float w0 = isfinite(w0_frac) ? w0_frac : 0.0f;
        float w1 = isfinite(w1_frac) ? w1_frac : 1.0f;
        w0 = path_clampf(w0, 0.0f, 1.0f);
        w1 = path_clampf(w1, 0.0f, 1.0f);
        if (w1 < w0) { const float tmp = w0; w0 = w1; w1 = tmp; }
        float s0 = w0 * L;
        float s1 = w1 * L;
        const float s_tail = L - tail_req;
        if (s1 > s_tail) s1 = s_tail;
        if (s0 > s1) s0 = s1;

        // 轮加速度预算（Lead 2026-10-25 裁决；证据见 temp/design/ARRIVAL_ALIGN_PLAN.md）：
        //   旋转斜坡期轮加速度需求 = 窗口内线性加速度 |a_lin| + |ω̇|·216mm ≤ PATH_WHEEL_ACC(1870)。
        //   旧实现直接按 PATH_W_DOT_TARGET=495.5°/s² 叠加平移加速度 800 ⇒ 2668 > 1870（1.43×）：
        //   Mecanum 逆解按最大轮 RPM 限幅 → 单侧截断 → 车体速度方向被扭转，沿程短走 0.28~0.49m。
        // 修法（不动协议/执行端）：
        //   ① 优先把旋转窗口放进**匀速段**（a_lin=0 ⇒ 需求 = ω̇·216 = 1868 ≤ 1870，恒成立）；
        //      窗口本身是 route 在 S 空间选的安全区间，**不扩窗**（扩到非 S 区不安全），只降整腿速度
        //      让 v²/(2a) 落在 s0 之前、v²/(2d) 落在 s1 之后（短腿减速 ⇒ 加减速段变短）。
        //   ② 匀速窗装不下（极短腿/窗口贴边）⇒ 把 ω̇ 下调到"线性加速叠加"预算允许值
        //      (1870−800)/216rad，再按窗口时长重试（更长转动时间，装不下就如实失败）。
        //   ③ v_scale 只是结果，不再作为唯一判据。
        const uint16_t vlo_q = (uint16_t)floorf(PATH_MIN_V_MM_S * PATH_V_Q);
        // 候选预算配置（按"成本从低到高"尝试）：
        //   A. 请求速度下窗口**本来就**落在匀速段（a_lin=0）⇒ 全 ω̇（需求 1868 ≤1870），零代价；
        //   B. 否则保速度、降 ω̇（需求 = PATH_ACC + ω̇·216 ≤1870），平移时长不变；
        //   C. B 装不下窗口时，回退全 ω̇ + 强制窗口落在匀速段（降整腿速度，成本最高）。
        const double budget = (double)PATH_WHEEL_ACC_MM_S2 * 0.995 - (double)PATH_ACC_MM_S2;
        double wd_budget = budget / ((double)PATH_WHEEL_LEVER_MM * (double)PATH_DEG2RAD);
        if (wd_budget > (double)PATH_W_DOT_TARGET) wd_budget = (double)PATH_W_DOT_TARGET;
        const double v_req = (double)vmax_q / PATH_V_Q;
        const bool cruise_now = (s0 >= v_req * v_req / (2.0 * (double)PATH_ACC_MM_S2)) &&
                                ((double)(L - s1) >= v_req * v_req / (2.0 * (double)PATH_DEC_MM_S2));
        struct { double w_dot; double a_lin; bool cruise; } CFG[3];
        int ncfg = 0;
        if (cruise_now) {
            CFG[ncfg].w_dot = (double)PATH_W_DOT_TARGET; CFG[ncfg].a_lin = 0.0;
            CFG[ncfg].cruise = false; ++ncfg;      // A：窗口本就在匀速段
        }
        CFG[ncfg].w_dot = wd_budget; CFG[ncfg].a_lin = (double)PATH_ACC_MM_S2;
        CFG[ncfg].cruise = false; ++ncfg;           // B：降 ω̇
        if (!cruise_now) {
            CFG[ncfg].w_dot = (double)PATH_W_DOT_TARGET; CFG[ncfg].a_lin = 0.0;
            CFG[ncfg].cruise = true; ++ncfg;        // C：全 ω̇ + 强制匀速窗
        }
        double w_dot = (double)PATH_W_DOT_TARGET;
        double a_lin = 0.0;
        bool rot_ok = false;
        float t0 = 0.0f, t1 = 0.0f, dwin = 0.0f;
        for (int mode = 0; mode < ncfg && !rot_ok; ++mode) {
            uint16_t vmax_ok = vmax_q;
            w_dot = CFG[mode].w_dot;
            a_lin = CFG[mode].a_lin;
            if (CFG[mode].cruise) {
                const double v2a = 2.0 * (double)PATH_ACC_MM_S2 * (double)s0;
                const double v2d = 2.0 * (double)PATH_DEC_MM_S2 * (double)(L - s1);
                const double v2 = (v2a < v2d) ? v2a : v2d;
                if (!(v2 > 0.0)) continue;
                const double v_cruise = sqrt(v2);
                uint16_t vq = (uint16_t)floorf(v_cruise * PATH_V_Q);
                if (vq < vmax_ok) vmax_ok = vq;
                if (vmax_ok < vlo_q) continue;      // 匀速窗不可行 ⇒ 该配置不可用
            }
            const double rot_dur = path_rot_duration_wd(dh_abs, w_dot) * 1.002 + 1.0e-5;
            const uint16_t hi = vmax_ok;
            if (!(path_fill_profile(plan->v_samp, plan->t_samp, ns, ds, hi, cap) > 0.0f)) continue;
            // 快路径（绝大多数腿）：请求速度下窗口时长已够 ⇒ 不降速、不二分。
            vmax_q = hi;
            const double dwin_hi = (double)(path_time_of_s(plan, s1) - path_time_of_s(plan, s0));
            if (dwin_hi < (double)rot_dur) {
                const uint16_t lo0 = vlo_q;
                if (!(path_fill_profile(plan->v_samp, plan->t_samp, ns, ds, lo0, cap) > 0.0f))
                    continue;
                const float d_lo = path_time_of_s(plan, s1) - path_time_of_s(plan, s0);
                if (!((double)d_lo >= rot_dur)) continue;   // 最低速也装不下 ⇒ 下一种模式
                uint16_t lo = lo0, hh = hi;
                for (int it = 0; it < 18; ++it) {
                    const uint16_t mid = (uint16_t)(((uint32_t)lo + (uint32_t)hh) / 2u);
                    if (mid <= lo || mid >= hh) break;
                    if (!(path_fill_profile(plan->v_samp, plan->t_samp, ns, ds, mid, cap) > 0.0f))
                        continue;
                    const float dm = path_time_of_s(plan, s1) - path_time_of_s(plan, s0);
                    if ((double)dm >= rot_dur) lo = mid; else hh = mid;
                }
                vmax_q = lo;
            }
            total = path_fill_profile(plan->v_samp, plan->t_samp, ns, ds, vmax_q, cap);
            if (!(total > 0.0f) || !isfinite(total)) continue;
            t0 = path_time_of_s(plan, s0);
            t1 = path_time_of_s(plan, s1);
            dwin = t1 - t0;
            rot_ok = (dwin > 0.0f) && ((double)dwin >= rot_dur);
        }
        if (!rot_ok) return false;
        const double wpk = path_trap_peak_wd(dh_abs, (double)dwin, w_dot);
        const double wramp = wpk / w_dot;
        if (!(wramp > 0.0) || !isfinite(wramp) || !isfinite(wpk)) return false;
        plan->has_rot = 1u;
        plan->rot_t0_s = t0;
        plan->rot_t1_s = t1;
        plan->rot_w_ramp_s = (float)wramp;
        plan->rot_w_pk_dps = (float)((dh < 0.0f) ? -wpk : wpk);
        plan->rot_w_dot_dps2 = (float)w_dot;
        const double demand = a_lin + w_dot * (double)PATH_DEG2RAD * (double)PATH_WHEEL_LEVER_MM;
        plan->wheel_acc_demand_mm_s2 = (float)demand;
        plan->wheel_acc_ratio = (float)(demand / (double)PATH_WHEEL_ACC_MM_S2);
    }
    plan->v_scale = ((float)vmax_q / PATH_V_Q) / vmax_req;
    plan->v_max_mm_s = (float)vmax_q / PATH_V_Q;
    plan->total_s = total;
    plan->n_wp = n;
    plan->built = true;
    return true;
    #undef PATH_T_OF
    #undef PATH_ELL_OF
    #undef PATH_KPK_OF
}

bool Chassis_Path_Build(chassis_path_t *plan, const chassis_wp_t *wps, uint8_t n,
                        float speed_cap_mm_s, float sx_mm, float sy_mm, float sh_deg) {
    return Chassis_Path_BuildTo_(plan, wps, n, speed_cap_mm_s, sx_mm, sy_mm, sh_deg,
                                 NAN, 0.0f, 0.0f, 1.0f);
}

bool Chassis_Path_BuildTo(chassis_path_t *plan, const chassis_wp_t *wps, uint8_t n,
                          float speed_cap_mm_s, float sx_mm, float sy_mm, float sh_deg,
                          float end_h_deg) {
    return Chassis_Path_BuildTo_(plan, wps, n, speed_cap_mm_s, sx_mm, sy_mm, sh_deg,
                                 end_h_deg, 0.0f, 0.0f, 1.0f);
}

bool Chassis_Path_BuildTo2(chassis_path_t *plan, const chassis_wp_t *wps, uint8_t n,
                           float speed_cap_mm_s, float sx_mm, float sy_mm, float sh_deg,
                           float end_h_deg, float straight_tail_mm) {
    return Chassis_Path_BuildTo_(plan, wps, n, speed_cap_mm_s, sx_mm, sy_mm, sh_deg,
                                 end_h_deg, straight_tail_mm, 0.0f, 1.0f);
}

bool Chassis_Path_BuildToW(chassis_path_t *plan, const chassis_wp_t *wps, uint8_t n,
                           float speed_cap_mm_s, float sx_mm, float sy_mm, float sh_deg,
                           float end_h_deg, float straight_tail_mm,
                           float w0_frac, float w1_frac) {
    return Chassis_Path_BuildTo_(plan, wps, n, speed_cap_mm_s, sx_mm, sy_mm, sh_deg,
                                 end_h_deg, straight_tail_mm, w0_frac, w1_frac);
}

// ══ 运行时查询（每 2ms 一拍）═══════════════════════════════════════════════
void Chassis_Path_At(const chassis_path_t *plan, float t_s, chassis_path_out_t *out) {
    if (!out) return;
    out->vx_field_mm_s = 0.0f;
    out->vy_field_mm_s = 0.0f;
    out->heading_deg = 0.0f;
    out->heading_rate_dps = 0.0f;
    out->kappa_1_mm = 0.0f;
    if (!plan || !plan->built || plan->n_piece == 0 || plan->n_samp == 0) return;

    // 计划结束（含退化计划）：速度 0，航向停在腿末航向（执行端腿末保持就靠这一拍）。
    if (!(plan->total_s > 0.0f) || t_s >= plan->total_s) {
        out->heading_deg = Chassis_Path_Wrap180(plan->h_end_deg);
        float tan_tmp = 0.0f, kap = 0.0f;
        path_geom_at(plan, plan->len_mm, &tan_tmp, &kap);
        out->kappa_1_mm = kap;
        return;
    }
    if (t_s < 0.0f) t_s = 0.0f;

    // 平移：速度大小 × 路径切向（与车头航向解耦，麦轮可任意方向平移）。
    float v = 0.0f, s = 0.0f;
    path_sv_of_t(plan, t_s, &v, &s);
    float tan_deg = 0.0f, kappa = 0.0f;
    path_geom_at(plan, s, &tan_deg, &kappa);
    const float tr = tan_deg * PATH_DEG2RAD;
    out->vx_field_mm_s = v * cosf(tr);
    out->vy_field_mm_s = v * sinf(tr);
    out->kappa_1_mm = kappa;

    // 航向：t<rot_t0 恒起点航向；窗内梯形 ω（double 计算）；t≥rot_t1 恒到站航向。
    if (!plan->has_rot) {
        out->heading_deg = Chassis_Path_Wrap180(plan->h_end_deg);
        return;
    }
    const float t0 = plan->rot_t0_s, t1 = plan->rot_t1_s;
    if (t_s < t0) {
        out->heading_deg = Chassis_Path_Wrap180(plan->h_start_deg);
        return;
    }
    if (t_s >= t1) {
        out->heading_deg = Chassis_Path_Wrap180(plan->h_end_deg);
        return;
    }
    const double dur = (double)(t1 - t0);
    const double ramp = (double)plan->rot_w_ramp_s;
    const double wpk = (double)plan->rot_w_pk_dps;
    const double tau = (double)t_s - (double)t0;
    const double dh = path_trap_dh_d(dur, ramp, wpk, tau);
    const double rate = path_trap_rate_d(dur, ramp, wpk, tau);
    out->heading_deg = Chassis_Path_Wrap180((float)((double)plan->h_start_deg + dh));
    out->heading_rate_dps = (float)rate;
}

float Chassis_Path_Duration(const chassis_path_t *plan) {
    return (plan && plan->built) ? plan->total_s : 0.0f;
}

float Chassis_Path_TAtS(const chassis_path_t *plan, float s_mm) {
    if (!plan || !plan->built || plan->n_samp == 0) return 0.0f;
    if (!(s_mm > 0.0f)) return 0.0f;
    if (s_mm >= plan->len_mm) return plan->total_s;
    const uint8_t ns = plan->n_samp;
    const float ds = plan->len_mm / (float)ns;
    int j = (int)(s_mm / ds);
    if (j < 0) j = 0;
    if (j > (int)ns - 1) j = (int)ns - 1;
    const float v0 = (float)plan->v_samp[j] * (1.0f / PATH_V_Q);
    const float v1 = (float)plan->v_samp[j + 1] * (1.0f / PATH_V_Q);
    const float dur = plan->t_samp[j + 1] - plan->t_samp[j];
    const float frac = s_mm - (float)j * ds;
    float tau = dur;
    if (dur > 1e-9f) {
        const float a = (v1 - v0) / dur;
        if (fabsf(a) < 1.0e-6f) {
            tau = (v0 > 1.0e-3f) ? (frac / v0) : dur;
        } else {
            const float disc = v0 * v0 + 2.0f * a * frac;
            if (disc > 0.0f) tau = (-v0 + sqrtf(disc)) / a;
        }
    }
    if (tau < 0.0f) tau = 0.0f;
    if (tau > dur) tau = dur;
    return plan->t_samp[j] + tau;
}

void Chassis_Path_HeadingAtS(const chassis_path_t *plan, float s_mm,
                              float *heading_deg, float *dtheta_ds_deg_per_mm) {
    float h = 0.0f, dthds = 0.0f;
    if (plan && plan->built && plan->n_piece > 0 && plan->n_samp > 0) {
        chassis_path_out_t o;
        Chassis_Path_At(plan, Chassis_Path_TAtS(plan, s_mm), &o);
        h = o.heading_deg;
        // dθ/ds = ω / v（链式法则）。旋转窗落在腿中段、窗内 v 是巡航速度（数百 mm/s），
        // 除法安全；起停段 ω = 0，即使 v→0 商也为 0。下限只防 0/0 的 NaN。
        const float v = hypotf(o.vx_field_mm_s, o.vy_field_mm_s);
        if (v > 1.0f) dthds = o.heading_rate_dps / v;
    }
    if (heading_deg) *heading_deg = h;
    if (dtheta_ds_deg_per_mm) *dtheta_ds_deg_per_mm = dthds;
}

void Chassis_Path_SVAtT(const chassis_path_t *plan, float t_s, float *v_mm_s, float *s_mm) {
    float v = 0.0f, s = 0.0f;
    if (plan && plan->built && plan->n_samp > 0 && plan->total_s > 0.0f) {
        if (t_s < 0.0f) t_s = 0.0f;
        if (t_s >= plan->total_s) {
            s = plan->len_mm;                       // 计划走完：v=0、s=腿长
        } else {
            path_sv_of_t(plan, t_s, &v, &s);
        }
    }
    if (v_mm_s) *v_mm_s = v;
    if (s_mm) *s_mm = s;
}

void Chassis_Path_GeomAtS(const chassis_path_t *plan, float s_mm, float *tan_deg, float *kappa_1_mm) {
    float t = 0.0f, k = 0.0f;
    if (plan && plan->built && plan->n_piece > 0) {
        path_geom_at(plan, s_mm, &t, &k);
    } else if (plan) {
        t = plan->tan_start_deg;
    }
    if (tan_deg) *tan_deg = t;
    if (kappa_1_mm) *kappa_1_mm = k;
}


// ═══════════════════════════════════════════════════════════════════════════
// 最终优化层：Route 折线腿 → 可执行腿（C2/时间参数化/速度·航向窗口/tail/真实扫掠复核）
// 用户定案三层架构 Avoid（节点路）→ Route（折线腿）→ Path（最终优化/裁定）。
// 本层只决定"怎么走"：速度、航向窗口、tail、圆角 λ，并对编译出的真实 C2 曲线做逐拍扫掠；
// 不决定"走哪条路"（Avoid/Route 的职责）。不可行如实返回 false（不重试/不兜底/不放宽）。
// 判据（唯一）：静态块 450×450 按车体 OBB + **边朝向余量**（外廊侧 CHASSIS_PATH_STATIC_CLEAR_MM、
//   十字侧 0）复核。雷达点只由 Avoid 消费（用户架构裁决），本层签名/判据里没有雷达。
//   场地边界线不是实体障碍（旧口径）：只参与"在哪转"的窗口选择，不作最终碰撞判据。
// ═══════════════════════════════════════════════════════════════════════════

static const double PTH_FIELD_MM   = 2400.0;
static const double PTH_CAR_HALF   = 150.0;
static const double PTH_ROT_HALF   = 212.132034355964;   // 45° 包络半宽 150·√2
static const double PTH_EPS_MM     = 0.05;
static const double PTH_SWEEP_FINE_MM = 2.0;             // 粗扫余量低于此值 ⇒ 5ms 精扫
static const double PTH_WIN_INSET_MM  = 8.0;
static const double PTH_TAIL_MAX_MM   = 150.0;
static const double PTH_G1_DKAPPA_MAX = 4.7e-4;          // 5mm 采样 max|Δκ| ≈ 5·λ 的硬门槛
static const double PTH_STATIC_CLEAR  = (double)CHASSIS_PATH_STATIC_CLEAR_MM;
static const double PTH_WIN_S_MIN     = (double)CHASSIS_PATH_WIN_S_MIN_MM;
static const double PTH_DEG2RAD = 0.017453292519943295;
static const double PTH_RAD2DEG = 57.29577951308232;

typedef struct { double x0, y0, x1, y1; } pth_rect_t;

// 四个 450×450 静态硬障碍（与 planner.STATIC_BLOCKS / 命题一致；路径最终复核唯一几何）
static const pth_rect_t PTH_BLOCK[4] = {
    { 550.0,  550.0, 1000.0, 1000.0},
    {1400.0,  550.0, 1850.0, 1000.0},
    { 550.0, 1400.0, 1000.0, 1850.0},
    {1400.0, 1400.0, 1850.0, 1850.0},
};

// ── 静态块四边朝向 → 车体余量（用户 2026-10-27 裁决）────────────────────────
// 25mm **只加在挨外廊的边**：四角块把场地分成"外廊环带"（块与场边之间）与"中央十字通行区"
// （块与块之间的两条 400mm 通道）。外廊是高速直行/换向段，车体贴块走时留 25mm；十字通道只有
// 400mm 宽，300×300 的车在内侧本来就只能"保持航向平移通过"（不能转），再往通道中心方向多留
// 25mm 只会把可用窗口压没，所以**十字侧边余量 = 0**（只要求物理不碰）。
// 表顺序 = {左(x0) 右(x1) 上(y0) 下(y1)}，1 = 外廊侧（+CHASSIS_PATH_STATIC_CLEAR_MM），0 = 十字侧。
static const uint8_t PTH_BLOCK_LANE_EDGE[4][4] = {
    {1, 0, 1, 0},   // B0 西北块：西/北 = 外廊；东/南 = 十字
    {0, 1, 1, 0},   // B1 东北块：东/北 = 外廊；西/南 = 十字
    {1, 0, 0, 1},   // B2 西南块：西/南 = 外廊；东/北 = 十字
    {0, 1, 0, 1},   // B3 东南块：东/南 = 外廊；西/北 = 十字
};

static double pth_snap(double v) { return floor(v * 1.0e6 + 0.5) / 1.0e6; }

static double pth_wrap180(double d) {
    while (d > 180.0) d -= 360.0;
    while (d <= -180.0) d += 360.0;
    return d;
}

// 车体 300×300 在航向 θ 下的**最大轴向外伸**（= 轴对齐包络半宽；cardinal 150、45° 212.13）
static double pth_half_at(double h_deg) {
    const double a = h_deg * PTH_DEG2RAD;
    return pth_snap(PTH_CAR_HALF * (fabs(cos(a)) + fabs(sin(a))));
}

// 场地边界余量（诊断/选窗用；边界线不是实体障碍，不作最终碰撞判据）
static double pth_margin_bh(double x, double y, double hw) {
    double m = x - hw;
    if (PTH_FIELD_MM - x - hw < m) m = PTH_FIELD_MM - x - hw;
    if (y - hw < m) m = y - hw;
    if (PTH_FIELD_MM - y - hw < m) m = PTH_FIELD_MM - y - hw;
    return m;
}

// ── 真实 OBB 判据（规范 §十二"真实逐拍 OBB 扫掠"；不再是旧 AABB 包络）──
// 车体 = 以 (x,y) 为中心、半宽 150、绕场地 z 轴转 h 的**有向矩形**。判距用凸多边形分离下界：
// 在车体两条边法向 + 矩形两条轴（共 4 条候选轴）上取投影间隙的最大值（对凸多边形而言
// 最大值是真实距离的下界，取 4 条边法向在轴对齐矩形下已覆盖全部候选极大方向）。
// ── 中央十字通行区（用户 2026-10-27 裁决）────────────────────────────────
// 四角块之间的两条 400mm 通道 + 交点。300×300 车在 400mm 通道内转不开（45° 包络 424mm），
// 所以十字内**强制禁止任何航向变化**：车只能保持航向、用麦轮直接平移通过；
// 转向只能在离开十字后的外廊/宽区/站点外沿完成。Path 在选航向窗口时按本区域过滤
// （窗口采样一点落在十字内即不可用于转向）；Route 在安排"哪条腿转向"时同样用它排除。
static bool pth_in_cross(double x, double y) {
    const bool v = (x >= 1000.0 && x <= 1400.0) && (y >= 550.0 && y <= 1850.0);
    const bool h = (y >= 1000.0 && y <= 1400.0) && (x >= 550.0 && x <= 1850.0);
    return v || h;
}

// clear[4] = 该矩形 {左 右 上 下} 四条边各自的扩边量（mm）；全 0 = 物理距离。
// **快路径**：同一朝向的 cos/sin 由调用方只算一次，4 个块共享。
// 为什么：ESP32-S3 无硬件双精度，double cos/sin 是规划耗时主因；公式与判据完全不变。
static double pth_obb_rect_gap_cs(double x, double y, double c, double s,
                                  double car0, const pth_rect_t *r, const double clear[4]) {
    const double x0 = r->x0 - clear[0], x1 = r->x1 + clear[1];
    const double y0 = r->y0 - clear[2], y1 = r->y1 + clear[3];
    const double cx = 0.5 * (x0 + x1), cy = 0.5 * (y0 + y1);
    const double hx = 0.5 * (x1 - x0), hy = 0.5 * (y1 - y0);
    const double dx = x - cx, dy = y - cy;
    // 候选轴：矩形两轴 + 车体两轴。车体为正方形 ⇒ 车体轴上的投影恒为 HALF；
    // 矩形轴上的车体投影 = HALF·(|c|+|s|)（= car0，已由调用方算好）。
    const double rp02 = hx * fabs(c) + hy * fabs(s);
    const double rp03 = hx * fabs(s) + hy * fabs(c);
    double best = fabs(dx) - car0 - hx;
    double g = fabs(dy) - car0 - hy;
    if (g > best) best = g;
    g = fabs(dx * c + dy * s) - PTH_CAR_HALF - rp02;
    if (g > best) best = g;
    g = fabs(-dx * s + dy * c) - PTH_CAR_HALF - rp03;
    if (g > best) best = g;
    return best;
}

static double pth_obb_rect_gap(double x, double y, double h_deg, const pth_rect_t *r,
                               const double clear[4]) {
    const double a = h_deg * PTH_DEG2RAD;
    const double c = cos(a), s = sin(a);
    return pth_obb_rect_gap_cs(x, y, c, s, PTH_CAR_HALF * (fabs(c) + fabs(s)), r, clear);
}

// 静态块余量。mode=0：物理距离（各边 0 扩边，诊断用）；
// mode=1：合规口径（外廊侧边 +CHASSIS_PATH_STATIC_CLEAR_MM，十字侧边 0）。取四块最小值。
static double pth_blocks_margin_cs(double x, double y, double c, double s,
                                   double car0, int mode) {
    double m = 1.0e30;
    for (uint8_t k = 0; k < 4; ++k) {
        double clear[4] = {0.0, 0.0, 0.0, 0.0};
        if (mode) {
            for (int e = 0; e < 4; ++e)
                clear[e] = PTH_BLOCK_LANE_EDGE[k][e] ? PTH_STATIC_CLEAR : 0.0;
        }
        const double d = pth_obb_rect_gap_cs(x, y, c, s, car0, &PTH_BLOCK[k], clear);
        if (d < m) m = d;
    }
    return m;
}

static double pth_blocks_margin(double x, double y, double h_deg, int mode) {
    const double a = h_deg * PTH_DEG2RAD;
    const double c = cos(a), s = sin(a);
    return pth_blocks_margin_cs(x, y, c, s, PTH_CAR_HALF * (fabs(c) + fabs(s)), mode);
}

// 最终判据口径余量（静态块边朝向合规），并透传两个诊断量
static double pth_point_dec(double x, double y, double h_deg,
                            double *out_static, double *out_static_clear) {
    const double a = h_deg * PTH_DEG2RAD;
    const double c = cos(a), s = sin(a);
    const double car0 = PTH_CAR_HALF * (fabs(c) + fabs(s));
    const double stat = pth_blocks_margin_cs(x, y, c, s, car0, 0);
    const double blk_dec = pth_blocks_margin_cs(x, y, c, s, car0, 1);
    if (out_static) *out_static = stat;
    if (out_static_clear) *out_static_clear = blk_dec;
    return pth_snap(blk_dec);
}

// 选窗用余量（静态块边朝向合规；"在哪转"的估计）
// 车体是正方形（90° 周期），转角过程中的最不利姿态落在 [0°,90°]：取 5° 步长逐姿态取最小。
// **场地边界不作为转向限制**（用户 2026-10-27 裁决口径）：边界线不是实体障碍（最终扫掠也不判
// 边界），站点/外廊贴边处的原地转向允许 45° 包络越过场地线；否则停靠区（y=150 等）整片
// 无法转向，90° 段只能拆成极短腿把整段压到 <100mm/s（实测链 53s，硬上限 45s 不达标）。
// 转向的实体判据只有：静态块边朝向 25mm（十字侧 0）。
// 19 个朝向的 cos/sin 只建一次表（运行时算，数值与逐次 cos(k·5°) 同源），每朝向共享给 4 块。
static double pth_margin_rot(double x, double y) {
    static double sc[19], ss[19];
    static bool tab_ok = false;
    if (!tab_ok) {
        for (int k = 0; k < 19; ++k) {
            const double a = (double)k * 5.0 * PTH_DEG2RAD;
            sc[k] = cos(a);
            ss[k] = sin(a);
        }
        tab_ok = true;
    }
    // 廉价下界（精确剪枝，不改变结果）：每块真实 OBB 间隙 ≥ max(|dx|-hx, |dy|-hy) - car0。
    // 对某朝向，若 min_块(max(|dx|-hx,|dy|-hy)) - car0 已 > 当前最优，则该朝向不可能更小。
    double bb0[4], bb1[4];
    double M = 1.0e30;
    for (uint8_t k = 0; k < 4; ++k) {
        double clear[4];
        for (int e = 0; e < 4; ++e)
            clear[e] = PTH_BLOCK_LANE_EDGE[k][e] ? PTH_STATIC_CLEAR : 0.0;
        const double x0 = PTH_BLOCK[k].x0 - clear[0], x1 = PTH_BLOCK[k].x1 + clear[1];
        const double y0 = PTH_BLOCK[k].y0 - clear[2], y1 = PTH_BLOCK[k].y1 + clear[3];
        const double dx = x - 0.5 * (x0 + x1), dy = y - 0.5 * (y0 + y1);
        bb0[k] = fabs(dx) - 0.5 * (x1 - x0);
        bb1[k] = fabs(dy) - 0.5 * (y1 - y0);
        const double lb = (bb0[k] > bb1[k]) ? bb0[k] : bb1[k];
        if (lb < M) M = lb;
    }
    double m = 1.0e30;
    for (int k = 0; k < 19; ++k) {
        const double c = sc[k], s = ss[k];
        const double car0 = PTH_CAR_HALF * (fabs(c) + fabs(s));
        if (M - car0 > m) continue;   // 该朝向所有块的真实间隙都 > 当前最优：跳过（结果不变）
        const double blk = pth_blocks_margin_cs(x, y, c, s, car0, 1);
        if (blk < m) m = blk;
    }
    return pth_snap(m);
}

// ── 真实编译路径逐拍扫掠（最终裁定；与执行端同一 Chassis_Path_At 积分）──────────
// 两段式：先自适应粗扫（8~20ms）；最小判据余量 < 2mm 时再固定 5ms 精扫。
// 位置前向欧拉积分（与执行端逐拍积分/真值重放同口径）。
// win0/win1 < 0 ⇒ 不复核航向窗口的十字通行区（无旋转腿）。
// *out_cross_win = 1 表示窗口 [win0,win1]·L 内有采样点落在中央十字通行区
// （用户 2026-10-27 裁决：十字内禁止任何航向变化 ⇒ 该窗口不可转，调用方如实拒绝）。
static double pth_sweep(const chassis_path_t *plan, double sx, double sy,
                        double *ex, double *ey, double *eh,
                        double *out_static, double *out_static_clear,
                        double win0, double win1, bool *out_cross_win) {
    chassis_path_out_t o;
    const double total = (double)Chassis_Path_Duration(plan);
    const double L = (double)plan->len_mm;
    const bool check_win = (win1 > win0) && (L > 1.0);
    const double s_win0 = win0 * L, s_win1 = win1 * L;
    if (out_cross_win) *out_cross_win = false;
    double x = sx, y = sy;
    double m = 1.0e30, m_static = 1.0e30, m_scl = 1.0e30;
    for (int pass = 0; pass < 2; ++pass) {
        const bool fine = (pass == 1);
        if (fine && (m >= (double)PTH_SWEEP_FINE_MM || m < -2.0)) break;
        x = sx;
        y = sy;
        m = 1.0e30;
        m_static = 1.0e30;
        m_scl = 1.0e30;
        double s = 0.0;
        double t = 0.0;
        for (int guard = 0; guard < 40000; ++guard) {
            Chassis_Path_At(plan, (float)t, &o);
            double d, ds, dscl;
            d = pth_point_dec(x, y, (double)o.heading_deg, &ds, &dscl);
            if (d < m) {
                m = d;
                PTH_TRACE_LOG("[PTH] worst @ t=%.2f x=%.0f y=%.0f h=%.1f d=%.2f (static=%.2f scl=%.2f)\n",
                              t, x, y, (double)o.heading_deg, d, ds, dscl);
            }
            if (ds < m_static) m_static = ds;
            if (dscl < m_scl) m_scl = dscl;
            if (check_win && out_cross_win && !*out_cross_win &&
                s >= s_win0 && s <= s_win1 && pth_in_cross(x, y)) {
                *out_cross_win = true;   // 旋转窗口内有十字采样：该窗口不可转
            }
            if (!(t < total)) break;
            double dt;
            if (fine) {
                dt = 0.005;
            } else {
                dt = 0.020;
                const double v = hypot(o.vx_field_mm_s, o.vy_field_mm_s);
                if (v > 1.0) { const double q = 5.0 / v; if (q < dt) dt = q; }
                const double wr = fabs((double)o.heading_rate_dps);
                if (wr > 1.0) { const double q = 1.0 / wr; if (q < dt) dt = q; }
            }
            if (dt < 0.001) dt = 0.001;
            double t2 = t + dt;
            if (t2 > total) t2 = total;
            x += (double)o.vx_field_mm_s * (t2 - t);
            y += (double)o.vy_field_mm_s * (t2 - t);
            s += hypot(o.vx_field_mm_s, o.vy_field_mm_s) * (t2 - t);
            t = t2;
        }
        Chassis_Path_At(plan, (float)total, &o);
        {
            double d, ds, dscl;
            d = pth_point_dec(x, y, (double)o.heading_deg, &ds, &dscl);
            if (d < m) m = d;
            if (ds < m_static) m_static = ds;
            if (dscl < m_scl) m_scl = dscl;
        }
        if (ex) *ex = x;
        if (ey) *ey = y;
        if (eh) *eh = (double)o.heading_deg;
        if (out_static) *out_static = m_static;
        if (out_static_clear) *out_static_clear = m_scl;
    }
    return m;
}

// ── 探针采样：用"不转向"计划取几何/速度剖面（窗口选择用；几何与航向窗口无关）──
#define PTH_MAXSAMP 2400
static float   s_sarc[PTH_MAXSAMP];
static float   s_smar[PTH_MAXSAMP];   // 该点 45° 包络余量（mm）
static uint8_t s_sok[PTH_MAXSAMP];    // 45° 包络余量 ≥0（可在此转向）
static int     s_ns;
static double  s_dts;
static double  s_L;
static chassis_path_t s_cp;           // 编译暂存（BuildToW 目标）
static chassis_path_t s_probe;        // 探针计划副本（窗口端点"位置→弧长比例"映射用）
static int     s_why = 0;             // 失败原因码（调试/映射 reason 用）
static double  s_m = 0.0;

// 探针轨迹上弧长比例 w 处的场地坐标（窗口端点位置；映射到实际编译腿用）
static double s_probe_sx, s_probe_sy;   // 探针腿起点（At 只给速度，位置需积分）
static bool pth_probe_xy(double w, double *x, double *y) {
    if (!s_probe.built) return false;
    float t = Chassis_Path_TAtS(&s_probe, (float)(w * (double)s_probe.len_mm));
    double px = s_probe_sx, py = s_probe_sy;
    double tt = 0.0;
    while (tt < (double)t) {
        const double dt = ((double)t - tt > 0.004) ? 0.004 : ((double)t - tt);
        chassis_path_out_t ot;
        Chassis_Path_At(&s_probe, (float)tt, &ot);
        px += (double)ot.vx_field_mm_s * dt;
        py += (double)ot.vy_field_mm_s * dt;
        tt += dt;
        if (!(dt > 0.0)) break;
    }
    *x = px; *y = py;
    return true;
}

// 实际编译腿上：找离目标位置最近的弧长比例（窗口从"探针比例"映射到"本腿比例"）
static double pth_arc_frac_at(const chassis_path_t *plan, double sx, double sy,
                              double tx, double ty) {
    if (!plan || !plan->built) return 0.0;
    const double total = (double)Chassis_Path_Duration(plan);
    double x = sx, y = sy, s = 0.0;
    double best_d = 1.0e30, best_w = 0.0;
    double t = 0.0;
    const double L = (double)plan->len_mm;
    while (t < total) {
        chassis_path_out_t o;
        Chassis_Path_At(plan, (float)t, &o);
        const double d = hypot(x - tx, y - ty);
        if (d < best_d) { best_d = d; best_w = (L > 1.0) ? (s / L) : 0.0; }
        double dt = 0.004;
        if (!(t + dt < total)) dt = total - t;
        x += (double)o.vx_field_mm_s * dt;
        y += (double)o.vy_field_mm_s * dt;
        s += hypot(o.vx_field_mm_s, o.vy_field_mm_s) * dt;
        if (!(dt > 0.0)) break;
        t += dt;
    }
    return best_w;
}

static bool pth_probe(const chassis_wp_t *wp, uint8_t n, double sx, double sy, double sh,
                      double speed) {
    if (!Chassis_Path_BuildToW(&s_cp, wp, n, (float)speed, (float)sx, (float)sy,
                               (float)sh, (float)sh, 0.0f, 0.0f, 1.0f)) return false;
    s_probe_sx = sx;
    s_probe_sy = sy;
    const double total = (double)Chassis_Path_Duration(&s_cp);
    if (!(total > 0.0)) return false;
    int ns = (int)(total / 0.004) + 2;
    if (ns > PTH_MAXSAMP) ns = PTH_MAXSAMP;
    if (ns < 8) ns = 8;
    const double dt = total / (double)(ns - 1);
    double x = sx, y = sy, s = 0.0;
    for (int i = 0; i < ns; ++i) {
        chassis_path_out_t o;
        Chassis_Path_At(&s_cp, (float)((double)i * dt), &o);
        s_sarc[i] = (float)s;
        {
            const double sm = pth_margin_rot(x, y);
            s_smar[i] = (float)sm;
            // 十字通行区内禁止安排转向窗口：即使 45° 余量够也不许在此转（用户裁决）。
            s_sok[i] = (uint8_t)((sm >= -PTH_EPS_MM) && !pth_in_cross(x, y));
        }
        if (i + 1 < ns) {
            chassis_path_out_t om;
            Chassis_Path_At(&s_cp, (float)(((double)i + 0.5) * dt), &om);
            s += hypot(om.vx_field_mm_s, om.vy_field_mm_s) * dt;
            x += (double)om.vx_field_mm_s * dt;
            y += (double)om.vy_field_mm_s * dt;
        }
    }
    s_ns = ns; s_dts = dt; s_L = s;
    return s_L > 20.0;
}

// 窗口 [wa,wb]（弧长比例）内的最小 45° 包络余量（G8 诊断）
static double pth_win_smin(double wa, double wb) {
    if (!(s_L > 1.0) || s_ns < 2) return 0.0;
    const double s0 = wa * s_L, s1 = wb * s_L;
    int i0 = 0, i1 = s_ns - 1;
    while (i0 + 1 < s_ns && (double)s_sarc[i0 + 1] < s0) ++i0;
    while (i1 > 0 && (double)s_sarc[i1 - 1] > s1) --i1;
    double smin = 1.0e30;
    for (int i = i0; i <= i1; i += 3) {
        if ((double)s_sarc[i] < s0 - 1e-3 || (double)s_sarc[i] > s1 + 1e-3) continue;
        if (s_smar[i] < smin) smin = (double)s_smar[i];
    }
    return (smin > 1.0e29) ? 0.0 : smin;
}

// 窗口内 45° 包络最小余量（G8 诊断；CompileLegToW 用）。
// 与 pth_probe/pth_win_smin **同一 4ms 网格、同一中点速度 Euler 积分、同一余量函数**：
// 只对窗口内且与 pth_win_smin 相同索引（i0+3k）的采样点计算 pth_margin_rot，
// 因此诊断值与整腿采样版逐位一致，但余量计算量降到窗口内 1/3。
static bool pth_probe_win_min(const chassis_wp_t *wp, uint8_t n, double sx, double sy, double sh,
                              double speed, double w0, double w1, double *out_min) {
    if (!Chassis_Path_BuildToW(&s_cp, wp, n, (float)speed, (float)sx, (float)sy,
                               (float)sh, (float)sh, 0.0f, 0.0f, 1.0f)) return false;
    s_probe_sx = sx;
    s_probe_sy = sy;
    const double total = (double)Chassis_Path_Duration(&s_cp);
    if (!(total > 0.0)) return false;
    int ns = (int)(total / 0.004) + 2;
    if (ns > PTH_MAXSAMP) ns = PTH_MAXSAMP;
    if (ns < 8) ns = 8;
    const double dt = total / (double)(ns - 1);
    // pass①：弧长（与 pth_probe 相同的网格/中点速度积分）——只用于定位窗口索引
    double s = 0.0;
    for (int i = 0; i < ns; ++i) {
        s_sarc[i] = (float)s;
        if (i + 1 < ns) {
            chassis_path_out_t om;
            Chassis_Path_At(&s_cp, (float)(((double)i + 0.5) * dt), &om);
            s += hypot(om.vx_field_mm_s, om.vy_field_mm_s) * dt;
        }
    }
    s_ns = ns;
    s_dts = dt;
    s_L = s;
    if (!(s_L > 20.0)) return false;
    const double s0 = w0 * s_L, s1 = w1 * s_L;
    int i0 = 0, i1 = ns - 1;
    while (i0 + 1 < ns && (double)s_sarc[i0 + 1] < s0) ++i0;
    while (i1 > 0 && (double)s_sarc[i1 - 1] > s1) --i1;
    // pass②：同一 Euler 积分位置；只对窗口内 i0+3k 采样点算余量
    double x = sx, y = sy, smin = 1.0e30;
    for (int i = 0; i < ns; ++i) {
        if (i >= i0 && i <= i1 && ((i - i0) % 3) == 0 &&
            (double)s_sarc[i] >= s0 - 1e-3 && (double)s_sarc[i] <= s1 + 1e-3) {
            const double sm = pth_margin_rot(x, y);
            if (sm < smin) smin = sm;
        }
        if (i + 1 < ns) {
            chassis_path_out_t om;
            Chassis_Path_At(&s_cp, (float)(((double)i + 0.5) * dt), &om);
            x += (double)om.vx_field_mm_s * dt;
            y += (double)om.vy_field_mm_s * dt;
        }
    }
    *out_min = (smin > 1.0e29) ? 0.0 : smin;
    return true;
}

// 在探针轨迹上找"45° 包络安全的最长连续区间"，最多返回 4 个窗口（弧长比例）
static int pth_find_windows(double *w0_arc, double *w1_arc) {
    struct win_t { int i, j; double dur; int cls; };
    static win_t cand[8];
    int nc = 0;
    for (int i = 0; i < s_ns;) {
        if (!s_sok[i]) { ++i; continue; }
        int j = i;
        while (j + 1 < s_ns && s_sok[j + 1]) ++j;
        // ① 高余量子区间（45° 余量 ≥ CHASSIS_PATH_WIN_S_MIN_MM）
        int h = i;
        while (h <= j) {
            while (h <= j && s_smar[h] < (float)PTH_WIN_S_MIN) ++h;
            if (h > j) break;
            int e = h;
            while (e + 1 <= j && s_smar[e + 1] >= (float)PTH_WIN_S_MIN) ++e;
            if (nc < 8) { cand[nc].i = h; cand[nc].j = e;
                          cand[nc].dur = (double)(e - h) * s_dts; cand[nc].cls = 0; ++nc; }
            h = e + 1;
        }
        // ② 兜底：整段 45° 安全区间（可能 <2mm 的窄窗；贴边段装不下 45° 包络时用）
        if (nc < 8) { cand[nc].i = i; cand[nc].j = j;
                      cand[nc].dur = (double)(j - i) * s_dts; cand[nc].cls = 1; ++nc; }
        i = j + 1;
    }
    // 排序：先按类（高余量子区间优先），同类按**窗口弧长（mm）从长到短**。
    // 为什么按长度：转向窗口越长 ⇒ Path 需要的整腿降速越少（v_thr ∝ 窗口弧长）。
    // 旧基线 41.3~41.6s 就是靠"宽区窗口足够长"；短窗口会把 180° 腿压到 ~50mm/s。
    for (int a = 0; a < nc; ++a)
        for (int b = a + 1; b < nc; ++b) {
            const double sa = (double)s_sarc[cand[a].j] - (double)s_sarc[cand[a].i];
            const double sb = (double)s_sarc[cand[b].j] - (double)s_sarc[cand[b].i];
            const bool sw = (cand[b].cls < cand[a].cls) ||
                            (cand[b].cls == cand[a].cls && sb > sa);
            if (sw) { const win_t t = cand[a]; cand[a] = cand[b]; cand[b] = t; }
        }
    int nw = 0;
    for (int k = 0; k < nc && nw < 4; ++k) {
        const double s0 = (double)s_sarc[cand[k].i], s1 = (double)s_sarc[cand[k].j];
        const double len = s1 - s0;
        if (!(len > 12.0)) continue;      // 最短窗口 12mm；时长不够由 path 层整腿降速补齐
        double inset = (cand[k].cls == 0) ? (PTH_WIN_INSET_MM * 0.3) : PTH_WIN_INSET_MM;
        if (inset > 0.15 * len) inset = 0.15 * len;
        double a0 = (s0 + inset) / s_L;
        double a1 = (s1 - inset) / s_L;
        if (a0 < 0.0) a0 = 0.0;
        if (a1 > 1.0) a1 = 1.0;
        if (!(a1 - a0 > 0.004)) continue;
        w0_arc[nw] = a0; w1_arc[nw] = a1;
        ++nw;
    }
    return nw;
}

// ── 编译+复核一条候选腿 ───────────────────────────────────────────────────
static bool pth_make_leg(chassis_path_leg_t *out,
                         const chassis_wp_t *wp, uint8_t n,
                         double sx, double sy, double sh,
                         double end_h, double tail_mm, double w0, double w1,
                         double speed) {
    if (n < 2 || n > CHASSIS_PATH_MAX_WP) { s_why = 1; return false; }
    const bool arrival_leg = isfinite(end_h);
    double speed_eff = speed;
    // 纯转向腿（原地转，位移 ≈ 0）：没有平移可降速，速度/窗口时长都无意义 ⇒ 跳过"到站跟踪约束"
    // 的降速（否则会把速度压到下限 10mm/s，日志上看起来像爬行）。安全性仍由下面的 pth_sweep
    // （旋转全过程逐姿态 OBB）与 G1/轮加速度判据裁定。
    bool inplace_turn = true;
    for (uint8_t k = 0; k < n; ++k) {
        if (hypot((double)wp[k].x_mm - sx, (double)wp[k].y_mm - sy) >=
            (double)CHASSIS_PATH_INPLACE_LEN_MM) { inplace_turn = false; break; }
    }

    // 到站腿跟踪约束（Lead 2026-10-26 确定性策略）：窗内 ω 峰值 ≤ PATH_ROT_W_TRACK_MAX_DPS，
    // 否则按比例降低**该腿**速度（窗时长随之变长 ⇒ ω_pk 下降），到不可行再如实拒绝。
    if (arrival_leg && !inplace_turn) {
        const double dh_a = fabs(pth_wrap180(end_h - sh));
        if (dh_a >= (double)PATH_TURN_MIN_DEG) {
            const double w_tr = (double)PATH_ROT_W_TRACK_MAX_DPS;
            const double D_tr = (dh_a / w_tr + w_tr / (double)PATH_W_DOT_TARGET) * 1.02;
            const double wspan = w1 - w0;
            if (wspan > 0.02 && D_tr > 1.0e-6) {
                double L_est = 0.0, px = sx, py = sy;
                for (uint8_t k = 0; k < n; ++k) {
                    L_est += hypot((double)wp[k].x_mm - px, (double)wp[k].y_mm - py);
                    px = wp[k].x_mm; py = wp[k].y_mm;
                }
                const double v_thr = wspan * L_est * 1.15 / D_tr * 0.97;
                if (v_thr < speed_eff) speed_eff = (v_thr > 10.0) ? v_thr : 10.0;
            }
        }
    }
    if (!Chassis_Path_BuildToW(&s_cp, wp, n, (float)speed_eff, (float)sx, (float)sy, (float)sh,
                               (float)end_h, (float)tail_mm, (float)w0, (float)w1)) {
        s_why = 2;
        return false;
    }
    if (arrival_leg && s_cp.has_rot && !inplace_turn) {
        const double w_tr = (double)PATH_ROT_W_TRACK_MAX_DPS;
        const double dh_abs_a = fabs(pth_wrap180(end_h - sh));
        const double D_tr = (dh_abs_a / w_tr + w_tr / (double)PATH_W_DOT_TARGET) * 1.02;
        for (int it = 0; it < 2; ++it) {
            const double wpk = fabs((double)s_cp.rot_w_pk_dps);
            if (wpk <= w_tr + 0.5) break;
            double vnew;
            if (D_tr > 1.0e-6 && s_cp.len_mm > 1.0f) {
                const double wspan = w1 - w0;
                vnew = (wspan > 0.02) ? (wspan * (double)s_cp.len_mm / D_tr * 0.96)
                                      : (speed_eff * (w_tr * 0.96) / wpk);
            } else {
                vnew = speed_eff * (w_tr * 0.96) / wpk;
            }
            if (vnew >= speed_eff) vnew = speed_eff * (w_tr * 0.96) / wpk;
            speed_eff = vnew;
            if (speed_eff < 10.0) { s_why = 9; return false; }
            if (!Chassis_Path_BuildToW(&s_cp, wp, n, (float)speed_eff, (float)sx, (float)sy,
                                       (float)sh, (float)end_h, (float)tail_mm, (float)w0,
                                       (float)w1)) {
                s_why = 2;
                return false;
            }
        }
        if (fabs((double)s_cp.rot_w_pk_dps) > w_tr + 0.5) { s_why = 9; return false; }
    }
    // 窗口位置映射：探针的弧长比例直接套到本腿会因圆角截短（腿长变化 20~80mm）而偏 30~40mm，
    // 偏差落在块角/窄段上就会把"安全窗口"变成扫掠越界。按**位置**重映射一次：
    //   探针比例 w → 探针轨迹上的位置 → 本腿离该位置最近的弧长比例。
    if (s_probe.built && w1 > w0) {
        double px0 = 0.0, py0 = 0.0, px1 = 0.0, py1 = 0.0;
        if (pth_probe_xy(w0, &px0, &py0) && pth_probe_xy(w1, &px1, &py1)) {
            const double n0 = pth_arc_frac_at(&s_cp, sx, sy, px0, py0);
            const double n1 = pth_arc_frac_at(&s_cp, sx, sy, px1, py1);
            if ((fabs(n0 - w0) > 1.5e-3 || fabs(n1 - w1) > 1.5e-3) && n1 > n0 + 1e-4) {
                w0 = n0;
                w1 = n1;
                if (!Chassis_Path_BuildToW(&s_cp, wp, n, (float)speed_eff, (float)sx, (float)sy,
                                           (float)sh, (float)end_h, (float)tail_mm,
                                           (float)w0, (float)w1)) {
                    s_why = 2;
                    return false;
                }
                PTH_TRACE_LOG("[PTH] remap win -> [%.4f,%.4f]\n", w0, w1);
            }
        }
    }
    const double dur = (double)Chassis_Path_Duration(&s_cp);
    if (!(dur > 0.0)) { s_why = 3; return false; }
    if ((double)s_cp.wheel_acc_ratio > 1.0 + 1.0e-4) { s_why = 8; return false; }
    if ((double)s_cp.kappa_slope_max_1_mm2 * 5.0 > PTH_G1_DKAPPA_MAX) { s_why = 7; return false; }
    double ex = sx, ey = sy, eh = sh, m_phys = 0.0, m_scl = 0.0;
    bool cross_win = false;
    // 航向窗口的十字通行区复核（用户 2026-10-27 裁决）：显式窗口 w0/w1 由调用方给出时，
    // Path 是**最终裁定者**，必须自己复核"窗口内没有任何采样点落在中央十字通行区"。
    // 只对真有旋转的窗口做（无旋转腿的 w0/w1 不产生航向变化）。
    const double win_chk0 = (s_cp.has_rot && w1 > w0) ? w0 : -1.0;
    const double win_chk1 = (s_cp.has_rot && w1 > w0) ? w1 : -1.0;
    const double m = pth_sweep(&s_cp, sx, sy, &ex, &ey, &eh, &m_phys, &m_scl,
                               win_chk0, win_chk1, &cross_win);
    if (cross_win) { s_why = 2; return false; }   // NO_WINDOW：窗口压到十字 ⇒ 不可转
    if (!(m >= -PTH_EPS_MM)) { s_why = 4; s_m = m; return false; }
    if (hypot(ex - (double)wp[n - 1].x_mm, ey - (double)wp[n - 1].y_mm) > 3.0) {
        s_why = 5;
        return false;
    }
    if (isfinite(end_h) && fabs(pth_wrap180(eh - end_h)) > 0.3) { s_why = 6; return false; }

    memset(out, 0, sizeof(*out));
    out->n_wp = n;
    for (uint8_t k = 0; k < n; ++k) out->wp[k] = wp[k];
    out->end_h_deg = (float)end_h;
    out->speed_mm_s = (uint16_t)(speed_eff + 0.5);
    out->w0 = (float)w0;
    out->w1 = (float)w1;
    out->tail_mm = (float)tail_mm;
    out->h_end_deg = (float)Chassis_Path_Wrap180((float)eh);
    out->est_s = (float)dur;
    out->len_mm = s_cp.len_mm;
    out->min_margin_mm = (float)m;
    out->min_static_margin_mm = (float)m_phys;
    out->min_static_clear_mm = (float)m_scl;
    out->wheel_acc_ratio = s_cp.wheel_acc_ratio;
    out->rot_w_pk_dps = s_cp.rot_w_pk_dps;
    return true;
}

// 圆角切点长（G1 门槛内允许的最短）：T(λ) = T_ref·√(λ_target/λ)，G1 允许 λ ≤ G1/5。
float Chassis_Path_CornerTangentG1MaxMm(float dh_deg) {
    const double th = fabs((double)dh_deg) * PTH_DEG2RAD;
    if (!(th > 1.0e-6)) return 0.0f;
    double T_ref = 0.0, ell = 0.0, kpk = 0.0, inset = 0.0;
    if (!path_corner_ref(th, (double)PATH_KAPPA_DOT_TARGET, &T_ref, &ell, &kpk, &inset))
        return 0.0f;
    const double lam_g1 = PTH_G1_DKAPPA_MAX / 5.0;
    return (float)(T_ref * sqrt((double)PATH_KAPPA_DOT_TARGET / lam_g1));
}

// 目标 λ 下的切点长（Route 估计内切点位置用）
float Chassis_Path_CornerTangentTargetMm(float dh_deg) {
    const double th = fabs((double)dh_deg) * PTH_DEG2RAD;
    if (!(th > 1.0e-6)) return 0.0f;
    double T_ref = 0.0, ell = 0.0, kpk = 0.0, inset = 0.0;
    if (!path_corner_ref(th, (double)PATH_KAPPA_DOT_TARGET, &T_ref, &ell, &kpk, &inset))
        return 0.0f;
    return (float)T_ref;
}

// 静态几何评估（Route staging 用）：45° 包络 + 静态块边朝向余量 + 边界。
float Chassis_Path_StaticRotMargin(float x_mm, float y_mm) {
    if (!isfinite(x_mm) || !isfinite(y_mm)) return -1.0e30f;
    return (float)pth_margin_rot((double)x_mm, (double)y_mm);
}

bool Chassis_Path_InCrossZone(float x_mm, float y_mm) {
    if (!isfinite(x_mm) || !isfinite(y_mm)) return false;
    return pth_in_cross((double)x_mm, (double)y_mm);
}

float Chassis_Path_StaticClearMm(float x_mm, float y_mm, float h_deg) {
    if (!isfinite(x_mm) || !isfinite(y_mm) || !isfinite(h_deg)) return -1.0e30f;
    return (float)pth_blocks_margin((double)x_mm, (double)y_mm, (double)h_deg, 1);
}

float Chassis_Path_StaticGapMm(float x_mm, float y_mm, float h_deg) {
    if (!isfinite(x_mm) || !isfinite(y_mm) || !isfinite(h_deg)) return -1.0e30f;
    return (float)pth_blocks_margin((double)x_mm, (double)y_mm, (double)h_deg, 0);
}

// ── 计划装配（RouteTask 用；腿列表 + 计划级诊断唯一口径）────────────────────
void Chassis_Path_PlanReset(chassis_path_plan_t *plan) {
    if (plan) memset(plan, 0, sizeof(*plan));
}

void Chassis_Path_PlanAddLeg(chassis_path_plan_t *plan, const chassis_path_leg_t *leg) {
    if (!plan || !leg || plan->n_leg >= CHASSIS_PATH_MAX_LEG) return;
    if (plan->n_leg == 0) {
        plan->min_margin_mm = leg->min_margin_mm;
        plan->min_static_margin_mm = leg->min_static_margin_mm;
        plan->min_static_clear_mm = leg->min_static_clear_mm;
    } else {
        if (leg->min_margin_mm < plan->min_margin_mm)
            plan->min_margin_mm = leg->min_margin_mm;
        if (leg->min_static_margin_mm < plan->min_static_margin_mm)
            plan->min_static_margin_mm = leg->min_static_margin_mm;
        if (leg->min_static_clear_mm < plan->min_static_clear_mm)
            plan->min_static_clear_mm = leg->min_static_clear_mm;
    }
    plan->est_s += leg->est_s + (float)MOVE_SETTLE_MS * 0.001f;
    plan->total_len_mm += leg->len_mm;
    plan->leg[plan->n_leg++] = *leg;
}

static uint8_t pth_reason_from_why(int why) {
    switch (why) {
    case 1: return 1;   // BAD_INPUT
    case 4: return 3;   // SWEEP
    case 9: return 5;   // TRACK
    default: return 4;  // GEOMETRY（BuildToW 失败/G1/轮加速度/末点/末航向）
    }
}

// ── 最终优化公开入口 ──────────────────────────────────────────────────────
bool Chassis_Path_CompileLeg(chassis_path_leg_t *out,
                             const chassis_wp_t *wps, uint8_t n,
                             float sx_mm, float sy_mm, float sh_deg,
                             float end_h_deg, uint16_t speed_mm_s) {
    if (!out) return false;
    memset(out, 0, sizeof(*out));
    out->reason = 1;
    if (!wps || n < 2 || n > CHASSIS_PATH_MAX_WP) return false;
    if (!isfinite(sx_mm) || !isfinite(sy_mm) || !isfinite(sh_deg)) return false;
    for (uint8_t i = 0; i < n; ++i)
        if (!isfinite(wps[i].x_mm) || !isfinite(wps[i].y_mm)) return false;
    const double sx = (double)sx_mm, sy = (double)sy_mm, sh = (double)sh_deg;
    const double speed = (speed_mm_s > 0) ? (double)speed_mm_s
                                          : (double)PATH_SPEED_DEFAULT_MM_S;
    // 航向契约：NAN = 本腿不做航向变化（保持起点航向，多腿中间腿）
    const double gh = isfinite(end_h_deg) ? (double)end_h_deg : sh;
    const double dh = fabs(pth_wrap180(gh - sh));

    if (dh < (double)PATH_TURN_MIN_DEG) {
        // 不需要转向：整条折线一条腿（末航向 = 起点航向）
        if (pth_make_leg(out, wps, n, sx, sy, sh, gh, 0.0, 0.0, 1.0, speed)) {
            out->end_h_deg = end_h_deg;   // 契约字段保留调用方输入（NAN = 中间腿/不做航向变化）
            out->reason = 0;
            return true;
        }
        out->reason = pth_reason_from_why(s_why);
        return false;
    }

    // 需要转向：探针取几何/速度剖面 → 找 45° 包络安全的窗口 → 选 tail → 编译+扫掠复核
    if (!pth_probe(wps, n, sx, sy, sh, speed)) {
        out->reason = 4;   // GEOMETRY：探针编译失败（退化几何/圆角装不下）
        return false;
    }
    memcpy(&s_probe, &s_cp, sizeof(s_probe));   // 探针副本（窗口端点位置映射基准）
    double a0[4], a1[4];
    const int nw = pth_find_windows(a0, a1);
    PTH_TRACE_LOG("[PTH] probe L=%.0f ns=%d nw=%d", s_L, s_ns, nw);
    for (int k = 0; k < nw; ++k) PTH_TRACE_LOG(" [%.3f,%.3f]", a0[k], a1[k]);
    PTH_TRACE_LOG("\n");
    if (nw <= 0) {
        out->reason = 2;   // NO_WINDOW：整条腿都放不下 45° 转向包络
        return false;
    }
    double tail0 = s_L * 0.12;
    if (tail0 > PTH_TAIL_MAX_MM) tail0 = PTH_TAIL_MAX_MM;
    static const double TFRAC[4] = {1.0, 0.6, 0.3, 0.0};
    const double rot_need = (double)Chassis_Path_RotDurDeg((float)dh);
    const double acc_frac = 0.5 * speed * speed / (double)PATH_ACC_MM_S2 / s_L;
    const double dec_frac = 0.5 * speed * speed / (double)PATH_DEC_MM_S2 / s_L;
    int last_why = 2;
    for (int ti = 0; ti < 4; ++ti) {
        const double tail = tail0 * TFRAC[ti];
        const double w_end = 1.0 - tail / s_L;
        bool tail_related = false;
        for (int pass = 0; pass < 2; ++pass) {
            for (int k = 0; k < nw; ++k) {
                double wa = a0[k], wb = a1[k];
                if (wb > w_end) wb = w_end;
                if (wa >= wb) continue;
                const double win_raw = (wb - wa) * s_L / speed;
                if (pass == 0 && win_raw < rot_need * 1.02) continue;
                if (pass == 1 && win_raw >= rot_need * 1.02) continue;
                double ca = wa, cb = wb;
                if (ca < acc_frac) ca = acc_frac;
                if (cb > 1.0 - dec_frac) cb = 1.0 - dec_frac;
                const bool clip_ok = (cb > ca && (cb - ca) * s_L / speed >= rot_need * 1.02);
                if (win_raw >= rot_need * 1.02 || !clip_ok) {
                    if (pth_make_leg(out, wps, n, sx, sy, sh, gh, tail, wa, wb, speed)) {
                        out->win_s_min_mm = (float)pth_win_smin(wa, wb);
                        out->win_len_mm = (float)((wb - wa) * s_L);
                        out->reason = 0;
                        return true;
                    }
                } else if (pth_make_leg(out, wps, n, sx, sy, sh, gh, tail, ca, cb, speed)) {
                    out->win_s_min_mm = (float)pth_win_smin(ca, cb);
                    out->win_len_mm = (float)((cb - ca) * s_L);
                    out->reason = 0;
                    return true;
                }
                last_why = s_why;
                PTH_TRACE_LOG("[PTH] tail=%.0f win=[%.3f,%.3f] fail why=%d m=%.2f\n",
                              tail, wa, wb, s_why, s_m);
                // BuildToW 失败(2) / G1 圆角被 tail 挤爆(7)：都可能靠缩短 tail 救，
                // 继续试更短 tail（0 = 不要尾段直线）；扫掠/端点/跟踪类失败与 tail 无关。
                if (s_why == 2 || s_why == 7) tail_related = true;
            }
        }
        if (!tail_related) break;
    }
    PTH_TRACE_LOG("[PTH] all windows/tails failed: L=%.0f nw=%d tail0=%.0f rot_need=%.2f v=%.0f\n",
                  s_L, nw, tail0, rot_need, speed);
    out->reason = pth_reason_from_why(last_why);
    return false;
}

// ── 显式窗口/tail/速度入口（RouteTask 用；Path 最终裁定，不做窗口搜索）──────────
bool Chassis_Path_CompileLegToW(chassis_path_leg_t *out,
                                const chassis_wp_t *wps, uint8_t n,
                                uint16_t speed_cap_mm_s,
                                float sx_mm, float sy_mm, float sh_deg,
                                float end_h_deg, float tail_mm,
                                float w0, float w1) {
    if (!out) return false;
    memset(out, 0, sizeof(*out));
    out->reason = 1;
    if (!wps || n < 2 || n > CHASSIS_PATH_MAX_WP) return false;
    if (!isfinite(sx_mm) || !isfinite(sy_mm) || !isfinite(sh_deg)) return false;
    if (!isfinite(tail_mm) || !isfinite(w0) || !isfinite(w1)) return false;
    if (!(tail_mm >= 0.0f) || !(w0 >= 0.0f) || !(w1 <= 1.0f) || !(w0 < w1)) return false;
    for (uint8_t i = 0; i < n; ++i)
        if (!isfinite(wps[i].x_mm) || !isfinite(wps[i].y_mm)) return false;

    const double sx = (double)sx_mm, sy = (double)sy_mm, sh = (double)sh_deg;
    const double speed = (speed_cap_mm_s > 0) ? (double)speed_cap_mm_s
                                              : (double)PATH_SPEED_DEFAULT_MM_S;
    // 航向契约：NAN = 本腿不做航向变化（保持起点航向；BuildToW 不接受 NAN）
    const double gh = isfinite(end_h_deg) ? (double)end_h_deg : sh;

    if (!pth_make_leg(out, wps, n, sx, sy, sh, gh, (double)tail_mm,
                      (double)w0, (double)w1, speed)) {
        out->reason = pth_reason_from_why(s_why);
        return false;
    }
    // 契约字段：end_h 保留输入（NAN = 本腿不做航向变化）；窗口/tail 回报实际使用值。
    out->end_h_deg = end_h_deg;
    out->w0 = w0;
    out->w1 = w1;
    out->tail_mm = tail_mm;
    // G8 诊断（旋转腿）：同一无转向探针网格上只对窗口内采样点求 45° 包络最小余量
    // （与 pth_probe/pth_win_smin 同网格、同积分、同余量函数 ⇒ 诊断值不变，余量计算量降一个量级）。
    if (isfinite(end_h_deg) && fabs(pth_wrap180(gh - sh)) >= (double)PATH_TURN_MIN_DEG) {
        double smin = 0.0;
        if (pth_probe_win_min(wps, n, sx, sy, sh, speed,
                              (double)w0, (double)w1, &smin)) {
            out->win_s_min_mm = (float)smin;
            out->win_len_mm = (float)(((double)w1 - (double)w0) * s_L);
        } else {
            out->win_s_min_mm = 0.0f;
            out->win_len_mm = 0.0f;
        }
    }
    out->reason = 0;
    return true;
}
