#include "manip/arm/vision_servo/vision_servo.h"

#include <math.h>
#include <string.h>

// 公共控制律实现。为什么把公式集中在这里：三环与原料各写一份时，增益夹持/阻尼/
// 脉冲限幅一旦调参就会漂移；本文件只做数值，全部调用点共享同一份判据。
static float clampf(float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

static bool finite3(float a, float b, float c) {
    return isfinite(a) && isfinite(b) && isfinite(c);
}

// 每轮从任务自己的模型初值起步，禁止把上一轮/另一目标的割线带进新会话。
void arm_vs_control_reset(arm_vs_control_t *c, float initial_kd) {
    if (!c) return;
    memset(c, 0, sizeof(*c));
    c->coarse_gain = 0.0f;
    c->kd_est = initial_kd;
}

bool arm_vs_window_stats(const float *u, const float *v, uint8_t n,
                         arm_vs_window_t *out) {
    if (!u || !v || !out || n == 0) return false;
    float mu = 0.0f, mv = 0.0f;
    for (uint8_t i = 0; i < n; ++i) {
        if (!isfinite(u[i]) || !isfinite(v[i])) return false;
        mu += u[i]; mv += v[i];
    }
    mu /= n; mv /= n;
    float vu = 0.0f, vv = 0.0f;
    for (uint8_t i = 0; i < n; ++i) {
        const float du = u[i] - mu, dv = v[i] - mv;
        vu += du * du; vv += dv * dv;
    }
    out->mean_u = mu; out->mean_v = mv;
    out->sigma_u = sqrtf(vu / n); out->sigma_v = sqrtf(vv / n);
    return true;
}

bool arm_vs_window_ok(float mean_u, float mean_v, float sigma_u, float sigma_v,
                      float u_tol_px, float v_tol_px, float sigma_tol_px) {
    if (!finite3(mean_u, mean_v, sigma_u) || !isfinite(sigma_v) ||
        !finite3(u_tol_px, v_tol_px, sigma_tol_px) ||
        u_tol_px < 0.0f || v_tol_px < 0.0f || sigma_tol_px < 0.0f) return false;
    return fabsf(mean_u) <= u_tol_px && fabsf(mean_v) <= v_tol_px &&
           sigma_u <= sigma_tol_px && sigma_v <= sigma_tol_px;
}

float arm_vs_kpsi_by_width(float base_kpsi, float width_px, float cal_width_px) {
    if (!finite3(base_kpsi, width_px, cal_width_px) ||
        base_kpsi <= 0.0f || width_px <= 0.0f || cal_width_px <= 0.0f) return 0.0f;
    return base_kpsi * width_px / cal_width_px;
}

float arm_vs_kd(const arm_vs_control_t *c, float model_kd) {
    if (c && isfinite(c->kd_est) && c->kd_est > 0.0f) return c->kd_est;
    return (isfinite(model_kd) && model_kd > 0.0f) ? model_kd : 0.0f;
}

bool arm_vs_estimate_pose(float psi_now_deg, float d_now_mm,
                          float err_u_px, float err_v_px,
                          float kpsi_px_per_deg, float kd_px_per_mm,
                          float d_min_mm, float d_max_mm,
                          float *psi_out_deg, float *d_out_mm) {
    if (!psi_out_deg || !d_out_mm ||
        !finite3(psi_now_deg, d_now_mm, err_u_px) ||
        !finite3(err_v_px, kpsi_px_per_deg, kd_px_per_mm) ||
        !isfinite(d_min_mm) || !isfinite(d_max_mm) || d_min_mm > d_max_mm ||
        kpsi_px_per_deg <= 0.0f || kd_px_per_mm <= 0.0f) return false;
    *psi_out_deg = psi_now_deg - err_u_px / kpsi_px_per_deg;
    *d_out_mm = clampf(d_now_mm + err_v_px / kd_px_per_mm, d_min_mm, d_max_mm);
    return isfinite(*psi_out_deg) && isfinite(*d_out_mm);
}

// 粗段割线：Δψ 太小没有信噪比，伸缩同时动过则 u 里混入耦合，都丢弃；
// 斜率只在物理合理带内采信，带外用 EMA 保留旧估计，避免一次误检让步长翻倍。
void arm_vs_learn_coarse_coupled(arm_vs_control_t *c,
                                 float before_err_u, float before_psi_deg, float before_d_mm,
                                 float now_err_u, float now_psi_deg, float now_d_mm,
                                 float couple_tol_mm) {
    if (!c || !finite3(before_err_u, before_psi_deg, before_d_mm) ||
        !finite3(now_err_u, now_psi_deg, now_d_mm)) return;
    const float dpsi = now_psi_deg - before_psi_deg;
    if (fabsf(dpsi) < ARM_VS_COARSE_LEARN_MIN_DEG) return;
    // 耦合门：默认 2mm（两轴同时动过就不采信）；耦合步由调用方传入更大的容忍值，
    // 只放宽这一条，斜率物理带与 EMA 不变 —— 方向不对（u 反向变）的样本仍被 SLOPE_MIN 拒掉。
    const float tol = (isfinite(couple_tol_mm) && couple_tol_mm > 0.0f)
                          ? couple_tol_mm : ARM_VS_COARSE_MAX_COUPLE_MM;
    if (fabsf(now_d_mm - before_d_mm) > tol) return;
    const float g = (now_err_u - before_err_u) / dpsi;
    if (g <= ARM_VS_COARSE_SLOPE_MIN || g >= ARM_VS_COARSE_SLOPE_MAX) return;
    c->coarse_gain = c->coarse_gain > 0.0f
        ? (1.0f - ARM_VS_COARSE_LEARN_EMA) * c->coarse_gain + ARM_VS_COARSE_LEARN_EMA * g
        : g;
}

void arm_vs_learn_coarse(arm_vs_control_t *c,
                         float before_err_u, float before_psi_deg, float before_d_mm,
                         float now_err_u, float now_psi_deg, float now_d_mm) {
    arm_vs_learn_coarse_coupled(c, before_err_u, before_psi_deg, before_d_mm,
                                now_err_u, now_psi_deg, now_d_mm,
                                ARM_VS_COARSE_MAX_COUPLE_MM);
}

float arm_vs_coarse_kpsi(const arm_vs_control_t *c, float model_kpsi) {
    if (!isfinite(model_kpsi) || model_kpsi <= 0.0f) return 0.0f;
    if (!c || !isfinite(c->coarse_gain) || c->coarse_gain <= 0.0f) return model_kpsi;
    return clampf(c->coarse_gain,
                  ARM_VIS_COARSE_GAIN_LO * model_kpsi,
                  ARM_VIS_COARSE_GAIN_HI * model_kpsi);
}

// 模型斜率不确定时只走 0.7 残差；已有实测割线才敢走 0.9。步长按“视野位移”封顶，
// 不按角度封顶：位移有界才能保证相邻两帧检出框可比，不会把自摆画面当成新目标。
// 上限与阻尼都可由调用方给（三环：ARM_VIS_COARSE_MAX_PX + 自动阻尼；原料：160px + 0.9）。
// 除 lim/damp 外两者完全同一套斜率夹持与符号。damp<=0 = 自动（有实测割线 0.9、否则 0.7）。
float arm_vs_coarse_rotation_step_px_damp(const arm_vs_control_t *c, float err_u_px,
                                          float model_kpsi, float max_px, float damp) {
    const float k = arm_vs_coarse_kpsi(c, model_kpsi);
    if (k <= 0.0f || !isfinite(err_u_px)) return 0.0f;
    const float cap = (isfinite(max_px) && max_px > 0.0f) ? max_px : ARM_VIS_COARSE_MAX_PX;
    const float lim = cap / k;
    const float d = (isfinite(damp) && damp > 0.0f)
        ? damp
        : ((c && c->coarse_gain > 0.0f) ? ARM_VS_COARSE_DAMP_MEASURED : ARM_VIS_COARSE_DAMP);
    return d * clampf(-err_u_px / k, -lim, lim);
}

float arm_vs_coarse_rotation_step_px(const arm_vs_control_t *c,
                                     float err_u_px, float model_kpsi, float max_px) {
    return arm_vs_coarse_rotation_step_px_damp(c, err_u_px, model_kpsi, max_px, 0.0f);
}

float arm_vs_coarse_rotation_step(const arm_vs_control_t *c,
                                  float err_u_px, float model_kpsi) {
    return arm_vs_coarse_rotation_step_px_damp(c, err_u_px, model_kpsi,
                                               ARM_VIS_COARSE_MAX_PX, 0.0f);
}

// 精修 kd：只有两窗之间确实动过足够距离才采信 Δv/Δd；夹持带必须收窄，
// 一旦把 kd 估小，脉冲会按反比放大，造成纵向来回冲并把水平误差耦合带跑。
void arm_vs_observe_fine(arm_vs_control_t *c, float mean_err_v_px, float d_mm) {
    if (!c || !isfinite(mean_err_v_px) || !isfinite(d_mm)) return;
    if (c->kd_have_prev) {
        const float dd_mm = d_mm - c->kd_prev_d_mm;
        if (fabsf(dd_mm) > ARM_VS_FINE_KD_MIN_MOVE_MM) {
            const float kd = fabsf((mean_err_v_px - c->kd_prev_v) / dd_mm);
            if (kd > ARM_VS_KD_MIN_PX_PER_MM && kd < ARM_VS_KD_MAX_PX_PER_MM) {
                c->kd_est = clampf((1.0f - ARM_VS_FINE_KD_EMA) * c->kd_est +
                                   ARM_VS_FINE_KD_EMA * kd,
                                   ARM_VS_KD_MIN_PX_PER_MM, ARM_VS_KD_MAX_PX_PER_MM);
            }
        }
    }
    c->kd_prev_d_mm = d_mm;
    c->kd_prev_v = mean_err_v_px;
    c->kd_have_prev = true;
}

// 精修水平：每步只走六成残差；下限按转臂量化步长，低于它落点改不动，上限防跨大步越零。
float arm_vs_fine_rotation_step(float err_u_px, float model_kpsi) {
    const float g = model_kpsi * ARM_VIS_FINE_G_SCALE;
    if (!isfinite(err_u_px) || !isfinite(g) || g <= 0.0f || fabsf(err_u_px) <= 0.0f) return 0.0f;
    float mag = ARM_VIS_FINE_PROP_DAMP * fabsf(err_u_px) / g;
    mag = clampf(mag, ARM_VIS_PSI_MIN_STEP_DEG * ARM_VS_FINE_MIN_STEP_PWM,
                 ARM_VIS_FINE_CONT_STEP_MAX_DEG);
    return err_u_px > 0.0f ? -mag : mag;
}

// 纵向脉冲唯一实现：kd 实测会跳，满量修正必过冲，小残差走七成；大残差用满量
// 弥补“最小脉宽+电机斜坡”的欠交付。脉冲长度/速度都夹在电机可执行范围内。
arm_vs_pulse_t arm_vs_extension_pulse_cfg(float mean_err_v_px, float kd_px_per_mm,
                                          float action_px, float slack_mm) {
    arm_vs_pulse_t p = {};
    if (!isfinite(mean_err_v_px) || !isfinite(kd_px_per_mm) || kd_px_per_mm <= 0.0f ||
        !isfinite(action_px) || action_px <= 0.0f || !isfinite(slack_mm) ||
        fabsf(mean_err_v_px) <= 0.0f) return p;
    const float damp = fabsf(mean_err_v_px) > 2.0f * action_px
        ? ARM_VIS_FINE_D_DAMP_BIG : ARM_VIS_FINE_D_DAMP;
    const float mm = damp * fabsf(mean_err_v_px) / kd_px_per_mm + slack_mm;
    p.speed_mm_s = clampf(fabsf(mean_err_v_px) * ARM_VIS_FINE_V_D_PER_PX,
                          ARM_VIS_FINE_D_MM_S_MIN, ARM_VIS_FINE_D_MM_S);
    const float ms = clampf(mm / p.speed_mm_s * 1000.0f,
                            ARM_VIS_FINE_D_PULSE_MS, ARM_VIS_FINE_D_PULSE_MAX_MS);
    p.duration_ms = (uint32_t)ms;
    p.signed_distance_mm = mean_err_v_px > 0.0f ? mm : -mm;
    return p;
}

arm_vs_pulse_t arm_vs_extension_pulse(float mean_err_v_px, float kd_px_per_mm,
                                      bool compensate_slack) {
    return arm_vs_extension_pulse_cfg(mean_err_v_px, kd_px_per_mm,
                                      ARM_VIS_FINE_V_ACT_PX,
                                      compensate_slack ? ARM_VIS_FINE_D_SLACK_MM : 0.0f);
}
