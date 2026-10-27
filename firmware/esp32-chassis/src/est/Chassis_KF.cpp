// ══ 航向误差估计：EKF 核心（估计层；不接入控制、不调参）═════════════════════
// 职责：状态 x=[heading_deg, gyro_bias_dps] 的预测（陀螺航向变化率输入）、站点视觉绝对
//       航向量测更新、NEES/创新诊断。纯逻辑：不读传感器、不写控制量、不碰位置。
// 坐标/单位：heading = 车头场地视觉角（deg，0=东 90=南 180=西 270=北，误差 wrap180）；
//       deg·s⁻¹ / dps / s。
// 依赖：Chassis_KF.h + Chassis_Config.h（KF_* 唯一参数源）+ math.h/string.h；
//       无 Arduino/FreeRTOS/Map/Imu/Chassis_Path 依赖，可主机编译测试。
// 纪律：不调参（数值只来自调用方给的 params）、无全局状态、不做"是否到位/是否失败"判据。
//       估计器只报告估计与不确定度；运动何时停/何时继续由计划与时间决定。
//
// 数值口径：预测/更新的 heading↔bias 子块算式（含乘加顺序、Cholesky 解的两步除法、
// Joseph 形式、对称化）逐字沿用旧 4 状态实现的 heading/bias 子块，2 状态版本与旧实现
// 在同一输入序列上逐数值一致（tests/host/test_kf.cpp 用旧实现固化的参考序列验收）。

#include "Chassis_KF.h"

#include <math.h>
#include <string.h>

#include "../chassis/Chassis_Config.h"

// 角度归一到 (-180, 180]（与 Chassis_Wrap180/Map 同一约定）。
static float kf_wrap180(float d) {
    while (d > 180.0f) d -= 360.0f;
    while (d <= -180.0f) d += 360.0f;
    return d;
}

// 清空最近一次创新诊断（Reset / 更新失败时用：不把旧创新当本次结果）。
static void kf_innovation_clear(chassis_kf_t *kf) {
    kf->innovation_valid = false;
    kf->innovation = 0.0f;
    kf->S = 0.0f;
}

// ══ 参数 ────────────────────────────────────────────────────────────
chassis_kf_params_t Chassis_KF_DefaultParams(void) {
    // 唯一参数源 = Chassis_Config.h 的 KF_*（本文件不调参）。
    chassis_kf_params_t p;
    p.q_heading_deg2_per_s   = KF_Q_HEADING_DEG2_PER_S;
    p.q_scale                = KF_Q_SCALE;
    p.q_bias_dps2_per_s      = KF_Q_BIAS_DPS2_PER_S;
    p.r_station_heading_deg2 = KF_R_STATION_HEAD_DEG2;
    p.p0_heading_deg2        = KF_P0_HEADING_DEG2;
    p.p0_bias_dps2           = KF_P0_BIAS_DPS2;
    return p;
}

// ══ 初始化 / 参数 / 重锚 ═══════════════════════════════════════════════
// 状态清零、P=diag(p0_*)、参数拷入；params=NULL 表示全零参数（纯数学测试用）。
void Chassis_KF_Init(chassis_kf_t *kf, const chassis_kf_params_t *params) {
    if (!kf) return;
    memset(kf, 0, sizeof(*kf));
    if (params) {
        kf->params = *params;
    } else {
        memset(&kf->params, 0, sizeof(kf->params));
    }
    kf->x[0] = 0.0f;
    kf->x[1] = 0.0f;
    kf->P[0][0] = kf->params.p0_heading_deg2;
    kf->P[0][1] = 0.0f;
    kf->P[1][0] = 0.0f;
    kf->P[1][1] = kf->params.p0_bias_dps2;
    kf_innovation_clear(kf);
}

// 参数原地更新：只改 params，不动状态与协方差（调试入口）。
void Chassis_KF_SetParams(chassis_kf_t *kf, const chassis_kf_params_t *params) {
    if (!kf) return;
    if (params) {
        kf->params = *params;
    } else {
        memset(&kf->params, 0, sizeof(kf->params));
    }
}

// 重锚：航向置给定值（wrap180）、P_θθ 回 P0；**保留零偏状态 x[bias] 与 P_bb**；创新诊断作废。
// 为什么保留零偏（2026-10-23 实机）：bias 只能由绝对航向量测间接观测，而重锚恰恰是航向量测
// 到来的时刻——在重锚里把 bias 归零 + P 回 P0，等于每次刚拿到信息就把估计抹掉，实测 [KF] 的
// b 恒为 0.0000，这条随机游走/漂移从未被估过。开机路径不受影响：Map_Init 先 Chassis_KF_Init
// （状态与 P 全清、bias=0）再调本函数。
// 航向↔零偏的交叉协方差随 P 重建自然归零（航向由重锚宣布为已知），不影响后续观测性重建。
// n_predict 是累计诊断计数，不随重锚清零。
void Chassis_KF_Reset(chassis_kf_t *kf, float heading_deg) {
    if (!kf) return;
    const float bias_keep = kf->x[1];
    const float p_bias_keep = kf->P[1][1];
    kf->P[0][0] = kf->params.p0_heading_deg2;
    kf->P[0][1] = 0.0f;
    kf->P[1][0] = 0.0f;
    kf->P[1][1] = p_bias_keep;
    kf->x[0] = kf_wrap180(heading_deg);
    kf->x[1] = bias_keep;
    kf_innovation_clear(kf);
}

// 零偏残差归零：IMU 软件零偏换值后调用（见 Chassis_KF.h 契约）。
// 只动零偏相关项，航向状态与协方差保持不变；交叉项清零保证 P 仍对称正定。
void Chassis_KF_ResetBias(chassis_kf_t *kf) {
    if (!kf) return;
    kf->x[1] = 0.0f;
    kf->P[1][0] = 0.0f;
    kf->P[0][1] = 0.0f;
    kf->P[1][1] = kf->params.p0_bias_dps2;
}

// ══ 预测一拍 ═══════════════════════════════════════════════════════════
// 状态方程（与控制输入同拍）：
//   θ⁻ = wrap180(θ + (rate_meas − bias)·dt)
//   F = [[1, −dt], [0, 1]]（∂θ⁻/∂bias = −dt；bias 随机游走均值为 0）
//
// Q（对角，按"每单位量"的噪声密度乘本拍实际增量）：
//   Q_θθ = q_heading·dt + (Δh·q_scale)² （陀螺随机游走 + 航向标度误差随转角放大）
//   Q_bb = q_bias·dt                    （零偏随机游走）
//
// P⁻ 的 heading/bias 子块按旧 4 状态实现的同一乘加顺序展开（旧版先做完整 4×4 的
// F·P·Fᵀ，位置行/列对子块贡献恒为 0，且 Q 只加对角）：
//   FP 行 = [P_θθ + (−dt)·P_bθ,  P_θb + (−dt)·P_bb]
//   FP 零偏行 = [P_bθ, P_bb]
//   FPFt_θθ = FP_θθ + FP_θb·(−dt)
//   FPFt_θb = FP_θb
//   FPFt_bθ = FP_bθ + FP_bb·(−dt)
//   FPFt_bb = FP_bb
// 最后 P[θ][b]、P[b][θ] 取 (a+b)/2 对称化（与旧实现 kf_mat4_symmetrize 同口径）。
void Chassis_KF_Predict(chassis_kf_t *kf, float rate_dps, float dt_s) {
    if (!kf || !(dt_s > 0.0f)) return;   // 契约：dt<=0 不推进（不产生"零时间"噪声）

    const float heading_prior = kf->x[0];
    const float dh_deg = (rate_dps - kf->x[1]) * dt_s;
    kf->x[0] = kf_wrap180(heading_prior + dh_deg);
    ++kf->n_predict;

    // P⁻ = F·P·Fᵀ + Q（子块算式与旧 4 状态实现的 heading/bias 子块同序）
    const float pb00 = kf->P[0][0], pb01 = kf->P[0][1];
    const float pb10 = kf->P[1][0], pb11 = kf->P[1][1];
    const float fp00 = pb00 + (-dt_s) * pb10;
    const float fp01 = pb01 + (-dt_s) * pb11;
    const float fp10 = pb10;
    const float fp11 = pb11;

    float fpf00 = fp00 + fp01 * (-dt_s);
    float fpf01 = fp01;
    float fpf10 = fp10 + fp11 * (-dt_s);
    float fpf11 = fp11;

    const float scale_err_deg = dh_deg * kf->params.q_scale;
    const float q_head = kf->params.q_heading_deg2_per_s * dt_s +
                         scale_err_deg * scale_err_deg;
    const float q_bias = kf->params.q_bias_dps2_per_s * dt_s;
    fpf00 += q_head;
    fpf11 += q_bias;

    const float sym = 0.5f * (fpf01 + fpf10);
    kf->P[0][0] = fpf00;
    kf->P[0][1] = sym;
    kf->P[1][0] = sym;
    kf->P[1][1] = fpf11;
}

// ══ 站点视觉航向量测更新 ═══════════════════════════════════════════════
// 量测模型：z = 场地系绝对航向（0x17 三环线角换算），H 只选 heading。
//   ν = wrap180(z − θ⁻)
//   S = P_θθ⁻ + R_head
//   K = P⁻·Hᵀ/S = [P_θθ, P_bθ]ᵀ/S（按旧实现 Cholesky 解的两步除法：((p/√S)/√S)）
//   x⁺ = x⁻ + K·ν（θ 更新后 wrap180）
//   Joseph 形式：P⁺ = (I−K·H)·P⁻·(I−K·H)ᵀ + K·R·Kᵀ
//     —— 对任意 K 都保持对称半正定，避免简单形式 P⁺=(I−KH)P⁻ 在浮点误差下失对称/失正定。
// 返回 false 的口径只有一个：S 数值退化（非正/非有限）。此时状态与协方差保持原样，
//   创新诊断作废（调用方如实报"未更新"）。
bool Chassis_KF_UpdateHeading(chassis_kf_t *kf, float heading_deg) {
    if (!kf) return false;

    // S = P_θθ⁻ + R（与旧实现 S[0][0] = P[idx][idx] + r 同序）
    const float S = kf->P[0][0] + kf->params.r_station_heading_deg2;
    // 旧实现用 Cholesky 主元判据（d>0 且有限）判数值退化；1 自由度即 S 本身。
    if (!(S > 0.0f) || !isfinite(S)) {
        kf_innovation_clear(kf);
        return false;
    }
    const float L = sqrtf(S);
    // K = P⁻·Hᵀ·S⁻¹；旧实现解 L·Lᵀ·k = b 得 k=(b/L)/L（两步除法，保持逐数值一致）
    const float K0 = (kf->P[0][0] / L) / L;
    const float K1 = (kf->P[1][0] / L) / L;

    // 创新 ν = z − h(x⁻)；heading wrap180
    const float nu_raw = heading_deg - kf->x[0];
    const float nu = kf_wrap180(nu_raw);

    // 状态更新（用先验 P 与 K；heading 更新后再 wrap）
    kf->x[0] += K0 * nu;
    kf->x[1] += K1 * nu;
    kf->x[0] = kf_wrap180(kf->x[0]);

    // Joseph 形式：A = I − K·H ⇒ A = [[1−K0, 0], [−K1, 1]]
    const float pb00 = kf->P[0][0], pb01 = kf->P[0][1];
    const float pb10 = kf->P[1][0], pb11 = kf->P[1][1];
    const float a00 = 1.0f - K0;
    const float a10 = -K1;
    const float ap00 = a00 * pb00;
    const float ap01 = a00 * pb01;
    const float ap10 = a10 * pb00 + pb10;
    const float ap11 = a10 * pb01 + pb11;
    const float apa00 = ap00 * a00;
    const float apa01 = ap00 * a10 + ap01;
    const float apa10 = ap10 * a00;
    const float apa11 = ap10 * a10 + ap11;

    // K·R·Kᵀ（R 只有一个标量分量；乘加顺序与旧实现一致）
    const float r = kf->params.r_station_heading_deg2;
    const float krk00 = (K0 * r) * K0;
    const float krk01 = (K0 * r) * K1;
    const float krk10 = (K1 * r) * K0;
    const float krk11 = (K1 * r) * K1;

    const float p00 = apa00 + krk00;
    const float p01 = apa01 + krk01;
    const float p10 = apa10 + krk10;
    const float p11 = apa11 + krk11;
    const float sym = 0.5f * (p01 + p10);
    kf->P[0][0] = p00;
    kf->P[0][1] = sym;
    kf->P[1][0] = sym;
    kf->P[1][1] = p11;

    // 创新诊断（供 1Hz 日志/离线一致性打印）
    kf->innovation_valid = true;
    kf->innovation = nu;
    kf->S = S;
    return true;
}

// ══ 诊断 ═══════════════════════════════════════════════════════════════
bool Chassis_KF_LastInnovation(const chassis_kf_t *kf, float *nu, float *S) {
    if (!kf || !kf->innovation_valid) return false;
    if (nu) *nu = kf->innovation;
    if (S) *S = kf->S;
    return true;
}

// NEES = ν²/P_θθ（1 自由度 χ²；ν = wrap180(truth − est)）。
// 无偏模型下 mean(NEES) ≈ 1；离线一致性实验只看均值/分位，不作为运动判据。
// P_θθ 数值退化（非正/非有限）时返回 NAN（调用方据此判定样本不可用）。
float Chassis_KF_NEES_Heading(const chassis_kf_t *kf, float heading_deg) {
    if (!kf) return NAN;
    const float p = kf->P[0][0];
    if (!(p > 0.0f) || !isfinite(p)) return NAN;
    const float e = kf_wrap180(heading_deg - kf->x[0]);
    const float L = sqrtf(p);
    // 与旧实现 kf_chol_solve 同序（两步除法），保持逐数值一致
    const float sol = (e / L) / L;
    const float nees = e * sol;
    return isfinite(nees) ? nees : NAN;
}
