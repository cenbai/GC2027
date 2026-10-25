// ══ 位姿误差估计：EKF 核心（基础设施；不接入控制、不调参）══════════════════
// 职责：状态 x=[x_mm, y_mm, heading_deg, gyro_bias_dps] 的预测（里程计+陀螺输入）、
//       站点视觉绝对位姿量测更新、NEES/创新诊断，以及沿一条 Chassis_Path 计划的
//       离线误差预算（PlanBound）。纯逻辑：不读传感器、不写控制量。
// 坐标/单位：场地系 x 右 y 下；heading = 车头场地视觉角（deg，0=东 90=南 180=西 270=北）；
//       mm / mm·s⁻¹ / deg / deg·s⁻¹ / dps / s。位置积分与 Map.cpp 同口径（一阶：
//       本模块用先验航向旋转本拍位移，Map 用增量时刻航向；差 O(dt²)）：
//         fx = dx_f·cos h + dy_l·sin h，fy = dx_f·sin h − dy_l·cos h（dy_l 车体左正）。
// 依赖：Chassis_KF.h + Chassis_Config.h（KF_* 唯一参数源，全部占位待实测）+ math.h/string.h；
//       无 Arduino/FreeRTOS/Map/Imu 依赖，可主机编译测试。
// 纪律：不调参（数值只来自调用方给的 params）、无全局状态、不做"是否到位/是否失败"判据。
//       估计器只报告估计与不确定度；运动何时停/何时继续由计划与时间决定。

#include "Chassis_KF.h"

#include <math.h>
#include <string.h>

#include "../chassis/Chassis_Config.h"

static const float KF_DEG2RAD = 0.017453292519943295f;   // deg → rad（F 的偏导要用）
// 离线误差预算的积分步长 = 控制拍：与控制环同一时间分辨率，拐角速率/剖面不会被抽样漏掉。
static const float KF_PLAN_DT_S = (float)CTRL_PERIOD_MS * 0.001f;

// 角度归一到 (-180, 180]（与 Chassis_Wrap180/Map 同一约定）。
static float kf_wrap180(float d) {
    while (d > 180.0f) d -= 360.0f;
    while (d <= -180.0f) d += 360.0f;
    return d;
}

// ── 4×4 矩阵小工具（P/F 运算；避免动态内存）──────────────────────────
static void kf_mat4_zero(float A[4][4]) {
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j) A[i][j] = 0.0f;
}

// C = A·B
static void kf_mat4_mul(const float A[4][4], const float B[4][4], float C[4][4]) {
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            float sum = 0.0f;
            for (int k = 0; k < 4; ++k) sum += A[i][k] * B[k][j];
            C[i][j] = sum;
        }
    }
}

// C = A·Bᵀ（P 传播里 C=F·P·Fᵀ 的第二次乘法）
static void kf_mat4_mul_bt(const float A[4][4], const float B[4][4], float C[4][4]) {
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            float sum = 0.0f;
            for (int k = 0; k < 4; ++k) sum += A[i][k] * B[j][k];
            C[i][j] = sum;
        }
    }
}

// P 对称化：用 (P+Pᵀ)/2 抹掉浮点乘法带来的非对称分量，保证后续 Cholesky 可用。
static void kf_mat4_symmetrize(float P[4][4]) {
    for (int i = 0; i < 4; ++i) {
        for (int j = i + 1; j < 4; ++j) {
            const float v = 0.5f * (P[i][j] + P[j][i]);
            P[i][j] = v;
            P[j][i] = v;
        }
    }
}

// ── 对称正定矩阵 Cholesky 分解（m ≤ 3）：S = L·Lᵀ ────────────────────
// 返回 false = 主元非正/非有限（数值退化）；调用方据此"不更新、保持原状态"。
static bool kf_chol_factor(const float S[3][3], int m, float L[3][3]) {
    for (int i = 0; i < m; ++i)
        for (int j = 0; j < m; ++j) L[i][j] = 0.0f;
    for (int i = 0; i < m; ++i) {
        float d = S[i][i];
        for (int k = 0; k < i; ++k) d -= L[i][k] * L[i][k];
        if (!(d > 0.0f) || !isfinite(d)) return false;
        L[i][i] = sqrtf(d);
        for (int j = i + 1; j < m; ++j) {
            float sum = S[j][i];
            for (int k = 0; k < i; ++k) sum -= L[j][k] * L[i][k];
            L[j][i] = sum / L[i][i];
        }
    }
    return true;
}

// 解 L·Lᵀ·x = b（前代 + 回代）；L 由 kf_chol_factor 得到。
static void kf_chol_solve(const float L[3][3], int m, const float b[3], float x[3]) {
    float y[3];
    for (int i = 0; i < m; ++i) {
        float sum = b[i];
        for (int k = 0; k < i; ++k) sum -= L[i][k] * y[k];
        y[i] = sum / L[i][i];
    }
    for (int i = m - 1; i >= 0; --i) {
        float sum = y[i];
        for (int k = i + 1; k < m; ++k) sum -= L[k][i] * x[k];
        x[i] = sum / L[i][i];
    }
    for (int i = m; i < 3; ++i) x[i] = 0.0f;
}

// 清空最近一次创新诊断（Reset / 更新失败时用：不把旧创新当本次结果）。
static void kf_innovation_clear(chassis_kf_t *kf) {
    kf->innovation_valid = false;
    kf->innovation_mask = 0;
    for (int i = 0; i < 3; ++i) {
        kf->innovation[i] = 0.0f;
        for (int j = 0; j < 3; ++j) kf->S[i][j] = 0.0f;
    }
}

// ══ 参数 ────────────────────────────────────────────────────────────
chassis_kf_params_t Chassis_KF_DefaultParams(void) {
    // 唯一参数源 = Chassis_Config.h 的 KF_*（全部占位初值，待实机实测标定；本文件不调参）。
    chassis_kf_params_t p;
    p.q_odom_mm2_per_mm     = KF_Q_ODOM_MM2_PER_MM;
    p.q_heading_deg2_per_s  = KF_Q_HEADING_DEG2_PER_S;
    p.q_scale               = KF_Q_SCALE;
    p.q_bias_dps2_per_s     = KF_Q_BIAS_DPS2_PER_S;
    p.r_station_xy_mm2      = KF_R_STATION_XY_MM2;
    p.r_station_heading_deg2 = KF_R_STATION_HEAD_DEG2;
    p.p0_xy_mm2             = KF_P0_XY_MM2;
    p.p0_heading_deg2       = KF_P0_HEADING_DEG2;
    p.p0_bias_dps2          = KF_P0_BIAS_DPS2;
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
    for (int i = 0; i < CHASSIS_KF_N; ++i) kf->x[i] = 0.0f;
    kf->P[0][0] = kf->params.p0_xy_mm2;
    kf->P[1][1] = kf->params.p0_xy_mm2;
    kf->P[2][2] = kf->params.p0_heading_deg2;
    kf->P[3][3] = kf->params.p0_bias_dps2;
    kf_innovation_clear(kf);
}

// 参数原地更新：只改 params，不动状态与协方差（0x16/调试入口）。
void Chassis_KF_SetParams(chassis_kf_t *kf, const chassis_kf_params_t *params) {
    if (!kf) return;
    if (params) {
        kf->params = *params;
    } else {
        memset(&kf->params, 0, sizeof(kf->params));
    }
}

// 重锚：状态置给定位姿、P 位姿块回 P0；**保留零偏状态 x[3] 与 P[3][3]**；创新诊断作废。
// 为什么保留零偏（2026-10-23 实机）：bias 只能由绝对航向量测间接观测，而重锚恰恰是航向量测
// 到来的时刻——旧写法在这里把 bias 归零 + P 回 P0，等于每次刚拿到信息就把估计抹掉，
// 实测 [KF] 的 b 恒为 0.0000，这条随机游走/漂移从未被估过。开机路径不受影响：
// Map_Init 先 Chassis_KF_Init（状态与 P 全清、bias=0）再调本函数。
// 位姿↔零偏的交叉协方差随 P 重建自然归零（位姿由重锚宣布为已知），不影响后续观测性重建。
// n_predict 是累计诊断计数，不随重锚清零。
void Chassis_KF_Reset(chassis_kf_t *kf, float x_mm, float y_mm, float heading_deg) {
    if (!kf) return;
    const float bias_keep = kf->x[3];
    const float p_bias_keep = kf->P[3][3];
    for (int i = 0; i < CHASSIS_KF_N; ++i)
        for (int j = 0; j < CHASSIS_KF_N; ++j) kf->P[i][j] = 0.0f;
    kf->x[0] = x_mm;
    kf->x[1] = y_mm;
    kf->x[2] = kf_wrap180(heading_deg);
    kf->x[3] = bias_keep;
    kf->P[0][0] = kf->params.p0_xy_mm2;
    kf->P[1][1] = kf->params.p0_xy_mm2;
    kf->P[2][2] = kf->params.p0_heading_deg2;
    kf->P[3][3] = p_bias_keep;
    kf_innovation_clear(kf);
}

// 零偏残差归零：IMU 软件零偏换值后调用（见 Chassis_KF.h 契约）。
// 只动零偏相关项，位置/航向状态与协方差保持不变；交叉项清零保证 P 仍对称正定。
void Chassis_KF_ResetBias(chassis_kf_t *kf) {
    if (!kf) return;
    kf->x[3] = 0.0f;
    for (int i = 0; i < CHASSIS_KF_N; ++i) {
        kf->P[3][i] = 0.0f;
        kf->P[i][3] = 0.0f;
    }
    kf->P[3][3] = kf->params.p0_bias_dps2;
}

// ══ 预测一拍 ═══════════════════════════════════════════════════════════
// 状态方程（与控制输入同拍）：
//   θ⁻ = θ + (rate_meas − bias)·dt
//   x⁻ = x + dx_f·cosθ_rad + dy_l·sinθ_rad
//   y⁻ = y + dx_f·sinθ_rad − dy_l·cosθ_rad
// 位置行与 Map.cpp 的车体系→场地系积分逐字同口径（θ 取本拍预测前的先验航向）。
//
// F 的偏导（θ 的状态单位是 deg，所以对 θ_deg 求导要乘 dθ_rad/dθ_deg = π/180）：
//   ∂x⁻/∂θ_deg = [−dx_f·sinθ_rad + dy_l·cosθ_rad]·(π/180) = −fy·(π/180)
//   ∂y⁻/∂θ_deg = [ dx_f·cosθ_rad + dy_l·sinθ_rad]·(π/180) = +fx·(π/180)
//   ∂θ⁻/∂θ_deg = 1        ∂θ⁻/∂bias = −dt
//   ∂x⁻/∂bias = ∂y⁻/∂bias = 0，位置对位置/零偏对零偏为 1。
// 注意 π/180 不能省：1° 的航向标准差在 1m 行程上就是 17.45mm 的横向标准差，
//   漏掉该因子会把横向协方差低估约 3283 倍（deg→mrad 的量纲差）。
//
// Q（对角，按"每单位量"的噪声密度乘本拍实际增量）：
//   Q_xx = Q_yy = q_odom·|Δs|           （轮式打滑/比例误差，各向同性）
//   Q_θθ = q_heading·dt + (Δh·q_scale)² （陀螺随机游走 + 航向标度误差随转角放大）
//   Q_bb = q_bias·dt                    （零偏随机游走）
void Chassis_KF_Predict(chassis_kf_t *kf, float dx_f_mm, float dy_l_mm,
                        float rate_dps, float dt_s) {
    if (!kf || !(dt_s > 0.0f)) return;   // 契约：dt<=0 不推进（不产生"零时间"噪声）

    const float theta_deg = kf->x[2];
    const float th_rad = theta_deg * KF_DEG2RAD;
    const float c = cosf(th_rad), s = sinf(th_rad);

    // 本拍场地系位移（= Map 积分口径）
    const float fx_mm = dx_f_mm * c + dy_l_mm * s;
    const float fy_mm = dx_f_mm * s - dy_l_mm * c;

    // F（先验航向处线性化）
    float F[4][4];
    kf_mat4_zero(F);
    F[0][0] = 1.0f;
    F[1][1] = 1.0f;
    F[2][2] = 1.0f;
    F[3][3] = 1.0f;
    F[0][2] = -fy_mm * KF_DEG2RAD;   // ∂x/∂θ
    F[1][2] =  fx_mm * KF_DEG2RAD;   // ∂y/∂θ
    F[2][3] = -dt_s;                 // ∂θ/∂bias

    // 状态预测（x/y 用先验航向旋转；θ 用 rate−bias 推进；bias 随机游走均值为 0）
    kf->x[0] += fx_mm;
    kf->x[1] += fy_mm;
    const float dh_deg = (rate_dps - kf->x[3]) * dt_s;
    kf->x[2] = kf_wrap180(theta_deg + dh_deg);
    ++kf->n_predict;

    // P⁻ = F·P·Fᵀ + Q
    float FP[4][4], FPFt[4][4];
    kf_mat4_mul(F, kf->P, FP);
    kf_mat4_mul_bt(FP, F, FPFt);

    const float ds_mm = sqrtf(dx_f_mm * dx_f_mm + dy_l_mm * dy_l_mm);
    const float q_xy = kf->params.q_odom_mm2_per_mm * ds_mm;
    const float scale_err_deg = dh_deg * kf->params.q_scale;
    const float q_head = kf->params.q_heading_deg2_per_s * dt_s +
                         scale_err_deg * scale_err_deg;
    const float q_bias = kf->params.q_bias_dps2_per_s * dt_s;

    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j) kf->P[i][j] = FPFt[i][j];
    kf->P[0][0] += q_xy;
    kf->P[1][1] += q_xy;
    kf->P[2][2] += q_head;
    kf->P[3][3] += q_bias;
    kf_mat4_symmetrize(kf->P);
}

// ══ 站点视觉量测更新 ═══════════════════════════════════════════════════
// 量测模型：mask 位选中分量的"场地系绝对位姿观测" z=[x, y, heading]（未选中不参与）。
//   ν = z − H·x⁻（heading 分量按 wrap180）
//   S = H·P⁻·Hᵀ + R（R 对角：XY 用 r_station_xy_mm2，H 用 r_station_heading_deg2）
//   K = P⁻·Hᵀ·S⁻¹
//   x⁺ = x⁻ + K·ν
//   Joseph 形式：P⁺ = (I−K·H)·P⁻·(I−K·H)ᵀ + K·R·Kᵀ
//     —— 对任意 K 都保持对称半正定，避免简单形式 P⁺=(I−KH)P⁻ 在浮点误差下失对称/失正定。
// 返回 false 的口径只有两个：mask 无有效分量；S 数值退化（Cholesky 主元非正/非有限）。
//   此时状态与协方差保持原样，创新诊断作废（调用方如实报"未更新"）。
bool Chassis_KF_UpdateStation(chassis_kf_t *kf, float x_mm, float y_mm,
                              float heading_deg, uint8_t mask) {
    if (!kf) return false;

    const uint8_t used = (uint8_t)(mask & (CHASSIS_KF_M_X | CHASSIS_KF_M_Y | CHASSIS_KF_M_H));
    if (used == 0) {
        kf_innovation_clear(kf);
        return false;
    }

    // 观测分量（状态索引 0/1/2）与对应量测方差
    int idx[3];
    float r[3];
    float z[3];
    int m = 0;
    if (used & CHASSIS_KF_M_X) {
        idx[m] = 0;
        r[m] = kf->params.r_station_xy_mm2;
        z[m] = x_mm;
        ++m;
    }
    if (used & CHASSIS_KF_M_Y) {
        idx[m] = 1;
        r[m] = kf->params.r_station_xy_mm2;
        z[m] = y_mm;
        ++m;
    }
    if (used & CHASSIS_KF_M_H) {
        idx[m] = 2;
        r[m] = kf->params.r_station_heading_deg2;
        z[m] = heading_deg;
        ++m;
    }

    // 创新 ν = z − h(x⁻)；heading 分量 wrap180（其余分量为场地绝对量，无需 wrap）
    float nu[3];
    for (int a = 0; a < m; ++a) {
        nu[a] = z[a] - kf->x[idx[a]];
        if (idx[a] == 2) nu[a] = kf_wrap180(nu[a]);
    }

    // S = H·P⁻·Hᵀ + R（H 是选择行，故 S_ab = P[idx_a][idx_b] + δ_ab·r_a）
    float S[3][3];
    for (int a = 0; a < 3; ++a)
        for (int b = 0; b < 3; ++b) S[a][b] = 0.0f;
    for (int a = 0; a < m; ++a) {
        for (int b = 0; b < m; ++b) S[a][b] = kf->P[idx[a]][idx[b]];
        S[a][a] += r[a];
    }

    float L[3][3];
    if (!kf_chol_factor(S, m, L)) {
        kf_innovation_clear(kf);
        return false;
    }

    // K = P⁻·Hᵀ·S⁻¹：逐行解 S·k_rowᵀ = (P⁻·Hᵀ)_row
    float K[4][3];
    for (int i = 0; i < 4; ++i) {
        float b[3] = {0.0f, 0.0f, 0.0f};
        for (int a = 0; a < m; ++a) b[a] = kf->P[i][idx[a]];
        float sol[3];
        kf_chol_solve(L, m, b, sol);
        for (int a = 0; a < 3; ++a) K[i][a] = sol[a];
    }

    // 状态更新（heading 更新后再 wrap）
    const float P_before[4][4] = {{kf->P[0][0], kf->P[0][1], kf->P[0][2], kf->P[0][3]},
                                  {kf->P[1][0], kf->P[1][1], kf->P[1][2], kf->P[1][3]},
                                  {kf->P[2][0], kf->P[2][1], kf->P[2][2], kf->P[2][3]},
                                  {kf->P[3][0], kf->P[3][1], kf->P[3][2], kf->P[3][3]}};
    for (int i = 0; i < 4; ++i) {
        float delta = 0.0f;
        for (int a = 0; a < m; ++a) delta += K[i][a] * nu[a];
        kf->x[i] += delta;
    }
    kf->x[2] = kf_wrap180(kf->x[2]);

    // Joseph 形式：A = I − K·H（H 为选择行 ⇒ A[i][idx_a] = δ(i,idx_a) − K[i][a]）
    float A[4][4];
    kf_mat4_zero(A);
    for (int i = 0; i < 4; ++i) A[i][i] = 1.0f;
    for (int a = 0; a < m; ++a)
        for (int i = 0; i < 4; ++i) A[i][idx[a]] -= K[i][a];

    float AP[4][4], APA_t[4][4], KRK[4][4];
    kf_mat4_mul(A, P_before, AP);
    kf_mat4_mul_bt(AP, A, APA_t);
    kf_mat4_zero(KRK);
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j) {
            float sum = 0.0f;
            for (int a = 0; a < m; ++a) sum += K[i][a] * r[a] * K[j][a];
            KRK[i][j] = sum;
        }
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j) kf->P[i][j] = APA_t[i][j] + KRK[i][j];
    kf_mat4_symmetrize(kf->P);

    // 创新诊断（供离线一致性/实机整定打印）：按状态分量索引存满 3 维，未观测分量置 0。
    kf->innovation_valid = true;
    kf->innovation_mask = used;
    for (int i = 0; i < 3; ++i) kf->innovation[i] = 0.0f;
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) kf->S[i][j] = 0.0f;
    for (int a = 0; a < m; ++a) {
        kf->innovation[idx[a]] = nu[a];
        for (int b = 0; b < m; ++b) kf->S[idx[a]][idx[b]] = S[a][b];
    }
    return true;
}

// ══ 诊断 ═══════════════════════════════════════════════════════════════
bool Chassis_KF_LastInnovation(const chassis_kf_t *kf, float z[3], float S[3][3]) {
    if (!kf || !kf->innovation_valid) return false;
    if (z) {
        for (int i = 0; i < 3; ++i) z[i] = kf->innovation[i];
    }
    if (S) {
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j) S[i][j] = kf->S[i][j];
    }
    return true;
}

// NEES = eᵀ·P⁻¹·e（e = truth − est，前 3 维；heading 残差 wrap180）。
// 无偏模型下 3 自由度 χ² 的期望 = 3；离线一致性实验只看均值/分位，不作为运动判据。
// P 的前 3×3 块数值退化（Cholesky 失败）时返回 NAN（调用方据此判定样本不可用）。
float Chassis_KF_NEES(const chassis_kf_t *kf, float x_mm, float y_mm,
                       float heading_deg) {
    if (!kf) return NAN;
    float e[3];
    e[0] = x_mm - kf->x[0];
    e[1] = y_mm - kf->x[1];
    e[2] = kf_wrap180(heading_deg - kf->x[2]);

    float P3[3][3];
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) P3[i][j] = kf->P[i][j];

    float L[3][3];
    if (!kf_chol_factor(P3, 3, L)) return NAN;
    float sol[3];
    kf_chol_solve(L, 3, e, sol);
    const float nees = e[0] * sol[0] + e[1] * sol[1] + e[2] * sol[2];
    return isfinite(nees) ? nees : NAN;
}

// ══ 离线误差预算（阶段 0；设计期/主机工具）════════════════════════════
// 位置 2×2 协方差在参考航向 h 下的沿/横 3σ：
//   u = (cos h, sin h) 沿路径方向，n = (−sin h, cos h) 横向；
//   σ²_along = uᵀ·P_xy·u，σ²_cross = nᵀ·P_xy·n，3σ = 3·√max(0, σ²)。
static void kf_project_3sigma(const chassis_kf_t *kf, float heading_deg,
                              float *along_mm, float *cross_mm) {
    const float h = heading_deg * KF_DEG2RAD;
    const float ux = cosf(h), uy = sinf(h);
    const float nx = -uy, ny = ux;
    const float p00 = kf->P[0][0], p01 = kf->P[0][1], p11 = kf->P[1][1];
    float s_along = ux * ux * p00 + 2.0f * ux * uy * p01 + uy * uy * p11;
    float s_cross = nx * nx * p00 + 2.0f * nx * ny * p01 + ny * ny * p11;
    if (s_along < 0.0f) s_along = 0.0f;
    if (s_cross < 0.0f) s_cross = 0.0f;
    *along_mm = 3.0f * sqrtf(s_along);
    *cross_mm = 3.0f * sqrtf(s_cross);
}

// 沿计划传播协方差：名义轨迹由 Chassis_Path_At 的参考速度/航向/航向速率驱动，
// 与运行时同一 F/Q 逐拍 Predict（无测量）。航向与平移切线**解耦**（mecanum 蟹行 +
// 腿内转向），所以车体系位移必须由世界系速度按参考航向旋转得到：
//   dx_f = (vx·cos h + vy·sin h)·dt，dy_l = (−vx·sin h + vy·cos h)·dt；
// heading_rate 直接作为预测输入 rate。
// 输出：腿末沿/横 3σ 与全程最大横向 3σ（离线误差预算工具，不接控制、不参与判定）。
bool Chassis_KF_PlanBound(const chassis_path_t *plan,
                          const chassis_kf_params_t *params,
                          chassis_kf_bound_t *out) {
    if (!out) return false;
    out->nominal_dist_mm = 0.0f;
    out->end_sigma3_along_mm = 0.0f;
    out->end_sigma3_cross_mm = 0.0f;
    out->max_sigma3_cross_mm = 0.0f;
    if (!plan || !plan->built || plan->n_ph == 0) return false;
    const float total_s = plan->total_s;
    if (!(total_s > 0.0f) || !isfinite(total_s)) return false;

    chassis_kf_params_t defaults;
    const chassis_kf_params_t *use = params;
    if (!use) {                       // 未给参数 = 用 Config 宏的占位初值（离线工具便利）
        defaults = Chassis_KF_DefaultParams();
        use = &defaults;
    }

    chassis_kf_t kf;
    Chassis_KF_Init(&kf, use);
    kf.x[2] = plan->ph[0].h0_deg;     // 名义起点航向 = 计划首相位起始航向；位置取 (0,0)

    float dist_mm = 0.0f;
    float end_along = 0.0f, end_cross = 0.0f, max_cross = 0.0f;

    // 起点（P0）也计入全程最大横向：计划未动时的不确定度同样是预算的一部分。
    kf_project_3sigma(&kf, plan->ph[0].h0_deg, &end_along, &end_cross);
    max_cross = end_cross;

    float t_s = 0.0f;
    while (t_s < total_s) {
        float step_s = total_s - t_s;
        if (step_s > KF_PLAN_DT_S) step_s = KF_PLAN_DT_S;
        // 相位中点采样：速度/航向在一个控制拍内的变化用中点近似，避免边界抽样偏差。
        chassis_path_out_t o;
        Chassis_Path_At(plan, t_s + 0.5f * step_s, &o);
        const float v_mm_s = sqrtf(o.vx_field_mm_s * o.vx_field_mm_s +
                                   o.vy_field_mm_s * o.vy_field_mm_s);
        // 世界系速度 → 车体系位移（航向与切线解耦，不能假设只有前向分量）
        const float h_rad = o.heading_deg * KF_DEG2RAD;
        const float ch = cosf(h_rad), sh = sinf(h_rad);
        const float dx_f_mm = (o.vx_field_mm_s * ch + o.vy_field_mm_s * sh) * step_s;
        const float dy_l_mm = (-o.vx_field_mm_s * sh + o.vy_field_mm_s * ch) * step_s;
        Chassis_KF_Predict(&kf, dx_f_mm, dy_l_mm, o.heading_rate_dps, step_s);
        dist_mm += v_mm_s * step_s;
        kf_project_3sigma(&kf, o.heading_deg, &end_along, &end_cross);
        if (end_cross > max_cross) max_cross = end_cross;
        t_s += step_s;
    }

    out->nominal_dist_mm = dist_mm;
    out->end_sigma3_along_mm = end_along;
    out->end_sigma3_cross_mm = end_cross;
    out->max_sigma3_cross_mm = max_cross;
    return true;
}