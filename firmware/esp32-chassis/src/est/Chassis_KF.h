#ifndef EST_CHASSIS_KF_H
#define EST_CHASSIS_KF_H

#include <stdbool.h>
#include <stdint.h>

// ══ 航向误差估计：EKF 核心（估计层：Map 同步预测 + 站点视觉航向量测；**不接入控制修正、不调参**）══
// 为什么有它：底盘航向 = 纯陀螺 Z 轴积分（开机零偏窗给初值 + 在线微调），腿内没有绝对航向
// 参考时物理零偏/标度误差只能靠站点视觉航向量测（0x17 三环线角）观测；KF 把"零偏残差"作为
// 可观测状态，每拍如实给出航向方差，供一致性诊断（NEES）与实测标定使用。
// 依据 docs/底盘固件架构与编码规范.md §十三 与 docs/KF航向量测口径决策.md。
//
// 状态 x = [heading_deg, gyro_bias_dps]
//   heading_deg：车头场地视觉角（0=东 90=南 180=西 270=北；误差按 wrap180 处理）；
//   gyro_bias_dps：陀螺零偏残差（"视觉航向变化率"口径，加到 rate 上的系统性误差）。
//   为什么把 bias 放状态里：腿内没有绝对航向参考时它不可观测；只有站点视觉给绝对航向量测时，
//   bias 才被观测到（KF 不产生信息，只能如实给出越漂越大的协方差）。
//   位置不在本估计器内：场地系位姿由 Map 的 20ms 里程计积分唯一维护；重锚（0x06/0x16）直接
//   重播种 Map 位置，KF 只保留航向/零偏两个分量（位置预测/位置量测不在估计层）。
//
// 预测（每拍，控制输入 = 陀螺航向变化率）：
//   θ⁻ = wrap180(θ + (rate_meas − bias)·dt)
//   P⁻ = F·P·Fᵀ + Q(dt)，F = [[1, −dt], [0, 1]]（航向行依赖零偏；零偏自身随机游走）
//   Q 对角：Q_θθ = q_heading·dt + (Δh·q_scale)²（陀螺噪声 + 标度误差随转角放大），
//           Q_bb = q_bias·dt；数值全部来自调用方给的 params，本模块不调参。
//
// 量测更新（站点视觉，只观测航向）：
//   ν = wrap180(z − θ⁻)，S = P_θθ⁻ + R_head，K = P⁻·Hᵀ/S
//   x⁺ = x⁻ + K·ν；P⁺ = (I−K·H)·P⁻·(I−K·H)ᵀ + K·R·Kᵀ（Joseph，对任意 K 保持对称半正定）
//
// 接线边界（规范 §十三）：
//   · 已接估计层：Map 的 20ms 位姿任务同步调用 Predict（同一份航向增量）；
//     0x17 三环航向量测成功后的纯量测调用 UpdateHeading（不改位姿/基准）；
//     0x06/0x16 重锚调用 Reset（只重播航向，零偏残差保留）；IMU 软件零偏换值调用 ResetBias；
//     0x18 转向误差量测用 NEES_Heading 做一致性诊断（只读，不作判据）；
//   · 不接入控制修正：底盘执行仍是纯前馈，没有"有界修正"（v_cmd = 名义 + 修正）这一段；
//   · 不做任何"是否到位/是否失败/是否放弃"判断（EST_MOD 只估计，不决策）；
//   · 不做视觉像素→场地坐标的几何换算（属站点/视觉域）。
//
// 纯逻辑模块：不依赖 Arduino/FreeRTOS/Map/Imu/Chassis_Path；无全局状态，可在主机编译测试。

#define CHASSIS_KF_N 2   // 状态维数：[heading_deg, gyro_bias_dps]

typedef struct {
    // ── 过程噪声（按"每单位量"给密度，逐拍乘实际增量）────────────────────
    float q_heading_deg2_per_s;   // 航向随机游走（陀螺噪声）: var += q·dt
    float q_scale;                // 航向标度误差 1σ（无量纲）: var += (Δh·q_scale)²
    float q_bias_dps2_per_s;      // 陀螺零偏随机游走: var += q·dt
    // ── 站点视觉航向量测噪声 ─────────────────────────────────────────
    float r_station_heading_deg2; // 航向量测方差（deg²）
    // ── 初始协方差（上电/0x06 重播种后）──────────────────────────────
    float p0_heading_deg2;
    float p0_bias_dps2;
} chassis_kf_params_t;

typedef struct {
    chassis_kf_params_t params;             // 当前参数（Init/SetParams 拷入；唯一参数源是 Config 宏）
    float x[CHASSIS_KF_N];                  // 状态估计：[heading_deg, gyro_bias_dps]
    float P[CHASSIS_KF_N][CHASSIS_KF_N];    // 协方差（对称）
    uint32_t n_predict;                     // 预测次数（诊断）
    // 最近一次航向量测更新的诊断量（离线一致性/NEES 用；无更新时 valid=false）。
    // ν = wrap180(z − θ⁻)（deg）；S = P_θθ⁻ + R_head（deg²，1 自由度）。
    bool  innovation_valid;
    float innovation;
    float S;
} chassis_kf_t;

// 默认参数：从 Chassis_Config.h 的 KF_* 宏生成（唯一参数源）。
chassis_kf_params_t Chassis_KF_DefaultParams(void);

// 初始化：状态清零（heading/bias=0），P=diag(p0_heading, p0_bias)，参数拷入
// （NULL = 全零参数，仅用于纯数学测试）。
void Chassis_KF_Init(chassis_kf_t *kf, const chassis_kf_params_t *params);
// 参数原地更新（调试入口）；不改变当前状态与协方差。
void Chassis_KF_SetParams(chassis_kf_t *kf, const chassis_kf_params_t *params);

// 重锚（0x06 标定/0x16 站点重播种）：航向置为给定值（wrap180）且 P_θθ 回 P0；
// **零偏状态保留**（零偏只能由绝对航向量测间接观测，而重锚正是量测到来的时刻；
// 清掉 = 刚拿到信息就抹掉）。零偏协方差同样保留，航向↔零偏交叉项随 P 重建归零。
// n_predict 是累计诊断计数，不随重锚清零。
void Chassis_KF_Reset(chassis_kf_t *kf, float heading_deg);

// 零偏残差归零：x[bias]=0、P 的零偏行列回 P0 对角、交叉项清零。
// 调用时机 = IMU 软件零偏重采完成（Imu_BiasGeneration 变化）。本状态是"软件零偏之后的残差"，
// 上游刚换了权威值，残差必须从 0 重新开始（同一物理量只允许一个权威）。
void Chassis_KF_ResetBias(chassis_kf_t *kf);

// 预测一拍：rate_dps = 视觉航向变化率(deg/s，即 d(heading)/dt；与 IMU 的 ω_ccw 差一个
// 负号，接线时由采集层换算并对拍）；dt_s > 0；dt_s<=0 直接返回（不推进）。
// 契约：调用方保证输入为有限值（NaN/Inf 是上游 bug，本模块不加运行时门去掩盖）。
void Chassis_KF_Predict(chassis_kf_t *kf, float rate_dps, float dt_s);

// 站点视觉航向量测更新：场地系绝对航向观测（0x17 三环线角）。返回 false = 数值退化
// （创新方差不可用：S 非正/非有限）——此时不更新、状态与协方差保持不变，创新诊断清空
// （调用方如实报"未更新"）。
bool Chassis_KF_UpdateHeading(chassis_kf_t *kf, float heading_deg);

// 最近一次航向量测诊断（ν 与 S）；无更新返回 false。供 1Hz 日志/离线一致性监测。
bool Chassis_KF_LastInnovation(const chassis_kf_t *kf, float *nu, float *S);

// NEES = ν²/P_θθ（1 自由度；ν = wrap180(truth − est)）。
// 离线一致性实验用：无偏模型下 mean(NEES) ≈ 1（1 自由度 χ² 的期望）。
// P_θθ 数值退化时返回 NAN（调用方据此判定样本不可用）。
float Chassis_KF_NEES_Heading(const chassis_kf_t *kf, float heading_deg);

#endif // EST_CHASSIS_KF_H
