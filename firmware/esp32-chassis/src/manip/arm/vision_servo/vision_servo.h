#ifndef MANIP_ARM_VISION_SERVO_H
#define MANIP_ARM_VISION_SERVO_H

// ── 公共二维视觉伺服纯控制律 ─────────────────────────────────────────
// 职责：统一残差→Δψ/Δd、粗段割线、kd 在线估计、观测窗与纵向脉冲；三环/原料共用。
// 边界：纯数值，不选目标、不读相机、不直接运动；时序和 ctrl 调用归 vision_servo_session。
// 禁止：不出现环号、物料框、升降位姿或编码器计数；不做累计时长/次数失败判据。
// 统一残差：err_u=target_u-tool_u、err_v=target_v-tool_v；
// 因而 Δψ=-err_u/kψ、Δd=+err_v/kd。公开接口只出现 px/deg/mm/ms。

#include <stdbool.h>
#include <stdint.h>
#include "chassis_config.h"

#ifdef __cplusplus
extern "C" {
#endif

// 在线增益的采信边界与学习速率（三环实机控制律的公共参数）。
#define ARM_VS_KD_MIN_PX_PER_MM          1.2f
#define ARM_VS_KD_MAX_PX_PER_MM          6.0f
#define ARM_VS_COARSE_LEARN_MIN_DEG      0.2f
#define ARM_VS_COARSE_MAX_COUPLE_MM      2.0f
#define ARM_VS_COARSE_SLOPE_MIN          1.0f
#define ARM_VS_COARSE_SLOPE_MAX          25.0f
#define ARM_VS_COARSE_LEARN_EMA          0.5f
#define ARM_VS_COARSE_DAMP_MEASURED      0.9f
// 首条实测 kd 直接采用（不做 EMA）的位移下限：位移太小信噪比不够，仍按 EMA 收敛。
#define ARM_VS_KD_REPLACE_MIN_MOVE_MM    5.0f
// 耦合步里有意义的伸缩分量下限（mm）：低于它就退回单轴路径，不为 0.1mm 走三轴位姿。
#define ARM_VS_COUPLED_MIN_D_MM          0.5f
// 精修转臂最小步长（× ARM_VIS_PSI_MIN_STEP_DEG 0.17°）= 0.34° → 改 6.0f = **1.02°**。
// 依据（2026-11-04 台架脉宽微步实测，观测构型 ψ=180°/d=80/z=100，0x2A 直控转臂脉宽）：
//   +4µs(0.54°) → 环心 u 无变化；+8µs(1.08°) → 仅 0.2°；+16µs(2.16°) → 1.15°；
//   同脉宽往返差 0.5~0.9°（回差）。⇒ 0.34° 步不产生位移，精修永远停在机械分辨率终止上。
#define ARM_VS_FINE_MIN_STEP_PWM         6.0f
#define ARM_VS_FINE_KD_MIN_MOVE_MM       0.5f
#define ARM_VS_FINE_KD_EMA               0.3f
#define ARM_VS_FINE_BUF_N                24
#define ARM_VS_KD_PROBE_MM               4.0f
#define ARM_VS_KD_PROBE_MIN_MM           1.0f
#define ARM_VS_FINE_WINDOW_SIGMA_TOL     1.5f
#define ARM_VS_SETTLE_MIN_FRAMES         4
#define ARM_VS_SETTLE_KICK_FRAMES        8
#define ARM_VS_SETTLE_MIN_OBS_MS         800U
#define ARM_VS_COARSE_U_BAND_MIN_PX      2.0f
#define ARM_VS_POSE_PROBE_PSI_DEG        2.0f   // 无自然转臂运动时的一次位姿测量探针
#define ARM_VS_FINE_STALL_SAT            200
#define ARM_VS_FINE_D_PULSE_TAIL_MS      80U   // 脉冲定时后等电机斜坡收尾
#define ARM_VS_FINE_D_NOPROG_N           3      // 连续无位移脉冲数=真实故障，不是重试配额
#define ARM_VS_FINE_D_NOPROG_MM          (40.0f / ARM_EXTEND_COUNTS_PER_MM) // 实测 40 counts

typedef struct {
    float coarse_gain;       // 实测 ∂u/∂ψ；<=0 表示尚无有效割线
    float kd_est;            // 当前 |∂v/∂d| 估计
    float kd_prev_v;         // 上一有效窗的 err_v
    float kd_prev_d_mm;      // 上一有效窗的伸缩收回读数
    bool kd_have_prev;
} arm_vs_control_t;

typedef struct {
    float mean_u, mean_v;
    float sigma_u, sigma_v;
} arm_vs_window_t;

typedef struct {
    float signed_distance_mm; // + 回缩 / - 伸出
    float speed_mm_s;         // 正数
    uint32_t duration_ms;
} arm_vs_pulse_t;

// 三环与原料共有的目标位姿估计：当前命令位姿 + 本帧残余 / 实测局部增益。
// 成功只表示“可以交付目标位姿”，不要求机械臂已把像素残余闭环到零。
bool arm_vs_estimate_pose(float psi_now_deg, float d_now_mm,
                          float err_u_px, float err_v_px,
                          float kpsi_px_per_deg, float kd_px_per_mm,
                          float d_min_mm, float d_max_mm,
                          float *psi_out_deg, float *d_out_mm);

void arm_vs_control_reset(arm_vs_control_t *c, float initial_kd);

// 精修窗统计；n<1、空指针或非有限样本均拒绝。
bool arm_vs_window_stats(const float *u, const float *v, uint8_t n,
                         arm_vs_window_t *out);
bool arm_vs_window_ok(float mean_u, float mean_v, float sigma_u, float sigma_v,
                      float u_tol_px, float v_tol_px, float sigma_tol_px);

// 框宽尺度模型只由三环适配层传入；原料使用自己的固定初值，不套用环框宽。
float arm_vs_kpsi_by_width(float base_kpsi, float width_px, float cal_width_px);
float arm_vs_kd(const arm_vs_control_t *c, float model_kd);

// 粗段转臂割线：最小角增量、伸缩耦合排除、物理斜率带与 EMA。
void arm_vs_learn_coarse(arm_vs_control_t *c,
                         float before_err_u, float before_psi_deg, float before_d_mm,
                         float now_err_u, float now_psi_deg, float now_d_mm);
// 耦合步（转臂与伸缩同拍下发）的割线学习：只有 Δd 的采信门放宽到 couple_tol_mm，
// 最小角增量、物理斜率带 [SLOPE_MIN, SLOPE_MAX] 与 EMA 全部不变 —— 放宽的是"两轴同时动
// 过就不采信"，前提是 u 侧只归因于转臂变化、v 侧只归因于伸缩变化（调用方保证同拍同步）。
void arm_vs_learn_coarse_coupled(arm_vs_control_t *c,
                                 float before_err_u, float before_psi_deg, float before_d_mm,
                                 float now_err_u, float now_psi_deg, float now_d_mm,
                                 float couple_tol_mm);
float arm_vs_coarse_kpsi(const arm_vs_control_t *c, float model_kpsi);
float arm_vs_coarse_rotation_step(const arm_vs_control_t *c,
                                  float err_u_px, float model_kpsi);
// 同上，但"视野位移上限"由调用方给：原料要首步走满残余（大上限），三环沿用
// ARM_VIS_COARSE_MAX_PX。斜率夹持与符号完全相同，只有 lim 不同。
float arm_vs_coarse_rotation_step_px(const arm_vs_control_t *c, float err_u_px,
                                     float model_kpsi, float max_px);
// 再放开阻尼（damp<=0 = 自动：有实测割线 0.9、否则 0.7）。原料固定 ARM_RAW_COARSE_DAMP。
float arm_vs_coarse_rotation_step_px_damp(const arm_vs_control_t *c, float err_u_px,
                                          float model_kpsi, float max_px, float damp);

// 精修窗观测：用真实 Δv/Δd 更新 kd，再记录本窗供下一窗使用。
void arm_vs_observe_fine(arm_vs_control_t *c, float mean_err_v_px, float d_mm);
float arm_vs_fine_rotation_step(float err_u_px, float model_kpsi);
// 纵向脉冲的唯一实现：action_px 是进入动作的残差门，大残差门按 2×action 派生。
arm_vs_pulse_t arm_vs_extension_pulse_cfg(float mean_err_v_px, float kd_px_per_mm,
                                          float action_px, float slack_mm);
arm_vs_pulse_t arm_vs_extension_pulse(float mean_err_v_px, float kd_px_per_mm,
                                      bool compensate_slack);

#ifdef __cplusplus
}
#endif

#endif
