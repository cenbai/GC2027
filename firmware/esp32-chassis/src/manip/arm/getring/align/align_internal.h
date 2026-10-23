#ifndef MANIP_ARM_ALIGN_INTERNAL_H
#define MANIP_ARM_ALIGN_INTERNAL_H

// ── align 内部共享面（只对本目录实现文件可见）────────────────────────────
// 职责：对齐上下文（一轮对中的全部中间量）与阶段函数的跨文件声明。
// 单位：结构里 u/v/w/h 是**像素**，psi_* 是**度**，毫米量用 _mm 后缀；
//       d_preset/coarse_d0/kd_prev_d 等仅作"下发命令的编码器口径"保存值。
// 依赖：align.h（对外类型，唯一定义）、ctrl.h、link/arm_cam.h、ring_geom.h（换算+常量）。
// 禁止：模块外 include 本头；本头不定义可变状态（只 extern），不 include 器件层头。

#include <stdint.h>
#include <math.h>
#include "chassis_config.h"

#include "link/arm_cam.h"
#include "manip/arm/ctrl/ctrl.h"
#include "manip/arm/getring/align/align.h"   // 对外状态/原因枚举与快照类型（唯一定义）
#include "manip/arm/getring/ring_geom.h"     // 半径↔读数换算 + 本域临时常量点

// 一轮对中的全部中间状态（单实例，定义在 align_core.cpp）。
// 只存"本轮的决策量"，不复制器件状态；器件状态一律现查 ctrl_*。
struct AlignContext {
    uint8_t state, reason, preset_step, hold, iters, n_rings, ring_no;
    uint16_t w_px, h_px, psi_cmds;
    float u, v, psi_deg;                    // 最近一帧的像素残差与转臂命令角（度）
    float psi_target_deg, psi_preset_deg;   // 本轮目标角 / 高侧预置角（度）
    int32_t d_preset;                       // 预置目标伸出读数；<=0 ⇒ 保持当前 d（"保半径"起对中）
    // 本轮期望平面半径（mm；<=0 不约束）。**唯一用途 = 最终验收基准**，
    // 不参与行进/入口准入（行进方向只由视觉残差决定）。
    float accept_radius_mm;
    bool  handoff;                          // 本轮是交接启动（指定目标角）：首个可信框一次性锁定
    bool  handoff_full_locked;              // 交接轮是否已锁到完整框（只升不降，避免被残框替换）
    int8_t psi_direction;
    uint8_t edge_sides, preset_retries;
    uint32_t t0, t_state, last_tick, command_ms, frame_id;
    bool have_target, target_edge, scale_ready;
    float cu, cv;                           // 最近目标框中心（px）
    bool psi_pending, psi_quick;
    uint8_t psi_stable;
    float stable_cu, stable_cv;
    uint32_t psi_ms, quiet_ms, bad_shape_ms, bad_rings_ms, drop_log_ms;
    bool preset_swing;
    // 预置②的**实测摆幅**（度）：③的观察窗按它取——大摆才需要等满观察窗。
    float preset_swing_deg;
    // 粗段实测割线：命令前后的 (ψ,u) 与当时的伸缩读数。
    float coarse_gain, coarse_u0, coarse_psi0; int32_t coarse_d0; bool coarse_have;
    int8_t ext_dir;                         // 伸缩轴上次运动方向（+1/-1/0=未知）：脉冲判换向
    uint8_t fine_d_n;                       // 本轮精修已发纵向脉冲数：空程只在第 1 条补偿
    float fine_horiz_u0;                    // 上一条水平步发出时的 |mu|（px）：停滞只按水平步判
    bool fine_horiz_pending;
    uint32_t bad_center_ms, fine_last_frame;
    uint32_t settle_frame0;                 // 进入 SETTLE 时刻的 frame_id（终态观察窗按新帧数计）
    uint8_t settle_bad_count;               // SETTLE 累计越带新帧数：离群帧不踢，反复越带及时复测
    uint16_t stream_wd_n;
    uint8_t stream_wd_phase;                // 断流重试边沿相位：0=该落 STANDBY、1=该回 PERIODIC
    uint32_t stream_wd_edge_ms;             // 落 STANDBY 的时刻（dwell 计时）
    uint32_t stream_retry_ms;
    float coarse_cf_u; bool coarse_cf_have;
    uint32_t psi_center_since;
    uint8_t psi_center_frames;
    uint8_t approach_phase, fine_n;
    bool psi_seen;                          // 转臂命令后是否已看到目标在正确方向上的位移
    float approach_goal;
    float fine_cu[ALIGN_FINE_BUF_N], fine_cv[ALIGN_FINE_BUF_N];   // 精修窗样本（px）
    float psi_window_u[ALIGN_PSI_WINDOW_CAP];                     // 转臂稳定窗样本（px）
    uint32_t psi_window_ms[ALIGN_PSI_WINDOW_CAP], psi_stable_since;
    uint8_t psi_window_n;
    uint32_t fine_since;
    bool fine_margin_ok;
    // 低位伸缩增益必须实测：该增益随高度强非线性（高位≈0.65px/mm，低位 2.5~3.9px/mm），
    // 按框宽线性外推会算大脉冲 ⇒ 每窗按"本窗 vs 上一窗"在线学。
    float kd_est, kd_prev_mv;
    int32_t kd_prev_d;
    bool kd_have_prev;
    uint8_t fine_stall;                     // 水平步连续无改善计数（只决定"该动谁"）
    bool verify_done;
    uint32_t verify_ms;
    uint8_t verify_frames;
    uint8_t verify_iter;                    // 到点复核追加修正次数（收敛式）
    float final_psi, final_d_mm;
    bool fine_d_pulse_active;
    uint8_t fine_d_no_prog;
    int32_t fine_d_pulse_start;
    // 顶到伸缩极限时的"径向探针"：往回收一段实测 Δv/Δd 标定 kd，之后 v 再大也能
    // 把环半径算准（kd 实测 2.6~3.9px/mm，不标定就没有精度）。只做一次。
    bool kd_probe_active, kd_probe_done;
    int32_t kd_probe_d0;
    float kd_probe_v0;
    uint32_t fine_drive_ms, fine_drive_dur_ms;   // 纵向脉冲：下发时刻与应走时长（ms）
    uint32_t fine_prev_t;                   // 上一个精修窗的时刻（诊断：打印窗间隔）
};

// 本轮结果的轨迹标识（由 align_start 写入，供 align_take_result 回带）
extern uint16_t s_track_id;
// 结果是否已被取走（取走后不再重复交付同一结果）
extern bool s_result_taken;

// 全局上下文与快照（定义在 align_core.cpp）
extern AlignContext s;
extern align_status_t s_pub;
extern arm_cam_item_t s_frame_items[ARM_CAM_MAX_ITEMS];
extern uint8_t s_frame_n;
extern uint32_t s_frame_age;
extern arm_cam_item_t s_acq_log[ALIGN_ACQ_LOG_N][ARM_CAM_MAX_ITEMS];
extern uint8_t s_acq_n[ALIGN_ACQ_LOG_N], s_acq_count;
extern uint32_t s_acq_age[ALIGN_ACQ_LOG_N];

// ── 编码器计数 ↔ mm（只在本文件族内使用）────────────────────────────────
// 视觉控制律内部按 counts 计算（与已实机验证的控制律逐字一致；改成 float 会改变判据行为），
// 但**对外接口只出现 mm**：进 ctrl 前换算、出 ctrl 后换算，单位转换点只在这两个函数。
// 两轴零点语义与 arm_pose_t 一致：counts 增大 = 下降（升降）/ 回缩（伸缩）。
static inline float align_lift_mm(int32_t counts) { return (float)counts / ARM_LIFT_COUNTS_PER_MM; }
static inline float align_ext_mm(int32_t counts)  { return (float)counts / ARM_EXTEND_COUNTS_PER_MM; }

// ── 跨文件函数（实现位置见注释）───────────────────────────────────────
// 启动/终止与状态派发（align.cpp）
bool align_start_at(float psi_target_deg, int32_t d_counts);
void align_publish(uint32_t now);
void align_finish(uint8_t reason);
void align_enter(uint8_t state);
void align_begin_verify(void);
void align_do_verify(uint32_t now);
void align_corrected_pose(float *psi_out, float *d_mm_out);

// 上下文/感知/运动原语（align_core.cpp）
float clampf(float v, float lo, float hi);
// 连续速度：axis 0=升降 1=伸缩（与 device 轴号一致），mm_s 符号同 counts（>0=下降/回缩）。
bool align_velocity(uint8_t axis, float mm_s);
void align_stop_velocity(void);          // 两轴一起退出连续速度（收尾/中止统一走这里）
bool align_lift_can_descend(void);
float align_k_psi_px_per_deg(void);
// 发一条转臂绝对角增量命令（度）。visual=true 表示命令后要等视觉观察窗。
bool align_command_psi_deg(float delta_deg, bool visual, bool quick = false);
bool align_psi_ready(uint32_t now);
bool align_shape_ok(uint16_t w_px, uint16_t h_px);
bool align_is_ring(const arm_cam_item_t &it);
bool align_read_target(void);
float align_coarse_u_band_px(void);
bool align_multi_persist(uint32_t now);
bool align_coarse_needed(void);
bool align_single_large(void);
bool align_centered(void);
bool align_drive_extend(float band_px, float gain = ARM_VIS_V_D_PER_PX);

// ── 期望半径带（**只做最终验收**，不做行进/入口否决）───────────────────
// 基准是该环的绝对期望半径 accept_radius_mm（由 getring 逐环给）。
// 半径带只能回答"最后交付的这个环对不对"，不能回答"能不能往那边走"：
// 行进方向由视觉残差决定（drive_extend / 精修），在行进段夹带会把
// "靠移动才能收敛到目标环"这一正常过程判死（成功轮次本来就在环3/环2 半径间穿越）。
static inline bool radius_band_on(void) {
    return s.accept_radius_mm > 0.0f && isfinite(s.accept_radius_mm);
}
// 观测推出的半径：当前伸缩读数 + 纵向残余 v 按 kd 折算。**判带必须用观测半径**：
// 只看读数会让裁决与视觉残差脱钩，等于没判。
static inline float align_radius_observed_mm(void) {
    const float d_mm = align_ext_mm(ctrl_axis_counts(ARM_AXIS_EXTEND));
    const float w = (float)s.w_px;
    if (w <= 1.0f) return ring_radius_mm(d_mm);      // 无框宽没法折算，退回读数
    const float kd = (s.kd_est > 1.0f) ? s.kd_est : ring_kd_px_per_mm(w);
    if (kd < 0.01f || !isfinite(kd)) return ring_radius_mm(d_mm);
    return ring_radius_mm(d_mm + s.v / kd);
}
// 观测到的环是否落在期望半径带内（带外 = 看到的不是想要的那个环）。
// **唯一调用点 = 到点复核的最终验收。**
static inline bool radius_observed_in_band(void) {
    if (!radius_band_on()) return true;
    return fabsf(align_radius_observed_mm() - s.accept_radius_mm) <= ARM_ALIGN_RADIUS_BAND_MM;
}

// 阶段入口（align.cpp 的 tick 派发）
void align_do_preset(uint32_t now);
void align_do_coarse(uint32_t now);
void align_do_descend(uint32_t now);
void align_do_fine(uint32_t now);
void align_do_settle(uint32_t now);

// 逼近/落点记录（粗段与精修共用）
bool align_begin_approach(float goal_deg);
float align_k_d_px_per_mm(void);
bool align_fine_extend_pulse(float mv_px);
bool align_fine_window_ok(float mu_px, float mv_px, float su_px, float sv_px);

#endif