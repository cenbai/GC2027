#ifndef MANIP_ARM_ALIGN_INTERNAL_H
#define MANIP_ARM_ALIGN_INTERNAL_H

// ── 视觉伺服对中的**内部**共享面（不对模块外可见）────────────────────
// 目的：把原本 1200 行单文件里的 78 字段 AlignContext 与各阶段函数按职责
// 拆到 align_core / align_coarse / align_fine / align 四个文件。
// 模块外只能用 getring/align.h 的对外接口，不得 include 本头。

#include <stdint.h>
#include <math.h>
#include "chassis_config.h"

#include "link/arm_cam.h"
#include "manip/arm/ctrl/ctrl.h"
#include "manip/arm/getring/align/align.h"   // 对外状态/原因枚举与快照类型（唯一定义）
#include "manip/arm/getring/ring_geom.h"     // 半径↔伸缩读数唯一换算点（与 scan/getring 共用）

struct AlignContext {
    uint8_t state, reason, preset_step, hold, iters, n_rings, ring_no;
    uint16_t w_px, h_px, psi_cmds;
    float u, v, psi_deg;
    float psi_target_deg, psi_preset_deg;   // 本轮目标角/高侧预置角（运行期，可由 0x2E sub=3 指定）
    int32_t d_preset;                       // 本轮预置的目标伸出距离；<=0 ⇒ 保持当前 d（交接“保半径”起对中）
    // 本轮"期望平面半径带"（mm；<=0 不约束）。与 d_preset 语义正交：
    // d_preset 是预置运动命令；本字段是**最终验收判据**的基准（唯一用途），
    // 用来在交付前回答"我交付的这个环，半径对不对"（环3 R≈237 / 环2 R≈187，间距 50mm）。
    // 它**不参与行进/入口准入** —— 历史的执行夹带与带外超时出口已全部撤销。
    float accept_radius_mm;
    bool  handoff;                          // 本轮是“交接”启动（指定目标角）：首个可信框一次性锁定
    bool  handoff_full_locked;              // 交接轮是否已锁到过完整框（只升不降，避免被残框替换）
    int8_t psi_direction;
    uint8_t edge_sides, preset_retries;
    uint32_t t0, t_state, last_tick, command_ms, last_target_ms, frame_id;
    bool saw_frame, have_target, target_edge, scale_ready;
    float cu, cv;
    bool psi_pending, psi_quick;
    uint8_t psi_stable;
    float stable_cu, stable_cv;
    uint32_t psi_ms, quiet_ms, bad_shape_ms, fine_drive_ms, fine_drive_dur_ms, bad_rings_ms, drop_log_ms;
    bool preset_swing, fine_drive_cont;
    // 预置②的**实测摆幅**：③的观察窗按它取——大摆才需要等满 ARM_VIS_PSI_OBSERVE_MS，
    // 链条交接里多摆的那几度扫完即静止，等满只是每环白等 250ms。
    float preset_swing_deg;
    float coarse_gain, coarse_u0, coarse_psi0; int32_t coarse_d0; bool coarse_have;
    float fine_scan_dir, fine_mu_prev;   // 精修单向扫描：方向 + 上一窗 mu（判越零）
    // 换向回差的**轮内在线估计**：换向步落点 u1 = u0·(1−gt/g) − sign(u0)·gt·(b_used−b_true)，
    // 一次落点就能解出 (b_used−b_true)。先验偏大 ⇒ 每步都越零 ⇒ 每步都换向 ⇒ 极限环；
    // 先验偏小 ⇒ 首步欠冲不越零 ⇒ 后续同向续步（不付回差）一步到位。所以在线修正只往下调也安全。
    float fine_b_est, fine_step_mu, fine_step_psi0;
    bool fine_step_pending, fine_step_rev;
    float fine_prev_u;                   // （保留）上一窗 |mu|
    int8_t ext_dir;                      // 伸缩轴上一次运动方向（+1/-1/0=未知）：精修脉冲判换向
    uint8_t fine_d_n;                    // 本轮精修已发的纵向脉冲数：空程只在第 1 条补偿
    bool fine_step_stale;                // 上一条水平步之后插过纵向脉冲：其落点不能用于"是否有效"判据
    float fine_step_b;                   // 上一条水平步里含的回差量：只有 >0 的步才能反解 b
    float psi_run;                       // 精修段本轮同向命令的累积角度：剩余回差 = max(b−psi_run,0)
    uint32_t fine_prev_t;                // 上一个精修窗的时刻：打印 dt，量化每窗实际耗时
    float fine_step_run;                 // 发该步之前已累积的同向命令：反解 b 要用
    float fine_horiz_u0;                 // 上一条水平步发出时的 |mu|：停滞只按水平步判
    bool fine_horiz_pending;
    uint32_t bad_center_ms, fine_last_frame;
    uint8_t settle_bad_count;             // SETTLE累计越带新帧数；离群帧不踢，反复越带及时复测
    uint16_t stream_wd_n;
    uint8_t stream_wd_phase;   // 断流重试的边沿相位：0=该落 STANDBY、1=该回 PERIODIC
    uint32_t stream_wd_edge_ms; // 落 STANDBY 的时刻（dwell 计时）
    uint32_t stream_retry_ms;
    float coarse_cf_u; bool coarse_cf_have;
    uint32_t psi_center_since;
    uint8_t psi_center_frames;
    uint8_t approach_phase, fine_n;
    bool fine_normalized, psi_seen;
    float approach_goal;
    // 逼近前的"稳定参考点"：用预置段实测的增益把这段修正算准（模型增益run-to-run差40%）。
    float approach_u0, approach_psi0;
    uint8_t land_n;
    float land_deg[12],land_u[12];
    uint16_t land_samples[12];
    float fine_cu[24], fine_cv[24];
    float psi_window_u[64];
    uint32_t psi_window_ms[64],psi_stable_since;
    uint8_t psi_window_n;
    uint32_t fine_since;
    bool fine_margin_ok;
    // 低位伸缩增益必须实测：B01在w=133测0.65px/mm，w≈220实测2.5..2.9px/mm（差4倍），
    // 按框宽线性外推会算大2.5倍脉冲 ⇒ 每次都在目标两侧来回。这里按"本窗vs上一窗"在线学。
    float kd_est, kd_prev_mv;
    int32_t kd_prev_d;
    bool kd_have_prev;
    // 落点不再改善 ⇒ 已到转臂分辨率/回差极限：停在验收带内交SETTLE，不再空转逼近（t68共10段）。
    float fine_best_u;
    uint8_t fine_stall;
    bool fine_seen_u;
    // 伸缩脉冲"有驱动无进展"检测：脉冲走完后位置没变 ⇒ 软限位/丢帧/堵转，
    // 连续 N 次如实失败（真实故障允许终止，不能无限空转 —— 实测曾卡 4 分钟）。
    bool verify_cmd_sent, verify_done;
    uint32_t verify_ms;
    uint8_t verify_frames;
    uint8_t verify_iter;      // 到点复核追加修正次数（收敛式，上限 2）
    float final_psi, final_d_mm;
    bool fine_d_pulse_active;
    uint8_t fine_d_no_prog;
    int32_t fine_d_pulse_start;
    // 顶到伸缩极限时的"径向探针"：往回收 4mm 实测 Δv/Δd 标定 kd，
    // 之后 v 再大也能把环半径算准（kd 实测 2.6~3.9px/mm，不标定就没有精度）。
    bool kd_probe_active, kd_probe_done;
    int32_t kd_probe_d0;
    float kd_probe_v0;
};

// 本轮结果的轨迹标识（由 getring 在启动时写入，供结果回带）
extern uint16_t s_track_id;
// 结果是否已被取走（取走后不再重复交付同一结果）
extern bool s_result_taken;

// 全局上下文与状态（定义在 align_core.cpp）
extern AlignContext s;
extern align_status_t s_pub;
extern arm_cam_item_t s_frame_items[ARM_CAM_MAX_ITEMS];
extern uint8_t s_frame_n;
extern uint32_t s_frame_age;
extern arm_cam_item_t s_acq_log[12][ARM_CAM_MAX_ITEMS];
extern uint8_t s_acq_n[12], s_acq_count;
extern uint32_t s_acq_age[12];

// ── 编码器计数 ↔ mm（只在本文件族内使用）──────────────────────────
// 视觉控制律内部按 counts 计算（与已实机验证的旧实现逐字一致），但**对外接口
// 只出现 mm**：进 ctrl 前换算、出 ctrl 后换算，单位转换点集中在这两个函数里。
// 两轴零点语义与 arm_pose_t 一致：counts 增大 = 下降（升降）/ 回缩（伸缩）。
static inline float align_lift_mm(int32_t counts) {
    return (float)counts / ARM_LIFT_COUNTS_PER_MM;
}
static inline float align_ext_mm(int32_t counts) {
    return (float)counts / ARM_EXTEND_COUNTS_PER_MM;
}

// ── 跨文件函数声明（原为 static，跨文件使用后去掉 static）──
bool align_start_at(float psi_target_deg, int32_t d_counts);
float clampf(float v, float lo, float hi);
void publish(uint32_t now);
void stop_velocity(void);
void finish(uint8_t reason);
void enter(uint8_t state);
bool velocity(uint8_t axis, float mm_s);
bool lift_can_descend(void);
float k_psi(void);
bool command_psi(float delta, bool visual, bool quick = false);
bool psi_ready(uint32_t now);
bool shape_ok(uint16_t w, uint16_t h);
bool is_ring(const arm_cam_item_t &it);
bool read_target(void);
float coarse_u_band(void);
bool multi_persist(uint32_t now);
bool coarse_needed(void);
bool single_large(void);
bool centered(void);
bool drive_extend(float band, float gain = ARM_VIS_V_D_PER_PX);

// ── 期望半径带（**只做最终验收**，不做行进/入口否决）─────────────────
// 基准是该环的绝对期望半径 accept_radius_mm（由 getring 逐环给）。
// 演进史（务必理解为什么只剩"验收"这一处）：
//   · 最初在 single_large()/drive_extend()/旁路①②③/精修脉冲/贴边回收 六处都夹，
//     实测把对中冻死：成功轮次的 align 本来就在 d≈44（R≈237 环3）↔ d≈99（R≈187
//     环2）之间来回穿越，而夹带按方向禁止这段穿越（d 与 R 反相），d 被冻在带边界，
//     每拍 velocity(EXTEND,0)，2.4s 后 MOVE_FAIL。
//   · 结论：**半径带只能回答"最后交付的这个环对不对"，不能回答"能不能往那边走"。**
//     行进方向由视觉残差决定（drive_extend/fine 那一套），半径只在验收定夺。
static inline bool radius_band_on(void) {
    return s.accept_radius_mm > 0.0f && isfinite(s.accept_radius_mm);
}
// 观测推出的半径：当前伸缩读数 + 纵向残余 v 按 kd 折算。换算本体在 ring_geom.h，
// 这里只提供服务给验收判据。**判带必须用观测半径而不是当前读数**：若只看读数，
// 裁决与视觉残差脱钩，等于没判。
static inline float align_radius_observed_mm(void) {
    const float d_mm = align_ext_mm(ctrl_axis_counts(ARM_AXIS_EXTEND));
    const float w = (float)s.w_px;
    if (w <= 1.0f) return ring_radius_mm(d_mm);      // 无框宽就没法折算，退回读数
    const float kd = (s.kd_est > 1.0f) ? s.kd_est : ring_kd_px_per_mm(w);
    if (kd < 0.01f || !isfinite(kd)) return ring_radius_mm(d_mm);
    return ring_radius_mm(d_mm + s.v / kd);
}
// 观测到的那个环是否落在该环的期望半径带内（带外 = 看到的不是想要的那个环）。
// **唯一调用点 = do_verify 的最终验收。**
static inline bool radius_observed_in_band(void) {
    if (!radius_band_on()) return true;
    return fabsf(align_radius_observed_mm() - s.accept_radius_mm) <= ARM_ALIGN_RADIUS_BAND_MM;
}

// 阶段入口（align.cpp 的 tick 派发）
void do_preset(uint32_t now);
void do_coarse(uint32_t now);
void do_descend(uint32_t now);
void do_fine(uint32_t now);
void do_settle(uint32_t now);
void align_begin_verify(void);
void do_verify(uint32_t now);
void align_corrected_pose(float *psi_out, float *d_mm_out);
// 逼近/落点记录（coarse 与 fine 共用）
bool begin_approach(float goal);

// 精修段内部（被 begin_approach / do_coarse 使用）
float k_d_px_per_mm(void);
bool fine_drive_extend(float mv);
bool fine_window_ok(float mu, float mv, float su, float sv);
void record_landing(float mu);
float learned_gain_psi(void);
float gain_psi_use(void);
float psi_goal_from_records(float mu);

#endif
