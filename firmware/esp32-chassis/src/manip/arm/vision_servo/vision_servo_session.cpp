// ── 公共二维视觉伺服会话：已选目标 → 转臂/伸缩闭环 → 稳定结果 ─────────────
// 职责：拥有 COARSE/FINE/SETTLE、新帧/TTL/断流、命令后机械响应窗、在线增益和 STOP 收尾。
// 单位：px / 度 / mm / mm·s⁻¹ / ms；不出现升降位姿或编码器计数，运动只经 ctrl。
// 依赖：vision_servo.h（纯控制律）、ctrl.h（唯一运动入口）、link/arm_cam.h（已选观测）。
// 禁止：不选环/不选料、不做环半径验收、不驱动升降、不设累计时长/次数失败门。
#include "manip/arm/vision_servo/vision_servo_session.h"
#include "manip/arm/vision_servo/vision_servo.h"

#include <Arduino.h>
#include <math.h>
#include <string.h>
#include "chassis_config.h"
#include "link/usb_tx.h"
#include "manip/arm/arm.h"
#include "manip/arm/arm_reach.h"   // 可达带唯一口径（本层的伸缩夹紧与它同源）
#include "manip/arm/ctrl/ctrl.h"

#define VS_FINE_BUF_N ARM_VS_FINE_BUF_N
#define VS_KD_PROBE_MM ARM_VS_KD_PROBE_MM
#define VS_KD_PROBE_MIN_MM ARM_VS_KD_PROBE_MIN_MM
#define VS_FINE_WINDOW_SIGMA_TOL ARM_VS_FINE_WINDOW_SIGMA_TOL
#define VS_FINE_KD_MIN_MOVE_MM ARM_VS_FINE_KD_MIN_MOVE_MM
#define VS_FINE_KD_EMA ARM_VS_FINE_KD_EMA
#define VS_SETTLE_MIN_FRAMES ARM_VS_SETTLE_MIN_FRAMES
#define VS_SETTLE_KICK_FRAMES ARM_VS_SETTLE_KICK_FRAMES
#define VS_SETTLE_MIN_OBS_MS ARM_VS_SETTLE_MIN_OBS_MS
#define VS_COARSE_U_BAND_MIN_PX ARM_VS_COARSE_U_BAND_MIN_PX
#define VS_POSE_PROBE_PSI_DEG ARM_VS_POSE_PROBE_PSI_DEG
#define VS_FINE_STALL_SAT ARM_VS_FINE_STALL_SAT
#define VS_FINE_D_PULSE_TAIL_MS ARM_VS_FINE_D_PULSE_TAIL_MS
#define VS_FINE_D_NOPROG_N ARM_VS_FINE_D_NOPROG_N
#define VS_FINE_D_NOPROG_MM ARM_VS_FINE_D_NOPROG_MM

struct VisionServo {
    vision_servo_config_t cfg;       // 任务适配层给的门限/增益；不含环号或物料语义
    vision_servo_observation_t obs;  // 本帧已选目标（px 与质量标志）
    arm_vs_control_t visual;         // 公共粗段割线与增益学习状态
    uint8_t phase, result;           // 会话阶段 / 结束原因（POSE_READY/STOPPED/…）
    bool acquire_seen, scale_ready;  // 首帧已见 / 环已达到可测尺度
    float err_u, err_v, kd_est;      // 统一残差 target-tool；kd 为低位在线估计
    uint32_t t0, t_state, last_tick, frame_id, frame_age;
    bool have_frame;                 // 至少消费过一帧，用于跳帧连续性判断
    uint32_t stream_retry_ms, stream_edge_ms; // 断流重试与 STANDBY 边沿时刻
    uint16_t stream_wd_n, iters;     // 断流重试次数 / 已下发修正数（只遥测）
    uint8_t stream_wd_phase;         // 0=正常；1=已落 STANDBY 等 dwell
    bool psi_pending;                // 已发转臂命令，必须等机械响应窗
    float psi_step_cmd;              // 上一条转臂修正的步长（度；机械分辨率终止判据用）
    bool  u_res_limited;             // 转臂已判到机械分辨率：u 轴按"已达极限"处理（只对三环）
    uint32_t psi_ms;                 // 转臂命令时刻
    // 粗段学习只在“单轴变化、伸缩未耦合”时采信；命令前后各留锚点。
    float coarse_u0, coarse_psi0, coarse_d0, coarse_v0, coarse_ext_d0;
    bool coarse_have, coarse_cf_have, coarse_ext_have;
    bool kd_measured;                  // 位姿估计所需的伸缩实测增益
    bool clean_gain_valid;             // 已从"目标没动过"的样本学出 kψ（交付只认这一条）
    float coarse_cf_u;
    int8_t coarse_ext_dir;             // 连续伸缩割线方向；换向后重新锚定
    bool ext_absolute_pending;       // 已发伸缩绝对位置，等轴忙与静默
    uint32_t ext_command_ms;
    int8_t ext_dir;                  // 最近一次伸缩命令方向，用于一次空程补偿
    uint8_t fine_d_n;                // 精修纵向脉冲计数（首条才补空程）
    // 精修窗只按独立新帧累积；同一帧重复计入不增加信息。
    float fine_cu[VS_FINE_BUF_N], fine_cv[VS_FINE_BUF_N];
    uint8_t fine_n;
    uint32_t fine_since, fine_last_frame, quiet_ms;
    bool fine_margin_ok;             // 本窗均值+σ进带；不是最终验收
    // kd 在线学习：只有两窗之间确实发生足够伸缩位移才采信 Δv/Δd。
    float kd_prev_v, kd_prev_d;
    bool kd_have_prev;
    float fine_horiz_u0;             // 上一条水平步前的 |u|
    bool fine_horiz_pending;
    uint8_t fine_stall;              // 连续无改善计数，只用于判“该动谁”
    // 纵向脉冲：有界速度、定时停车重测；连续速度不会自己停。
    bool pulse_active;
    uint32_t pulse_ms, pulse_dur_ms;
    float pulse_start_mm;             // 脉冲起点，用于“有驱动无进展”真实故障判据
    uint8_t pulse_noprog;             // 连续无位移脉冲数（脉冲走完才检查）
    // 终态：单帧出带只记账，持续越带才踢回精修，避免 FINE↔SETTLE 互踢。
    uint32_t settle_frame0, bad_center_ms, bad_rings_ms;
    uint8_t settle_bad_count, hold;
    // 「无目标」事实出口：连续 N 个独立新帧零候选（空白视野）⇒ 如实结束会话（仅三环会话）。
    uint16_t no_target_n;
    // 顶到伸缩极限时的 radial 探针：只在 ring 模式采信一次，不用于原料反算交付。
    bool kd_probe_active, kd_probe_done;
    float kd_probe_d0, kd_probe_v0;
};
static VisionServo s;
static arm_cam_item_t s_items[ARM_CAM_MAX_ITEMS];

static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
// 伸缩可执行带 = 唯一口径 arm_raws_reach_band()（含伺服速度余量，见 arm_reach.h）。
// 本层不再自己维护 min/max/margin 三个数：以前那三行是第二套口径，与任务侧
// [0,144.25] 的判定对不上，会出现"任务说能到、伺服夹到端点停住"。
static arm_reach_band_t s_band_cache;
static const arm_reach_band_t &reach_band(void) {
    arm_raws_reach_band(&s_band_cache);
    return s_band_cache;
}
static float ext_min_mm(void) { return reach_band().d_lo_mm; }
static float ext_max_mm(void) { return reach_band().d_hi_mm; }
// 环框宽随高度变化，kψ 必须按当前框宽缩放；原料框物理尺寸不同，配置 false 用固定初值。
static float width_model(void) {
    return s.cfg.width_gain_model
        ? arm_vs_kpsi_by_width(s.cfg.initial_kpsi_px_per_deg, s.obs.w_px, ARM_VIS_CAL_W_PX)
        : s.cfg.initial_kpsi_px_per_deg;
}
static float model_kpsi(void) {
    return arm_vs_coarse_kpsi(&s.visual, width_model());
}
static bool centered_value(float u, float v) {
    if (s.cfg.euclidean_final) {
        const float r = s.cfg.final_euclidean_px;
        return u * u + v * v <= r * r;
    }
    return fabsf(u) <= s.cfg.final_u_px && fabsf(v) <= s.cfg.final_v_px;
}
// 机械分辨率已到（且残余仍在可信带内）时，u 轴按"已达极限"处理：否则 SETTLE 判 !centered()
// 会把人踢回 FINE，形成 FINE↔SETTLE 死循环。残余超过 ARM_VIS_PSI_RES_MAX_PX 时不放过。
static bool centered(void) {
    const bool ignore_u = (s.cfg.ring_stages || s.cfg.res_limited_exit) && s.u_res_limited &&
                          fabsf(s.err_u) <= ARM_VIS_PSI_RES_MAX_PX;
    return centered_value(ignore_u ? 0.0f : s.err_u, s.err_v);
}
// 画内余量：框中心相对工具轴的允许偏移。2px 下限只是退化保护（框比画幅还大时
// 不返回负数），不是第二个判据。
static float frame_limit(float tool_px, float size_px, float span_px) {
    const float half = 0.5f * size_px;
    const float margin = ARM_VIS_EDGE_MARGIN_PX;
    const float lim = fminf(tool_px - half - margin, span_px - tool_px - half - margin);
    return fmaxf(VS_COARSE_U_BAND_MIN_PX, lim);
}
// 目标宽（下降/尺度门的参照）：默认环目标宽，暂存区替代时由 align 切到物料框实测宽。
static float s_target_w_px = ARM_VIS_TARGET_W_PX;
void vision_servo_target_w_px_set(float w_px) {
    s_target_w_px = (isfinite(w_px) && w_px > 1.0f) ? w_px : ARM_VIS_TARGET_W_PX;
}
static float vs_target_w(void) { return s_target_w_px; }

float vision_servo_frame_u_limit_px(float w_px) {
    return frame_limit(s.cfg.tool_u_px, fmaxf(w_px, vs_target_w()), (float)ARM_VIS_IMAGE_W_PX);
}
float vision_servo_frame_v_limit_px(float h_px) {
    return frame_limit(s.cfg.tool_v_px, fmaxf(h_px, vs_target_w()), (float)ARM_VIS_IMAGE_H_PX);
}
// 粗修退出带 = min("够用"上限（策略）, 画内余量（几何）)。几何项在这里、折回判据在
// align 的下降段，两处**同一个函数**：折回必然让粗修判"需要动"，死区在构造上不存在。
static float coarse_u_band(void) {
    if (!s.cfg.ring_stages) return s.cfg.coarse_u_px;
    return fminf(ARM_VIS_COARSE_PX, vision_servo_frame_u_limit_px(s.obs.w_px));
}
// 粗修单步的视野位移上限：原料按 cfg 给大值（首步走满残余），三环沿用 ARM_VIS_COARSE_MAX_PX。
static float coarse_step_limit_px(void) {
    return (isfinite(s.cfg.coarse_max_px) && s.cfg.coarse_max_px > 0.0f)
               ? s.cfg.coarse_max_px : ARM_VIS_COARSE_MAX_PX;
}
// 粗修单步阻尼：cfg 给了就用它（原料 0.9），否则 0 = 控制律自动档（三环原行为）。
static float coarse_damp(void) {
    return (isfinite(s.cfg.coarse_damp) && s.cfg.coarse_damp > 0.0f) ? s.cfg.coarse_damp : 0.0f;
}
// 耦合步的 Δd 采信上限：默认与单轴同一个 2mm 耦合门，耦合步按 cfg 放宽。
static float coarse_couple_tol_mm(void) {
    if (!s.cfg.coupled_coarse) return 0.0f;   // 0 = 控制律内部取 ARM_VS_COARSE_MAX_COUPLE_MM
    return (isfinite(s.cfg.coarse_couple_mm) && s.cfg.coarse_couple_mm > 0.0f)
               ? s.cfg.coarse_couple_mm : ARM_VS_COARSE_MAX_COUPLE_MM;
}
// 三环专有：单环、无贴边、形状/尺度合格才算“可精修的大环”；原料单目标天然满足。
static bool single_large(void) {
    if (!s.cfg.ring_stages) return true;
    const float min_side = vs_target_w() * ARM_VIS_BOX_MIN_FRAC;
    return s.obs.target_count == 1 && s.obs.edge_sides == 0 && s.obs.shape_ok &&
        (s.scale_ready || s.obs.w_px >= vs_target_w() - ARM_VIS_RANGE_TOL_PX) &&
        s.obs.w_px >= min_side && s.obs.h_px >= min_side &&
        s.obs.w_px <= ARM_VIS_BOX_MAX_PX && s.obs.h_px <= ARM_VIS_BOX_MAX_PX;
}
static void clear_windows(bool keep_coarse_anchors = false) {
    s.u_res_limited = false;   // 观测窗重置 ⇒ "到极限"的判定作废，必须重新量一次
    s.hold = 0; s.fine_n = 0; s.fine_since = 0; s.fine_margin_ok = false;
    s.quiet_ms = 0; s.bad_center_ms = 0;
    // 跳帧/丢目标后的样本不再与上一条命令对应，禁止拿它做增益学习。
    // 原料仅因“停稳计时”暂不放行时，目标关联仍连续，保留运动前后锚点供位姿估计。
    if (!keep_coarse_anchors) { s.coarse_have = false; s.coarse_ext_have = false; }
    s.kd_have_prev = false; s.visual.kd_have_prev = false;
    if (s.phase == VISION_SERVO_SETTLE) s.t_state = millis();
}
static void release_extend(void) { ctrl_release_retract_velocity(); }
static void enter(uint8_t phase) {
    s.phase = phase; s.t_state = millis(); s.hold = 0; s.fine_n = 0; s.fine_since = 0;
    s.quiet_ms = 0; s.bad_center_ms = 0;
    if (phase != VISION_SERVO_SETTLE) s.fine_margin_ok = false;
    if (phase == VISION_SERVO_SETTLE) { s.settle_bad_count = 0; s.settle_frame0 = s.frame_id; }
}
// 唯一收尾口：先摘连续速度（不会自动停），非正常结果再停轴；相机回 STANDBY。
static void finish(uint8_t result) {
    release_extend();
    if (result != VISION_SERVO_POSE_READY) ctrl_stop();
    s.result = result;
    LOG.printf("[VS] 会话结束 result=%u u=%.2f v=%.2f kd=%.2f iters=%u elapsed=%lums t=%lums\n",
               (unsigned)result, (double)s.err_u, (double)s.err_v, (double)s.kd_est,
               (unsigned)s.iters, (unsigned long)(millis() - s.t0), (unsigned long)millis());
    s.phase = result == VISION_SERVO_POSE_READY ? VISION_SERVO_DONE : VISION_SERVO_FAILED;
    arm_cam_set_capture_mode(ARM_CAP_STANDBY);
}
// 外部收尾只用一次：ring 的 align_finish 把成功/故障/中止映射到同一结束语义。
void vision_servo_complete(vision_servo_result_t result) {
    if (result != VISION_SERVO_RUNNING && s.phase != VISION_SERVO_DONE && s.phase != VISION_SERVO_FAILED)
        finish(result);
}
void vision_servo_abort(void) { vision_servo_complete(VISION_SERVO_STOPPED); }
bool vision_servo_busy(void) {
    return s.phase != VISION_SERVO_IDLE && s.phase != VISION_SERVO_DONE && s.phase != VISION_SERVO_FAILED;
}
vision_servo_result_t vision_servo_result(void) { return (vision_servo_result_t)s.result; }
uint8_t vision_servo_phase(void) { return s.phase; }

// 启动一次会话：只接收已校准且器件在线；start_acquire 区分三环（首帧进粗修）与原料（直接粗修）。
// capture_already_running=true 表示预置阶段已开周期流，交接时不能再落 STANDBY 付重启延迟。
bool vision_servo_start(const vision_servo_config_t *config) {
    if (!config || !config->select || vision_servo_busy() || !ctrl_is_calibrated() || !ctrl_is_present() ||
        !isfinite(config->initial_kpsi_px_per_deg) || config->initial_kpsi_px_per_deg <= 0.0f ||
        !isfinite(config->initial_kd_px_per_mm) || config->initial_kd_px_per_mm <= 0.0f ||
        !isfinite(config->min_kd_px_per_mm) || !isfinite(config->max_kd_px_per_mm) ||
        config->min_kd_px_per_mm <= 0.0f ||
        config->min_kd_px_per_mm >= config->max_kd_px_per_mm) return false;
    ctrl_release_retract_velocity();
    memset(&s, 0, sizeof(s));
    s.cfg = *config;
    arm_vs_control_reset(&s.visual, config->initial_kd_px_per_mm);
    s.kd_est = config->initial_kd_px_per_mm;
    s.phase = config->start_acquire ? VISION_SERVO_ACQUIRE : VISION_SERVO_COARSE;
    s.result = VISION_SERVO_RUNNING;
    s.no_target_n = 0;
    s.t0 = s.t_state = s.stream_retry_ms = millis();
    s.frame_id = arm_cam_stats()->vision;
    if (!config->capture_already_running) arm_cam_set_capture_mode(ARM_CAP_PERIODIC);
    arm_cam_clear_queue();
    return true;
}
// 三环下降/排他或到点复核结束，交回公共二维闭环；reset 对应阶段的窗口再继续。
void vision_servo_resume_coarse(void) {
    if (s.phase != VISION_SERVO_EXTERNAL) return;
    s.scale_ready = false; s.coarse_cf_have = false; enter(VISION_SERVO_COARSE);
}
void vision_servo_resume_fine(void) {
    if (s.phase != VISION_SERVO_EXTERNAL) return;
    s.scale_ready = true; s.fine_stall = 0; s.fine_d_n = 0;
    s.bad_rings_ms = 0; enter(VISION_SERVO_FINE);
}
static bool at_limit(int dir) {
    const float d = ctrl_axis_mm(ARM_AXIS_EXTEND);
    // 端点判据 = 唯一口径的可执行带端点（带内就是追得动的范围，出带 = 到极限）。
    return dir > 0 ? d >= ext_max_mm() : d <= ext_min_mm();
}
static bool move_extend_velocity(float mm_s) {
    s.ext_dir = mm_s > 0.0f ? 1 : (mm_s < 0.0f ? -1 : s.ext_dir);
    if (ctrl_retract_velocity(mm_s)) return true;
    if (at_limit(mm_s > 0.0f ? 1 : -1)) return false;
    finish(VISION_SERVO_MOVE_FAIL); return false;
}
static bool command_psi(float delta_deg) {
    const float goal = ctrl_rotate_command_deg() + delta_deg;
    if (!ctrl_rotate_to_deg(goal)) {
        finish(goal < ARM_ROT_MIN_DEG || goal > ARM_ROT_SOFT_MAX_DEG
               ? VISION_SERVO_UNREACHABLE : VISION_SERVO_MOVE_FAIL);
        return false;
    }
    s.psi_pending = true; s.psi_ms = millis();
    s.psi_step_cmd = delta_deg;   // 机械分辨率终止判据要用"上一条命令有多大"
    LOG.printf("[VS] 转臂修正 u=%.2f step=%.3f goal=%.3f\n", (double)s.err_u, (double)delta_deg, (double)goal);
    if (s.iters < UINT16_MAX) ++s.iters;
    return true;
}
// 命令后机械响应门：转臂必须等 ARM_VIS_PSI_OBSERVE_MS（舵机机械响应实测，不是图像延迟），
// 伸缩绝对位置必须等轴不忙且过静默窗；否则会在同一批旧帧上重复下发同向步长。
static bool motion_ready(uint32_t now) {
    if (s.psi_pending) {
        if (ctrl_rotate_busy() || now - s.psi_ms < ARM_VIS_PSI_OBSERVE_MS) return false;
        s.psi_pending = false;
    }
    if (s.ext_absolute_pending) {
        if (ctrl_axis_busy(ARM_AXIS_EXTEND) || now - s.ext_command_ms < ARM_VIS_CMD_HOLD_MS) return false;
        s.ext_absolute_pending = false;
    }
    return true;
}
static void coarse_learn(void) {
    if (!s.coarse_have || s.psi_pending || s.ext_absolute_pending) return;
    s.coarse_have = false;   // 锚点一律清掉：不能用上一段的锚点配这一段
    // 割线可信度只用**物理斜率带**判，不用"目标是否自己动过"判：
    // 我们自己的每一步命令都会让目标在图像里跳一次（>56px 时整帧还会被判 reassociated），
    // 帧序上无法把"自己的位移"与"转盘转位"分开——按后者做门会把**所有**样本判脏
    // （主机回归实测：耦合步样本全丢 ⇒ coarse_gain 恒 0 ⇒ 每秒话白打两条测量探针、2° 步原地打转）。
    // 而转盘转位污染的样本（实测 kψ 2.67 / 真值 7.5）本来就落在物理带外，被下面这条门拒掉。
    if (!s.cfg.ring_stages) {
        const float dpsi = ctrl_rotate_command_deg() - s.coarse_psi0;
        if (fabsf(dpsi) >= ARM_VS_COARSE_LEARN_MIN_DEG) {
            const float g = (s.err_u - s.coarse_u0) / dpsi;
            const float model = width_model();
            if (!(g >= ARM_VIS_COARSE_GAIN_LO * model && g <= ARM_VIS_COARSE_GAIN_HI * model)) return;
        }
    }
    if (!s.cfg.ring_stages) {
        const float dpsi = ctrl_rotate_command_deg() - s.coarse_psi0;
        if (fabsf(dpsi) >= ARM_VS_COARSE_LEARN_MIN_DEG) {
            const float g = (s.err_u - s.coarse_u0) / dpsi;
            const float model = width_model();
            if (!(g >= ARM_VIS_COARSE_GAIN_LO * model && g <= ARM_VIS_COARSE_GAIN_HI * model)) return;
        }
    }
    // 耦合步的样本也必须能学 kψ：把"伸缩耦合"门放宽到单步伸缩限幅以上（斜率物理带不变）。
    arm_vs_learn_coarse_coupled(&s.visual, s.coarse_u0, s.coarse_psi0, s.coarse_d0,
                                s.err_u, ctrl_rotate_command_deg(), ctrl_axis_mm(ARM_AXIS_EXTEND),
                                coarse_couple_tol_mm());
    // 交付门只认这一条：脏样本学出来的 gain 不许进交付位姿（夹持带只兜底、不替代判据）。
    if (!s.cfg.ring_stages && s.visual.coarse_gain > 0.0f) s.clean_gain_valid = true;
}
// 伸缩割线只在“真实位移足够”时更新 kd；小于信噪比门或增益在采信带外保持上次估计。
static void coarse_learn_extension(void) {
    if (!s.coarse_ext_have || s.ext_absolute_pending) return;
    const float d_now = ctrl_axis_mm(ARM_AXIS_EXTEND);
    const float dd = d_now - s.coarse_ext_d0;
    // 连续速度下保留同一锚点累计真实位移；不能每帧因位移过小而重锚，否则永远学不到 kd。
    if (fabsf(dd) <= VS_FINE_KD_MIN_MOVE_MM) return;
    s.coarse_ext_have = false;
    const float kd = fabsf((s.err_v - s.coarse_v0) / dd);
    // 原料再用"模型 ±60%"的物理带卡一次：kd 初值 2.4、实测 1.76~4.49，带外样本（转盘位移
    // 混进 Δv 或顶到行程被夹住）不许直接进交付反算。三环沿用 cfg 的宽区间。
    const float kd_lo = s.cfg.ring_stages ? s.cfg.min_kd_px_per_mm
                                          : fmaxf(s.cfg.min_kd_px_per_mm, 0.6f * ARM_RAW_K_D_PX_PER_MM);
    const float kd_hi = s.cfg.ring_stages ? s.cfg.max_kd_px_per_mm
                                          : fminf(s.cfg.max_kd_px_per_mm, 1.6f * ARM_RAW_K_D_PX_PER_MM);
    if (kd > kd_lo && kd < kd_hi) {
        // 原料：首条足够大的实测割线直接采用（与两条测量探针同口径）。交付位姿在 1~2 次
        // 移动后就要用 kd 反算，从错误初值做 EMA 会把 d 打偏几十 mm；位移太小信噪比不够时
        // 仍按 EMA 收敛。三环保持 EMA（kd_first_replace=0）。
        if (s.cfg.kd_first_replace && !s.kd_measured && fabsf(dd) >= ARM_VS_KD_REPLACE_MIN_MOVE_MM) {
            s.kd_est = kd;
        } else {
            s.kd_est = clampf((1.0f - VS_FINE_KD_EMA) * s.kd_est + VS_FINE_KD_EMA * kd,
                              s.cfg.min_kd_px_per_mm, s.cfg.max_kd_px_per_mm);
        }
        s.kd_measured = true;
    }
}
static bool coarse_confirm(void) {
    if (s.cfg.absolute_coarse) return true;
    if (!s.coarse_cf_have) { s.coarse_cf_u = s.err_u; s.coarse_cf_have = true; return true; }
    if (fabsf(s.err_u - s.coarse_cf_u) > ARM_VIS_COARSE_JUMP_PX) {
        s.coarse_cf_u = s.err_u; return false;
    }
    s.coarse_cf_u = s.err_u; return true;
}
static bool multi_persist(uint32_t now) {
    if (single_large()) { s.bad_rings_ms = 0; return false; }
    if (s.bad_rings_ms == 0) s.bad_rings_ms = now;
    return now - s.bad_rings_ms > ARM_VIS_MULTI_HOLD_MS;
}
static void external_event(vision_servo_event_t event) {
    release_extend(); enter(VISION_SERVO_EXTERNAL);
    if (s.cfg.event) s.cfg.event(s.cfg.ctx, event);
}
// 到达行程端：三环在反算带内可继续精修并交付；原料必须真实进入抓取容差，否则不可达。
static bool limit_policy(void) {
    if (!s.cfg.ring_stages) { finish(VISION_SERVO_UNREACHABLE); return false; }
    if (fabsf(s.err_v) <= s.cfg.final_v_px) { vision_servo_resume_fine(); return false; }
    finish(VISION_SERVO_MOVE_FAIL); return false;
}
static void arm_coarse_sample(void) {
    s.coarse_u0 = s.err_u; s.coarse_psi0 = ctrl_rotate_command_deg();
    s.coarse_d0 = ctrl_axis_mm(ARM_AXIS_EXTEND); s.coarse_have = true;
}
// 三环触边恢复：贴边时先判断哪一轴能真正把目标拉回，单轴动作；原料无贴边语义。
static void do_edge(void) {
    // 贴边恢复优先于一切纵向/横向保视：先把下降段可能残留的升降连续速度摘掉，
    // 否则“进 COARSE 回收”和“升降还在走”会同时改变 v，回收方向被自己搅乱。
    ctrl_release_lower_velocity();
    const uint8_t e = s.obs.edge_sides;
    const bool left = e & ARM_CAM_IF_EDGE_LEFT, right = e & ARM_CAM_IF_EDGE_RIGHT;
    const bool top = e & ARM_CAM_IF_EDGE_TOP, bottom = e & ARM_CAM_IF_EDGE_BOTTOM;
    if ((left && right) || (top && bottom) || e == 0) { release_extend(); return; }
    const bool vert_ok = !(top || bottom) && fabsf(s.err_v) <= s.cfg.coarse_v_px;
    const bool do_h = (left || right) && vert_ok && (!(top || bottom) || fabsf(s.err_u) >= fabsf(s.err_v));
    if (do_h) {
        release_extend();
        float step = clampf(arm_vs_coarse_rotation_step(&s.visual, s.err_u, width_model()),
                            -s.cfg.coarse_max_psi_deg, s.cfg.coarse_max_psi_deg);
        const float minstep = right ? -ARM_VIS_PSI_EDGE_MIN_DEG : ARM_VIS_PSI_EDGE_MIN_DEG;
        if (fabsf(step) < fabsf(minstep)) step = minstep;
        arm_coarse_sample(); command_psi(step);
    } else {
        if (s.obs.shape_ok && fabsf(s.err_v) <= s.cfg.coarse_v_px) { release_extend(); return; }
        const float speed = fmaxf(fabsf(s.err_v) * ARM_VIS_V_D_PER_PX, ARM_VIS_EDGE_D_MM_S);
        move_extend_velocity(bottom ? speed : -speed);
    }
}
// 原料快速交付出口（在 COARSE 内，不等 FINE 的 6 帧窗）：已下发 ≥N 次修正、残余进入
// ARM_RAW_QUICK_* 带、且两轴的局部增益都已实测 ⇒ 直接交付"当前命令位姿 + 残余反算"。
// 为什么必须"先有实测增益"：交付位姿 = 当前位姿 + 残余/k，k 的误差直接变成落点误差。
// kd 初值 2.36 与在线实测 1.76~4.49 可差近一倍 ⇒ 50px 残余能变成 20mm 落点偏差，所以
// 增益未实测时只放过小到"模型误差 × 残余"可忽略的残余（ARM_RAW_MODEL_SAFE_*）；
// 否则本拍不进交付，让后面的修正步把增益量出来（或退回 FINE 的测量探针）。
static bool raw_quick_deliver(void) {
    const uint8_t need = s.cfg.deliver_after_iters;
    if (need == 0 || s.iters < need) return false;
    if (fabsf(s.err_u) > ARM_RAW_QUICK_U_PX || fabsf(s.err_v) > ARM_RAW_QUICK_V_PX) return false;
    // kψ 只能用"干净样本学出来的"割线（转盘在转时学歪的有会话实测偏到 2.67）；
    // 没有干净割线时只有残余小到"模型误差 × 残余"可忽略才用模型 7.0 交付。
    const bool kpsi_ok = s.clean_gain_valid || fabsf(s.err_u) <= ARM_RAW_MODEL_SAFE_U_PX;
    const bool kd_ok = s.kd_measured || fabsf(s.err_v) <= ARM_RAW_MODEL_SAFE_V_PX;
    if (!kpsi_ok || !kd_ok) return false;
    LOG.printf("[VS] 快速交付 u=%.2f v=%.2f kpsi=%.2f kd=%.2f(%s) iters=%u\n",
               (double)s.err_u, (double)s.err_v, (double)s.visual.coarse_gain, (double)s.kd_est,
               s.kd_measured ? "实测" : "模型", (unsigned)s.iters);
    return true;
}
// 耦合粗修：|u|、|v| 同时超带时，用一次 ctrl_pose_start 同时提交转臂目标角与伸缩目标读数，
// 运动耗时从"先伸缩再转臂"的 sum 变成 max（两个轴各自闭环，互不打断）。
// lower 传当前实测值：device 对"已在死区"的目标只补一条零速帧、不启动闭环
// （ctrl/device_motion.cpp:132-142），因此不会驱动升降，观测高度不变。
// 返回 true = 本拍走的是耦合路径（已下发，成败由结果决定）；false = 交给单轴原路径。
static bool do_coupled_coarse(uint32_t now) {
    // 升降轴在动（正常不会发生）就不提交三轴位姿：ctrl_pose_start 是"全有或全无"，
    // 任一轴忙会整条被拒，反而白丢这一次修正。
    if (ctrl_axis_busy(ARM_AXIS_LIFT)) return false;
    if (!(s.kd_est > 0.0f)) return false;
    const float psi_now = ctrl_rotate_command_deg();
    const float d_now = ctrl_axis_mm(ARM_AXIS_EXTEND);
    float step = clampf(arm_vs_coarse_rotation_step_px_damp(
                            &s.visual, s.err_u, width_model(),
                            coarse_step_limit_px(), coarse_damp()),
                        -s.cfg.coarse_max_psi_deg, s.cfg.coarse_max_psi_deg);
    if (fabsf(step) < ARM_VIS_PSI_MIN_STEP_DEG)
        step = s.err_u > 0.0f ? -ARM_VIS_PSI_MIN_STEP_DEG : ARM_VIS_PSI_MIN_STEP_DEG;
    // 伸缩单步：阻尼同 u 侧（原料 0.9），但限幅仍是 ARM_RAW_COARSE_MAX_D_STEP_MM ——
    // 伸缩行程有限（内/外端都要留余量），不跟着"走满残差"放大。
    const float dd = clampf(coarse_damp() * s.err_v / s.kd_est,
                            -s.cfg.coarse_max_d_mm, s.cfg.coarse_max_d_mm);
    // 安全边界（不放宽，只是先夹进唯一口径的可执行带 arm_raws_reach_band()）：
    // 转臂落在带内 ψ 量程、伸缩落在带内（已含伺服速度余量）；lower 保持当前实测值不动。
    // 夹到 0 步长的轴 ⇒ 本拍退回单轴路径。
    const float psi_goal = clampf(psi_now + step, reach_band().psi_lo_deg,
                                  reach_band().psi_hi_deg);
    const float d_goal = clampf(d_now + dd, ext_min_mm(), ext_max_mm());
    if (fabsf(psi_goal - psi_now) < ARM_VIS_PSI_MIN_STEP_DEG ||
        fabsf(d_goal - d_now) < ARM_VS_COUPLED_MIN_D_MM) return false;
    arm_pose_t pose = {};
    pose.rotate_cmd_deg = psi_goal;
    pose.retract_mm = d_goal;
    pose.lower_mm = ctrl_axis_mm(ARM_AXIS_LIFT);
    // 运动前后锚点（必须在命令前取）：u 侧只认转臂变化、v 侧只认伸缩变化；
    // 耦合步的 Δd 由 coarse_couple_tol_mm() 放行，斜率物理带不变。
    arm_coarse_sample();
    s.coarse_v0 = s.err_v; s.coarse_ext_d0 = d_now; s.coarse_ext_have = true;
    s.coarse_ext_dir = dd > 0.0f ? 1 : -1;
    s.coarse_cf_have = false;
    if (!ctrl_pose_start(&pose)) {
        finish(at_limit(dd > 0.0f ? 1 : -1) ? VISION_SERVO_UNREACHABLE : VISION_SERVO_MOVE_FAIL);
        return true;
    }
    // 两根轴都要等：motion_ready 用这两个 pending 分别核对 ctrl_rotate_busy() 与
    // ctrl_axis_busy(ARM_AXIS_EXTEND)（其余等待窗保持原样）。
    s.psi_pending = true; s.psi_ms = now; s.psi_step_cmd = psi_goal - psi_now;
    s.ext_absolute_pending = true; s.ext_command_ms = now; s.ext_dir = s.coarse_ext_dir;
    if (s.iters < UINT16_MAX) ++s.iters;
    LOG.printf("[VS] 耦合粗修 u=%.2f v=%.2f ⇒ ψ %.2f→%.2f d %.2f→%.2f（lower %.2f 不动）\n",
               (double)s.err_u, (double)s.err_v, (double)psi_now, (double)psi_goal,
               (double)d_now, (double)d_goal, (double)pose.lower_mm);
    return true;
}
// 粗段：每拍先等上一条命令的机械响应，再学习增益；单轴情形一次只动一根轴，避免 kψ/kd 相互污染；
// 耦合模式（原料）在两轴同时超带时一次提交三轴位姿。三环触边优先回收完整视野。
static void do_coarse(uint32_t now) {
    if (!motion_ready(now)) { release_extend(); return; }
    coarse_learn();
    coarse_learn_extension();
    // 原料快速交付：这一拍残余已经够交付（且两轴增益已实测）就直接收尾，不进 FINE/SETTLE ——
    // 否则 FINE 还要再攒 6 帧窗、并可能补打转臂/伸缩两条位姿测量探针。
    if (raw_quick_deliver()) { release_extend(); finish(VISION_SERVO_POSE_READY); return; }
    if (s.cfg.ring_stages && s.obs.edge_sides) { do_edge(); return; }
    const bool need_u = fabsf(s.err_u) > fmaxf(coarse_u_band(), ARM_VIS_COARSE_EXIT_PX);
    const bool need_v = fabsf(s.err_v) > s.cfg.coarse_v_px;
    const bool needed = need_u || need_v || s.obs.edge_sides != 0;
    if (!needed) {
        release_extend(); s.coarse_ext_have = false;
        if (s.cfg.ring_stages) external_event(VISION_SERVO_EVENT_COARSE_DONE);
        else enter(VISION_SERVO_FINE);
        return;
    }
    if (!coarse_confirm()) { release_extend(); return; }
    // 耦合步：两轴同时超带 ⇒ 一次 ctrl_pose_start（运动耗时 sum→max）；单轴情形回落到原路径。
    if (s.cfg.coupled_coarse && need_u && need_v && do_coupled_coarse(now)) return;
    if (need_v) {
        const int dir = s.err_v > 0.0f ? 1 : -1;
        if (at_limit(dir)) {
            if (s.cfg.ring_stages && !s.kd_probe_done) {
                if (!s.kd_probe_active) {
                    s.kd_probe_active = true; s.kd_probe_v0 = s.err_v;
                    s.kd_probe_d0 = ctrl_axis_mm(ARM_AXIS_EXTEND);
                    if (!ctrl_retract_to_mm(s.kd_probe_d0 + VS_KD_PROBE_MM, ARM_SETTLE_TRANSIT)) {
                        finish(VISION_SERVO_MOVE_FAIL); return;
                    }
                    s.ext_absolute_pending = true; s.ext_command_ms = now; return;
                }
                const float dd = ctrl_axis_mm(ARM_AXIS_EXTEND) - s.kd_probe_d0;
                if (fabsf(dd) > VS_KD_PROBE_MIN_MM) {
                    const float kd = fabsf((s.err_v - s.kd_probe_v0) / dd);
                    if (kd > s.cfg.min_kd_px_per_mm && kd < s.cfg.max_kd_px_per_mm) s.kd_est = kd;
                }
                s.kd_probe_active = false; s.kd_probe_done = true; return;
            }
            limit_policy(); return;
        }
        if (s.cfg.absolute_coarse) {
            // 原料一次只动伸缩；0.7 阻尼防高 kd 满量过冲，下一次观测用真实 Δv/Δd 更新 kd。
            release_extend();
            const float dd = clampf(ARM_VIS_COARSE_DAMP * s.err_v / s.kd_est,
                                    -s.cfg.coarse_max_d_mm, s.cfg.coarse_max_d_mm);
            s.coarse_v0 = s.err_v; s.coarse_ext_d0 = ctrl_axis_mm(ARM_AXIS_EXTEND);
            s.coarse_ext_have = true;
            // 目标先按轴行程夹紧再下发：不夹的话 149.3mm 这类目标会被 device 直接拒绝
            // （实测 "[A!] EXT 目标 79332 counts 越软限位，拒绝" ⇒ 整场定位报 MOVE_FAIL）。
            // 夹紧就意味着"这一侧够不着" —— 按可达性语义收尾（原料 UNREACHABLE、三环按原 limit_policy），
            // 由上层退到最近可达位等待，而不是把可达性问题伪装成运动故障。
            const float d_req = ctrl_axis_mm(ARM_AXIS_EXTEND) + dd;
            const float d_lo = ext_min_mm();
            const float d_hi = ext_max_mm();
            const float d_goal = clampf(d_req, d_lo, d_hi);
            if (fabsf(d_goal - d_req) > 0.01f) {
                LOG.printf("[VS] 伸缩目标 %.2f 超可达带[%.2f,%.2f] ⇒ 判不可达（退到 %.2f）\n",
                           (double)d_req, (double)d_lo, (double)d_hi, (double)d_goal);
                finish(s.cfg.ring_stages ? VISION_SERVO_MOVE_FAIL : VISION_SERVO_UNREACHABLE);
                return;
            }
            if (!ctrl_retract_to_mm(d_goal, ARM_SETTLE_TRANSIT)) {
                finish(at_limit(dir) ? VISION_SERVO_UNREACHABLE : VISION_SERVO_MOVE_FAIL); return;
            }
            s.ext_absolute_pending = true; s.ext_command_ms = now;
            // 原料：绝对伸缩步也算"一次修正"（交付判据 deliver_after_iters 计全部下发过的修正，
            // 只有转臂步时，u 已在带内而 v 还偏的会话会永远凑不满次数）。三环此值为 0，不受影响。
            if (s.cfg.deliver_after_iters && s.iters < UINT16_MAX) ++s.iters;
        } else {
            // 连续粗修也用正常运动产生的 Δv/Δd 辨识局部增益；无需追加“标定动作”。
            // 只在方向改变时重锚，避免把换向空程当作成像斜率。
            if (!s.coarse_ext_have || s.coarse_ext_dir != dir) {
                s.coarse_v0 = s.err_v;
                s.coarse_ext_d0 = ctrl_axis_mm(ARM_AXIS_EXTEND);
                s.coarse_ext_have = true;
                s.coarse_ext_dir = dir;
            }
            move_extend_velocity(clampf(s.err_v * ARM_VIS_V_D_PER_PX, -ARM_VIS_V_D_MAX, ARM_VIS_V_D_MAX));
        }
        return;
    }
    if (need_u) {
        release_extend(); s.coarse_ext_have = false;
        float step = clampf(arm_vs_coarse_rotation_step_px_damp(
                                &s.visual, s.err_u, width_model(),
                                coarse_step_limit_px(), coarse_damp()),
                            -s.cfg.coarse_max_psi_deg, s.cfg.coarse_max_psi_deg);
        if (fabsf(step) < ARM_VIS_PSI_MIN_STEP_DEG)
            step = s.err_u > 0.0f ? -ARM_VIS_PSI_MIN_STEP_DEG : ARM_VIS_PSI_MIN_STEP_DEG;
        arm_coarse_sample(); s.coarse_cf_have = false; command_psi(step);
    }
}
// 纵向脉冲：阻尼残差 + 首条空程补偿，定时停车重测；连续速度闭环会因 EMA 滞后冲过头。
// 符号契约：mv>0 增大收回读数；反号会把 v 推到画面外并顶到行程端。
static bool fine_extend_pulse(float mv) {
    const float action = s.cfg.euclidean_final ? s.cfg.final_euclidean_px : s.cfg.fine_v_act_px;
    const bool rev = s.fine_d_n == 0 && s.ext_dir != 0;
    const arm_vs_pulse_t pulse = arm_vs_extension_pulse_cfg(
        mv, s.kd_est, action, rev ? ARM_VIS_FINE_D_SLACK_MM : 0.0f);
    if (pulse.speed_mm_s <= 0.0f || pulse.duration_ms == 0) return false;
    s.pulse_start_mm = ctrl_axis_mm(ARM_AXIS_EXTEND);
    if (!move_extend_velocity(mv > 0.0f ? pulse.speed_mm_s : -pulse.speed_mm_s)) {
        if (at_limit(mv > 0.0f ? 1 : -1)) limit_policy();
        return false;
    }
    ++s.fine_d_n; s.pulse_active = true; s.pulse_ms = millis(); s.pulse_dur_ms = pulse.duration_ms;
    LOG.printf("[VS] EXT脉冲 v=%.2f kd=%.3f %.1fmm/s %lums%s\n",
               (double)mv, (double)s.kd_est, (double)pulse.speed_mm_s,
               (unsigned long)pulse.duration_ms, rev ? " 含空程" : "");
    return true;
}
// 精修 kd 在线估计：信号只取两窗真实 Δv/Δd；夹持带收窄，估小会把脉冲放大成过冲。
static void learn_fine_kd(float mv, float d_now) {
    if (s.kd_have_prev) {
        const float dd = d_now - s.kd_prev_d;
        if (fabsf(dd) > VS_FINE_KD_MIN_MOVE_MM) {
            const float kd = fabsf((mv - s.kd_prev_v) / dd);
            if (kd > s.cfg.min_kd_px_per_mm && kd < s.cfg.max_kd_px_per_mm) {
                s.kd_est = clampf((1.0f - VS_FINE_KD_EMA) * s.kd_est + VS_FINE_KD_EMA * kd,
                                  s.cfg.min_kd_px_per_mm, s.cfg.max_kd_px_per_mm);
                s.kd_measured = true;
            }
        }
    }
    s.kd_prev_d = d_now; s.kd_prev_v = mv; s.kd_have_prev = true;
}
// 精修：先有界纵向脉冲，再水平阻尼步；窗口只取独立新帧，σ 过大整窗丢弃重采。
// 最终放行仍由 SETTLE 逐帧验收，不用窗口均值代替真实到位。
static void do_fine(uint32_t now) {
    if (!single_large()) {
        release_extend(); s.fine_n = 0;
        if (multi_persist(now)) external_event(VISION_SERVO_EVENT_MULTI_RING);
        return;
    }
    s.bad_rings_ms = 0;
    if (!motion_ready(now)) { release_extend(); return; }
    coarse_learn();
    // 位姿估计需要可观测的局部增益。自然粗修没产生对应轴运动时，用小位移
    // 测量探针求 Δpixel/Δpose；得到有效割线才放行，不把目标残余闭环到零。
    if (!s.cfg.ring_stages && s.visual.coarse_gain <= 0.0f) {
        const float dir = ctrl_rotate_command_deg() + VS_POSE_PROBE_PSI_DEG <= ARM_ROT_SOFT_MAX_DEG
                              ? 1.0f : -1.0f;
        LOG.println("[VS] 转臂位姿测量探针");
        arm_coarse_sample(); command_psi(dir * VS_POSE_PROBE_PSI_DEG); return;
    }
    if (!s.cfg.ring_stages && !s.kd_measured) {
        if (!s.kd_probe_active) {
            int dir = s.err_v > 0.0f ? 1 : (s.err_v < 0.0f ? -1 : 1);
            if (at_limit(dir)) dir = -dir;
            if (at_limit(dir)) { finish(VISION_SERVO_UNREACHABLE); return; }
            s.kd_probe_active = true;
            s.kd_probe_v0 = s.err_v;
            s.kd_probe_d0 = ctrl_axis_mm(ARM_AXIS_EXTEND);
            LOG.println("[VS] 伸缩位姿测量探针");
            if (!ctrl_retract_to_mm(s.kd_probe_d0 + dir * VS_KD_PROBE_MM, ARM_SETTLE_TRANSIT)) {
                finish(VISION_SERVO_MOVE_FAIL); return;
            }
            s.ext_absolute_pending = true; s.ext_command_ms = now; return;
        }
        const float dd = ctrl_axis_mm(ARM_AXIS_EXTEND) - s.kd_probe_d0;
        if (fabsf(dd) > VS_KD_PROBE_MIN_MM) {
            const float kd = fabsf((s.err_v - s.kd_probe_v0) / dd);
            if (kd > s.cfg.min_kd_px_per_mm && kd < s.cfg.max_kd_px_per_mm) {
                s.kd_est = kd; s.kd_measured = true;
            }
        }
        s.kd_probe_active = false;
        s.fine_n = 0; s.quiet_ms = now; return;
    }
    if (s.pulse_active) {
        if (now - s.pulse_ms < s.pulse_dur_ms + VS_FINE_D_PULSE_TAIL_MS) return;
        // 脉冲走完核对是否真的动了：连续无进展 = 软限位/堵转/失联等真实故障，
        // 如实失败并保留现场，不把“永远发脉冲”伪装成还在收敛。
        const float moved_mm = fabsf(ctrl_axis_mm(ARM_AXIS_EXTEND) - s.pulse_start_mm);
        if (moved_mm <= VS_FINE_D_NOPROG_MM) {
            if (++s.pulse_noprog >= VS_FINE_D_NOPROG_N) {
                finish(VISION_SERVO_MOVE_FAIL); return;
            }
        } else {
            s.pulse_noprog = 0;
        }
        release_extend(); s.pulse_active = false; s.quiet_ms = now; s.fine_n = 0; return;
    }
    release_extend();
    if (s.quiet_ms == 0) s.quiet_ms = now;
    if (now - s.quiet_ms < ARM_VIS_CMD_HOLD_MS || s.fine_last_frame == s.frame_id) return;
    s.fine_last_frame = s.frame_id;
    if (s.fine_n == 0) s.fine_since = now;
    if (s.fine_n == ARM_VIS_FINE_SAMPLES) {
        memmove(s.fine_cu, s.fine_cu + 1, (ARM_VIS_FINE_SAMPLES - 1) * sizeof(float));
        memmove(s.fine_cv, s.fine_cv + 1, (ARM_VIS_FINE_SAMPLES - 1) * sizeof(float));
        s.fine_n = ARM_VIS_FINE_SAMPLES - 1;
    }
    s.fine_cu[s.fine_n] = s.err_u; s.fine_cv[s.fine_n] = s.err_v;
    if (++s.fine_n < ARM_VIS_FINE_SAMPLES || now - s.fine_since < ARM_VIS_FINE_WINDOW_MS) return;
    arm_vs_window_t window;
    if (!arm_vs_window_stats(s.fine_cu, s.fine_cv, ARM_VIS_FINE_SAMPLES, &window)) {
        s.fine_n = 0; s.fine_since = 0; return;
    }
    const float mu = window.mean_u, mv = window.mean_v, su = window.sigma_u, sv = window.sigma_v;
    s.fine_n = 0; s.fine_since = 0;
    if (su > ARM_VIS_FINE_SIGMA_MAX_PX * VS_FINE_WINDOW_SIGMA_TOL ||
        sv > ARM_VIS_FINE_SIGMA_MAX_PX * VS_FINE_WINDOW_SIGMA_TOL) return;
    learn_fine_kd(mv, ctrl_axis_mm(ARM_AXIS_EXTEND));
    if (s.fine_horiz_pending) {
        s.fine_horiz_pending = false;
        // "有改善"只看 |u| 趋势：比上一步小至少 IMPROVE_PX，或已经落到最终带内。
        // 旧判据把"u 同号且 ≥0.4px"也算跨越（crossed），于是 u 在 6~10px 同号抖动时
        // 无进展计数永远清零 ⇒ 0.34° 地板步会一直空转发下去（2026-11-01 原料站实测
        // 单次会话 17 次迭代里 9 次是这种空转，且把会话拖到 19.4s）。残余的符号不需要
        // 单独判：过冲到另一侧同样由 |u| 趋势体现，交付位姿本来就用残余反算。
        const bool improved = fabsf(mu) < s.fine_horiz_u0 - ARM_VIS_FINE_IMPROVE_PX ||
                              fabsf(mu) <= ARM_VIS_FINE_IMPROVE_PX;
        if (improved) s.fine_stall = 0;
        else if (s.fine_stall < VS_FINE_STALL_SAT) ++s.fine_stall;
    }
    s.fine_margin_ok = s.cfg.euclidean_final
        ? centered_value(mu, mv)
        : fabsf(mu) <= s.cfg.fine_u_px && fabsf(mv) <= s.cfg.fine_v_act_px;
    s.fine_margin_ok = s.fine_margin_ok && su <= ARM_VIS_FINE_SIGMA_MAX_PX && sv <= ARM_VIS_FINE_SIGMA_MAX_PX;
    // 快速交付（原料专用）：交付位姿 = "当前命令位姿 + 残余反算"，把残余压小并不改变交付结果，
    // 只是每一步多花 250ms 观察窗 + 6 帧窗 ≈ 0.5~0.8s。已下发 N 次修正、残余进入可用带 ⇒
    // 直接把当前残余交给上层，不再追求机械对齐（三环仍走 SETTLE 验收，不受影响）。
    if (s.cfg.deliver_after_iters && s.iters >= s.cfg.deliver_after_iters &&
        fabsf(mu) <= ARM_RAW_QUICK_U_PX && fabsf(mv) <= ARM_RAW_QUICK_V_PX) {
        s.fine_margin_ok = true;
        release_extend();
        finish(VISION_SERVO_POSE_READY);
        return;
    }
    if (s.fine_margin_ok && centered()) { release_extend(); enter(VISION_SERVO_SETTLE); return; }
    const bool v_action = s.cfg.euclidean_final
        ? !centered_value(mu, mv) && fabsf(mv) >= fabsf(mu) : fabsf(mv) > s.cfg.fine_v_act_px;
    if (v_action) {
        if (at_limit(mv > 0.0f ? 1 : -1)) {
            if (s.cfg.ring_stages) s.kd_probe_done = true;
            else { finish(VISION_SERVO_UNREACHABLE); return; }
        } else { fine_extend_pulse(mv); return; }
    }
    const bool u_action = s.cfg.euclidean_final ? !centered_value(mu, mv) : fabsf(mu) > s.cfg.fine_u_px;
    if (u_action) {
        // 机械分辨率终止：上一步已经小到机械分不出来（≤ ARM_VIS_PSI_RES_DEG）且这次观测没改善
        // ⇒ 再发同向小步也不会有位移，按当前残余交付（否则原地重发，每次空转 ~650ms）。
        const bool res_limited = (s.cfg.ring_stages || s.cfg.res_limited_exit) &&
                                 s.fine_stall >= 1 &&
                                 fabsf(s.psi_step_cmd) <= ARM_VIS_PSI_RES_DEG &&
                                 fabsf(mu) <= ARM_VIS_PSI_RES_MAX_PX;
        if (res_limited) {
            s.u_res_limited = true;
            LOG.printf("[VS] 转臂已到机械分辨率（上一步 %.2f° 观测无改善），按当前残余交付 u=%.2f\n",
                       (double)s.psi_step_cmd, (double)mu);
        }
        if (!s.cfg.euclidean_final &&
            ((fabsf(mu) <= s.cfg.final_u_px && s.fine_stall >= 1) || res_limited)) {
            s.fine_margin_ok = true; release_extend(); enter(VISION_SERVO_SETTLE); return;
        }
        s.fine_horiz_u0 = fabsf(mu); s.fine_horiz_pending = true;
        command_psi(arm_vs_fine_rotation_step(mu, model_kpsi())); return;
    }
    if (centered()) { s.fine_margin_ok = true; release_extend(); enter(VISION_SERVO_SETTLE); }
}
// 终态：单帧出带只记账，持续越带才回精修；观察窗按新帧数保证，ARM_VIS_SETTLE_MS 只是断流兜底。
static void do_settle(uint32_t now) {
    release_extend();
    if (!single_large()) {
        s.hold = 0;
        if (multi_persist(now)) external_event(VISION_SERVO_EVENT_MULTI_RING);
        return;
    }
    s.bad_rings_ms = 0;
    if (!centered() || !s.fine_margin_ok) {
        s.hold = 0;
        if (s.settle_bad_count < UINT8_MAX) ++s.settle_bad_count;
        if (s.bad_center_ms == 0) s.bad_center_ms = now;
        if ((s.settle_bad_count < VS_SETTLE_KICK_FRAMES || now - s.t_state < VS_SETTLE_MIN_OBS_MS) &&
            now - s.bad_center_ms < ARM_VIS_SETTLE_KICK_MS) return;
        enter(VISION_SERVO_FINE); return;
    }
    if (ctrl_rotate_busy() || s.psi_pending) return;
    if ((uint32_t)(s.frame_id - s.settle_frame0) < VS_SETTLE_MIN_FRAMES &&
        now - s.t_state < ARM_VIS_SETTLE_MS) return;
    if (++s.hold >= ARM_VIS_N_HOLD) {
        if (s.cfg.ring_stages) external_event(VISION_SERVO_EVENT_SETTLED);
        else finish(VISION_SERVO_POSE_READY);
    }
}
// 10ms 节拍，但只在新帧上决策；跳帧/超时/丢目标都清观测窗，等待恢复不算失败。
// 相机断流按 STANDBY→dwell→PERIODIC 造真实边沿，重复发同一模式在设备侧无效。
void vision_servo_tick(void) {
    if (!vision_servo_busy()) return;
    // STOP 是安全通路：不参与 10ms 视觉节流，下一拍立即收尾。
    if (arm_stop_requested()) { finish(VISION_SERVO_STOPPED); return; }
    const uint32_t now = millis();
    if (now - s.last_tick < ARM_VIS_TICK_MS) return;
    s.last_tick = now;
    static uint32_t diag_ms = 0;
    if (now - diag_ms >= 2000U) {
        diag_ms = now;
        LOG.printf("[VS?] phase=%u u=%.2f v=%.2f kd=%.2f fine_n=%u pulse=%d psi=%d hold=%u\n",
                   (unsigned)s.phase, (double)s.err_u, (double)s.err_v, (double)s.kd_est,
                   (unsigned)s.fine_n, (int)s.pulse_active, (int)s.psi_pending, (unsigned)s.hold);
    }
    if (!ctrl_is_present()) { finish(VISION_SERVO_OFFLINE); return; }
    // 三环在下降段驱动升降；原料保持观测高度，只核对本轮真正驱动的伸缩轴。
    if ((s.cfg.ring_stages && ctrl_axis_failed(ARM_AXIS_LIFT)) ||
        ctrl_axis_failed(ARM_AXIS_EXTEND)) {
        finish(VISION_SERVO_MOVE_FAIL); return;
    }
    if (s.pulse_active && now - s.pulse_ms >= s.pulse_dur_ms) {
        release_extend(); s.pulse_active = false; s.fine_n = 0; s.quiet_ms = now;
    }
    uint8_t n_items = 0;
    uint32_t age = 0, frame = 0;
    if (!arm_cam_pop(s_items, &n_items, &age, &frame)) {
        if (!arm_cam_vision_ready(ARM_CAM_FRAME_TTL_MS)) { release_extend(); clear_windows(); }
        if (!arm_cam_vision_ready(ARM_VIS_STREAM_WD_MS)) {
            if (s.stream_wd_phase == 0 && now - s.stream_retry_ms >= ARM_VIS_STREAM_WD_MS) {
                if (s.stream_wd_n < UINT16_MAX) ++s.stream_wd_n;
                arm_cam_set_capture_mode(ARM_CAP_STANDBY);
                s.stream_wd_phase = 1; s.stream_edge_ms = now;
            } else if (s.stream_wd_phase == 1 && now - s.stream_edge_ms >= ARM_VIS_STREAM_DWELL_MS) {
                arm_cam_set_capture_mode(ARM_CAP_PERIODIC); arm_cam_clear_queue();
                s.stream_wd_phase = 0; s.stream_retry_ms = now;
            }
        } else if (s.stream_wd_phase) s.stream_wd_phase = 0;
        return;
    }
    if (s.have_frame && (uint32_t)(frame - s.frame_id) != 1) clear_windows();
    s.have_frame = true; s.frame_id = frame; s.frame_age = age; s.stream_retry_ms = now;
    vision_servo_observation_t obs = {};
    if (age > ARM_CAM_FRAME_TTL_MS || !s.cfg.select(s.cfg.ctx, s_items, n_items, age, &obs)) {
        // 关联跳变（select 返回 false）在我们自己刚摆过之后是常态：一步大位移会让目标在图像里
        // 跳出 ARM_RAW_ASSOC_PX。此时不能把运动前锚点一起清掉——清了就学不到这一步的割线，
        // 原料会掉进 FINE 白打两条测量探针（主机回归实测：耦合步样本全丢 ⇒ 每会话多两次动作）。
        // 锚点留到下一帧，由控制律的物理斜率带判这段样本能不能用。
        // 事实出口（仅三环会话；原料要等转盘把料送进视野，不能这么退出）：
        // 连续 N 个独立新帧里一个合格候选都没有 ⇒ 该位置确实无环（空白视野/车偏了一格），
        // 如实收尾，由三环域据此判"无稳定环检出"。断流（无新帧）另有 stream watchdog。
        if (s.cfg.ring_stages && age <= ARM_CAM_FRAME_TTL_MS) {
            if (s.no_target_n < UINT16_MAX) ++s.no_target_n;
            if (s.no_target_n >= ARM_VIS_NO_TARGET_FRAMES) {
                release_extend();
                finish(VISION_SERVO_NO_TARGET);
                return;
            }
        }
        release_extend(); clear_windows(s.iters > 0); return;
    }
    if (!obs.ready) {
        // 已关联但还在等转盘停稳：精修/验收窗重采，运动测量锚点仍可对应同一目标。
        release_extend(); clear_windows(true); return;
    }
    s.obs = obs;
    s.no_target_n = 0;
    s.err_u = obs.u_px - s.cfg.tool_u_px;
    s.err_v = obs.v_px - s.cfg.tool_v_px;
    // 三环贴边优先于形状门：被画面裁切的框形状必然不合格，但它是“目标还在视野里”
    // 的唯一证据。旧 align_tick 先判 target_edge、再判形状；顺序反过来会让贴边框在
    // COARSE 每帧被丢弃，do_edge 永远执行不到（实机表现为长时间无任何运动命令）。
    // EXTERNAL 阶段由三环下降/复核自己处理 target_edge，不在这里抢。
    if (s.cfg.ring_stages && s.phase != VISION_SERVO_ACQUIRE &&
        s.phase != VISION_SERVO_EXTERNAL && s.obs.edge_sides != 0) {
        s.scale_ready = false;
        if (s.phase != VISION_SERVO_COARSE) enter(VISION_SERVO_COARSE);
        // 旧 align_do_coarse 的贴边分支也在 coarse_confirm() 之后；无命令的跳变
        // 先确认一帧再回收，避免把检测框的瞬时跳变当成新的贴边方向。
        if (!coarse_confirm()) { release_extend(); return; }
        do_coarse(now);
        return;
    }
    if (s.cfg.ring_stages && s.phase != VISION_SERVO_ACQUIRE &&
        s.phase != VISION_SERVO_EXTERNAL &&
        (!obs.shape_ok || obs.w_px > ARM_VIS_BOX_MAX_PX || obs.h_px > ARM_VIS_BOX_MAX_PX)) {
        release_extend(); clear_windows(); return;
    }
    switch (s.phase) {
    case VISION_SERVO_ACQUIRE:
        if (s.acquire_seen) enter(VISION_SERVO_COARSE); else s.acquire_seen = true;
        break;
    case VISION_SERVO_COARSE: do_coarse(now); break;
    case VISION_SERVO_FINE: do_fine(now); break;
    case VISION_SERVO_SETTLE: do_settle(now); break;
    case VISION_SERVO_EXTERNAL: if (s.cfg.external) s.cfg.external(s.cfg.ctx, now); break;
    default: break;
    }
}
void vision_servo_get_status(vision_servo_status_t *out) {
    if (!out) return;
    memset(out, 0, sizeof(*out));
    out->phase = s.phase; out->result = s.result;
    out->err_u_px = s.err_u; out->err_v_px = s.err_v; out->kd_px_per_mm = s.kd_est;
    // 原料交付位姿只能拿"夹持带内的实测割线"或模型：脏样本（转盘在转时的配对）学出的
    // 2.67 px/° 会直接变成 6° 的 ψ 偏差，所以这里一律经 arm_vs_coarse_kpsi 夹到
    // [ARM_VIS_COARSE_GAIN_LO, HI]×模型。三环是静止目标、割线本来干净，保持原口径。
    out->kpsi_px_per_deg = s.cfg.ring_stages
        ? (s.visual.coarse_gain > 0.0f ? s.visual.coarse_gain : width_model())
        : arm_vs_coarse_kpsi(&s.visual, width_model());
    out->u_px = s.obs.u_px; out->v_px = s.obs.v_px; out->w_px = s.obs.w_px; out->h_px = s.obs.h_px;
    out->frame_id = s.frame_id; out->frame_age_ms = s.frame_age; out->elapsed_ms = millis() - s.t0;
    out->iters = s.iters; out->hold = s.hold; out->target_valid = s.obs.u_px != 0.0f || s.obs.v_px != 0.0f;
    out->psi_pending = s.psi_pending;
}
