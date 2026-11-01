// getRaws：原料选料、锁料关联与转盘停稳；观测修正与位姿估计统一委托公共层。
#include "manip/arm/getRaws/getRaws.h"

#include <Arduino.h>
#include <math.h>
#include "chassis_config.h"
#include "link/arm_cam.h"
#include "link/usb_tx.h"
#include "manip/arm/ctrl/ctrl.h"
#include "manip/arm/vision_servo/vision_servo.h"

static float dist2(float u0, float v0, float u1, float v1) {
    const float du = u0 - u1, dv = v0 - v1;
    return du * du + dv * dv;
}
static float clampf_local(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
// 转盘停稳门：关联跳变、窗口内累计位移超带或丢帧都从当前样本重新计时；
// 这段只回答“能不能开始测量”，不是公共会话的终态收敛判据。
//
// 判据必须是"窗口内累计位移"，不能是"帧间位移"：命题图 2 的原料转盘**匀速转动
// 6–10 秒/圈**、只在随机位置间歇停。φ200 圆上的料在图像里约 130~260 px/s（kd≈2.5px/mm），
// 30fps 下每帧只动 4~9px —— 按帧间位移判（旧实现：单帧位移 <ARM_RAW_STABLE_PX 即算静止）
// 会把 10 秒/圈的转动判成"停稳"，控制环于是追着转动的料跑（2026-11-01 原料站实测：
// 同一次会话 u 在 +35/+44/−48 之间来回、8~14 次迭代、单次 6.6~19.4s）。
// 改成以窗口锚点判累计位移后，转动段永远凑不满 STABLE_MS，只有真停住才放行测量。
// 停窗观测埋点（只读遥测，不参与任何判据）：本次会话里"窗口因目标移动/关联跳变而重锚"
// 的次数。用来实测转盘驻留与间隔（轮询 1 次 = 一次停窗里量到的样子）。
static uint32_t s_win_resets;
// ── 割线配对可信度（只读标志，不参与任何运动/重试/时长判据）────────────────
// 学到的 kψ/kd 只有来自"目标自己没动过"的那一段才可信：转盘在转时料自己走了，两次观测
// 之间 Δu/Δv 混进它的位移（实测有会话把 kψ 学成 2.67、真值 7.5 ⇒ 交付 ψ 偏 6°以上）。
// 关键是把两种重锚分开：**臂在动时的重锚是我们自己下的命令**造成的（预期，不能算脏），
// 臂已停稳（≥ ARM_VIS_PSI_OBSERVE_MS）之后停稳窗还被重锚 ⇒ 是料自己在走（转盘转位）。
static bool s_track_reanchored;    // 本次 track_update 是否重锚了停稳窗
static uint32_t s_self_resets;     // 目标自身运动代数（臂停稳后仍重锚的次数）
static uint32_t s_self_reset_seen; // 上次被接受的观测时的代数（比较基准）
static uint32_t s_arm_idle_ms;     // 臂停稳起点；0 = 正在动/未就绪
void arm_raws_track_reset(arm_raw_track_t *track) {
    if (!track) return;
    track->active = false; track->u_px = 0.0f; track->v_px = 0.0f;
    track->ref_u_px = 0.0f; track->ref_v_px = 0.0f;
    track->stable_since_ms = 0u;
}
bool arm_raws_track_update(arm_raw_track_t *track, float u_px, float v_px, uint32_t now_ms) {
    if (!track) return false;
    s_track_reanchored = false;
    if (!track->active || dist2(track->u_px, track->v_px, u_px, v_px) >
                          ARM_RAW_ASSOC_PX * ARM_RAW_ASSOC_PX) {
        // 新目标/关联跳变：窗口从这一帧重算
        if (track->active) ++s_win_resets;
        s_track_reanchored = true;
        track->active = true; track->stable_since_ms = now_ms;
        track->ref_u_px = u_px; track->ref_v_px = v_px;
    } else if (dist2(track->ref_u_px, track->ref_v_px, u_px, v_px) >
               ARM_RAW_STABLE_PX * ARM_RAW_STABLE_PX) {
        // 相对窗口锚点超带 ⇒ 仍在动；窗口从这一帧重算（转动段样本不计入停稳时长）。
        // 单帧判据是刻意的：它同时起"只在确实静止的帧上测量"的作用——允许单帧跳变通过
        // 会让伺服拿臂运动中的帧去决策（2026-11-01 实测：改 2 帧判据后原会话从 5 次迭代
        // 劣化到 17 次、单次 6.8s→27.9s，已回退）。
        ++s_win_resets;
        s_track_reanchored = true;
        track->stable_since_ms = now_ms;
        track->ref_u_px = u_px; track->ref_v_px = v_px;
    }
    track->u_px = u_px; track->v_px = v_px;
    return (uint32_t)(now_ms - track->stable_since_ms) >= ARM_RAW_STABLE_MS;
}
void arm_raws_track_miss(arm_raw_track_t *track) { arm_raws_track_reset(track); }

static bool s_locked;
static float s_lock_u, s_lock_v;
static arm_raw_track_t s_track;
static uint8_t s_required_color;   // 1..6=任务码颜色；0=调试不限色
static uint32_t s_session_start_ms;  // 本次定位会话起点（停窗埋点用）
// ── 交付前馈用的像素速度（px/s）──────────────────────────────────────
// 停稳门放行只说明"窗口内位移够小"，不等于零速；从观测到夹爪真正闭合还有约
// ARM_RAW_LEAD_MS 的机械时间，这段漂移必须补进交付位姿，否则会变成落点偏差。
// 只取"臂没在动 + 本帧没有重新关联"的相邻帧算速度（自己摆臂造成的位移不是料的速度）。
static float s_vel_u_ps, s_vel_v_ps;
static bool s_vel_have;
static float s_vel_pu, s_vel_pv;
static uint32_t s_vel_ms;

// 原料选目标：首次按“离工具轴最近”锁定，之后每帧只相对上一观测找最近候选；
// 跳变/丢帧由停稳门重新计时。公共会话只消费这里选好的单个目标。
static bool select_raw(void *, const arm_cam_item_t *items, uint8_t n_items, uint32_t age_ms,
                       vision_servo_observation_t *out) {
    int best = -1;
    float best_d2 = 0.0f;
    uint8_t count = 0;
    for (uint8_t i = 0; i < n_items; ++i) {
        const arm_cam_item_t &it = items[i];
        const uint8_t need = ARM_CAM_IF_VALID | ARM_CAM_IF_IS_BALL;
        if ((it.flags & need) != need || it.w_px == 0 || it.h_px == 0) continue;
        if (s_required_color && it.target_slot != s_required_color) continue;
        ++count;
        const float d2 = s_locked ? dist2(it.cu_px, it.cv_px, s_lock_u, s_lock_v)
                                  : dist2(it.cu_px, it.cv_px, ARM_VIS_CX_PX, ARM_VIS_CY_PX);
        if (best < 0 || d2 < best_d2) { best = i; best_d2 = d2; }
    }
    if (best < 0) { arm_raws_track_miss(&s_track); return false; }
    const arm_cam_item_t &it = items[best];
    // 关联跳变意味着运动前后可能已不是同一个观测目标；本帧使旧测量锚点失效。
    const bool reassociated = s_track.active &&
        dist2(s_track.u_px, s_track.v_px, it.cu_px, it.cv_px) > ARM_RAW_ASSOC_PX * ARM_RAW_ASSOC_PX;
    s_locked = true;                 // 首次最近工具轴选料；此后只相对上一观测连续关联
    s_lock_u = it.cu_px; s_lock_v = it.cv_px;
    out->u_px = it.cu_px; out->v_px = it.cv_px; out->w_px = it.w_px; out->h_px = it.h_px;
    out->target_count = count; out->edge_sides = 0; out->shape_ok = true;
    // 稳定时长按帧样本时刻计，不把 FIFO 补消费时刻误当独立采样时间。
    const uint32_t sample_ms = (uint32_t)(millis() - age_ms);
    const bool ready = arm_raws_track_update(&s_track, it.cu_px, it.cv_px, sample_ms);
    // ── 配对可信度（只读，喂给公共会话的学习门）──────────────────────────
    // 本帧没有重新关联、且"上次被接受的观测"以来目标自己没动过 ⇒ 这段 Δ 只归因于我们
    // 自己下的命令，割线干净。臂在动时的重锚是我们造成的（预期），只有当臂已停稳
    // ≥ 机械响应窗、停稳窗却还被重锚时，才算"料自己在走"。
    const uint32_t now_ms = millis();
    const bool arm_busy = ctrl_rotate_busy() || ctrl_axis_busy(ARM_AXIS_LIFT) ||
                          ctrl_axis_busy(ARM_AXIS_EXTEND);
    if (arm_busy) s_arm_idle_ms = 0;
    else if (s_arm_idle_ms == 0) s_arm_idle_ms = now_ms;
    if (s_track_reanchored && !arm_busy && s_arm_idle_ms != 0 &&
        (uint32_t)(now_ms - s_arm_idle_ms) >= ARM_VIS_PSI_OBSERVE_MS) ++s_self_resets;
    // 像素速度（交付前馈）：臂没在动、且这一帧没有跳变 ⇒ 位移只归因于料自己在动。
    if (arm_busy || reassociated) { s_vel_have = false; }
    else if (!s_vel_have) { s_vel_have = true; s_vel_pu = it.cu_px; s_vel_pv = it.cv_px; s_vel_ms = sample_ms; }
    else {
        const uint32_t dt_ms = sample_ms - s_vel_ms;
        if (dt_ms >= 10u && dt_ms <= 250u) {
            const float vu = (it.cu_px - s_vel_pu) * 1000.0f / (float)dt_ms;
            const float vv = (it.cv_px - s_vel_pv) * 1000.0f / (float)dt_ms;
            s_vel_u_ps = s_vel_u_ps + ARM_RAW_VEL_EMA * (vu - s_vel_u_ps);
            s_vel_v_ps = s_vel_v_ps + ARM_RAW_VEL_EMA * (vv - s_vel_v_ps);
        }
        s_vel_pu = it.cu_px; s_vel_pv = it.cv_px; s_vel_ms = sample_ms;
    }
    out->track_dirty = reassociated || s_self_resets != s_self_reset_seen;
    if (ready) s_self_reset_seen = s_self_resets;   // 只有被接受的观测才推进比较基准
    // 停稳放行边沿埋点：会话起多久才拿到"可测"的停窗、期间重锚几次。
    // 只用于实测停窗驻留/间隔，不参与任何判据（转盘转 6–10s/圈，重锚次数就是转动证据）。
    static bool s_ready_prev = false;
    if (ready && !s_ready_prev) {
        LOG.printf("[RAW] 停稳放行：会话起 %lums，窗口重锚 %u 次\n",
                   (unsigned long)(sample_ms - s_session_start_ms), (unsigned)s_win_resets);
    }
    s_ready_prev = ready;
    out->ready = ready;
    return !reassociated;
}

// 与三环共用“当前命令位姿 + 残余 / 局部增益”的估计契约。
// 这里只计算并交付目标位姿，不把机械臂实际对齐到工具轴作为成功条件。
static bool estimate_pose(const vision_servo_status_t &vs, arm_pose_t *out) {
    const float kpsi = (isfinite(vs.kpsi_px_per_deg) && vs.kpsi_px_per_deg > 0.1f)
                           ? vs.kpsi_px_per_deg : ARM_RAW_K_PSI;
    const float kd = (isfinite(vs.kd_px_per_mm) && vs.kd_px_per_mm > 0.1f)
                         ? vs.kd_px_per_mm : ARM_RAW_K_D_PX_PER_MM;
    const float psi_now = ctrl_rotate_command_deg();
    const float d_now = ctrl_axis_mm(ARM_AXIS_EXTEND);
    // 交付前馈：从这次观测到夹爪闭合还有约 ARM_RAW_LEAD_MS 的机械时间（一条三轴位姿的
    // 下降段 + 落稳）。料若还在缓慢漂移，就按 v×LEAD 提前瞄准，而不是等它完全停住。
    // 幅值夹在 ±ARM_RAW_LEAD_MAX_PX：估歪了最多多补这么多，不会把落点带跑。
    const float lead_s = (float)ARM_RAW_LEAD_MS / 1000.0f;
    const float lead_u = clampf_local(s_vel_u_ps * lead_s, -ARM_RAW_LEAD_MAX_PX, ARM_RAW_LEAD_MAX_PX);
    const float lead_v = clampf_local(s_vel_v_ps * lead_s, -ARM_RAW_LEAD_MAX_PX, ARM_RAW_LEAD_MAX_PX);
    float psi_target = psi_now, d_target = d_now;
    if (!arm_vs_estimate_pose(psi_now, d_now, vs.err_u_px + lead_u, vs.err_v_px + lead_v, kpsi, kd,
                              (float)ARM_EXTEND_MIN_PULSES / ARM_EXTEND_COUNTS_PER_MM,
                              (float)ARM_EXTEND_MAX_PULSES / ARM_EXTEND_COUNTS_PER_MM,
                              &psi_target, &d_target)) return false;
    out->rotate_cmd_deg = psi_target;
    out->retract_mm = d_target;
    out->lower_mm = ctrl_axis_mm(ARM_AXIS_LIFT);
    LOG.printf("[RAW] 目标位姿估计：u=%.2f+lead=%.2f v=%.2f+lead=%.2f kpsi=%.2f kd=%.2f ⇒ ψ %.2f→%.2f d %.2f→%.2f\n",
               (double)vs.err_u_px, (double)lead_u, (double)vs.err_v_px, (double)lead_v,
               (double)kpsi, (double)kd,
               (double)psi_now, (double)psi_target, (double)d_now, (double)d_target);
    return true;
}

// 阻塞驱动公共观测会话，在可测量的宽验收带内交付原料目标位姿。
// 宽验收带只是局部模型的测量条件，不是“实际对齐容差”；本函数不做第二次精对齐。
vision_servo_result_t arm_raws_locate_target(arm_pose_t *out, uint8_t color_id) {
    if (!out || color_id > 6) return VISION_SERVO_MOVE_FAIL;
    s_required_color = color_id;
    if (!arm_cam_set_expected_color(color_id)) return VISION_SERVO_OFFLINE;
    LOG.printf("[RAW] 目标颜色：%u（0=不限）\n", (unsigned)color_id);
    s_locked = false; s_lock_u = s_lock_v = 0.0f;
    arm_raws_track_reset(&s_track);
    s_win_resets = 0;
    s_track_reanchored = false; s_self_resets = 0; s_self_reset_seen = 0; s_arm_idle_ms = 0;
    s_vel_u_ps = 0.0f; s_vel_v_ps = 0.0f; s_vel_have = false;
    s_session_start_ms = millis();
    vision_servo_config_t cfg = {};
    cfg.tool_u_px = ARM_VIS_CX_PX; cfg.tool_v_px = ARM_VIS_CY_PX;
    cfg.initial_kpsi_px_per_deg = ARM_RAW_K_PSI;
    cfg.initial_kd_px_per_mm = ARM_RAW_K_D_PX_PER_MM;
    cfg.min_kd_px_per_mm = 0.20f; cfg.max_kd_px_per_mm = 12.0f;
    // 粗修退出带 = 快速交付带：原料的"够用"标准就是"残余能反算出位姿"，不是"像素归零"。
    // 两处用同一对常量 ⇒ 不会再出现"粗修判已到位、交付判还不够"的缝隙。
    cfg.coarse_u_px = ARM_RAW_QUICK_U_PX; cfg.coarse_v_px = ARM_RAW_QUICK_V_PX;
    cfg.fine_u_px = ARM_VIS_FINE_SETTLE_PX; cfg.fine_v_act_px = ARM_VIS_FINE_V_ACT_PX;
    cfg.final_u_px = ARM_VIS_DZ_PX; cfg.final_v_px = ARM_VIS_DZ_V_PX;
    cfg.final_euclidean_px = 0.0f;
    cfg.coarse_max_psi_deg = ARM_RAW_COARSE_MAX_PSI_STEP_DEG;
    cfg.coarse_max_d_mm = ARM_RAW_COARSE_MAX_D_STEP_MM;
    // 首步按实测 kψ 走满残余：视野位移上限从公共 35px 放开到原料自己的 200px。
    cfg.coarse_max_px = ARM_RAW_COARSE_MAX_PX;
    // 耦合步（转臂+伸缩一次提交）：Δd 采信门必须 ≥ 单步伸缩限幅，否则耦合样本全被丢。
    cfg.coarse_couple_mm = ARM_RAW_COARSE_COUPLE_MM;
    cfg.coupled_coarse = true;
    cfg.kd_first_replace = true;
    // 0.9：模型 kψ 最坏误差 ±30% 时仍单调收敛；每多一步就多一次停稳窗重锚（≈0.3s），
    // 所以首步宁可走满残差也不留 30% 反复。
    cfg.coarse_damp = ARM_RAW_COARSE_DAMP;
    cfg.start_acquire = false;
    cfg.capture_already_running = false;
    cfg.width_gain_model = false;
    // 绝对粗修：每一步都是"到绝对目标的闭环 + 零速保持"，交付时两轴静止、
    // 位姿与残差来自同一状态。连续速度粗修的刹车段会让"当前实测 d"与真帧对不上
    // （60mm/s 的余速在收尾几十 ms 里能再走 2~4mm），把交付位姿打偏。
    cfg.absolute_coarse = true;
    cfg.euclidean_final = false;
    cfg.ring_stages = false;
    // 转臂到机械分辨率（上一步修正 ≤0.5°、本次观测无改善、残余 ≤20px）就按当前残余交付：
    // 与三环同一判据；原料没有下降段，落点由 estimate_pose 用残余反算，不需要机械对齐。
    // 依据：2026-11-01 原料站实测单次会话 17 次迭代里 9 次是 0.34° 地板步空转（每步 ~0.5s），
    // 会话被拖到 19.4s；同类判据在三环已实机验证（docs/实测/2026-11-01-三环位姿段机械分辨率终止.md）。
    cfg.res_limited_exit = true;
    // 已下发 1 次修正、残余进入快速带（|u|≤30px、|v|≤50px）且两轴增益已实测 ⇒ 直接交付：
    // 位姿 = 当前命令位姿 + 残余/k，残余大小只决定反算量，不决定精度；再迭代是空转。
    // 典型形态 = 第 1 次耦合移动后一个观察窗就交付；带外由第 2 次耦合移动兜底。
    cfg.deliver_after_iters = 1;
    cfg.select = select_raw;
    if (!vision_servo_start(&cfg)) return VISION_SERVO_MOVE_FAIL;
    while (vision_servo_busy()) {
        vision_servo_tick();
        if (vision_servo_busy()) vTaskDelay(pdMS_TO_TICKS(1));
    }
    const vision_servo_result_t result = vision_servo_result();
    if (result != VISION_SERVO_POSE_READY) return result;
    vision_servo_status_t vs = {};
    vision_servo_get_status(&vs);
    return estimate_pose(vs, out) ? VISION_SERVO_POSE_READY : VISION_SERVO_MOVE_FAIL;
}
