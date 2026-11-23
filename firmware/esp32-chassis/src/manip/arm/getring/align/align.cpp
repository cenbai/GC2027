// ── align 三环适配：预置 → 公共二维闭环 → 下降排他 → 公共精修 → 到点复核
// 职责：保留三环专有的选环/形状/半径验收和结果交付；二维 COARSE/FINE/SETTLE 委托 vision_servo。
// 单位：对外 mm / 度 / px / ms；编码器计数只在 ring 专有下降判据与 ctrl 边界出现。
// 依赖：align_internal.h、vision_servo_session.h、ctrl.h、link/arm_cam.h。
// 禁止：不设累计时间/次数失败门；不保留第二套二维控制律；只有真实故障与显式 STOP 才终止。
#include <Arduino.h>
#include "link/usb_tx.h"
#include <math.h>
#include <string.h>
#include "chassis_config.h"
#include "link/arm_cam.h"
#include "manip/arm/getring/align/align_internal.h"   // 内部共享面（本模块多文件）
#include "manip/arm/vision_servo/vision_servo.h"          // 公共残余→目标位姿估计

// 本轮结果元信息（由 align_start 写入，供 align_take_result 回带）
uint16_t s_track_id = 0;
bool s_result_taken = false;

// 三环只提供“已经选好的环观测”；二维 COARSE/FINE/SETTLE 全部经公共会话。
// 这里把公共会话收到的 items/age 镜像回 align 的观测缓存，再走原 align_read_target：
// 首个完整框/交接锁定/错环恢复/贴边判定都是环语义，不能由公共层替它选目标。
static bool ring_select(void *, const arm_cam_item_t *items, uint8_t n_items,
                        uint32_t age_ms, vision_servo_observation_t *out) {
    if (n_items > ARM_CAM_MAX_ITEMS) return false;
    memcpy(s_frame_items, items, n_items * sizeof(arm_cam_item_t));
    s_frame_n = n_items; s_frame_age = age_ms;
    if (!align_read_target()) return false;
    out->u_px = s.cu; out->v_px = s.cv;
    out->w_px = s.w_px; out->h_px = s.h_px;
    out->target_count = s.n_rings; out->edge_sides = s.edge_sides;
    out->shape_ok = align_shape_ok(s.w_px, s.h_px);
    out->ready = true;
    return true;
}

// 公共会话不推进三环专有状态，只在明确事件点交回：粗修完→下降排他；稳定→到点复核；
// 多环持续→回到 RANGE 继续下降。
static void ring_event(void *, vision_servo_event_t event) {
    if (event == VISION_SERVO_EVENT_COARSE_DONE) align_enter(ALIGN_RANGE);
    else if (event == VISION_SERVO_EVENT_SETTLED) {
        // 首次进复核：清"最好残余"基准（追加修正内部会再调 begin_verify，不能重复清）
        s.verify_best_u = 1e9f; s.verify_best_v = 1e9f;
        align_begin_verify();
    }
    else if (event == VISION_SERVO_EVENT_MULTI_RING) align_enter(ALIGN_RANGE);
}

// 公共会话处于 EXTERNAL 时，每帧仍负责断流/观测更新；这里只跑三环下降与复核的专属动作。
static void ring_external(void *, uint32_t now) {
    if (s.state == ALIGN_RANGE || s.state == ALIGN_EXCLUSIVE) align_do_descend(now);
    else if (s.state == ALIGN_VERIFY) align_do_verify(now);
}

// 三环 profile：保留环宽 kψ 模型、低位 kd 初值和连续速度粗修；final 用环的分轴验收带。
// 预置③已经开了周期流；若在交接时重启相机，会白付一次 STANDBY→PERIODIC 启动延迟。
static bool ring_session_start(void) {
    vision_servo_config_t cfg = {};
    cfg.tool_u_px = ARM_VIS_CX_PX; cfg.tool_v_px = ARM_VIS_CY_PX;
    // kψ 的几何口径：环在半径 R 处，转臂 1° 让环在像面上移动 R·(π/180)，再除以像元尺度
    // (OD/w) ⇒ kψ = R·(π/180)·w/OD。**它同时随 R 与 w 变**；公共会话的 width_model() 只
    // 按 w 缩放，所以这里把"当前 R 的 kψ 折算到参考框宽"传进去，等价于把 R 因子带进会话。
    // ARM_VIS_K_PSI(4.66 @ w=148) 反推的标定点是 R≈171mm；在本作业点 R≈205~250，
    // 不折算会低估 20~45%（步长偏大 ⇒ 过冲、多迭代）。
    const float r_now_mm = ring_radius_mm(ctrl_axis_mm(ARM_AXIS_EXTEND));
    cfg.initial_kpsi_px_per_deg =
        (r_now_mm > 0.0f)
            ? r_now_mm * ARM_DEG2RAD * ARM_VIS_CAL_W_PX / ARM_RING_OD_MM
            : ARM_VIS_K_PSI;
    cfg.initial_kd_px_per_mm = ARM_VIS_K_D_LOW_PX_PER_MM;
    cfg.min_kd_px_per_mm = ALIGN_KD_MIN_PX_PER_MM;
    cfg.max_kd_px_per_mm = ALIGN_KD_MAX_PX_PER_MM;
    cfg.coarse_u_px = ARM_VIS_COARSE_PX; cfg.coarse_v_px = ARM_VIS_COARSE_V_PX;
    // 三环路径用**历史紧带**（见 config/manip.h 的 ARM_VIS_RING_*）：交付位姿=命令位姿+残余反算，
    // 带越宽外推越多、模型误差进得越多。原料路径在 getRaws 用公共带，互不影响。
    cfg.fine_u_px = ARM_VIS_RING_FINE_SETTLE_PX; cfg.fine_v_act_px = ARM_VIS_RING_FINE_V_ACT_PX;
    cfg.final_u_px = ARM_VIS_RING_DZ_U_PX; cfg.final_v_px = ARM_VIS_RING_DZ_V_PX;
    cfg.final_euclidean_px = 0.0f;
    cfg.coarse_max_psi_deg = ARM_VIS_PSI_COARSE_MAX_DEG;
    cfg.coarse_max_d_mm = 0.0f;             // 三环粗修走连续速度，不用原料绝对步进
    cfg.start_acquire = true;
    cfg.capture_already_running = true;      // 预置③已开周期流，不能在交接时重启
    cfg.width_gain_model = true;
    cfg.absolute_coarse = false;
    cfg.euclidean_final = false;
    cfg.ring_stages = true;
    cfg.select = ring_select; cfg.event = ring_event; cfg.external = ring_external;
    return vision_servo_start(&cfg);
}

// 10ms tick：公共会话负责决策，这里只把状态镜像到 0x31 并保持三环状态枚举；
// 公共会话的结束原因映射成三环原有 reason，协议/结果语义不变。
static void ring_session_tick(uint32_t now) {
    if (!vision_servo_busy() && !ring_session_start()) {
        align_finish(ALIGN_R_MOVE_FAIL); return;
    }
    vision_servo_tick();
    vision_servo_status_t vs;
    vision_servo_get_status(&vs);
    s.u = vs.err_u_px; s.v = vs.err_v_px;
    s.w_px = (uint16_t)lroundf(vs.w_px); s.h_px = (uint16_t)lroundf(vs.h_px);
    s.frame_id = vs.frame_id; s.visual.kd_est = vs.kd_px_per_mm;
    s.iters = vs.iters > UINT8_MAX ? UINT8_MAX : (uint8_t)vs.iters;
    if (vs.phase != VISION_SERVO_EXTERNAL) {
        uint8_t mapped = s.state;
        if (vs.phase == VISION_SERVO_ACQUIRE) mapped = ALIGN_ACQUIRE;
        else if (vs.phase == VISION_SERVO_COARSE) mapped = ALIGN_COARSE;
        else if (vs.phase == VISION_SERVO_FINE) mapped = ALIGN_FINE;
        else if (vs.phase == VISION_SERVO_SETTLE) mapped = ALIGN_SETTLE;
        if (mapped != s.state) align_enter(mapped);
    }
    if (vs.phase == VISION_SERVO_FINE) {
        // 精修迟迟不交付时，把"闭环看到的残差 / 目标宽 / 实际轴位"打出来（2s 限流）。
        static uint32_t hold_ms = 0;
        const uint32_t now_ms = millis();
        if (now_ms - hold_ms > 2000u) {
            hold_ms = now_ms;
            LOG.printf("[AV] hold u=%.1f v=%.1f w=%.0f tgt=%.0f mat=%d d=%.2f psi=%.1f\n",
                       (double)vs.err_u_px, (double)vs.err_v_px, (double)vs.w_px,
                       (double)align_target_w_px(), (int)s_target_is_material,
                       (double)ctrl_axis_mm(ARM_AXIS_EXTEND),
                       (double)ctrl_rotate_command_deg());
        }
    }
    if (!vision_servo_busy()) {
        // 三环可能已在 EXTERNAL 回调里按 WRONG_TARGET/OFFLINE 收尾；那次 reason 更具体，
        // 不能被公共会话的 MOVE_FAIL 再覆盖（否则半径错环恢复路径被吞掉）。
        if (s.state == ALIGN_DONE || s.state == ALIGN_FAIL) { (void)now; return; }
        const vision_servo_result_t result = vision_servo_result();
        if (result == VISION_SERVO_POSE_READY) align_finish(ALIGN_R_OK);
        else if (result == VISION_SERVO_OFFLINE) align_finish(ALIGN_R_OFFLINE);
        else if (result == VISION_SERVO_STOPPED) align_finish(ALIGN_R_ABORTED);
        else if (result == VISION_SERVO_NO_TARGET) align_finish(ALIGN_R_NO_RING);
        else align_finish(ALIGN_R_MOVE_FAIL);
    }
    (void)now;
}


// 主入口：带上扫描给的观测条件（方位角、观测半径、轨迹号）。
// 就地从观测构型起对中是"环不丢"的前提：扫描是在某个半径上看见它的，
// 半径不带过来，环可能直接不在视野里。
// 暂存区适配开关（由 getring 按站点请求置位；默认关闭 ⇒ 所有站仍严格认环）。
bool s_allow_material = false;
bool s_material_only = false;   // 码垛批次：只认物料框（环框不参与选框）
// 本轮锁定的目标是否为"物料框替代"：尺度换算用物料外径而不是环外径。
bool s_target_is_material = false;

void align_allow_material_only(bool on) { s_material_only = on; }

void align_allow_material(bool on) {
    s_allow_material = on;
    s_target_is_material = false;
    // 每次换站/换轮都回到环口径；真正切到物料框时由 align_read_target 再切过去。
    vision_servo_target_w_px_set(ARM_VIS_TARGET_W_PX);
}

bool align_start(const align_request_t *req) {
    // 每轮起步都按环口径；目标真正锁成物料框时由 align_read_target 再切过去。
    s_target_is_material = false;
    vision_servo_target_w_px_set(ARM_VIS_TARGET_W_PX);
    if (!req) return false;
    // 编码器计数只留在 align 内部的旧控制律；对外始终是 mm。
    if (!isfinite(req->retract_mm) || req->retract_mm < 0.0f ||
        req->retract_mm > ARM_EXTEND_MAX_PULSES / ARM_EXTEND_COUNTS_PER_MM) return false;
    const int32_t counts = (int32_t)lroundf(req->retract_mm * ARM_EXTEND_COUNTS_PER_MM);
    const bool ok = align_start_at(req->rotate_cmd_deg, counts);
    if (ok) s_track_id = req->track_id;
    return ok;
}

bool align_start_at(float psi_target_deg, int32_t d_counts) {
    if (align_busy() || !ctrl_is_calibrated() || !ctrl_is_present() || ctrl_is_busy() || ctrl_rotate_busy()) return false;
    // 目标角可运行期指定（连续扫描要对中"刚看见的那一个环"）。<0 ⇒ 用宏的示教角。
    // 高侧预置角 = 目标角 + 同一份同向偏置，保持"减角逼近"这一与放置示教一致的到位方向。
    const float offset = ARM_VIS_PSI_PRESET_DEG - ARM_VIS_PSI_TARGET_DEG;
    const float target_deg = (psi_target_deg < 0.0f) ? ARM_VIS_PSI_TARGET_DEG : psi_target_deg;
    const float preset_deg = target_deg + offset;
    if (!(target_deg >= ARM_ROT_MIN_DEG && target_deg <= ARM_ROT_SOFT_MAX_DEG)) return false;   // NaN 也在此被拒
    if (preset_deg < ARM_ROT_MIN_DEG || preset_deg > ARM_ROT_SOFT_MAX_DEG) return false;
    // 新一轮启动必须先把上一轮可能残留的连续速度摘掉（连续速度不会自己停）。
    align_stop_velocity(); memset(&s, 0, sizeof(s));s_acq_count=0;
    s.psi_target_deg = target_deg; s.psi_preset_deg = preset_deg;
    // d_counts<=0 ⇒ 保持当前伸出距离就地起对中（交接"保半径"）。见预置①。
    s.d_preset = (d_counts > 0) ? d_counts : 0;
    s_track_id = 0;                          // 未指定时回带 0
    s_result_taken = false;                  // 新一轮：结果可再交付
    s.handoff = (psi_target_deg >= 0.0f);    // 运行期指定目标角 = 交接启动
    s.handoff_full_locked = false;
    s.state = ALIGN_PRESET; s.t0 = s.t_state = s.command_ms = millis();
    s.psi_deg = ctrl_rotate_command_deg(); // 命令角不是测量角，不假定每轮从校准0°开始
    arm_vs_control_reset(&s.visual, ARM_VIS_K_D_LOW_PX_PER_MM); // 公共控制律：低位初值 + 每窗实测更新
    arm_cam_set_capture_mode(ARM_CAP_STANDBY);
    arm_cam_clear_queue();
    align_publish(s.t0);
    LOG.printf("[AV] 启动（目标角 ψ%.1f°/预置 ψ%.1f°/d%d%s/z%d，精修带%.2fpx，无累计时间失败门）\n",
                  (double)s.psi_target_deg,(double)s.psi_preset_deg,
                  (int)(s.d_preset > 0 ? s.d_preset : ctrl_axis_counts(ARM_AXIS_EXTEND)),
                  s.d_preset > 0 ? "" : "（保半径）",
                  (int)ARM_ALIGN_OBS_LOWER_COUNTS,(double)ARM_VIS_FINE_SETTLE_PX);
    return true;
}
// 由"当前命令位姿 + 实测残余"反算环的真实位姿（交付与到点复核共用）。
//   ψ_ring = ψ_cmd − u/kψ ; d_ring = d_cmd + v/kd
// 尺度 s_mm = 环外径/框宽；kψ = R_cam·(π/180)/s_mm；kd = 1/s_mm。
void align_corrected_pose(float *psi_out, float *d_mm_out) {
    const float d_mm = align_ext_mm(s_pub.d_counts);
    float psi_v = ctrl_rotate_command_deg();
    float d_v = d_mm;
    const float w = (float)s_pub.w_px;
    if (w > 1.0f) {
        // 中心口径相同（料压在环上），但**尺寸口径不同**：环框量 Ø95、物料框量 Ø44 量级。
        // 缩放必须用目标自己的等效外径，否则 mm/px 放大 2 倍多、精修步长全错。
        const float od_mm = s_target_is_material ? ARM_MATERIAL_SCALE_OD_MM : ARM_RING_OD_MM;
        const float s_mm = od_mm / w;
        const float kpsi = (ARM_VIS_R0_MM - d_mm) * ARM_DEG2RAD / s_mm;
        const float kd = (s.visual.kd_est > 1.0f) ? s.visual.kd_est : (1.0f / s_mm);
        if (kpsi > ALIGN_KPSI_MIN_PX_PER_DEG && kd > ALIGN_KD_MIN_PX_PER_MM_CALC) {
            (void)arm_vs_estimate_pose(psi_v, d_mm, (float)s_pub.u_err, (float)s_pub.v_err,
                                       kpsi, kd, 0.0f,
                                       (float)ARM_EXTEND_MAX_PULSES / ARM_EXTEND_COUNTS_PER_MM,
                                       &psi_v, &d_v);
        }
    }
    if (psi_out) *psi_out = psi_v;
    if (d_mm_out) *d_mm_out = d_v;
}
// 到点复核：按反算位姿把残余修正下发给轴，然后进入 VERIFY 观察。
// **只下发真的需要纠正的轴**（判据复用 device 的到位死区 ARM_SERVO_DEAD_COUNTS，
// 不新增阈值）：残差在死区内的轴重发一次绝对运动只会白付一条命令的固定开销
// （零速保持 + 爬行段 + 到位判定），对最终位姿没有贡献。
void align_begin_verify(void) {
    float psi_v = 0.0f, d_v = 0.0f;
    align_corrected_pose(&psi_v, &d_v);
    align_stop_velocity();
    // 过渡档：到点复核的修正是为了随后 VERIFY 视觉复核（终端位姿不参与接触），两轴都短拍停稳。
    const int32_t z_err = ARM_ALIGN_OBS_LOWER_COUNTS - ctrl_axis_counts(ARM_AXIS_LIFT);
    if (z_err > ARM_SERVO_DEAD_COUNTS || z_err < -(int32_t)ARM_SERVO_DEAD_COUNTS)
        ctrl_lower_to_mm(align_lift_mm(ARM_ALIGN_OBS_LOWER_COUNTS), ARM_SETTLE_TRANSIT);
    const int32_t d_now = ctrl_axis_counts(ARM_AXIS_EXTEND);
    const int32_t d_want = (int32_t)lroundf(d_v * ARM_EXTEND_COUNTS_PER_MM);
    if (d_want - d_now > ARM_SERVO_DEAD_COUNTS || d_now - d_want > ARM_SERVO_DEAD_COUNTS)
        ctrl_retract_to_mm(d_v, ARM_SETTLE_TRANSIT);
    // 转臂量化步 ≈0.17°，差不到一个可执行步就没有修正量。
    if (fabsf(ctrl_rotate_command_deg() - psi_v) > ALIGN_ROT_CMD_EPS_DEG) ctrl_rotate_to_deg(psi_v);
    s.verify_ms = millis();
    s.verify_frames = 0;
    LOG.printf("[AV] 到点复核：命令修正后位姿 ψ=%.2f° d=%.2fmm（残余 u=%.1f v=%.1f）\n",
                  (double)psi_v, (double)d_v, (double)s.u, (double)s.v);
    align_enter(ALIGN_VERIFY);
}
void align_do_verify(uint32_t now) {
    if (ctrl_axis_busy(ARM_AXIS_LIFT) || ctrl_axis_busy(ARM_AXIS_EXTEND) || ctrl_rotate_busy()) return;
    if (now - s.verify_ms < ARM_VIS_SETTLE_MS) return;
    if (s.verify_frames < ALIGN_VERIFY_MIN_FRAMES) { ++s.verify_frames; return; }   // 等几次新帧测量
    // 追加修正只在"能真正改善"的方向做：
    //  · 纵向：伸缩已钳在行程端时重发同一个 d 毫无收益，直接用反算记账，不再重发命令；
    //  · 横向：只追 1 次，且必须真的超带（伺服 0.17°≈2px 量化，多追反而放大抖动）。
    const float au = fabsf(s.u), av = fabsf(s.v);
    const bool over_band = (au > ARM_VIS_RING_DZ_U_PX) || (av > ARM_VIS_RING_DZ_V_PX);
    // 只在"真的改善了"时继续追加：转臂量化地板 0.17°≈2px，残差在量化量级上会来回抖，
    // 盲目追到次数上限会把已经收敛的残余再打回去（实测环3 两次追加修正全白费）。
    // 首次追加不设门槛（要至少试一次），之后必须比本次复核的最好值改善 ≥ 一个可判增量。
    const bool improved = (au < s.verify_best_u - ARM_VIS_FINE_IMPROVE_PX) ||
                          (av < s.verify_best_v - ARM_VIS_FINE_IMPROVE_PX);
    if (au < s.verify_best_u) s.verify_best_u = au;
    if (av < s.verify_best_v) s.verify_best_v = av;
    if (over_band && s.verify_iter < ALIGN_VERIFY_MAX_ITER && (s.verify_iter == 0 || improved)) {
        ++s.verify_iter;
        LOG.printf("[AV] 到点复核残余超带（u=%.1f v=%.1f）⇒ 第 %u 次追加修正\n",
                      (double)s.u, (double)s.v, (unsigned)s.verify_iter);
        align_begin_verify();
        return;
    }
    if (over_band && s.verify_iter > 0 && !improved) {
        LOG.printf("[AV] 到点复核停止追加：残余 u=%.1f v=%.1f 已到量化地板（最好 %.1f/%.1f）\n",
                   (double)s.u, (double)s.v, (double)s.verify_best_u, (double)s.verify_best_v);
    }
    // 为什么不在这里做"半径验收"：绝对期望半径带是固定标定常量（随伸缩零点漂移变成假门），
    // 且"运动后判错 → 重新定位"等于在动作末尾加迭代配额（规范 §一.2 禁项）。
    // 选环已由当次观测的相对几何/环序在前段完成；交付只问最终视觉确认。
    // 收敛或到次数上限：最后一次数学修正后交付"命令该位姿后残余≈0"的结果
    float psi_v = 0.0f, d_v = 0.0f;
    align_corrected_pose(&psi_v, &d_v);
    s.final_psi = psi_v; s.final_d_mm = d_v; s.verify_done = true;
    LOG.printf("[AV] 到点复核完成：残余 u=%.1f v=%.1f ⇒ 交付 ψ=%.2f° d=%.2fmm\n",
                  (double)s.u, (double)s.v, (double)psi_v, (double)d_v);
    align_finish(ALIGN_R_OK);
}
bool align_init(void) {
    memset(&s, 0, sizeof(s));
    memset(&s_pub, 0, sizeof(s_pub));
    s.state = ALIGN_IDLE;
    s_track_id = 0;
    s_result_taken = false;
    return true;
}

void align_abort(void) { if (align_busy()) align_finish(ALIGN_R_ABORTED); }

bool align_busy(void) {
    return s.state != ALIGN_IDLE && s.state != ALIGN_DONE && s.state != ALIGN_FAIL;
}
void align_tick(void) {
    if (!align_busy()) return;
    const uint32_t now = millis();
    if (now - s.last_tick < ARM_VIS_TICK_MS) return;
    s.last_tick = now;
    if (!ctrl_is_present()) { align_finish(ALIGN_R_OFFLINE); return; }
    if (s.state == ALIGN_PRESET) { align_do_preset(now); align_publish(now); return; }
    ring_session_tick(now); align_publish(now); return;
}
// ── 结果交付 ────────────────────────────────────────────────────
// 语义：ALIGN_DONE 表示"机械臂已到达 result.pose 且通过最终视觉确认"，
// 因此 task 拿到结果后不需要再走一次几何解算（位姿只在此处换算一次）。
// pose 是**定位完成瞬间**的快照：后续任何移动都会让它不再代表当前位置。
bool align_result_available(void) {
    return s.state == ALIGN_DONE && !s_result_taken;
}
bool align_take_result(arm_ring_pose_result_t *out) {
    if (!align_result_available()) return false;
    if (out) {
        memset(out, 0, sizeof(*out));
        out->track_id = s_track_id;
        out->ring_no  = s.ring_no;
        // 位姿反算：停准带只保证机械停在验收带内，精度由**残余偏差**反算（估计误差反而更小）。
        float psi_out = 0.0f, d_out = 0.0f;
        if (s.verify_done) { psi_out = s.final_psi; d_out = s.final_d_mm; }
        else align_corrected_pose(&psi_out, &d_out);
        // 环位姿交付的升降深度 = **环平面（物料操作高度）**，不是观测构型高度：
        // chain 的放料/回取直接用它（chain.cpp 的 place_lower_mm），
        // 观测构型在 ARM_OBS_LOWER_MM 上（0x16 同高度），两者相差的那一段就是视差来源。
        out->pose.lower_mm       = ARM_LIFT_GROUND_CONTACT_MM;
        out->pose.retract_mm     = d_out;
        out->pose.rotate_cmd_deg = psi_out;
        LOG.printf("[AV] 位姿反算 残余(u=%d,v=%d,w=%u) ψ %.2f→%.2f d %.2f→%.2f\n",
                      (int)s_pub.u_err, (int)s_pub.v_err, (unsigned)s_pub.w_px,
                      (double)ctrl_rotate_command_deg(), (double)psi_out,
                      (double)align_ext_mm(s_pub.d_counts), (double)d_out);
        out->pose_valid          = true;
        out->verified            = true;
        out->residual_u_px       = (float)s_pub.u_err;
        out->residual_v_px       = (float)s_pub.v_err;
        out->final_width_px      = s_pub.w_px;
        out->final_height_px     = s_pub.h_px;
        out->final_ring_count    = s_pub.n_rings;
        out->source_frame_id     = s.frame_id;
        out->elapsed_ms          = s_pub.elapsed_ms;
    }
    s_result_taken = true;
    return true;
}

const align_status_t *align_get_status(void) { return &s_pub; }
const char *align_state_name(uint8_t st) {
    switch (st) {
    case ALIGN_IDLE: return "IDLE"; case ALIGN_PRESET: return "PRESET";
    case ALIGN_ACQUIRE: return "ACQUIRE"; case ALIGN_SELECT: return "SELECT";
    case ALIGN_COARSE: return "COARSE"; case ALIGN_RANGE: return "RANGE";
    case ALIGN_EXCLUSIVE: return "EXCL"; case ALIGN_FINE: return "FINE";
    case ALIGN_VERIFY: return "VERIFY";
    case ALIGN_SETTLE: return "SETTLE"; case ALIGN_DONE: return "DONE";
    case ALIGN_FAIL: return "FAIL"; default: return "?";
    }
}
