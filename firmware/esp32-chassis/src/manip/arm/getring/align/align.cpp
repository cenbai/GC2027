// ── align 对外入口：状态机派发（预置 → 保视 → 下降放大 → 低位精修 → 到点复核）
// 职责：启动/中止一轮对中；按 10ms 节拍派发到各阶段；交付"已到位且通过视觉确认"的位姿。
// 单位：对外 mm / 度 / px / ms；编码器计数只在内部判据与 ctrl 边界出现。
// 依赖：align_internal.h、ctrl.h、link/arm_cam.h。
// 禁止：不设累计时间/次数失败门；只有真实器件故障与显式 STOP 才终止本轮对中。
#include <Arduino.h>
#include "link/usb_tx.h"
#include <math.h>
#include <string.h>
#include "chassis_config.h"
#include "link/arm_cam.h"
#include "manip/arm/getring/align/align_internal.h"   // 内部共享面（本模块多文件）

// 本轮结果元信息（由 align_start 写入，供 align_take_result 回带）
uint16_t s_track_id = 0;
bool s_result_taken = false;

// 主入口：带上扫描给的观测条件（方位角、观测半径、轨迹号）。
// 就地从观测构型起对中是"环不丢"的前提：扫描是在某个半径上看见它的，
// 半径不带过来，环可能直接不在视野里。
bool align_start(const align_request_t *req) {
    if (!req) return false;
    // 编码器计数只留在 align 内部的旧控制律；对外始终是 mm。
    if (!isfinite(req->retract_mm) || req->retract_mm < 0.0f ||
        req->retract_mm > ARM_EXTEND_MAX_PULSES / ARM_EXTEND_COUNTS_PER_MM) return false;
    const int32_t counts = (int32_t)lroundf(req->retract_mm * ARM_EXTEND_COUNTS_PER_MM);
    const bool ok = align_start_at(req->rotate_cmd_deg, counts);
    if (ok) {
        s_track_id = req->track_id;
        // 期望半径带必须在 align_start_at 之后写：那里 memset 了整个上下文。
        // 非有限值/<=0 一律按"不约束"处理。
        s.accept_radius_mm = (isfinite(req->accept_radius_mm) && req->accept_radius_mm > 0.0f)
                                 ? req->accept_radius_mm : 0.0f;
    }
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
    s.stream_retry_ms=s.t0; // 启动重试时钟，避免以系统运行时长触发立即重发
    s.psi_deg = ctrl_rotate_command_deg(); // 命令角不是测量角，不假定每轮从校准0°开始
    s.kd_est = ARM_VIS_K_D_LOW_PX_PER_MM; // 低位实测初值；每窗按真实位移再更新
    s.kd_have_prev = false;
    arm_cam_set_capture_mode(ARM_CAP_STANDBY);
    arm_cam_clear_queue();
    align_publish(s.t0);
    LOG.printf("[AV] 启动（目标角 ψ%.1f°/预置 ψ%.1f°/d%d%s/z%d，精修带%.2fpx，无累计时间失败门）\n",
                  (double)s.psi_target_deg,(double)s.psi_preset_deg,
                  (int)(s.d_preset > 0 ? s.d_preset : ctrl_axis_counts(ARM_AXIS_EXTEND)),
                  s.d_preset > 0 ? "" : "（保半径）",
                  (int)ARM_LIFT_GROUND_CONTACT_COUNTS,(double)ARM_VIS_FINE_SETTLE_PX);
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
        const float s_mm = ARM_RING_OD_MM / w;
        const float kpsi = (ARM_VIS_R0_MM - d_mm) * ARM_DEG2RAD / s_mm;
        const float kd = (s.kd_est > 1.0f) ? s.kd_est : (1.0f / s_mm);
        if (kpsi > ALIGN_KPSI_MIN_PX_PER_DEG && isfinite(kpsi)) psi_v -= (float)s_pub.u_err / kpsi;
        if (kd > ALIGN_KD_MIN_PX_PER_MM_CALC && isfinite(kd)) d_v += (float)s_pub.v_err / kd;
    }
    const float d_hi = (float)ARM_EXTEND_MAX_PULSES / ARM_EXTEND_COUNTS_PER_MM;
    if (d_v < 0.0f) d_v = 0.0f;
    if (d_v > d_hi) d_v = d_hi;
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
    const int32_t z_err = ARM_LIFT_GROUND_CONTACT_COUNTS - ctrl_axis_counts(ARM_AXIS_LIFT);
    if (z_err > ARM_SERVO_DEAD_COUNTS || z_err < -(int32_t)ARM_SERVO_DEAD_COUNTS)
        ctrl_lower_to_mm(align_lift_mm(ARM_LIFT_GROUND_CONTACT_COUNTS), ARM_SETTLE_TRANSIT);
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
    const bool over_band = (fabsf(s.u) > ARM_VIS_DZ_PX) || (fabsf(s.v) > ARM_VIS_DZ_PX);
    if (over_band && s.verify_iter < ALIGN_VERIFY_MAX_ITER) {
        ++s.verify_iter;
        LOG.printf("[AV] 到点复核残余超带（u=%.1f v=%.1f）⇒ 第 %u 次追加修正\n",
                      (double)s.u, (double)s.v, (unsigned)s.verify_iter);
        align_begin_verify();
        return;
    }
    // ── 半径验收：**半径带的唯一判点** ──────────────────────────────
    // 到点复核收敛、残余已在死区内，此时才问"我交付的这个环，半径对不对？"
    // 用观测半径（当前读数 + 残余折算）而不是纯读数：读数只反映臂在哪，
    // 观测半径才反映"视觉看到的那个环"在哪。
    // 带外 ⇒ ALIGN_R_WRONG_TARGET（观测类）：轴是好的，认错环了。
    // 上层按"丢弃观测、重新发现"处理，并可用 accept_radius_mm 反算 d_expected
    // 先开环送到该环标称半径再重试 —— 不是把整条链判死。
    if (radius_band_on() && !radius_observed_in_band()) {
        LOG.printf("[AV!] 半径验收不过：观测R=%.1f 期望R=%.1f±%.0f（d=%.2f）⇒ WRONG_TARGET\n",
                      (double)align_radius_observed_mm(), (double)s.accept_radius_mm,
                      (double)ARM_ALIGN_RADIUS_BAND_MM,
                      (double)align_ext_mm(ctrl_axis_counts(ARM_AXIS_EXTEND)));
        align_finish(ALIGN_R_WRONG_TARGET);
        return;
    }
    // 收敛或到次数上限：最后一次数学修正后交付"命令该位姿后残余≈0"的结果
    float psi_v = 0.0f, d_v = 0.0f;
    align_corrected_pose(&psi_v, &d_v);
    s.final_psi = psi_v; s.final_d_mm = d_v; s.verify_done = true;
    LOG.printf("[AV] 到点复核完成：残余 u=%.1f v=%.1f ⇒ 交付 ψ=%.2f° d=%.2fmm（R=%.1f）\n",
                  (double)s.u, (double)s.v, (double)psi_v, (double)d_v,
                  (double)s.accept_radius_mm);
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
    // 纵向脉冲到期必须按本机时间停车：连续速度不会自己停，等下一帧才 release 就超走一段。
    if(s.fine_drive_ms && now-s.fine_drive_ms>=s.fine_drive_dur_ms){
        ctrl_release_retract_velocity();s.fine_drive_ms=0;s.fine_drive_dur_ms=0;s.fine_n=0;s.quiet_ms=now;
    }
    if (!ctrl_is_present()) { align_finish(ALIGN_R_OFFLINE); return; }
    if (s.state == ALIGN_PRESET) { align_do_preset(now); align_publish(now); return; }
    if (ctrl_axis_failed(ARM_AXIS_LIFT) || ctrl_axis_failed(ARM_AXIS_EXTEND)) {
        LOG.printf("[AV!] @axis_failed lift=%d ext=%d\n",(int)ctrl_axis_failed(ARM_AXIS_LIFT),(int)ctrl_axis_failed(ARM_AXIS_EXTEND));
        align_finish(ALIGN_R_MOVE_FAIL); return;
    }
    uint32_t frame_id=0;
    if (!arm_cam_pop(s_frame_items,&s_frame_n,&s_frame_age,&frame_id)) {
        // 新帧间保持上一条速度，但绝不拿同一帧重复决策或累计稳态。
        if (!arm_cam_vision_ready(ARM_CAM_FRAME_TTL_MS)) {
            align_stop_velocity(); s.hold = 0; s.quiet_ms = 0; s.psi_stable = 0;s.psi_window_n=0;s.psi_stable_since=0; s.fine_n = 0; s.fine_since=0;s.fine_margin_ok=false; s.psi_center_since=0;s.psi_center_frames=0;
            if (s.state == ALIGN_SETTLE) s.t_state = now;
        }
        // 相机断流看门狗：臂端相机只在收到抓帧模式后才上行，若那条命令丢了/被吞，
        // 无新帧时停住等待，按间隔重发模式，不按累计时长放弃。
        // ⚠ 重复发同一个 PERIODIC 无效（相机侧边沿触发）⇒ 断流重试必须先落 STANDBY
        //    再回 PERIODIC（一次真正的边沿），否则看门狗等于空转、表现为"原地等待"。
        if (!arm_cam_vision_ready(ARM_VIS_STREAM_WD_MS)) {
            if (s.stream_wd_phase == 0 && now - s.stream_retry_ms >= ARM_VIS_STREAM_WD_MS) {
                if (s.stream_wd_n < UINT16_MAX) ++s.stream_wd_n;
                arm_cam_set_capture_mode(ARM_CAP_STANDBY);          // 先落 0
                s.stream_wd_phase = 1; s.stream_wd_edge_ms = now;
                LOG.printf("[AV!] 相机断流 >%dms：落 STANDBY #%u\n",
                              (int)ARM_VIS_STREAM_WD_MS, (unsigned)s.stream_wd_n);
            } else if (s.stream_wd_phase == 1 &&
                       now - s.stream_wd_edge_ms >= ARM_VIS_STREAM_DWELL_MS) {
                arm_cam_set_capture_mode(ARM_CAP_PERIODIC);          // 停够 dwell 再回 1
                arm_cam_clear_queue();
                s.stream_wd_phase = 0; s.stream_retry_ms = now;
                LOG.printf("[AV!] 相机断流：停 %dms 后回 PERIODIC #%u\n",
                              (int)ARM_VIS_STREAM_DWELL_MS, (unsigned)s.stream_wd_n);
            }
        } else if (s.stream_wd_phase) {
            s.stream_wd_phase = 0;   // 帧回来了，相位复位
        }
        // 等待新帧并节流重发，不按局部计时放弃。
        align_publish(now); return;
    }
    if ((uint32_t)(frame_id - s.frame_id) != 1) {
        // 最新缓存跨过了未检查的消息，不能把中间未知样本算作连续稳定。
        s.hold = 0; s.psi_stable = 0;s.psi_window_n=0;s.psi_stable_since=0; s.quiet_ms = 0; s.fine_n = 0;s.fine_since=0;s.fine_margin_ok=false;
        if (s.state == ALIGN_SETTLE) s.t_state = now;
    }
    s.frame_id = frame_id;
    s.stream_retry_ms=now;
    // SETTLE 只按帧内 ±验收带累计；提前放行（按帧内抖动）实测不如死等：
    // "帧间几乎不动"在机构还在缓慢回弹时同样成立，提前采信等于把回弹中的落点当终值。
    if(s.state==ALIGN_ACQUIRE && s_acq_count<ALIGN_ACQ_LOG_N){
        s_acq_n[s_acq_count]=s_frame_n;s_acq_age[s_acq_count]=s_frame_age;
        memcpy(s_acq_log[s_acq_count],s_frame_items,s_frame_n*sizeof(arm_cam_item_t));++s_acq_count;
    }
    if (!align_read_target()) {
        align_stop_velocity(); s.hold = 0; s.quiet_ms = 0; s.psi_stable = 0;s.psi_window_n=0;s.psi_stable_since=0; s.fine_n = 0; s.fine_since=0;s.fine_margin_ok=false; s.psi_center_since=0;s.psi_center_frames=0;
        if (s.state == ALIGN_SETTLE) s.t_state = now;
        // 保留原目标关联，停住等待恢复，不按累计时长退出。
        align_publish(now); return;
    }
    if(!align_single_large() || !align_centered()){s.psi_center_since=0;s.psi_center_frames=0;}
    // 触边方向恢复优先于中心/形状/尺度出口。半环形状不合格仍允许先回收完整视野。
    if (s.state != ALIGN_ACQUIRE && s.state != ALIGN_SELECT) {
        if (s.target_edge) {
            ctrl_release_lower_velocity(); s.hold = 0; s.quiet_ms = 0;
            if (s.state != ALIGN_COARSE) {
                s.approach_phase=0;
                align_enter(ALIGN_COARSE);
            }
            align_do_coarse(now); align_publish(now); return;
        }
        if (!align_shape_ok(s.w_px, s.h_px)) {
            align_stop_velocity(); s.hold = 0; s.quiet_ms = 0; s.psi_stable = 0;s.psi_window_n=0;s.psi_stable_since=0; s.fine_n = 0; s.fine_since=0;s.fine_margin_ok=false; s.psi_center_since=0;s.psi_center_frames=0;
            if (s.state == ALIGN_SETTLE) s.t_state = now;
            if (s.bad_shape_ms == 0) {
                s.bad_shape_ms = now;
                LOG.printf("[AV] 暂停异常形状 w=%u h=%u cu=%.3f cv=%.3f\n", s.w_px, s.h_px, (double)s.cu, (double)s.cv);
            }
            align_publish(now); return; // 异常帧不行动、不累计；不拿旧误差填零
        }
        s.bad_shape_ms = 0;
        if (s.w_px > ARM_VIS_BOX_MAX_PX || s.h_px > ARM_VIS_BOX_MAX_PX) {
            align_stop_velocity(); s.hold=0; s.fine_n=0; s.fine_margin_ok=false;
            if(s.state==ALIGN_SETTLE)s.t_state=now;
            align_publish(now); return; // 不可信尺寸暂停，不当作机械故障
        }
    }
    // 期望半径带**不在行进段监测**。它只在最终验收判一次：
    // 观测半径落在 accept_radius_mm±ARM_ALIGN_RADIUS_BAND_MM 才算通过。
    // 行进段的判带会把"要靠移动才能收敛到目标环"这一正常过程判死。
    switch (s.state) {
    case ALIGN_ACQUIRE: align_enter(ALIGN_SELECT); break;
    case ALIGN_SELECT: align_enter(ALIGN_COARSE); break;
    case ALIGN_COARSE: align_do_coarse(now); break;
    case ALIGN_RANGE:
    case ALIGN_EXCLUSIVE: align_do_descend(now); break;
    case ALIGN_FINE: align_do_fine(now); break;
    case ALIGN_SETTLE: align_do_settle(now); break;
    case ALIGN_VERIFY: align_do_verify(now); break;
    default: break;
    }
    align_publish(now);
    // 诊断遥测（只打印，不作为失败/放弃判据）：静默卡住时用它定位阻塞标志。
    static uint32_t s_diag_ms = 0;
    if (now - s_diag_ms >= ALIGN_DIAG_MS) {
        s_diag_ms = now;
        LOG.printf("[AV?] 诊断 state=%s u=%.1f v=%.1f w=%u n=%u psi_pend=%d rot_busy=%d "
                      "frame=%lu fine_n=%u margin=%d settle_bad=%u d=%ld z=%ld edge=%02x\n",
                      align_state_name(s.state), (double)s.u, (double)s.v, (unsigned)s.w_px,
                      (unsigned)s.n_rings, (int)s.psi_pending, (int)ctrl_rotate_busy(),
                      (unsigned long)s.frame_id, (unsigned)s.fine_n, (int)s.fine_margin_ok,
                      (unsigned)s.settle_bad_count, (long)ctrl_axis_counts(ARM_AXIS_EXTEND),
                      (long)ctrl_axis_counts(ARM_AXIS_LIFT), (unsigned)s.edge_sides);
    }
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
        out->pose.lower_mm       = align_lift_mm(s_pub.z_counts);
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
