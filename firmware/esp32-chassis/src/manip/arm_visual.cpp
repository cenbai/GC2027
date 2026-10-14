// 视觉对中策略：保视粗定位 → 下降缩小视场/放大目标 → 固定高度精对中。
// 计算与执行全在 arm 域；相机只测量，桥只启动/中止/读状态。
#include <Arduino.h>
#include <math.h>
#include <string.h>
#include "chassis_config.h"
#include "link/arm_cam.h"
#include "manip/arm_vis_internal.h"   // 内部共享面（本模块多文件）



bool arm_vis_start(float psi_target_deg) {
    return arm_vis_start_at(psi_target_deg, ARM_VIS_D_PRESET_COUNTS);
}

bool arm_vis_start_at(float psi_target_deg, int32_t d_counts) {
    if (arm_vis_active() || !arm_is_calibrated() || !arm_is_present() || arm_is_busy() || arm_rot_busy()) return false;
    // 目标角可运行期指定（连续扫描要对中“刚看见的那一个环”）。<0 ⇒ 用宏的示教角（原行为）。
    // 高侧预置角 = 目标角 + 同一份同向偏置，保持“减角逼近”这一与放置示教一致的到位方向。
    const float offset = ARM_VIS_PSI_PRESET_DEG - ARM_VIS_PSI_TARGET_DEG;
    const float target = (psi_target_deg < 0.0f) ? ARM_VIS_PSI_TARGET_DEG : psi_target_deg;
    const float preset = target + offset;
    if (!(target >= ARM_ROT_MIN_DEG && target <= ARM_ROT_SOFT_MAX_DEG)) return false;   // NaN 也在此被拒
    if (preset < ARM_ROT_MIN_DEG || preset > ARM_ROT_SOFT_MAX_DEG) return false;
    stop_velocity(); memset(&s, 0, sizeof(s));s_acq_count=0;
    s.psi_target_deg = target; s.psi_preset_deg = preset;
    // d_counts<=0 ⇒ 保持当前伸出距离就地起对中（交接“保半径”）。见 do_preset 预置①。
    s.d_preset = (d_counts > 0) ? d_counts : 0;
    s.handoff = (psi_target_deg >= 0.0f);   // 运行期指定目标角 = 交接启动
    s.handoff_full_locked = false;
    s.state = ARM_VIS_PRESET; s.t0 = s.t_state = s.command_ms = s.last_target_ms = millis();
    s.stream_retry_ms=s.t0; // 启动重试时钟，避免以系统运行时长触发立即重发
    s.psi_deg = arm_rot_command_deg(); // 命令角不是测量角，不假定每轮从校准0°开始
    s.kd_est = ARM_VIS_K_D_LOW_PX_PER_MM; // 低位实测初值；每窗按真实位移再更新
    s.fine_b_est = ARM_VIS_PSI_BACKLASH_DEG; // 换向回差先验（15 条换向步反解 1.33±0.09°），轮内在线修正
    s.fine_prev_u = 1e9f; s.fine_seen_u = false;
    s.kd_have_prev = false;
    arm_cam_set_capture_mode(ARM_CAP_STANDBY);
    arm_cam_clear_queue();
    publish(s.t0);
    Serial.printf("[AV] 启动（目标角 ψ%.1f°/预置 ψ%.1f°/d%d%s/z%d，精修带%.2fpx，无累计时间失败门）\n",
                  (double)s.psi_target_deg,(double)s.psi_preset_deg,
                  (int)(s.d_preset > 0 ? s.d_preset : arm_get_pos(ARM_AXIS_EXTEND)),
                  s.d_preset > 0 ? "" : "（保半径）",
                  (int)ARM_LIFT_GROUND_CONTACT_COUNTS,(double)ARM_VIS_FINE_SETTLE_PX);
    return true;
}
void arm_vis_abort(void) { if (arm_vis_active()) finish(ARM_VIS_R_ABORTED); }
bool arm_vis_active(void) {
    return s.state != ARM_VIS_IDLE && s.state != ARM_VIS_DONE && s.state != ARM_VIS_FAIL;
}
void arm_vis_tick(void) {
    if (!arm_vis_active()) return;
    const uint32_t now = millis();
    if (now - s.last_tick < ARM_VIS_TICK_MS) return;
    s.last_tick = now;
    // 速度脉冲到期必须按本机时间停车，不能等下一帧到来才停。
    if(s.fine_drive_ms && now-s.fine_drive_ms>=s.fine_drive_dur_ms){
        arm_servo_release(ARM_AXIS_EXTEND);s.fine_drive_ms=0;s.fine_drive_dur_ms=0;s.fine_n=0;s.quiet_ms=now;
    }
    if (!arm_is_present()) { finish(ARM_VIS_R_OFFLINE); return; }
    if (s.state == ARM_VIS_PRESET) { do_preset(now); publish(now); return; }
    if (arm_axis_failed(ARM_AXIS_LIFT) || arm_axis_failed(ARM_AXIS_EXTEND)) {
        Serial.printf("[AV!] @axis_failed lift=%d ext=%d\n",(int)arm_axis_failed(ARM_AXIS_LIFT),(int)arm_axis_failed(ARM_AXIS_EXTEND));
        finish(ARM_VIS_R_MOVE_FAIL); return;
    }
    uint32_t frame_id=0;
    if (!arm_cam_pop(s_frame_items,&s_frame_n,&s_frame_age,&frame_id)) {
        // 新帧间保持上一条速度，但绝不拿同一帧重复决策或累计稳态。
        if (!arm_cam_vision_ready(ARM_CAM_FRAME_TTL_MS)) {
            stop_velocity(); s.hold = 0; s.quiet_ms = 0; s.psi_stable = 0;s.psi_window_n=0;s.psi_stable_since=0; s.fine_n = 0; s.fine_since=0;s.fine_margin_ok=false; s.psi_center_since=0;s.psi_center_frames=0;
            if (s.state == ARM_VIS_SETTLE) s.t_state = now;
        }
        // 相机断流看门狗：臂端相机只在收到抓帧模式后才上行，若那条命令丢了/被吞，
        // 无新帧时停住等待，按间隔重发模式，不按累计时长放弃。
        // ⚠ 实测 2026-10-13：**重复发同一个 PERIODIC 无效**（相机侧边沿触发，连发 #25~#28 仍无帧，
        //   一直卡到 954ms+25s 后靠桥侧 mode 0→1 才恢复）。所以断流重试必须**先落 STANDBY 再回
        //   PERIODIC（一次真正的边沿）**，否则看门狗等于空转、表现为“原地等待”。
        if (!arm_cam_vision_ready(ARM_VIS_STREAM_WD_MS)) {
            if (s.stream_wd_phase == 0 && now - s.stream_retry_ms >= ARM_VIS_STREAM_WD_MS) {
                if (s.stream_wd_n < UINT16_MAX) ++s.stream_wd_n;
                arm_cam_set_capture_mode(ARM_CAP_STANDBY);          // 先落 0
                s.stream_wd_phase = 1; s.stream_wd_edge_ms = now;
                Serial.printf("[AV!] 相机断流 >%dms：落 STANDBY #%u\n",
                              (int)ARM_VIS_STREAM_WD_MS, (unsigned)s.stream_wd_n);
            } else if (s.stream_wd_phase == 1 &&
                       now - s.stream_wd_edge_ms >= ARM_VIS_STREAM_DWELL_MS) {
                arm_cam_set_capture_mode(ARM_CAP_PERIODIC);          // 停够 dwell 再回 1
                arm_cam_clear_queue();
                s.stream_wd_phase = 0; s.stream_retry_ms = now;
                Serial.printf("[AV!] 相机断流：停 %dms 后回 PERIODIC #%u\n",
                              (int)ARM_VIS_STREAM_DWELL_MS, (unsigned)s.stream_wd_n);
            }
        } else if (s.stream_wd_phase) {
            s.stream_wd_phase = 0;   // 帧回来了，相位复位
        }
        // 等待新帧并节流重发，不按3秒局部计时放弃。
        publish(now); return;
    }
    if ((uint32_t)(frame_id - s.frame_id) != 1) {
        // 最新缓存跨过了未检查的消息，不能把中间未知样本算作连续稳定。
        s.hold = 0; s.psi_stable = 0;s.psi_window_n=0;s.psi_stable_since=0; s.quiet_ms = 0; s.fine_n = 0;s.fine_since=0;s.fine_margin_ok=false;
        if (s.state == ARM_VIS_SETTLE) s.t_state = now;
    }
    s.frame_id = frame_id;
    s.stream_retry_ms=now;
    // ⚠ 试过按帧内实测提前放行沉降（连续 N 帧 |u| 抖动 < 阈值就结束等待）：三批都不如死等。
    //   QUIET_PX=0.35/5帧/120ms → 3.62s、5.62s（median 5.62，4/10<5s）；
    //   收紧到 0.20/6帧/150ms → median 4.67、6/10<5s。基线的死等 250ms 是 median 4.06、69%<5s。
    //   原因："帧间几乎不动"在机构还在缓慢回弹时同样成立，提前采信等于把回弹中的落点当终值。
    if(s.state==ARM_VIS_ACQUIRE && s_acq_count<12){
        s_acq_n[s_acq_count]=s_frame_n;s_acq_age[s_acq_count]=s_frame_age;
        memcpy(s_acq_log[s_acq_count],s_frame_items,s_frame_n*sizeof(arm_cam_item_t));++s_acq_count;
    }
    if (!read_target()) {
        stop_velocity(); s.hold = 0; s.quiet_ms = 0; s.psi_stable = 0;s.psi_window_n=0;s.psi_stable_since=0; s.fine_n = 0; s.fine_since=0;s.fine_margin_ok=false; s.psi_center_since=0;s.psi_center_frames=0;
        if (s.state == ARM_VIS_SETTLE) s.t_state = now;
        // 保留原目标关联，停住等待恢复，不按累计时长退出。
        publish(now); return;
    }
    if(!single_large() || !centered()){s.psi_center_since=0;s.psi_center_frames=0;}
    // 触边方向恢复优先于中心/形状/尺度出口。半环形状不合格仍允许先回收完整视野。
    if (s.state != ARM_VIS_ACQUIRE && s.state != ARM_VIS_SELECT) {
        if (s.target_edge) {
            arm_servo_release(ARM_AXIS_LIFT); s.hold = 0; s.quiet_ms = 0;
            if (s.state != ARM_VIS_COARSE) {
                s.approach_phase=0;s.fine_normalized=false;
                enter(ARM_VIS_COARSE);
            }
            do_coarse(now); publish(now); return;
        }
        if (!shape_ok(s.w_px, s.h_px)) {
            stop_velocity(); s.hold = 0; s.quiet_ms = 0; s.psi_stable = 0;s.psi_window_n=0;s.psi_stable_since=0; s.fine_n = 0; s.fine_since=0;s.fine_margin_ok=false; s.psi_center_since=0;s.psi_center_frames=0;
            if (s.state == ARM_VIS_SETTLE) s.t_state = now;
            if (s.bad_shape_ms == 0) {
                s.bad_shape_ms = now;
                Serial.printf("[AV] 暂停异常形状 w=%u h=%u cu=%.3f cv=%.3f\n", s.w_px, s.h_px, (double)s.cu, (double)s.cv);
            }
            publish(now); return; // 异常帧不行动、不累计；不拿旧误差填零
        }
        s.bad_shape_ms = 0;
        if (s.w_px > ARM_VIS_BOX_MAX_PX || s.h_px > ARM_VIS_BOX_MAX_PX) {
            stop_velocity(); s.hold=0; s.fine_n=0; s.fine_margin_ok=false;
            if(s.state==ARM_VIS_SETTLE)s.t_state=now;
            publish(now); return; // 不可信尺寸暂停，不当作机械故障
        }
    }
    switch (s.state) {
    case ARM_VIS_ACQUIRE: enter(ARM_VIS_SELECT); break;
    case ARM_VIS_SELECT: enter(ARM_VIS_COARSE); break;
    case ARM_VIS_COARSE: do_coarse(now); break;
    case ARM_VIS_RANGE:
    case ARM_VIS_EXCLUSIVE: do_descend(now); break;
    case ARM_VIS_FINE: do_fine(now); break;
    case ARM_VIS_SETTLE: do_settle(now); break;
    default: break;
    }
    publish(now);
}
const arm_vis_status_t *arm_vis_status(void) { return &s_pub; }
const char *arm_vis_state_name(uint8_t st) {
    switch (st) {
    case ARM_VIS_IDLE: return "IDLE"; case ARM_VIS_PRESET: return "PRESET";
    case ARM_VIS_ACQUIRE: return "ACQUIRE"; case ARM_VIS_SELECT: return "SELECT";
    case ARM_VIS_COARSE: return "COARSE"; case ARM_VIS_RANGE: return "RANGE";
    case ARM_VIS_EXCLUSIVE: return "EXCL"; case ARM_VIS_FINE: return "FINE";
    case ARM_VIS_SETTLE: return "SETTLE"; case ARM_VIS_DONE: return "DONE";
    case ARM_VIS_FAIL: return "FAIL"; default: return "?";
    }
}