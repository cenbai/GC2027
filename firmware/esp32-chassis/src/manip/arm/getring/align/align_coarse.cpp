// ── 三环适配粗段：预置 → 下降放大/单环排他 ────────────────────────────
// 职责：把臂摆到视觉工作构型；下降靠缩小视场获得单个完整大环，再交公共会话精修。
//       保视/粗修/精修已归 vision_servo，本文件不再持有二维控制律。
// 单位：像素残差（px）、角度（度）、速度（mm/s）；计数只在 ctrl 边界出现。
// 依赖：align_internal.h、vision_servo_session.h、ctrl.h、link/arm_cam.h。
// 禁止：不按半径带夹带行进（半径只在最终验收判）、不把"够不着"伪装成等待；
//       不在下降段重做公共粗修（会形成 RANGE↔COARSE 自激）。

#include <Arduino.h>
#include "link/usb_tx.h"
#include <math.h>

#include "manip/arm/getring/align/align_internal.h"
#include "chassis_config.h"
#include "link/arm_cam.h"
#include "manip/arm/ctrl/ctrl.h"

void align_do_preset(uint32_t now) {
    // 只核对本轮已发轴的故障；新预置命令由 ctrl 清除其旧状态，允许显式重试。
    if ((s.preset_step >= 1 && ctrl_axis_failed(ARM_AXIS_LIFT)) ||
        (s.preset_step >= 2 && ctrl_axis_failed(ARM_AXIS_EXTEND))) {
        align_finish(ALIGN_R_MOVE_FAIL); return;
    }
    if (now - s.command_ms < ARM_VIS_CMD_HOLD_MS) return;
    // 预置按"谁真正挡路"分步等待，不所有轴一起等：抬离一到位就摆转臂，
    // 转臂一摆过 100° 就开始下降——伸缩轴全程并行。
    switch (s.preset_step) {
    case 0: {
        // ① 抬离上端定位块（给转臂让位，也是 ψ<100° 时唯一允许的下降行程）+ 伸缩，并行。
        //    转臂本来就在大角度且离目标角很近时不用摆大弯，抬离省掉（上一动作多半已就位）。
        const bool at_stop = ctrl_axis_counts(ARM_AXIS_LIFT) <= ARM_LIFT_STOW_PULSES + ARM_SERVO_DEAD_COUNTS;
        const bool handoff_swing = s.handoff &&
            fabsf(s.psi_preset_deg - s.psi_deg) > ARM_VIS_PSI_SMALL_DEG;
        // 扫描后可能停在深位却要去另一个环的大角：不能按"已在工作高度"省略抬臂。
        const bool swing_big = handoff_swing || (at_stop &&
            (s.psi_deg < ARM_LIFT_PSI_GUARD_DEG ||
             fabsf(s.psi_preset_deg - s.psi_deg) > ARM_VIS_PSI_SMALL_DEG));
        s.preset_swing = swing_big;
        // 过渡档：抬离只是给转臂让位（下一步是另一根轴），升降终端位姿不参与接触。
        if (swing_big && !ctrl_lower_to_mm(align_lift_mm(ARM_LIFT_STOW_PULSES), ARM_SETTLE_TRANSIT)) { align_finish(ALIGN_R_MOVE_FAIL); return; }
        // d_preset<=0 = 交接"保半径"：扫描刚在这个 d 上看见环，就地从当前 d 起对中，
        // 不拉回示教 d（半径不带过来，环可能直接不在视野里）。
        // 过渡档：伸缩只是把对中起始半径摆好（下一步是视觉观测），终端位姿不参与接触。
        if (s.d_preset > 0 &&
            !ctrl_retract_to_mm(align_ext_mm(s.d_preset), ARM_SETTLE_TRANSIT)) { align_finish(ALIGN_R_MOVE_FAIL); return; }
        s.command_ms = now; ++s.preset_step;
        LOG.printf("[AV] 预置① %s ∥ d=%d%s\n", swing_big?"抬离 z=15000":"免抬离",
                      (int)(s.d_preset > 0 ? s.d_preset : ctrl_axis_counts(ARM_AXIS_EXTEND)),
                      s.d_preset > 0 ? "" : "（保当前半径）"); break;
    }
    case 1: {
        // ② 只等**升降**抬离到位就摆转臂；伸缩继续在后面并行跑。
        if (s.preset_swing && ctrl_axis_busy(ARM_AXIS_LIFT)) return;
        s.preset_swing_deg = fabsf(s.psi_preset_deg - s.psi_deg); // 供③按摆幅选观察窗
        if (s.preset_swing_deg < ARM_VIS_PSI_MIN_STEP_DEG) { ++s.preset_step; break; }
        if (!align_command_psi_deg(s.psi_preset_deg - s.psi_deg)) return;
        s.command_ms = now; ++s.preset_step;
        LOG.printf("[AV] 预置② ψ=%.1f°\n", (double)s.psi_preset_deg);
        break;
    }
    case 2: {
        // ③ 转臂摆过 100° 才允许大行程下降（ψ<100° 夹爪在底盘上方会撞底盘）。
        //    观察窗按**本次摆幅**取：整段观察窗是给"大摆扫过、画面还在晃"留的；
        //    交接里预置② 只多摆几度，扫完即静止，等满白等。
        const uint32_t swing_obs =
            (s.preset_swing_deg <= ARM_VIS_PSI_SMALL_DEG)
                ? (uint32_t)ARM_VIS_CMD_HOLD_MS : (uint32_t)ARM_VIS_PSI_OBSERVE_MS;
        if (ctrl_rotate_busy() || now - s.command_ms < swing_obs) return;
        if (fabsf(s.psi_target_deg - s.psi_deg) >= ARM_VIS_PSI_MIN_STEP_DEG &&
            !align_command_psi_deg(s.psi_target_deg - s.psi_deg)) return;
        // 下降与转臂减角回示教角并行；伸缩若还没跑完也随它并行（三轴互不干涉）。
        // 过渡档：到工作深度后立即开相机进 ACQUIRE 视觉观测，升降终端位姿不参与接触。
        // 直接落到**三环观测高度**（= 下降排他的目标高度），避免"降到观测高 → 再降 25mm 排他"的双段行程。
        if (!ctrl_lower_to_mm(align_lift_mm(ARM_ALIGN_OBS_LOWER_COUNTS), ARM_SETTLE_TRANSIT)) { align_finish(ALIGN_R_MOVE_FAIL); return; }
        // 相机提前进入周期流：下降过程中就在收帧，到位那一刻就有可用帧，省掉接管延迟。
        arm_cam_set_capture_mode(ARM_CAP_PERIODIC);
        s.command_ms = now; ++s.preset_step;
        LOG.printf("[AV] 预置③ 观测高度 z=%d ∥ ψ=%.1f°\n",
                      (int)ARM_ALIGN_OBS_LOWER_COUNTS,(double)s.psi_target_deg); break;
    }
    default:
        if (ctrl_axis_busy(ARM_AXIS_LIFT) || ctrl_axis_busy(ARM_AXIS_EXTEND)) return;
        // 真正核对两个方向的残差，不因 busy=false 就跳过未到位预置。
        {
            const bool ext_out = s.d_preset > 0 &&
                abs(ctrl_axis_counts(ARM_AXIS_EXTEND) - s.d_preset) > ARM_SERVO_DEAD_COUNTS;
            const bool lift_out = abs(ctrl_axis_counts(ARM_AXIS_LIFT) - ARM_ALIGN_OBS_LOWER_COUNTS) > ARM_SERVO_DEAD_COUNTS;
            if (ext_out || lift_out) {
                if (s.preset_retries < UINT8_MAX) ++s.preset_retries; // 仅统计
                LOG.printf("[AV] 预置停车复核超差，纠正原目标 #%u z=%ld d=%ld\n", s.preset_retries,
                              (long)ctrl_axis_counts(ARM_AXIS_LIFT), (long)ctrl_axis_counts(ARM_AXIS_EXTEND));
                // 过渡档：纠正预置位后仍要进 ACQUIRE 视觉观测，两轴终端位姿都不参与接触。
                if ((lift_out && !ctrl_lower_to_mm(align_lift_mm(ARM_ALIGN_OBS_LOWER_COUNTS), ARM_SETTLE_TRANSIT)) ||
                    (ext_out && !ctrl_retract_to_mm(align_ext_mm(s.d_preset), ARM_SETTLE_TRANSIT))) {
                    align_finish(ALIGN_R_MOVE_FAIL); return;
                }
                s.command_ms = now; return;
            }
        }
        arm_cam_clear_queue();
        s.frame_id = arm_cam_stats()->vision; // 预置前缓存不能成为首帧
        // 首次模式帧 TX 失败仍允许重发，无帧期间停止等待。
        arm_cam_set_capture_mode(ARM_CAP_PERIODIC);
        align_enter(ALIGN_ACQUIRE); break;
    }
}
// 该方向是否已被器件软限位钳死：device 的 servo_velocity 撞到"限位余量"时
// **不报错**、把速度钳成 0 仍返回成功，上层必须自己判，否则会永远等一个不会发生的位移。
static bool ext_cannot_move(int dir) {   // dir=+1 回缩，-1 伸出
    const int32_t d = ctrl_axis_counts(ARM_AXIS_EXTEND);
    if (dir > 0) return d >= ARM_EXTEND_MAX_PULSES - ARM_SERVO_VEL_MARGIN_C2;
    return d <= ARM_EXTEND_MIN_PULSES + ARM_SERVO_VEL_MARGIN_C2;
}

void align_do_descend(uint32_t now) {
    // ── 双向档：太近就抬升 ───────────────────────────────────────────
    // 原来只判"不够大 ⇒ 下降"，没有任何"太大 ⇒ 抬升"的出口；一旦真实大框被排除、
    // 或目标本身已经饱和，下降就没有终点（2026-11-06 实机：一路压到 170mm 深度上限）。
    // 这里把 remain 调成双向：正 ⇒ 下降、负 ⇒ 抬升，|remain| 进带后再走原有精修门。
    {
        const float remain_now = align_target_w_px() - (float)s.w_px;
        if (s.target_oversize || remain_now < -ARM_VIS_RANGE_TOL_PX) {
            const float vz_up = clampf(remain_now * ARM_VIS_V_Z_PER_PX,
                                       -ARM_VIS_V_Z_MAX, -ARM_VIS_V_Z_EXCL_MM_S);
            align_velocity(ARM_AXIS_LIFT, vz_up);
            return;
        }
    }
    // 公共会话已在 COARSE 交付前完成转臂观察；下降只处理三环专有排他。
    // 下降只满足最小测量尺度+单环；排他降得更低后绝不反向升回固定框宽。
    // 下降途中不因**小幅偏心**折回粗修：下降本身会通过耦合把 u/v 推走，
    //    "折回粗修→修好→再下降→再被推走"就是 RANGE↔COARSE 自激。
    // 折回判据 = 几何事实：**框正在出画**（与粗修退出带同源的 vision_servo_frame_*_limit_px）。
    // 不用固定 22px：那个数只是"某一帧框宽下刚好还在画内"的快照；框宽随下降增长后，
    // 固定值会同时高于/低于真实边界 —— "折回说别降、粗修说已到位"的缝隙就是这么来的。
    const bool v_stuck = ext_cannot_move((s.v > 0.0f) ? 1 : -1);
    const bool far_out = fabsf(s.u) > vision_servo_frame_u_limit_px((float)s.w_px) ||
                         (!v_stuck && fabsf(s.v) > vision_servo_frame_v_limit_px((float)s.h_px));
    if (s.target_edge || far_out) { align_stop_velocity(); align_enter(ALIGN_COARSE); vision_servo_resume_coarse(); return; }
    // 精修只处理**带内**小残差：尺度就绪 ≠ 可以进精修。大残差（>ARM_VIS_COARSE_PX）进 FINE
    // 会永久卡住——2026-11-05 台架实测 u=70.7px 在 FINE 里 d/psi 不动、命令任务被占死。
    const bool fine_band_ok = fabsf(s.u) <= ARM_VIS_COARSE_PX && fabsf(s.v) <= ARM_VIS_COARSE_PX;
    if (align_single_large() && fine_band_ok) { s.scale_ready = true; s.bad_rings_ms=0; align_stop_velocity(); align_enter(ALIGN_FINE); vision_servo_resume_fine(); return; }
    if (align_single_large() && !fine_band_ok) {
        // 尺度到位但残余还在带外 ⇒ 回粗修把它拉回带内（不新增状态、不设配额）。
        align_stop_velocity(); align_enter(ALIGN_COARSE); vision_servo_resume_coarse(); return;
    }
    // 还能继续下降时就直接降（排他本来就是靠下降缩小视场），不必先等闪烁确认；
    // 只有"已经降到不能再降"时才需要区分"多环是真的"还是"边缘伪框闪了一下"。
    const bool can_desc = align_lift_can_descend() && s.w_px < ARM_VIS_MAX_W_PX && s.h_px < ARM_VIS_MAX_W_PX;
    if (!can_desc && !align_multi_persist(now)) { align_stop_velocity(); return; }
    s.bad_rings_ms = 0;
    // 已完整且单环的大框可验收；尺寸上限只阻止未达标时继续下降，不能否定当前示教位置。
    if (!can_desc) {
        if(now-s.drop_log_ms>=ARM_VIS_STREAM_WD_MS){
            s.drop_log_ms=now;
            LOG.printf("[AV] 下降边界暂停 can=%d w=%u h=%u rings=%u z=%ld\n",
                          (int)align_lift_can_descend(),s.w_px,s.h_px,s.n_rings,(long)ctrl_axis_counts(ARM_AXIS_LIFT));
        }
        // 禁止继续下降，停住等待有效单环恢复；无累计截止。
        align_stop_velocity(); return;
    }
    if (ext_cannot_move((s.v > 0.0f) ? 1 : -1)) {
        if (fabsf(s.v) <= ARM_VIS_DZ_V_PX) {
            // 旁路②**不判半径带**（理由同旁路①：半径只在到点复核验收）。
            LOG.printf("[AV] 下降段伸缩该向已到极限 v=%.1f（反算带内）⇒ 转精修\n", (double)s.v);
            s.scale_ready = true; s.bad_rings_ms=0;
            align_stop_velocity();
            align_enter(ALIGN_FINE); vision_servo_resume_fine();
        } else {
            LOG.printf("[AV!] 下降段伸缩已到极限且残余超带 v=%.1f ⇒ MOVE_FAIL\n", (double)s.v);
            align_finish(ALIGN_R_MOVE_FAIL);
        }
        return;
    }
    if (!align_drive_extend(ARM_VIS_V_STOP_V_PX)) {
        // 伸缩已到行程极限：纵向残余由结果位姿反算补掉，直接进精修，不再空转。
        if (fabsf(s.v) <= ARM_VIS_DZ_V_PX) {
            // 旁路③**不判半径带**（理由同旁路①）。
            LOG.printf("[AV] 下降段伸缩到极限 v=%.1f（在反算带内）⇒ 转精修\n", (double)s.v);
            s.scale_ready = true; s.bad_rings_ms=0;
            align_stop_velocity();
            align_enter(ALIGN_FINE); vision_servo_resume_fine();
            return;
        }
        LOG.printf("[AV!] 下降段纵向推进被拒且残余超带 v=%.1f ⇒ MOVE_FAIL\n", (double)s.v);
        align_finish(ALIGN_R_MOVE_FAIL);
        return;
    }
    const float remain = align_target_w_px() - (float)s.w_px;
    const float vz = remain > ARM_VIS_RANGE_TOL_PX ?
        clampf(remain * ARM_VIS_V_Z_PER_PX, ARM_VIS_V_Z_EXCL_MM_S, ARM_VIS_V_Z_MAX) :
        ARM_VIS_V_Z_EXCL_MM_S;
    if (s.state == ALIGN_RANGE && remain <= ARM_VIS_RANGE_TOL_PX) align_enter(ALIGN_EXCLUSIVE);
    align_velocity(ARM_AXIS_LIFT, vz);
}
