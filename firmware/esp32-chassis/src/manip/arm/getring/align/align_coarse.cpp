// ── 对中粗段：预置 → 保视粗定位 → 下降/排他 ────────────────────────────
// 职责：把臂从任意构型摆到视觉工作构型（预置），在可测尺度上把目标拉回画面
//       并居中（保视），再下降放大目标、做单环排他，最后交给低位精修。
// 单位：像素残差（px）、角度（度）、速度（mm/s）；计数只在 ctrl 边界出现。
// 依赖：align_internal.h、ctrl.h、link/arm_cam.h。
// 禁止：不按半径带夹带行进（半径只在最终验收判）、不把"够不着"伪装成等待
//       （到软限位 ⇒ 走反算接受或如实失败）。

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
        if (!align_command_psi_deg(s.psi_preset_deg - s.psi_deg, false)) return;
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
            !align_command_psi_deg(s.psi_target_deg - s.psi_deg, false)) return;
        // 下降与转臂减角回示教角并行；伸缩若还没跑完也随它并行（三轴互不干涉）。
        // 过渡档：到工作深度后立即开相机进 ACQUIRE 视觉观测，升降终端位姿不参与接触。
        if (!ctrl_lower_to_mm(align_lift_mm(ARM_LIFT_GROUND_CONTACT_COUNTS), ARM_SETTLE_TRANSIT)) { align_finish(ALIGN_R_MOVE_FAIL); return; }
        // 相机提前进入周期流：下降过程中就在收帧，到位那一刻就有可用帧，省掉接管延迟。
        arm_cam_set_capture_mode(ARM_CAP_PERIODIC);
        s.command_ms = now; ++s.preset_step;
        LOG.printf("[AV] 预置③ 工作高度 z=%d ∥ ψ=%.1f°\n",
                      (int)ARM_LIFT_GROUND_CONTACT_COUNTS,(double)s.psi_target_deg); break;
    }
    default:
        if (ctrl_axis_busy(ARM_AXIS_LIFT) || ctrl_axis_busy(ARM_AXIS_EXTEND)) return;
        // 真正核对两个方向的残差，不因 busy=false 就跳过未到位预置。
        {
            const bool ext_out = s.d_preset > 0 &&
                abs(ctrl_axis_counts(ARM_AXIS_EXTEND) - s.d_preset) > ARM_SERVO_DEAD_COUNTS;
            const bool lift_out = abs(ctrl_axis_counts(ARM_AXIS_LIFT) - ARM_LIFT_GROUND_CONTACT_COUNTS) > ARM_SERVO_DEAD_COUNTS;
            if (ext_out || lift_out) {
                if (s.preset_retries < UINT8_MAX) ++s.preset_retries; // 仅统计
                LOG.printf("[AV] 预置停车复核超差，纠正原目标 #%u z=%ld d=%ld\n", s.preset_retries,
                              (long)ctrl_axis_counts(ARM_AXIS_LIFT), (long)ctrl_axis_counts(ARM_AXIS_EXTEND));
                // 过渡档：纠正预置位后仍要进 ACQUIRE 视觉观测，两轴终端位姿都不参与接触。
                if ((lift_out && !ctrl_lower_to_mm(align_lift_mm(ARM_LIFT_GROUND_CONTACT_COUNTS), ARM_SETTLE_TRANSIT)) ||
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
        s.stream_retry_ms=now;
        align_enter(ALIGN_ACQUIRE); break;
    }
}
// 粗段实测增益：记住上一条转臂命令前后的 (ψ,u)，用实算斜率做割线。
// 模型 k=4.66·w/148 实测偏 30%；粗修一旦过冲，精修段要用两段逼近去追——
// 那是整轮 5s 与 10s 的分水岭。
static void coarse_learn(void) {
    if (!s.coarse_have) return;
    s.coarse_have = false;
    const float dpsi = s.psi_deg - s.coarse_psi0;
    if (fabsf(dpsi) < ALIGN_COARSE_LEARN_MIN_DEG) return;
    const float dd_mm = (float)(ctrl_axis_counts(ARM_AXIS_EXTEND) - s.coarse_d0) / ARM_EXTEND_COUNTS_PER_MM;
    if (fabsf(dd_mm) > ALIGN_COARSE_LEARN_MAX_COUPLE_MM) return;   // 伸缩同时动过：Δu 里混了耦合，不采信
    const float g = (s.u - s.coarse_u0) / dpsi;
    if (g > ALIGN_COARSE_SLOPE_MIN_PX_PER_DEG && g < ALIGN_COARSE_SLOPE_MAX_PX_PER_DEG)
        s.coarse_gain = s.coarse_gain > 0.0f
            ? ((1.0f - ALIGN_COARSE_LEARN_EMA) * s.coarse_gain + ALIGN_COARSE_LEARN_EMA * g)
            : g;
}
// 实测割线只在"模型附近"才采信：污染时它会给出 2.4px/° 这种一半的斜率，
// 步长直接翻倍 → 视野剧变 → 检出框剧变 → 策略再把剧变当新误差折回去。
// 摆动是策略自己造的，所以这里必须夹住增益。
static float coarse_k(void) {
    const float km = align_k_psi_px_per_deg();
    if (s.coarse_gain <= 0.0f) return km;
    return clampf(s.coarse_gain, ARM_VIS_COARSE_GAIN_LO * km, ARM_VIS_COARSE_GAIN_HI * km);
}
// 有实测斜率就敢走满，只有模型时才退回阻尼值。
static float coarse_damp(void) { return s.coarse_gain > 0.0f ? ALIGN_COARSE_DAMP_MEASURED : ARM_VIS_COARSE_DAMP; }
// 一步最多把视野推多少像素：步长按**视野位移**封顶，而不是按角度。
// 视野位移有界 ⇒ 相邻两帧的检出框可比 ⇒ 不会把"自己摆出来的新画面"当成新目标。
static float coarse_step_deg(float u_px) {
    const float k = coarse_k();
    const float lim = ARM_VIS_COARSE_MAX_PX / k;
    return coarse_damp() * clampf(-u_px / k, -lim, lim);
}
// 该方向是否已被器件软限位钳死：device 的 servo_velocity 撞到"限位余量"时
// **不报错**、把速度钳成 0 仍返回成功，上层必须自己判，否则会永远等一个不会发生的位移。
static bool ext_cannot_move(int dir) {   // dir=+1 回缩，-1 伸出
    const int32_t d = ctrl_axis_counts(ARM_AXIS_EXTEND);
    if (dir > 0) return d >= ARM_EXTEND_MAX_PULSES - ARM_SERVO_VEL_MARGIN_C2;
    return d <= ARM_EXTEND_MIN_PULSES + ARM_SERVO_VEL_MARGIN_C2;
}

// 伸缩已到行程端却还被要求继续同向外移 ⇒ 目标机械上不可达（真实故障：软限位）。
// 如实失败交上层上报，不把"够不着"伪装成等待。
static bool extend_at_limit(void) {
    const int32_t d = ctrl_axis_counts(ARM_AXIS_EXTEND);
    if (s.v < -ARM_VIS_COARSE_V_PX && d <= ARM_EXTEND_MIN_PULSES + ARM_SERVO_DEAD_COUNTS) return true;
    if (s.v > ARM_VIS_COARSE_V_PX && d >= ARM_EXTEND_MAX_PULSES - ARM_SERVO_DEAD_COUNTS) return true;
    return false;
}
static void coarse_arm(void) {
    s.coarse_u0 = s.u; s.coarse_psi0 = s.psi_deg;
    s.coarse_d0 = ctrl_axis_counts(ARM_AXIS_EXTEND); s.coarse_have = true;
    s.coarse_cf_have = false;   // 命令之后测量本就该变，重新起确认
}
// 单帧跳变不追：**没有对应命令**却跳 >ARM_VIS_COARSE_JUMP_PX 时，先确认一次再动。
// 把剧变后的检出框当成新误差猛折回去，摆动全是策略自己造的。
static bool coarse_confirm(float u_px) {
    if (!s.coarse_cf_have) { s.coarse_cf_u = u_px; s.coarse_cf_have = true; return true; }  // 首个样本直接采信
    if (fabsf(u_px - s.coarse_cf_u) > ARM_VIS_COARSE_JUMP_PX) {
        static uint32_t dbg_ms = 0;   // 诊断：确认门拒绝的频率（只打印）
        if (millis() - dbg_ms > ALIGN_CONFIRM_LOG_MS) {
            dbg_ms = millis();
            LOG.printf("[AV?] confirm拒绝 u=%.1f cf=%.1f Δ=%.1f\n",
                          (double)u_px, (double)s.coarse_cf_u, (double)fabsf(u_px - s.coarse_cf_u));
        }
        s.coarse_cf_u = u_px; return false;
    }
    s.coarse_cf_u = u_px;
    return true;
}
void align_do_coarse(uint32_t now) {
    // 粗定位仅保留目标：单条大修正，绝不做精修探测/斜坡拆分。
    if (!align_psi_ready(now)) { align_stop_velocity(); return; }
    coarse_learn();
    if (!align_coarse_needed()) { align_stop_velocity(); align_enter(ALIGN_RANGE); return; }
    if (!coarse_confirm(s.u)) { align_stop_velocity(); return; }   // 无命令的跳变先确认一次再动
    if (s.target_edge) {
        ctrl_release_lower_velocity(); s.scale_ready = false;
        const bool left = s.edge_sides & ARM_CAM_IF_EDGE_LEFT;
        const bool right = s.edge_sides & ARM_CAM_IF_EDGE_RIGHT;
        const bool top = s.edge_sides & ARM_CAM_IF_EDGE_TOP;
        const bool bottom = s.edge_sides & ARM_CAM_IF_EDGE_BOTTOM;
        if ((left && right) || (top && bottom) || s.edge_sides == 0) {
            align_stop_velocity(); return; // 方向不明确先停，等可信新帧
        }
        // 角落同时贴两条相邻边时，按"离画面中心更远的那一轴"先动，而不是无脑先水平。
        // ⚠ 伸缩位移会显著改变 u（d 走 30mm 让 u 漂 15..30px），而转臂对 v 的耦合很小。
        // 所以纵向没进带时**永远先做纵向**，否则纵向一开动就把刚修好的水平又推歪。
        const bool horiz = (left || right);
        const bool vert  = (top || bottom);
        const bool vert_ok = !vert && fabsf(s.v) <= ARM_VIS_COARSE_V_PX;
        const bool do_h  = horiz && vert_ok && (!vert || fabsf(s.u) >= fabsf(s.v));
        if (do_h) {
            // 右贴边→视野右移→内容左移→ψ减；左贴边反之。
            ctrl_release_retract_velocity();
            // 按"中心偏移"给成比例的大步：截断框中心有偏但方向可靠，够把目标拉回画面。
            // 加阻尼：粗段的目标是单调收敛，不是一步到位。转臂在低位实测斜率随
            // 框宽/几何在 5..15px/° 之间跳，满步修正必然来回。
            const float need=clampf(coarse_step_deg(s.u),-ARM_VIS_PSI_COARSE_MAX_DEG,ARM_VIS_PSI_COARSE_MAX_DEG);
            // 最小步必须高过舵机死区(≈0.3°可能完全不动)，又不能大到过冲。
            const float minstep=right?-ARM_VIS_PSI_EDGE_MIN_DEG:ARM_VIS_PSI_EDGE_MIN_DEG;
            const float step=fabsf(need)<fabsf(minstep)?minstep:need;
            LOG.printf("[AV] 贴边回收 u=%.1f v=%.1f w=%u 环=%u edge=%02x 步=%.1f°\n",
                          (double)s.u,(double)s.v,s.w_px,s.n_rings,s.edge_sides,(double)step);
            // 回收阶段用快速观察：粗修不需要整段稳定窗。
            coarse_arm();
            align_command_psi_deg(step, true, true);
        } else {
            // 下贴边→d缩回让内容上移；上贴边→d伸出。截断框中心不用来定精度，但可以定速度。
            // 完整环且纵向已进带：别再推（提示位来自源端近边预警，形状异常时不能据此停）。
            if (align_shape_ok(s.w_px,s.h_px) && fabsf(s.v) <= ARM_VIS_COARSE_V_PX) { align_stop_velocity(); return; }
            const float vd=clampf(-s.v*ARM_VIS_V_D_PER_PX,-ARM_VIS_V_D_MAX,ARM_VIS_V_D_MAX);
            LOG.printf("[AV] 纵向回收 u=%.1f v=%.1f w=%u 环=%u edge=%02x\n",
                          (double)s.u,(double)s.v,s.w_px,s.n_rings,s.edge_sides);
            // 贴边回收是纵向通道（直接发速度、不经 drive_extend），它**不夹半径带**：
            // 截断框要靠这段纵向回收才能重见完整视野，夹住它就等于让截断框永远收不回来。
            {
                const float vedge=(bottom?1.0f:-1.0f)*fmaxf(fabsf(vd),ARM_VIS_EDGE_D_MM_S);
                align_velocity(ARM_AXIS_EXTEND, vedge);
            }
        }
        return;
    }
    // 一次只修一轴：纵向没进带就先做纵向（连续速度，快到），进了带再动转臂。
    // 两轴同时动会让"框宽→转臂增益"一直在变，水平永远收不敛。
    if (fabsf(s.v) > ARM_VIS_COARSE_V_PX) {
        const int need_dir = (s.v > 0.0f) ? 1 : -1;
        if (ext_cannot_move(need_dir)) {
            // 该向动不了：先用一次径向探针标定 kd（往回收一段，一定动得了），
            // 之后直接进精修（不经 RANGE，避免 COARSE↔RANGE 互踢）。
            // 之后 v 再大也能把环半径算准；探针只做一次。
            if (!s.kd_probe_done) {
                if (!s.kd_probe_active) {
                    s.kd_probe_active = true;
                    s.kd_probe_v0 = s.v;
                    s.kd_probe_d0 = ctrl_axis_counts(ARM_AXIS_EXTEND);
                    const float d_t = (float)s.kd_probe_d0 / ARM_EXTEND_COUNTS_PER_MM + ALIGN_KD_PROBE_MM;
                    LOG.printf("[AV] 顶到伸缩极限：径向探针 +%.1fmm 标定 kd（v=%.1f）\n", (double)ALIGN_KD_PROBE_MM, (double)s.v);
                    // 过渡档：探针只用于实测 kd（下一步读位置/视觉），终端位姿不参与接触。
                    ctrl_retract_to_mm(d_t, ARM_SETTLE_TRANSIT);
                    return;
                }
                if (ctrl_axis_busy(ARM_AXIS_EXTEND)) return;      // 等探针停下
                const float dd = ((float)ctrl_axis_counts(ARM_AXIS_EXTEND) - (float)s.kd_probe_d0)
                                 / ARM_EXTEND_COUNTS_PER_MM;
                if (fabsf(dd) > ALIGN_KD_PROBE_MIN_MM) {
                    const float kd = fabsf((s.v - s.kd_probe_v0) / dd);
                    if (kd > ALIGN_KD_MIN_PX_PER_MM && kd < ALIGN_KD_MAX_PX_PER_MM) s.kd_est = kd;
                    LOG.printf("[AV] kd 探针：Δd=%.2fmm Δv=%.2fpx ⇒ kd=%.2fpx/mm\n",
                                  (double)dd, (double)(s.v - s.kd_probe_v0), (double)kd);
                }
                s.kd_probe_active = false;
                s.kd_probe_done = true;
                return;
            }
            // 残余在反算带内就地接受（位姿由反算保证），否则如实失败。
            // 旁路①**不判半径带**：半径是验收判据，在这里拒会让"顶到伸缩极限"
            // 这条唯一的脱困路径直接变成 MOVE_FAIL。
            if (fabsf(s.v) <= ARM_VIS_DZ_V_PX) {
                LOG.printf("[AV] 伸缩该向已到极限 v=%.1f（反算带内）⇒ 直接进精修\n", (double)s.v);
                s.scale_ready = true; s.fine_stall=0;
                s.bad_rings_ms=0; s.fine_d_n=0; s.fine_prev_t=0;
                align_stop_velocity();
                align_enter(ALIGN_FINE);
            } else {
                LOG.printf("[AV!] 伸缩已到极限且残余超带 v=%.1f d=%ld ⇒ MOVE_FAIL\n",
                              (double)s.v, (long)ctrl_axis_counts(ARM_AXIS_EXTEND));
                align_finish(ALIGN_R_MOVE_FAIL);
            }
            return;
        }
        if (extend_at_limit()) {
            LOG.printf("[AV!] 目标超出伸缩行程 v=%.1f d=%ld（不可达）⇒ MOVE_FAIL\n",
                          (double)s.v, (long)ctrl_axis_counts(ARM_AXIS_EXTEND));
            align_finish(ALIGN_R_MOVE_FAIL);
            return;
        }
        if (!align_drive_extend(ARM_VIS_COARSE_V_PX)) {
            // 命令被拒 = 器件侧软限位/余量不足。若残余还在"位姿反算"能补的带内，
            // 就地接受（位姿精度由反算保证）；超带才如实失败，绝不静默空转。
            if (fabsf(s.v) <= ARM_VIS_DZ_V_PX) {
                LOG.printf("[AV] 伸缩已到极限 v=%.1f（在反算带内）⇒ 接受，继续\n", (double)s.v);
                align_stop_velocity();
                align_enter(ALIGN_RANGE);
                return;
            }
            LOG.printf("[AV!] 纵向推进被拒且残余超带 v=%.1f d=%ld ⇒ MOVE_FAIL\n",
                          (double)s.v, (long)ctrl_axis_counts(ARM_AXIS_EXTEND));
            align_finish(ALIGN_R_MOVE_FAIL);
            return;
        }
        return;
    }
    if (fabsf(s.u) > align_coarse_u_band_px()) {
        if (fabsf(s.u) > ARM_VIS_DZ_PX) {
            align_stop_velocity();
            // 粗保视在高处，实测增益与模型接近，直接用模型；加阻尼让它在斜率不确定时单调收敛。
            float goal=s.psi_deg+clampf(coarse_step_deg(s.u),
                                        -ARM_VIS_PSI_COARSE_MAX_DEG,ARM_VIS_PSI_COARSE_MAX_DEG);
            if(fabsf(ctrl_rotate_quantized_deg(goal)-ctrl_rotate_quantized_deg(s.psi_deg))<ALIGN_PSI_QUANT_EPS_DEG)
                goal=s.psi_deg+(s.u>0?-ARM_VIS_PSI_MIN_STEP_DEG:ARM_VIS_PSI_MIN_STEP_DEG);
            LOG.printf("[AV] 粗修 u=%.1f v=%.1f w=%u 环=%u 步=%.1f°\n",
                          (double)s.u,(double)s.v,s.w_px,s.n_rings,(double)(goal-s.psi_deg));
            coarse_arm();
            if (!align_command_psi_deg(goal-s.psi_deg,true,true)) {   // 粗保视同样快速观察
                LOG.printf("[AV!] 粗修转臂命令被拒 step=%.2f ψ=%.2f ⇒ MOVE_FAIL\n",
                              (double)(goal-s.psi_deg), (double)s.psi_deg);
                align_finish(ALIGN_R_MOVE_FAIL);
                return;
            }
        }
    }
}
void align_do_descend(uint32_t now) {
    // 已到低位的舵机修正必须先观察完，不能因短暂多环而插入粗修覆盖目标。
    if (!align_psi_ready(now)) { align_stop_velocity(); return; }
    // 下降只满足最小测量尺度+单环；排他降得更低后绝不反向升回固定框宽。
    // 下降途中不因**小幅偏心**折回粗修：下降本身会通过耦合把 u/v 推走，
    //    "折回粗修→修好→再下降→再被推走"就是 RANGE↔COARSE 自激。
    const bool v_stuck = ext_cannot_move((s.v > 0.0f) ? 1 : -1);
    const bool far_out = fabsf(s.u) > ARM_VIS_DESCEND_U_MAX_PX ||
                         (!v_stuck && fabsf(s.v) > ARM_VIS_DESCEND_V_MAX_PX);
    if (s.target_edge || far_out) { align_stop_velocity(); align_enter(ALIGN_COARSE); return; }
    if (align_single_large()) { s.scale_ready = true; s.fine_stall=0; s.bad_rings_ms=0; s.fine_d_n=0; s.fine_prev_t=0; align_stop_velocity(); align_enter(ALIGN_FINE); return; }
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
            s.scale_ready = true; s.fine_stall=0;
            s.bad_rings_ms=0; s.fine_d_n=0; s.fine_prev_t=0;
            align_stop_velocity();
            align_enter(ALIGN_FINE);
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
            s.scale_ready = true; s.fine_stall=0;
            s.bad_rings_ms=0; s.fine_d_n=0; s.fine_prev_t=0;
            align_stop_velocity();
            align_enter(ALIGN_FINE);
            return;
        }
        LOG.printf("[AV!] 下降段纵向推进被拒且残余超带 v=%.1f ⇒ MOVE_FAIL\n", (double)s.v);
        align_finish(ALIGN_R_MOVE_FAIL);
        return;
    }
    const float remain = ARM_VIS_TARGET_W_PX - (float)s.w_px;
    const float vz = remain > ARM_VIS_RANGE_TOL_PX ?
        clampf(remain * ARM_VIS_V_Z_PER_PX, ARM_VIS_V_Z_EXCL_MM_S, ARM_VIS_V_Z_MAX) :
        ARM_VIS_V_Z_EXCL_MM_S;
    if (s.state == ALIGN_RANGE && remain <= ARM_VIS_RANGE_TOL_PX) align_enter(ALIGN_EXCLUSIVE);
    align_velocity(ARM_AXIS_LIFT, vz);
}
bool align_begin_approach(float goal_deg) {
    goal_deg=ctrl_rotate_quantized_deg(goal_deg);
    s.approach_goal=goal_deg;
    // 精修的起/续/折返可能向任一方向；每步必须仅下发一条有位移的命令。
    // 单条直发后的观察窗与终态门仍分别检查。
    if (s.state == ALIGN_FINE || s.psi_deg >= goal_deg + ARM_VIS_PSI_APPROACH_DEG) {
        s.approach_phase=0; s.fine_n=0;
        align_stop_velocity();
        return align_command_psi_deg(goal_deg-s.psi_deg,true,true); // 一条到位；落点精度由随后的精修窗负责
    }
    const float preload=fmaxf(goal_deg,s.psi_deg)+ARM_VIS_PSI_APPROACH_DEG;
    if (goal_deg < ARM_ROT_MIN_DEG || preload > ARM_ROT_SOFT_MAX_DEG) {
        LOG.printf("[AV!] @approach goal=%.2f preload=%.2f\n",(double)goal_deg,(double)preload);
        align_finish(ALIGN_R_MOVE_FAIL); return false;
    }
    s.approach_goal=goal_deg;s.approach_phase=1;s.fine_n=0;
    align_stop_velocity();
    return align_command_psi_deg(preload-s.psi_deg,true,true); // 预置段快速放行；两段都有>=2°完整行程
}
