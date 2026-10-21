// ── 对中粗段：预置 + 粗保视 + 下降/排他 ──────────────────────────────
// 从旧 arm_visual.cpp 按职责切出并迁入 align（判据与常量未变）。

#include <Arduino.h>
#include "link/usb_tx.h"
#include <math.h>

#include "manip/arm/getring/align/align_internal.h"
#include "chassis_config.h"
#include "link/arm_cam.h"
#include "manip/arm/ctrl/ctrl.h"

void do_preset(uint32_t now) {
    // 只核对本轮已发轴的故障；新预置命令由arm清除其旧锁存，允许显式重试。
    if ((s.preset_step >= 1 && ctrl_axis_failed(ARM_AXIS_LIFT)) ||
        (s.preset_step >= 2 && ctrl_axis_failed(ARM_AXIS_EXTEND))) {
        finish(ALIGN_R_MOVE_FAIL); return;
    }
    if (now - s.command_ms < ARM_VIS_CMD_HOLD_MS) return;
    // 预置按"谁真正挡路"分步等待，不再所有轴一起等：抬离(134ms)一到位就摆转臂，
    // 转臂一摆过100°就开始下降——伸缩轴全程并行。原来三轴串行等，实测 3.13s，
    // 其中伸缩 0.89s、转臂 0.45s 都是白等的（t97 时间账）。
    switch (s.preset_step) {
    case 0: {
        // ① 抬离上端定位块（给转臂让位，也是 ψ<100° 时唯一允许的下降行程）+ 伸缩，并行。
        //    转臂本来就在大角度且离目标角很近时不用摆大弯，抬离省掉（赛时上一动作多半已就位）。
        // 非大角交接时，工作高度无需为卸载上端定位块而抬臂；
        // 大角扫描交接即使已在工作高度，也必须先抬到横摆余量位。
        const bool at_stop = ctrl_axis_counts(ARM_AXIS_LIFT) <= ARM_LIFT_STOW_PULSES + ARM_SERVO_DEAD_COUNTS;
        const bool handoff_swing = s.handoff &&
            fabsf(s.psi_preset_deg - s.psi_deg) > ARM_VIS_PSI_SMALL_DEG;
        // 扫描后可能停在深位却要去另一个环的大角：不能按“已在工作高度”省略抬臂。
        const bool swing_big = handoff_swing || (at_stop &&
            (s.psi_deg < ARM_LIFT_PSI_GUARD_DEG ||
             fabsf(s.psi_preset_deg - s.psi_deg) > ARM_VIS_PSI_SMALL_DEG));
        s.preset_swing = swing_big;
        if (swing_big && !ctrl_lower_to_mm(align_lift_mm(ARM_LIFT_STOW_PULSES))) { finish(ALIGN_R_MOVE_FAIL); return; }
        // d_preset<=0 = 交接“保半径”：扫描刚在这个 d 上看见环，就地从当前 d 起对中，
        // 不拉回示教 d。实测（2026-10-13）ψ210° 的环在示教 d=38072 下 ACQUIRE 环=0 锁不上，
        // 而扫描是在 d=11641 发现它的 —— 半径不带过来，环就丢了。
        if (s.d_preset > 0 &&
            !ctrl_retract_to_mm(align_ext_mm(s.d_preset))) { finish(ALIGN_R_MOVE_FAIL); return; }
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
        if (!command_psi(s.psi_preset_deg - s.psi_deg, false)) return;
        s.command_ms = now; ++s.preset_step;
        LOG.printf("[AV] 预置② ψ=%.1f°\n", (double)s.psi_preset_deg);
        break;
    }
    case 2: {
        // ③ 转臂摆过 100° 才允许大行程下降（用户口径：ψ<100° 夹爪在底盘上方会撞底盘）。
        //    摆完再留一段观察，别在转臂还在扫的时候下降。
        //    观察窗按**本次摆幅**取：整段 250ms 是给"大摆扫过、画面还在晃"留的；链条交接里预置②
        //    只是从当前角多摆几度到高侧（本环实测 0~5°，行程 ≤14ms），扫完即静止，250ms 买不到任何
        //    东西，却每环串行白等 250ms。摆幅已由预置②实测，小摆只留命令后最小静默。
        const uint32_t swing_obs =
            (s.preset_swing_deg <= ARM_VIS_PSI_SMALL_DEG)
                ? (uint32_t)ARM_VIS_CMD_HOLD_MS : (uint32_t)ARM_VIS_PSI_OBSERVE_MS;
        if (ctrl_rotate_busy() || now - s.command_ms < swing_obs) return;
        if (fabsf(s.psi_target_deg - s.psi_deg) >= ARM_VIS_PSI_MIN_STEP_DEG &&
            !command_psi(s.psi_target_deg - s.psi_deg, false)) return;
        // 下降与转臂减角回示教角并行；伸缩若还没跑完也随它并行（三轴互不干涉）。
        if (!ctrl_lower_to_mm(align_lift_mm(ARM_LIFT_GROUND_CONTACT_COUNTS))) { finish(ALIGN_R_MOVE_FAIL); return; }
        // 相机提前进入周期流：下降过程中就在收帧，到位那一刻就有可用帧，省掉接管延迟。
        arm_cam_set_capture_mode(ARM_CAP_PERIODIC);
        s.command_ms = now; ++s.preset_step;
        LOG.printf("[AV] 预置③ 工作高度 z=%d ∥ ψ=%.1f°\n",
                      (int)ARM_LIFT_GROUND_CONTACT_COUNTS,(double)s.psi_target_deg); break;
    }
    default:
        if (ctrl_axis_busy(ARM_AXIS_LIFT) || ctrl_axis_busy(ARM_AXIS_EXTEND)) return;
        // 真正核对两个方向的残差，不因 busy=false 就跳过未到位预置。
        const bool ext_out = s.d_preset > 0 &&
            abs(ctrl_axis_counts(ARM_AXIS_EXTEND) - s.d_preset) > ARM_SERVO_DEAD_COUNTS;
        const bool lift_out = abs(ctrl_axis_counts(ARM_AXIS_LIFT) - ARM_LIFT_GROUND_CONTACT_COUNTS) > ARM_SERVO_DEAD_COUNTS;
        if (ext_out || lift_out) {
            if (s.preset_retries < UINT8_MAX) ++s.preset_retries; // 仅统计
            LOG.printf("[AV] 预置停车复核超差，纠正原目标 #%u z=%ld d=%ld\n", s.preset_retries,
                          (long)ctrl_axis_counts(ARM_AXIS_LIFT), (long)ctrl_axis_counts(ARM_AXIS_EXTEND));
            if ((lift_out && !ctrl_lower_to_mm(align_lift_mm(ARM_LIFT_GROUND_CONTACT_COUNTS))) ||
                (ext_out && !ctrl_retract_to_mm(align_ext_mm(s.d_preset)))) {
                finish(ALIGN_R_MOVE_FAIL); return;
            }
            s.command_ms = now; return;
        }
        arm_cam_clear_queue();
        s.frame_id = arm_cam_stats()->vision; // 预置前缓存不能成为首帧
        // 首次模式TX失败仍允许重发，无帧期间停止。
        arm_cam_set_capture_mode(ARM_CAP_PERIODIC);
        s.stream_retry_ms=now;
        s.last_target_ms = now; enter(ALIGN_ACQUIRE); break;
    }
}
// 粗段实测增益：记住上一条转臂命令前后的 (ψ,u)，用实算斜率做割线。
// 模型 k=4.66·w/148 实测偏 30%（t110：一条 −17.9° 把 u 从 116 打到 −15，过冲），
// 而粗修一旦过冲，精修段就得用两段 1.5s 的逼近去追——那是整轮 5s 与 10s 的分水岭。
static void coarse_learn(void) {
    if (!s.coarse_have) return;
    s.coarse_have = false;
    const float dpsi = s.psi_deg - s.coarse_psi0;
    if (fabsf(dpsi) < 0.2f) return;
    const float dd_mm = (float)(ctrl_axis_counts(ARM_AXIS_EXTEND) - s.coarse_d0) / ARM_EXTEND_COUNTS_PER_MM;
    if (fabsf(dd_mm) > 2.0f) return;   // 伸缩同时动过：Δu 里混了耦合，这次不采信
    const float g = (s.u - s.coarse_u0) / dpsi;
    if (g > 1.0f && g < 25.0f)
        s.coarse_gain = s.coarse_gain > 0.0f ? (0.5f * s.coarse_gain + 0.5f * g) : g;
    // ⚠ 试过用粗段步标定精修回差（b = |Δψ| − Δu·sign(Δψ)/gt）：不可用。粗段那些大角度
    //   步恰好发生在"框被画面边裁掉"时（贴边回收），此时上报的 u 有偏，反解出的 b 在
    //   0.63~2.21° 之间乱跳（t486 实测 14 次），比固定先验 1.35° 更差：
    //   t486 11/12 DONE 但只有 6/11 <5s、median 4.92s（基线 median 4.06s）。
}
// 实测割线只在"模型附近"才采信。实测污染时它会给出 2.4px/° 这种一半的斜率，
// 步长直接翻倍 → 视野剧变 → 检出框剧变 → 策略再把剧变当新误差折回去。
// 摆动是策略自己造的（用户 2026-10-11 观察），所以这里必须夹住增益。
static float coarse_k(void) {
    const float km = k_psi();
    if (s.coarse_gain <= 0.0f) return km;
    return clampf(s.coarse_gain, ARM_VIS_COARSE_GAIN_LO * km, ARM_VIS_COARSE_GAIN_HI * km);
}
// 有实测斜率就敢走满（0.9），只有模型时才退回 0.7。
static float coarse_damp(void) { return s.coarse_gain > 0.0f ? 0.9f : ARM_VIS_COARSE_DAMP; }
// 一步最多把视野推多少像素：步长按**视野位移**封顶，而不是按角度。
// 视野位移有界 ⇒ 相邻两帧的检出框可比 ⇒ 不会把"自己摆出来的新画面"当成新目标。
static float coarse_step_deg(float u) {
    const float k = coarse_k();
    const float lim = ARM_VIS_COARSE_MAX_PX / k;
    // ⚠ 试过"大误差走满量+补回差"（ALIGN_COARSE_BIG_PX 档）：coarse 段确实从 1350ms
    //   降到 1207ms，但 FINE 从 1600ms 涨到 2390ms，整体没赚（t481~t484 40 轮 75%<5s
    //   vs 改动前 69%，但 median 4.45s 反而比 4.06s 差）。已回退，不要重复这一改。
    return coarse_damp() * clampf(-u / k, -lim, lim);
}
// 该方向是否已被器件软限位钳死：device 的 servo_velocity 撞到"限位余量"时
// **不报错**、把速度钳成 0 仍返回成功（device_axis.cpp:226），上层必须自己判，
// 否则会永远等一个不会发生的位移（实测卡 190s+）。
static bool ext_cannot_move(int dir) {   // dir=+1 回缩，-1 伸出
    const int32_t d = ctrl_axis_counts(ARM_AXIS_EXTEND);
    if (dir > 0) return d >= ARM_EXTEND_MAX_PULSES - ARM_SERVO_VEL_MARGIN_C2;
    return d <= ARM_EXTEND_MIN_PULSES + ARM_SERVO_VEL_MARGIN_C2;
}

// 伸缩已到行程端却还被要求继续同向外移 ⇒ 目标机械上不可达（真实故障：软限位）。
// 之前这里会静默空转（目标超出最大伸展时 COARSE 卡死 100s+，只有零星"低位剔除小环"日志），
// 现在如实失败交上层上报，不把"够不着"伪装成等待。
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
// 用户观察的因果：把剧变后的检出框当成新误差猛折回去，摆动全是策略自己造的。
// 实测 t261：u 从 −1.8 无命令跳到 +17.2，粗修立刻 −3.2°，随后目标丢失重走 ACQUIRE。
static bool coarse_confirm(float u) {
    if (!s.coarse_cf_have) { s.coarse_cf_u = u; s.coarse_cf_have = true; return true; }  // 首个样本直接采信
    if (fabsf(u - s.coarse_cf_u) > ARM_VIS_COARSE_JUMP_PX) {
        static uint32_t dbg_ms = 0;   // 诊断：确认门拒绝的频率（只打印）
        if (millis() - dbg_ms > 1000) {
            dbg_ms = millis();
            LOG.printf("[AV?] confirm拒绝 u=%.1f cf=%.1f Δ=%.1f\n",
                          (double)u, (double)s.coarse_cf_u, (double)fabsf(u - s.coarse_cf_u));
        }
        s.coarse_cf_u = u; return false;
    }
    s.coarse_cf_u = u;
    return true;
}
void do_coarse(uint32_t now) {
    // 粗定位仅保留目标：单条大修正，绝不做精修探测/斜坡拆分。
    if (!psi_ready(now)) { stop_velocity(); return; }
    coarse_learn();
    if (!coarse_needed()) { stop_velocity(); enter(ALIGN_RANGE); return; }
    if (!coarse_confirm(s.u)) { stop_velocity(); return; }   // 无命令的跳变先确认一次再动
    if (s.target_edge) {
        ctrl_release_lower_velocity(); s.scale_ready = false;
        const bool left = s.edge_sides & ARM_CAM_IF_EDGE_LEFT;
        const bool right = s.edge_sides & ARM_CAM_IF_EDGE_RIGHT;
        const bool top = s.edge_sides & ARM_CAM_IF_EDGE_TOP;
        const bool bottom = s.edge_sides & ARM_CAM_IF_EDGE_BOTTOM;
        if ((left && right) || (top && bottom) || s.edge_sides == 0) {
            stop_velocity(); return; // 方向不明确先停，等可信新帧
        }
        // 角落同时贴两条相邻边时，按"离画面中心更远的那一轴"先动，而不是无脑先水平：
        // 横向已经基本居中、纵向还差70px时，继续转臂永远回收不了（实测 t84 卡死）。
        // ⚠ 伸缩位移会显著改变 u（实测 t100：d 走 30mm 让 u 漂 15..30px），
        //    而转臂对 v 的耦合很小。所以纵向没进带时**永远先做纵向**，否则
        //    纵向一开动就把刚修好的水平又推歪，两边互相追，永远收不敛。
        const bool horiz = (left || right);
        const bool vert  = (top || bottom);
        const bool vert_ok = !vert && fabsf(s.v) <= ARM_VIS_COARSE_V_PX;
        const bool do_h  = horiz && vert_ok && (!vert || fabsf(s.u) >= fabsf(s.v));
        if (do_h) {
            // 右贴边→视野右移→内容左移→ψ减；左贴边反之。
            ctrl_release_retract_velocity();
            // 按"中心偏移"给成比例的大步：截断框中心有偏但方向可靠，够把目标拉回画面。
            // 固定2°一小步在车身偏移时要十几步（实测 t83：8s里只走了3步）。
            // 加阻尼：粗段的目标是单调收敛，不是一步到位。转臂在低位实测斜率随
            // 框宽/几何在 5..15px/° 之间跳，满步修正必然来回（t86：±28px 极限环）。
            const float need=clampf(coarse_step_deg(s.u),-ARM_VIS_PSI_COARSE_MAX_DEG,ARM_VIS_PSI_COARSE_MAX_DEG);
            // 最小步必须高过舵机死区(实测约0.3°可能完全不动)，又不能大到过冲：
            // 低位约8px/°，0.7°≈5.6px，正好把 ±5px 的贴边残差一次推回带内。
            const float minstep=right?-ARM_VIS_PSI_EDGE_MIN_DEG:ARM_VIS_PSI_EDGE_MIN_DEG;
            const float step=fabsf(need)<fabsf(minstep)?minstep:need;
            LOG.printf("[AV] 贴边回收 u=%.1f v=%.1f w=%u 环=%u edge=%02x 步=%.1f°\n",
                          (double)s.u,(double)s.v,s.w_px,s.n_rings,s.edge_sides,(double)step);
            // 回收阶段用快速观察：粗修不需要整段稳定窗，等它只会在车身偏移时耗尽时间。
            coarse_arm();
            command_psi(step, true, true);
        } else {
            // 下贴边→d缩回让内容上移；上贴边→d伸出。截断框中心不用来定精度，但可以定速度。
            // 固定8mm/s对30mm级的纵向回收要4s，改成按残差给速度（上限仍是V_D_MAX）。
            // 完整环且纵向已进带：别再推（提示位来自源端近边预警，形状异常时不能据此停）。
            if (shape_ok(s.w_px,s.h_px) && fabsf(s.v) <= ARM_VIS_COARSE_V_PX) { stop_velocity(); return; }
            const float vd=clampf(-s.v*ARM_VIS_V_D_PER_PX,-ARM_VIS_V_D_MAX,ARM_VIS_V_D_MAX);
            LOG.printf("[AV] 纵向回收 u=%.1f v=%.1f w=%u 环=%u edge=%02x\n",
                          (double)s.u,(double)s.v,s.w_px,s.n_rings,s.edge_sides);
            // 贴边回收是纵向通道（直接发速度、不经 drive_extend），但它**不夹半径带**：
            // 截断框要靠这段纵向回收才能重见完整视野，夹住它就等于让截断框永远收不回来。
            {
                const float vedge=(bottom?1.0f:-1.0f)*fmaxf(fabsf(vd),ARM_VIS_EDGE_D_MM_S);
                velocity(ARM_AXIS_EXTEND, vedge);
            }
            (void)horiz;
        }
        return;
    }
    // 一次只修一轴：纵向没进带就先做纵向（连续速度，快到），进了带再动转臂。
    // 两轴同时动会让"框宽→转臂增益"一直在变，水平永远收不敛。
    if (fabsf(s.v) > ARM_VIS_COARSE_V_PX) {
        const int need_dir = (s.v > 0.0f) ? 1 : -1;
        if (ext_cannot_move(need_dir)) {
            // 该向动不了：先用一次径向探针标定 kd（往回收 4mm，一定动得了），
            // 之后直接进精修（不经 RANGE，避免 COARSE↔RANGE 互踢）。
            // 之后 v 再大也能把环半径算准；探针只做一次。
            if (!s.kd_probe_done) {
                if (!s.kd_probe_active) {
                    s.kd_probe_active = true;
                    s.kd_probe_v0 = s.v;
                    s.kd_probe_d0 = ctrl_axis_counts(ARM_AXIS_EXTEND);
                    const float d_t = (float)s.kd_probe_d0 / ARM_EXTEND_COUNTS_PER_MM + 4.0f;
                    LOG.printf("[AV] 顶到伸缩极限：径向探针 +4mm 标定 kd（v=%.1f）\n", (double)s.v);
                    ctrl_retract_to_mm(d_t);
                    return;
                }
                if (ctrl_axis_busy(ARM_AXIS_EXTEND)) return;      // 等探针停下
                const float dd = ((float)ctrl_axis_counts(ARM_AXIS_EXTEND) - (float)s.kd_probe_d0)
                                 / ARM_EXTEND_COUNTS_PER_MM;
                if (fabsf(dd) > 1.0f) {
                    const float kd = fabsf((s.v - s.kd_probe_v0) / dd);
                    if (kd > 1.2f && kd < 6.0f) s.kd_est = kd;
                    LOG.printf("[AV] kd 探针：Δd=%.2fmm Δv=%.2fpx ⇒ kd=%.2fpx/mm\n",
                                  (double)dd, (double)(s.v - s.kd_probe_v0), (double)kd);
                }
                s.kd_probe_active = false;
                s.kd_probe_done = true;
                return;
            }
            // 残余在反算带内就地接受（位姿由反算保证），否则如实失败。
            // 旁路①**不再判半径带**：半径是验收判据，在 do_verify 统一定夺；
            // 在这里拒会让"顶到伸缩极限"这条唯一的脱困路径直接变成 MOVE_FAIL。
            if (fabsf(s.v) <= ARM_VIS_DZ_V_PX) {
                // 纵向够不着但可反算：不再走 RANGE/下降（会与 COARSE 互相踢），直接进精修，
                // 由精修把横向收进 6px 后接受，纵向残余交给结果位姿反算。
                LOG.printf("[AV] 伸缩该向已到极限 v=%.1f（反算带内）⇒ 直接进精修\n", (double)s.v);
                s.scale_ready = true; s.fine_best_u=1e9f; s.fine_stall=0; s.fine_seen_u=false;
                s.bad_rings_ms=0; s.psi_run=0.0f; s.fine_scan_dir=0.0f; s.fine_d_n=0; s.fine_prev_t=0;
                stop_velocity();
                enter(ALIGN_FINE);
            } else {
                LOG.printf("[AV!] 伸缩已到极限且残余超带 v=%.1f d=%ld ⇒ MOVE_FAIL\n",
                              (double)s.v, (long)ctrl_axis_counts(ARM_AXIS_EXTEND));
                finish(ALIGN_R_MOVE_FAIL);
            }
            return;
        }
        if (extend_at_limit()) {
            LOG.printf("[AV!] 目标超出伸缩行程 v=%.1f d=%ld（不可达）⇒ MOVE_FAIL\n",
                          (double)s.v, (long)ctrl_axis_counts(ARM_AXIS_EXTEND));
            finish(ALIGN_R_MOVE_FAIL);
            return;
        }
        if (!drive_extend(ARM_VIS_COARSE_V_PX)) {
            // 命令被拒 = 器件侧软限位/余量不足。若残余还在"位姿反算"能补的带内，
            // 就地接受（位姿精度由反算保证）；超带才如实失败，绝不静默空转。
            if (fabsf(s.v) <= ARM_VIS_DZ_V_PX) {
                LOG.printf("[AV] 伸缩已到极限 v=%.1f（在反算带内）⇒ 接受，继续\n", (double)s.v);
                stop_velocity();
                enter(ALIGN_RANGE);
                return;
            }
            LOG.printf("[AV!] 纵向推进被拒且残余超带 v=%.1f d=%ld ⇒ MOVE_FAIL\n",
                          (double)s.v, (long)ctrl_axis_counts(ARM_AXIS_EXTEND));
            finish(ALIGN_R_MOVE_FAIL);
            return;
        }
        return;
    }
    if (fabsf(s.u) > coarse_u_band()) {
        if (fabsf(s.u) > ARM_VIS_DZ_PX) {
            stop_velocity();
            // 粗保视在高处，实测增益与B01模型接近（t59记录4.6px/°，模型4.8），直接用模型；
            // 加阻尼让它在斜率不确定时单调收敛（理由同贴边回收）。
            float goal=s.psi_deg+clampf(coarse_step_deg(s.u),
                                        -ARM_VIS_PSI_COARSE_MAX_DEG,ARM_VIS_PSI_COARSE_MAX_DEG);
            if(fabsf(ctrl_rotate_quantized_deg(goal)-ctrl_rotate_quantized_deg(s.psi_deg))<0.01f)
                goal=s.psi_deg+(s.u>0?-ARM_VIS_PSI_MIN_STEP_DEG:ARM_VIS_PSI_MIN_STEP_DEG);
            LOG.printf("[AV] 粗修 u=%.1f v=%.1f w=%u 环=%u 步=%.1f°\n",
                          (double)s.u,(double)s.v,s.w_px,s.n_rings,(double)(goal-s.psi_deg));
            coarse_arm();
            if (!command_psi(goal-s.psi_deg,true,true)) {   // 粗保视同样快速观察
                LOG.printf("[AV!] 粗修转臂命令被拒 step=%.2f ψ=%.2f ⇒ MOVE_FAIL\n",
                              (double)(goal-s.psi_deg), (double)s.psi_deg);
                finish(ALIGN_R_MOVE_FAIL);
                return;
            }
        }
    }
}
void do_descend(uint32_t now) {
    // 已到低位的舵机修正必须先观察完，不能因短暂多环而插入粗修覆盖目标。
    if (!psi_ready(now)) { stop_velocity(); return; }
    // 下降只满足最小测量尺度+单环；排他降得更低后绝不反向升回固定框宽。
    // 下降途中不因**小幅偏心**折回粗修：下降本身会通过耦合把 u/v 推走，
    //    "折回粗修→修好→再下降→再被推走"就是 RANGE↔COARSE 自激
    //    （实测 t238：RANGE u=-4.0 → COARSE u=-6.8 → 粗修 1.6/1.7° → … 多花 4~6 条命令）。
    //    只有"目标快出画"才值得打断下降；水平对中留给低位精修（阶段顺序：先降到位再精对中）。
    const bool v_stuck = ext_cannot_move((s.v > 0.0f) ? 1 : -1);
    const bool far_out = fabsf(s.u) > ARM_VIS_DESCEND_U_MAX_PX ||
                         (!v_stuck && fabsf(s.v) > ARM_VIS_DESCEND_V_MAX_PX);
    if (s.target_edge || far_out) { stop_velocity(); enter(ALIGN_COARSE); return; }
    if (single_large()) { s.scale_ready = true; s.fine_best_u=1e9f; s.fine_stall=0; s.fine_seen_u=false; s.bad_rings_ms=0; s.psi_run=0.0f; s.fine_scan_dir=0.0f; s.fine_d_n=0; s.fine_prev_t=0; stop_velocity(); enter(ALIGN_FINE); return; }
    // 还能继续下降时就直接降（排他本来就是靠下降缩小视场），不必先等闪烁确认；
    // 只有"已经降到不能再降"时才需要区分"多环是真的"还是"边缘伪框闪了一下"。
    const bool can_desc = lift_can_descend() && s.w_px < ARM_VIS_MAX_W_PX && s.h_px < ARM_VIS_MAX_W_PX;
    // 带外超时由 align.cpp 的派发口统一判（三处阶段各写一遍必然漂移），此处不再重复。
    if (!can_desc && !multi_persist(now)) { stop_velocity(); return; }
    s.bad_rings_ms = 0;
    // 已完整且单环的大框可验收；230只阻止未达标时继续下降，不能否定当前示教位置。
    if (!can_desc) {
        if(now-s.drop_log_ms>=ARM_VIS_STREAM_WD_MS){
            s.drop_log_ms=now;
            LOG.printf("[AV] 下降边界暂停 can=%d w=%u h=%u rings=%u z=%ld\n",
                          (int)lift_can_descend(),s.w_px,s.h_px,s.n_rings,(long)ctrl_axis_counts(ARM_AXIS_LIFT));
        }
        // 禁止继续下降，停住等待有效单环恢复；无累计截止。
        stop_velocity(); return;
    }
    if (ext_cannot_move((s.v > 0.0f) ? 1 : -1)) {
        if (fabsf(s.v) <= ARM_VIS_DZ_V_PX) {
            // 旁路②**不再判半径带**（理由同旁路①：半径只在 do_verify 验收）。
            LOG.printf("[AV] 下降段伸缩该向已到极限 v=%.1f（反算带内）⇒ 转精修\n", (double)s.v);
            s.scale_ready = true; s.fine_best_u=1e9f; s.fine_stall=0; s.fine_seen_u=false;
            s.bad_rings_ms=0; s.psi_run=0.0f; s.fine_scan_dir=0.0f; s.fine_d_n=0; s.fine_prev_t=0;
            stop_velocity();
            enter(ALIGN_FINE);
        } else {
            LOG.printf("[AV!] 下降段伸缩已到极限且残余超带 v=%.1f ⇒ MOVE_FAIL\n", (double)s.v);
            finish(ALIGN_R_MOVE_FAIL);
        }
        return;
    }
    if (!drive_extend(ARM_VIS_V_STOP_V_PX)) {
        // 伸缩已到行程极限：纵向残余由结果位姿反算补掉，直接进精修，不再空转。
        if (fabsf(s.v) <= ARM_VIS_DZ_V_PX) {
            // 旁路③**不再判半径带**（理由同旁路①：半径只在 do_verify 验收）。
            LOG.printf("[AV] 下降段伸缩到极限 v=%.1f（在反算带内）⇒ 转精修\n", (double)s.v);
            s.scale_ready = true; s.fine_best_u=1e9f; s.fine_stall=0; s.fine_seen_u=false;
            s.bad_rings_ms=0; s.psi_run=0.0f; s.fine_scan_dir=0.0f; s.fine_d_n=0; s.fine_prev_t=0;
            stop_velocity();
            enter(ALIGN_FINE);
            return;
        }
        LOG.printf("[AV!] 下降段纵向推进被拒且残余超带 v=%.1f ⇒ MOVE_FAIL\n", (double)s.v);
        finish(ALIGN_R_MOVE_FAIL);
        return;
    }
    const float remain = ARM_VIS_TARGET_W_PX - (float)s.w_px;
    const float vz = remain > ARM_VIS_RANGE_TOL_PX ?
        clampf(remain * ARM_VIS_V_Z_PER_PX, ARM_VIS_V_Z_EXCL_MM_S, ARM_VIS_V_Z_MAX) :
        ARM_VIS_V_Z_EXCL_MM_S;
    if (s.state == ALIGN_RANGE && remain <= ARM_VIS_RANGE_TOL_PX) enter(ALIGN_EXCLUSIVE);
    velocity(ARM_AXIS_LIFT, vz);
}
bool begin_approach(float goal) {
    goal=ctrl_rotate_quantized_deg(goal);
    s.approach_goal=goal;
    // 精修的起/续/折返可能向任一方向；每步必须仅下发一条有位移的命令。
    // ARM_VIS_PSI_APPROACH_DEG=0 时，向上精修原本先发 goal，后发零增量 goal：
    // 两次都走 250ms 观察闸。t491 的慢轮水平窗间隔约 800ms；
    // 单条直发后的 t492/t493 多数约 500ms。连续新帧窗和终态门仍分别检查。
    // 非精修段的下向步仍保持原先的直发语义。
    if (s.state == ALIGN_FINE || s.psi_deg >= goal + ARM_VIS_PSI_APPROACH_DEG) {
        s.approach_phase=0; s.fine_n=0;
        s.approach_u0=s.u; s.approach_psi0=s.psi_deg;
        stop_velocity();
        return command_psi(goal-s.psi_deg,true,true); // 一条到位；落点精度由随后的精修窗负责
    }
    const float preload=fmaxf(goal,s.psi_deg)+ARM_VIS_PSI_APPROACH_DEG;
    if (goal < ARM_ROT_MIN_DEG || preload > ARM_ROT_SOFT_MAX_DEG) {
        LOG.printf("[AV!] @approach goal=%.2f preload=%.2f\n",(double)goal,(double)preload);
        finish(ALIGN_R_MOVE_FAIL); return false;
    }
    s.approach_goal=goal;s.approach_phase=1;s.fine_n=0;
    s.approach_u0=s.u;s.approach_psi0=s.psi_deg;
    stop_velocity();
    return command_psi(preload-s.psi_deg,true,true); // 预置段快速放行；两段都有>=2°完整行程
}

// ── 低位精修判据（策略核心，2026-10-11 重写）────────────────────────
// 终止判据 = 窗口均值进"半格带"且抖动不大；不再用 mean+k·σ≤DZ：静止σ本身
// 0.4..0.7px，该式对均值的要求会变成负数，实测终态已在±2px内仍空转到30s。
