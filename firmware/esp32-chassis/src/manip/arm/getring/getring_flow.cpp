// ── getring 流程推进：发现 → 交 align → 扫弧/预测续接 → 逐环交付 ─────────
// 职责：定位流程的状态机与节拍（每次 getring_tick 推进一步）：起入口扫描、把观测交给
//       align、处理对齐结果（入表/交付/恢复/扫弧续接）、环1 预测移动与对中。
// 单位：mm / 度 / px / ms；运动只下发 mm 与度，像素只在"交给 align"时透传观测。
// 依赖：getring_internal.h、scan.h、align.h、ctrl.h、link/arm_cam.h。
// 禁止：不做像素→位姿换算；不做安全判定；不设累计时间/次数放弃判据。
#include <Arduino.h>
#include "link/usb_tx.h"
#include <math.h>
#include <string.h>
#include "chassis_config.h"
#include "link/arm_cam.h"
#include "manip/arm/ctrl/ctrl.h"
#include "manip/arm/getring/getring_internal.h"

// ── 链式交付原语 ───────────────────────────────────────────────
// 把一个已验证位姿放进 s_gr_pending 队列并进入"已交付"状态：上层取走后，
// 定位链暂停（GETRING_PAUSED），等上层调 getring_next() 再继续下一环。
// 相机在这一刻退掉周期采集：上层要动臂去取放，这段时间画面没有用途，
// 留着周期上行只会白占 UART。
static void getring_chain_deliver(const arm_ring_pose_result_t &res) {
    s_gr_pending = res;
    s_gr_pending_valid = true;
    s_gr_aligning = false;
    s_gr_hint_valid = false;
    arm_cam_set_capture_mode(ARM_CAP_STANDBY);
    arm_cam_clear_queue();
    s_gr.state = GETRING_RESULT_READY;
    s_gr_active = false;        // busy 由 scan_busy/align_busy 兜住；这里不再自占
}
void getring_update_elapsed(void) {
    s_gr.elapsed_ms = s_gr_active ? (millis() - s_gr_t0) : s_gr.elapsed_ms;
    s_gr.poses_verified = s_gr_delivered;
}

void getring_fail(uint8_t reason) {
    s_gr.state = GETRING_FAILED;
    s_gr.reason = reason;
    s_gr_active = false;
    s_gr_aligning = false;
}

// 前置条件：两轴在线 + 已校准。真实故障只终止本条动作并如实上报，不设锁存位，
// 因此这里不查任何故障标志。
bool getring_axes_ready(void) {
    return ctrl_is_present() && ctrl_is_calibrated();
}
bool getring_axes_idle(void) { return !ctrl_is_busy() && !ctrl_rotate_busy(); }

// 当前"发现"阶段要找的是哪一环（按定位顺序；非链式为请求环号）。
static uint8_t getring_scan_target_ring(void) {
    if (s_gr_chain_mode) {
        return (s_gr_chain_step == 0) ? 3u : (s_gr_chain_step == 1 ? 2u : 1u);
    }
    return s_gr_req.requested_ring_no;
}
// 进入"发现"阶段：起窗口扫描（轴/器件前置条件不满足才失败；轴忙则下拍再试）。
void getring_scan_step(void) {
    if (!getring_axes_ready()) { getring_fail(3); return; }
    if (!getring_axes_idle()) return;
    // scan 选框的期望半径**必须在下发扫描前**填好（scan 一启动就取帧）：入口姿态下
    // 同帧两个 ~150px 环框的面积只差 0.3%，按面积择优等于抛硬币；按半径接近度择优
    // 才能分开环3 与环2。逐环取统一入口（环2 已是"实测环3 − 环间距"的现场值）。
    s_gr_req.scan.expected_r_mm = getring_expected_r_for(getring_scan_target_ring());   // 0 = 不约束
    if (!scan_begin(&s_gr_req.scan)) {
        LOG.println("[GR!] 发现扫描启动被拒（窗口/构型/器件准入）");
        getring_fail(3);
        return;
    }
    s_gr.state = GETRING_SCANNING;
    s_gr_hint_valid = false;
}

// ── 按几何先验重新定位（ALIGN_R_WRONG_TARGET 的恢复路径）──────────────
// 由期望半径反算该环的标称伸缩读数，开环把伸缩送过去，再就地起一次对中：
// 把"视觉在错误半径上收敛"变成"臂先站到正确的环半径上再看"。三环半径是固定几何量，
// 反算出的 d_expected 确定且相距 ~56mm，按轴限速亚秒级可达。
// 只做一次：站到标称半径后视觉仍判环不对 ⇒ 现场摆位与几何先验不符，再试只是空转
// （且会变成隐式重试门），交给上层如实上报观测类失败。
static void getring_begin_relocate(float accept_r_mm) {
    s_gr_relocate_pending = true;
    s_gr_relocate_tried = true;
    s_gr_relocate_d_mm = ring_d_of_radius_mm(accept_r_mm);
    LOG.printf("[GR] 半径验收不过 ⇒ 按几何先验重新定位：期望R=%.1f ⇒ 先送伸缩到 d=%.2fmm（当前 d=%.2fmm）\n",
                  (double)accept_r_mm, (double)s_gr_relocate_d_mm,
                  (double)((float)ctrl_axis_counts(ARM_AXIS_EXTEND) / ARM_EXTEND_COUNTS_PER_MM));
}
// 执行"送到标称半径"。返回 true = 已送达（或本就到位），false = 还在动。
// 走既有 ctrl 接口，软限位由 ctrl/device 自己夹取，本模块不重复限幅。
static bool getring_relocate_step(void) {
    if (!s_gr_relocate_pending) return true;
    if (!getring_axes_idle()) return false;
    if (s_gr_relocate_moving) {
        s_gr_relocate_moving = false;
        s_gr_relocate_pending = false;
        // 到位后丢弃旧观测：站到新半径上了，旧的那条观测是在别的构型下看到的。
        s_gr_hint_valid = false;
        LOG.println("[GR] 已到标称半径 ⇒ 丢弃旧观测，重新起对中");
        return true;
    }
    // 过渡档：送到标称半径后立即重起对中（视觉观测），伸缩终端位姿不参与接触。
    if (!ctrl_retract_to_mm(s_gr_relocate_d_mm, ARM_SETTLE_TRANSIT)) {
        LOG.println("[GR!] 重新定位的伸缩命令被拒（构型/器件准入）");
        s_gr_relocate_pending = false;
        s_gr_hint_valid = false;
        getring_fail(3);
        return true;
    }
    s_gr_relocate_moving = true;
    return false;
}

// 把一条观测交给 align（唯一换算入口是 align，本模块不碰像素/坐标）。
bool getring_start_align(const arm_ring_hint_t *h) {
    if (!getring_axes_ready()) { getring_fail(3); return false; }
    if (!getring_axes_idle()) return false;            // 忙 → 下拍再试
    align_request_t ar;
    memset(&ar, 0, sizeof(ar));
    ar.hint = *h;
    ar.track_id = h->track_id;
    // 目标角 = 该观测的臂系方位角；半径 = 观测时的伸缩位置（保半径就地起对中）。
    ar.rotate_cmd_deg = h->bearing_deg;
    ar.retract_mm = h->observe_retract_mm;
    ar.accept_radius_mm = s_gr_hint_accept_r_mm;   // 0 = 不约束
    if (!align_start(&ar)) {
        LOG.println("[GR!] 精对齐启动被拒（构型/器件准入）");
        getring_fail(3);
        return false;
    }
    return true;
}
static void getring_aligning_step(void) {
    if (s_gr_pending_valid) { s_gr.state = GETRING_RESULT_READY; return; }

    // 重新定位优先：先把伸缩送到该环标称读数，再**就地**重新起对中。
    // 放在最前面，避免"还没站到位就又被视觉拉回去"。
    // 注意：到位后不能走 getring_scan_step() —— 那会把臂送回入口姿态（scan_begin 无条件
    // 下发入口位姿），重新定位的成果就白费了。就在这里以当前构型起对中。
    if (s_gr_relocate_pending) {
        if (!getring_relocate_step()) return;      // 还在动
        // 到位：以当前构型起对中（hint 半径位置 = 实测读数，保持；方位角 = 当前命令角）
        memset(&s_gr_hint, 0, sizeof(s_gr_hint));
        s_gr_hint.bearing_deg = ctrl_rotate_command_deg();
        s_gr_hint.observe_retract_mm = 0.0f;   // <=0：保持当前半径（已由重新定位站好）
        s_gr_hint_valid = true;
        s_gr_aligning = false;
        s_gr.state = GETRING_ALIGNING;
    }

    if (!s_gr_aligning) {
        // 只处理"刚发现的那条观测"；没有观测 ⇒ 重新扫描（恢复路径，不是失败）。
        if (!s_gr_hint_valid) { getring_scan_step(); return; }
        if (!getring_start_align(&s_gr_hint)) return;
        s_gr_aligning = true;
        s_gr.state = GETRING_ALIGNING;
        return;
    }

    if (align_busy()) return;
    if (align_result_available()) {
        arm_ring_pose_result_t res;
        if (align_take_result(&res) && res.pose_valid && res.verified) {
            if (s_gr_ring1_aligning) {
                // 环1 对中成功。
                s_gr_ring1_aligning = false;
                getring_ring_table_add(res);
                LOG.printf("[GR] 环1 精确坐标 ψ=%.2f° z=%.2fmm d=%.2fmm\n",
                              (double)res.pose.rotate_cmd_deg, (double)res.pose.lower_mm,
                              (double)res.pose.retract_mm);
                getring_log_chain_acceptance(res);
                if (s_gr_chain_mode) {
                    // 链式：环1 立即交付，链走完。
                    s_gr_chain_step = 3;
                    getring_chain_deliver(res);
                    return;
                }
                LOG.println("[GR] 搜环结束：环3/环2/环1 已入环表（不交付取放序列）");
                s_gr_aligning = false;
                s_gr_hint_valid = false;
                s_gr.state = GETRING_DONE;
                s_gr_active = false;
                return;
            }
            if (s_gr_sweep.running && s_gr_sweep.aligning_ring2) {
                // 扫弧中发现的环2 对中成功：记精确坐标 ⇒ 扫弧到此结束，不再继续扫。
                getring_ring_table_add(res);
                s_gr_ring2_res = res;
                s_gr_sweep.ring2_aligned = true;
                LOG.printf("[GR] 环2 精确坐标 ψ=%.2f° z=%.2fmm d=%.2fmm ⇒ 扫弧结束\n",
                              (double)res.pose.rotate_cmd_deg, (double)res.pose.lower_mm,
                              (double)res.pose.retract_mm);
                getring_ring_table_add(s_gr_sweep.ring3);
                getring_sweep_cam_off();
                s_gr_sweep.running = false;
                s_gr_aligning = false;
                s_gr_hint_valid = false;
                if (s_gr_chain_mode) {
                    // 链式：环2 立即交付，上层取放完再来要环1。
                    s_gr_chain_step = 2;
                    getring_chain_deliver(res);
                    return;
                }
                getring_predict_ring1();      // 环3/环2 ⇒ 递推环1 预测位姿并移动到预测位（暂不对中）
                LOG.println("[GR] 搜环结束：环3/环2 已入环表（不交付取放序列）");
                s_gr.state = GETRING_PRED_MOVE;   // 等预测位到位；期间保持 busy 防任务侧停臂
                return;
            }
            LOG.printf("[GR] 环%d 精确坐标 ψ=%.2f° z=%.2fmm d=%.2fmm\n",
                          (unsigned)res.ring_no, (double)res.pose.rotate_cmd_deg,
                          (double)res.pose.lower_mm, (double)res.pose.retract_mm);
            if (s_gr_chain_mode) {
                // ── 链式模式：按定位顺序逐环交付 ─────────────────────
                // step 0 ⇒ 这是环3（链的第一环）：交付，并把环2 的搜索弧算好备用；
                // step 2 ⇒ 这是环1（链的最后一环）：交付，链走完。
                // step 1（环2）在扫弧分支里交付，走不到这里。
                if (s_gr_chain_step == 0) {
                    ring_arc_t arc[2];
                    getring_ring2_arc_from_ring3(res, arc);
                    s_gr_sweep.arc[0] = arc[0];
                    s_gr_sweep.arc[1] = arc[1];
                    s_gr_sweep.psi3_deg = res.pose.rotate_cmd_deg;
                    s_gr_sweep.R3_mm = ARM_VIS_R0_MM - res.pose.retract_mm;
                    s_gr_ring3_res = res;
                    // 环3 是本轮的半径锚点：环2 的期望半径由它现场推导（见 getring_expected_r_for）。
                    s_gr_R3_obs_mm = ring_radius_mm(res.pose.retract_mm);
                    LOG.printf("[GR] 半径锚点：环3 实测 R=%.1fmm ⇒ 环2 期望=%.1fmm（间距 %.1f）\n",
                                  (double)s_gr_R3_obs_mm, (double)getring_expected_r_for(2u),
                                  (double)ARM_RING_SPACING_MM);
                    s_gr_chain_step = 1;
                    getring_ring_table_add(res);
                    getring_chain_deliver(res);
                    return;
                }
                if (s_gr_chain_step == 2) {
                    s_gr_chain_step = 3;
                    getring_ring_table_add(res);
                    getring_chain_deliver(res);
                    return;
                }
                // 链式模式下位置不对的结果（例如视觉把环2 读成了别的号）：
                // 不入表、不交付，继续按几何链往下走（这里交回上层也没用）。
                LOG.println("[GR] 链式：本条结果不合链序，丢弃后继续按几何链推进");
                s_gr_aligning = false;
                s_gr_hint_valid = false;
                s_gr.state = GETRING_PAUSED;
                s_gr_active = false;
                return;
            }
            if (res.ring_no == 3 || res.ring_no == 0) {
                ring_arc_t arc[2];
                getring_ring2_arc_from_ring3(res, arc);
                for (int i = 0; i < 2; ++i) {
                    if (!arc[i].valid) continue;
                    LOG.printf("[GR] 环2 搜索弧%d：ψ=%.1f°(d=%.1fmm,r=%.1f) → ψ=%.1f°(d=%.1fmm,r=%.1f)\n",
                                  i, (double)arc[i].psi_a, (double)arc[i].d_a_mm,
                                  (double)arc[i].r_a_mm, (double)arc[i].psi_b,
                                  (double)arc[i].d_b_mm, (double)arc[i].r_b_mm);
                }
                s_gr_ring3_res = res;
                if (getring_sweep_begin(res, arc)) {   // 沿弧扫掠找环2，扫完再交付环3
                    s_gr_aligning = false;
                    s_gr.state = GETRING_SWEEPING;
                    return;
                }
            }
            s_gr_pending = res;
            s_gr_pending_valid = true;
            getring_ring_table_add(res);      // 已验证位姿入表（几何递推/多环交付用）
            s_gr_aligning = false;
            s_gr.state = GETRING_RESULT_READY;
        } else {
            if (s_gr_ring1_aligning) {
                s_gr_ring1_aligning = false;
                LOG.println("[GR] 环1 对中未通过确认 ⇒ 结束（保留环1 预测位姿）");
                s_gr_aligning = false;
                s_gr_hint_valid = false;
                s_gr.state = GETRING_DONE;
                s_gr_active = false;
                return;
            }
            if (s_gr_sweep.running && s_gr_sweep.aligning_ring2) {
                LOG.println("[GR] 环2 对中未通过确认 ⇒ 继续扫弧");
                getring_sweep_resume_after_align();
                return;
            }
            // 位姿未通过最终确认：这不是器件故障，丢弃该观测重新发现（恢复路径）。
            LOG.println("[GR] 精对齐结果未通过确认 ⇒ 重新发现");
            s_gr_aligning = false; s_gr_hint_valid = false; getring_scan_step();
        }
        return;
    }
    const align_status_t *as = align_get_status();
    if (as->reason == ALIGN_R_OFFLINE || as->reason == ALIGN_R_MOVE_FAIL ||
        as->reason == ALIGN_R_ABORTED) {
        LOG.printf("[GR!] 精对齐真实故障（state=%u reason=%u）\n",
                      (unsigned)as->state, (unsigned)as->reason);
        getring_fail(3);
        return;
    }
    // ── 半径验收不过（观测类，不是器件故障）──────────────────────────
    // 轴是好的，只是最后交付的那个环半径不对（看到的是隔壁环）⇒ 必须走恢复路径，
    // 不能归入上面的真实故障分支（那会把整条链判死）。
    // 恢复：按几何先验把伸缩送到该环标称读数，再就地重新起一次对中。
    if (as->reason == ALIGN_R_WRONG_TARGET) {
        s_gr_aligning = false;
        if (!s_gr_relocate_tried && s_gr_hint_accept_r_mm > 0.0f && isfinite(s_gr_hint_accept_r_mm)) {
            LOG.printf("[GR] 环%d 半径验收不过 ⇒ 重新定位（观测类失败，不判死）\n",
                          (unsigned)(s_gr_chain_mode ? (s_gr_chain_step == 0 ? 3 : (s_gr_chain_step == 1 ? 2 : 1))
                                                  : s_gr_req.requested_ring_no));
            getring_begin_relocate(s_gr_hint_accept_r_mm);
            s_gr.state = GETRING_ALIGNING;
            return;
        }
        // 已按几何先验重新定位过一次仍然半径不对（先验与观测二次矛盾）⇒ 仍不判死：
        // 丢弃观测重新发现。重扫会按当前目标环下发 expected_r_mm 择优，不是按面积抛硬币；
        // 推进判据始终是观测，不是累计时间/次数，因此这里不设失败门。
        LOG.printf("[GR] 环%d 半径验收仍不过（已重新定位过一次）⇒ 丢弃观测重新发现（观测类，不判死）\n",
                      (unsigned)(s_gr_chain_mode ? (s_gr_chain_step == 0 ? 3 : (s_gr_chain_step == 1 ? 2 : 1))
                                              : s_gr_req.requested_ring_no));
        s_gr_aligning = false;
        s_gr_hint_valid = false;
        getring_scan_step();
        return;
    }
    if (s_gr_ring1_aligning) {
        s_gr_ring1_aligning = false;
        LOG.printf("[GR] 环1 对中未成（state=%u reason=%u）⇒ 结束（保留环1 预测位姿）\n",
                      (unsigned)as->state, (unsigned)as->reason);
        s_gr_aligning = false;
        s_gr_hint_valid = false;
        s_gr.state = GETRING_DONE;
        s_gr_active = false;
        return;
    }
    if (s_gr_sweep.running && s_gr_sweep.aligning_ring2) {
        LOG.printf("[GR] 环2 对中未成（state=%u reason=%u）⇒ 继续扫弧\n",
                      (unsigned)as->state, (unsigned)as->reason);
        getring_sweep_resume_after_align();
        return;
    }
    // 候选不成立（NO_RING 等观测类失败）：不是器件故障 ⇒ 丢弃观测、重新发现。
    LOG.printf("[GR] 观测未对齐成（state=%u reason=%u）⇒ 重新发现\n",
                  (unsigned)as->state, (unsigned)as->reason);
    s_gr_aligning = false; s_gr_hint_valid = false; getring_scan_step();
}

void getring_tick(void) {
    if (!s_gr_active) return;
    getring_update_elapsed();

    if (s_gr.state == GETRING_SCANNING) {
        if (scan_busy()) return;            // 扫描自己按状态机走，这里只等它结束
        scan_status_t scan_status = {};
        scan_get_status(&scan_status);
        if (scan_status.state == SCAN_FAIL && scan_status.reason != SCAN_R_BOUNDARY) {
            getring_fail(3);
            return;
        }
        if (scan_pop_hint(&s_gr_hint)) {
            s_gr_hint_valid = true;
            s_gr.hints_found = 1;
        } else if (scan_status.state == SCAN_DONE) {
            // 扫描已完成"入口姿态 + 一次开环粗定位"：环3已被拉到画面中心附近，
            // 就地起对中（保持当前半径），成功即得到环3的精确坐标（已验证位姿）。
            memset(&s_gr_hint, 0, sizeof(s_gr_hint));
            s_gr_hint.bearing_deg = scan_status.psi_cmd;
            s_gr_hint.observe_retract_mm = 0.0f;   // <=0：保持当前半径
            // ⚠ 期望半径必须按**当前目标环**取：链式"环2 重发现"也会走到本分支，
            // 用环3 的带会去收环2 的观测（收错环）。
            s_gr_hint_accept_r_mm = getring_expected_r_for(getring_scan_target_ring());
            // 段内重启扫描（WRONG_TARGET 的重发现路径）**不清** s_gr_relocate_tried：
            // 否则"重新定位 → 重发现 → 再重新定位"会无限交替，几何先验机会变成无限重试。
            // 该标志只在新目标开始时清（getring_start / getring_next / 环1 预测对中）。
            s_gr_hint_valid = true;
            s_gr.hints_found = 1;
            // （scan 选框的期望半径在 getring_scan_step() 里下发 —— 必须早于 scan_begin。）
            LOG.printf("[GR] 粗定位完成 → 对中环%u（ψ=%.1f，保半径，期望R=%.1f）\n",
                          (unsigned)getring_scan_target_ring(), (double)scan_status.psi_cmd,
                          (double)s_gr_hint_accept_r_mm);
        } else {
            return;   // 扫描尚未结束
        }
        // 进入"精对齐"阶段：轴若还在收尾就下拍重试（不要退回重新扫描丢观测）。
        s_gr_aligning = false;
        s_gr.state = GETRING_ALIGNING;
        getring_aligning_step();
        return;
    }

    if (s_gr.state == GETRING_PRED_MOVE) {
        if (ctrl_axis_failed(ARM_AXIS_LIFT) || ctrl_axis_failed(ARM_AXIS_EXTEND)) { getring_fail(3); return; }
        if (!getring_axes_idle()) return;
        LOG.println("[GR] 环1 预测位已到位 → 对中环1");
        // 以预测位为粗种子起对中（保当前半径），精修后得到环1 精确坐标。
        memset(&s_gr_hint, 0, sizeof(s_gr_hint));
        s_gr_hint.bearing_deg = s_gr_pred_psi_deg;
        s_gr_hint.observe_retract_mm = 0.0f;
        // 环1 的期望半径来自几何递推 R1（三环共线等距，已在 getring_predict_ring1_from 算好）。
        // 不用固定宏：环1 半径就是链式递推的结果，写死常量等于在别处复制一份口径。
        s_gr_hint_accept_r_mm = s_gr_pred_r_mm;
        s_gr_relocate_tried = false;
        s_gr_hint_valid = true;
        if (getring_start_align(&s_gr_hint)) {
            s_gr_aligning = true;
            s_gr_ring1_aligning = true;
            s_gr.state = GETRING_ALIGNING;
            LOG.printf("[GR] 环1 对中启动（ψ=%.1f°，保半径，期望R=%.1f）\n",
                          (double)s_gr_pred_psi_deg, (double)s_gr_pred_r_mm);
        } else {
            LOG.println("[GR!] 环1 对中启动被拒 ⇒ 结束");
            s_gr.state = GETRING_DONE;
            s_gr_active = false;
        }
        return;
    }
    if (s_gr.state == GETRING_SWEEPING) { getring_sweep_step(); return; }
    if (s_gr.state == GETRING_ALIGNING || s_gr.state == GETRING_RESULT_READY) getring_aligning_step();
    // GETRING_PAUSED：链式模式下一环已交付、等上层做完取放再 getring_next()。
    // 这里刻意什么都不做（不重扫、不推进）：推进权在上层，避免定位链自己
    // 在臂正忙着取料的时候抢轴。
}
