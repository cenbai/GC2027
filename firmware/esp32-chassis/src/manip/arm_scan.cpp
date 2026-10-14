// ── 连续扫描状态机实现：发现器，只做单向步进 + 记录剔除 + 几何判据 ────────
// 不碰对中控制律，不做任何 u/v 收敛，不发送除“转臂到某角”以外的动作。
#include "manip/arm_scan.h"

#include <Arduino.h>
#include <math.h>
#include <string.h>

#include "chassis_config.h"
#include "link/arm_cam.h"
#include "manip/arm.h"
#include "manip/arm_scan_observe.h"

#ifndef ARM_SCAN_TICK_MS
#define ARM_SCAN_TICK_MS 20
#endif
#ifndef ARM_SCAN_SETTLE_MS
#define ARM_SCAN_SETTLE_MS 250     // 取帧窗**上限**（没帧可等时才走满；不是失败门）
#endif
#ifndef ARM_SCAN_MOTION_GUARD_MS
#define ARM_SCAN_MOTION_GUARD_MS 120   // 转臂停稳后到开始取帧的最小间隔（采样参数）
#endif
#ifndef ARM_SCAN_OBSERVE_FRAMES
#define ARM_SCAN_OBSERVE_FRAMES 4      // 取帧窗**目标帧数**：够这么多帧就立刻走下一步
#endif
#ifndef ARM_SCAN_RADIUS_MARGIN_COUNTS
// 自动半径：首个环对中收敛 d 之后，扫描半径 = d + 这个余量（用户口径 +10mm）。
#define ARM_SCAN_RADIUS_MARGIN_COUNTS 5314
#endif
#ifndef ARM_SCAN_CENTER_MIN_SEP_DEG
#define ARM_SCAN_CENTER_MIN_SEP_DEG 8.0f   // 方位角间隔小于它视为“同一个环”，不重复对中
#endif
#ifndef ARM_SCAN_MAX_TRIED
#define ARM_SCAN_MAX_TRIED 6               // 已交给过对中的方位角（含被拒候选），防重复交手
#endif

struct ScanCtx {
    arm_scan_state_t state;
    arm_scan_reason_t reason;
    float psi_lo, psi_hi, step, psi;
    int8_t dir;
    uint32_t t0, t_state, last_tick;
    uint8_t steps;
    uint8_t abort_after;   // 0=无；>0 到下一步后中止（保护性停车用）
    bool fail_latched;
    bool settled;          // 当前 ψ 已真正停稳（运动/停稳窗结束），此后的帧才归属本 ψ
    uint8_t obs_frames;    // 本姿态已在取帧窗内消费的帧数（够数就走，减少空等）
    // ── “一趟走完”上下文 ──
    int32_t d_scan;        // 扫描半径（<=0 表示不启用就地对中）
    float   seed_psi;      // 入口角已经对过的环的方位角（<0 无）
    uint8_t n_centered;
    uint8_t n_rejected;
    float   centered_psi[3];
    int32_t centered_d[3];
    bool    returning;     // 对中完成 → 回扫描半径/扫描角 的过渡段
    bool    prep;          // 自动半径模式的自启准备段（转入口角/下工作高度/到示教半径）
    bool    auto_radius;   // d_scan<0：首个环对中后自动定扫描半径 = d + 余量
    float   center_bearing;// 本次交出去的方位角
    // 交过手（不论成败）的方位角：对完中回到同一扫描角时，同一个环的记录还在，
    // 不再交手一次 —— 否则“对不上→继续扫→又选中它”会无限循环。
    float   tried_psi[ARM_SCAN_MAX_TRIED];
    uint8_t n_tried;
};

static ScanCtx sc;
static arm_scan_status_t sc_pub;
static arm_scan_multi_t s_multi;
static arm_cam_item_t s_items[ARM_CAM_MAX_ITEMS];
static uint8_t s_n;
static uint32_t s_age, s_fid;

static void publish(uint32_t now) {
    sc_pub.state = sc.state; sc_pub.reason = sc.reason;
    sc_pub.psi_cmd = sc.psi; sc_pub.psi_lo = sc.psi_lo; sc_pub.psi_hi = sc.psi_hi;
    sc_pub.step_deg = sc.step; sc_pub.steps = sc.steps;
    sc_pub.rings_seen = arm_scan_confirmed_count(&s_multi);
    sc_pub.z_counts = arm_get_pos(ARM_AXIS_LIFT);
    sc_pub.d_counts = arm_get_pos(ARM_AXIS_EXTEND);
    sc_pub.elapsed_ms = now - sc.t0;
    sc_pub.n_centered = sc.n_centered; sc_pub.n_center_rejected = sc.n_rejected;
    for (uint8_t i = 0; i < 3; ++i) {
        sc_pub.centered_psi[i] = sc.centered_psi[i];
        sc_pub.centered_d[i] = sc.centered_d[i];
    }
}
static void finish(arm_scan_reason_t reason, uint32_t now) {
    sc.reason = reason;
    sc.state = reason == ARM_SCAN_R_OK ? ARM_SCAN_DONE : ARM_SCAN_FAIL;
    publish(now);
    Serial.printf("[AS] %s reason=%u psi=%.1f steps=%u seen=%u ok=%u rel=%.3f 对中=%u 拒=%u\n",
                  reason == ARM_SCAN_R_OK ? "DONE" : "STOP", reason,
                  (double)sc.psi, (unsigned)sc.steps,
                  (unsigned)sc_pub.rings_seen, (unsigned)sc_pub.rings_ok,
                  (double)sc_pub.rel_dev, (unsigned)sc.n_centered, (unsigned)sc.n_rejected);
    for (uint8_t i = 0; i < sc.n_centered; ++i) {
        Serial.printf("[AS] 环%u ψ=%.1f d=%d\n", (unsigned)(i + 1),
                      (double)sc.centered_psi[i], (int)sc.centered_d[i]);
    }
    // 诊断（一趟走完）：每个记录槽为什么没被交给对中 —— 否则只能猜。
    for (uint8_t i = 0; i < s_multi.n_best; ++i) {
        arm_scan_candidate_t c;
        if (!arm_scan_best(&s_multi, i, &c)) { Serial.printf("[AS] 槽%u 无记录\n", (unsigned)i); continue; }
        const float b = arm_scan_bearing_deg(c);
        bool tried = false;
        for (uint8_t k = 0; k < sc.n_tried; ++k)
            if (fabsf(b - sc.tried_psi[k]) < ARM_SCAN_CENTER_MIN_SEP_DEG) tried = true;
        Serial.printf("[AS] 槽%u B=%.1f %ux%u 一致=%u 强=%u 交过=%u ψrec=%.0f\n",
                      (unsigned)i, (double)b, (unsigned)c.box.w_px, (unsigned)c.box.h_px,
                      arm_scan_bearing_ok(&s_multi, i) ? 1u : 0u,
                      arm_scan_strong_record(&s_multi, i) ? 1u : 0u, tried ? 1u : 0u,
                      (double)c.psi_deg);
    }
}
// 挑一个“值得就地交给对中”的环：已确认 + 已有记录 + **方位角跨姿态一致**（真环的
// B=ψ−u/k 与 ψ 无关；垃圾框/被切变形的框过不了）+ 与入口种子角/已对中环角距足够。
// 对中**没有时间失败门**，所以“可能不是环”的候选绝不能交出去 —— 这一关就是防线。
static int pick_center(float *out_bearing) {
    if (sc.d_scan == 0 || sc.n_centered >= 3) return -1;   // ==0 普通扫描；<0 自动半径
    for (uint8_t i = 0; i < s_multi.n_best; ++i) {
        arm_scan_candidate_t c;
        if (!arm_scan_best(&s_multi, i, &c)) continue;
        // 交出去的两个通道：跨姿态方位角一致（真环的 B 与 ψ 无关），或**强观测**
        // （未裁切且面积大 —— 扫描末段才出现的满屏框属于这类）。
        if (!arm_scan_bearing_ok(&s_multi, i) && !arm_scan_strong_record(&s_multi, i)) continue;
        if (c.box.w_px < ARM_VIS_ACQUIRE_MIN_PX || c.box.h_px < ARM_VIS_ACQUIRE_MIN_PX) continue;
        const float b = arm_scan_bearing_deg(c);
        if (sc.seed_psi >= 0.0f &&
            fabsf(b - sc.seed_psi) < ARM_SCAN_CENTER_MIN_SEP_DEG) continue;
        bool dup = false;
        for (uint8_t k = 0; k < sc.n_tried; ++k) {
            if (fabsf(b - sc.tried_psi[k]) < ARM_SCAN_CENTER_MIN_SEP_DEG) { dup = true; break; }
        }
        if (dup) continue;
        *out_bearing = b;
        return (int)i;
    }
    return -1;
}

// 记录剔除结果 → 近似共线等间距判据。返回通过判据的环数（0 或 3）。
static uint8_t evaluate(void) {
    arm_scan_candidate_t cand[ARM_SCAN_MAX_TRACKS + ARM_SCAN_MAX_RETIRED];
    uint8_t nc = 0;
    for (uint8_t i = 0; i < s_multi.n_best && nc < (uint8_t)(sizeof(cand) / sizeof(cand[0])); ++i) {
        arm_scan_candidate_t c;
        if (arm_scan_best(&s_multi, i, &c)) cand[nc++] = c;
    }
    // 记录可见化：判据没过时必须能看见“记录了什么”，否则只能猜（实机踩过）。
    for (uint8_t i = 0; i < nc; ++i) {
        const float th = arm_scan_bearing_deg(cand[i]);   // 与判据同一实现，不另算一套
        Serial.printf("[AS] rec%u psi=%.0f box=(%.0f,%.0f) %ux%u theta=%.1f\n",
                      (unsigned)i, (double)cand[i].psi_deg, (double)cand[i].box.cu_px,
                      (double)cand[i].box.cv_px, (unsigned)cand[i].box.w_px,
                      (unsigned)cand[i].box.h_px, (double)th);
    }
    uint8_t idx[3]; float rel = 0.0f;
    const uint8_t r = arm_scan_select_triplet(cand, nc, idx, &rel);
    sc_pub.rel_dev = rel;
    if (r != 3) { sc_pub.rings_ok = 0; return 0; }
    for (uint8_t i = 0; i < 3; ++i) sc_pub.ring_psi[i] = cand[idx[i]].psi_deg;
    sc_pub.rings_ok = 3;
    return 3;
}
static bool at_end(void) {
    return sc.dir > 0 ? (sc.psi >= sc.psi_hi - 0.05f) : (sc.psi <= sc.psi_lo + 0.05f);
}

bool arm_scan_start(float psi_lo, float psi_hi, float step_deg, int8_t dir) {
    return arm_scan_start_center(psi_lo, psi_hi, step_deg, dir, 0, -1.0f);
}

bool arm_scan_start_center(float psi_lo, float psi_hi, float step_deg, int8_t dir,
                           int32_t d_scan, float seed_psi) {
    if (arm_scan_active()) return false;
    if (!arm_is_calibrated() || !arm_is_present() || arm_is_busy() || arm_rot_busy()) return false;
    // 上端用软件上限（不是映射量程 ARM_ROT_MAX_DEG）：扫描区间同样不得越过 230°。
    if (!(psi_lo >= ARM_ROT_MIN_DEG && psi_hi <= ARM_ROT_SOFT_MAX_DEG)) return false;
    if (!(psi_hi > psi_lo)) return false;
    if (!(step_deg > 0.0f) || step_deg > (psi_hi - psi_lo)) return false;
    if (dir == 0) return false;
    memset(&sc, 0, sizeof(sc));
    arm_scan_multi_reset(&s_multi);
    sc.psi_lo = psi_lo; sc.psi_hi = psi_hi; sc.step = step_deg; sc.dir = dir;
    // 入口角 = 行进方向的反侧端点：**先把臂真正转过去**再起扫。
    // 否则起点只是账面值（臂还在别处），实际扫过的区间与命令区间不一致 ——
    // 实测踩过：臂停在 210° 时启动 [140,220] 递增扫描，只会扫到 210→220。
    sc.psi = dir > 0 ? psi_lo : psi_hi;
    // d_scan > 0 固定半径；== 0 普通扫描（不对中）；< 0 **自动半径**：先到示教半径起扫，
    // 首个环就地保半径对中拿到它的 d，之后扫描半径 = d + ARM_SCAN_RADIUS_MARGIN_COUNTS。
    sc.d_scan = d_scan;
    sc.seed_psi = seed_psi;
    sc.n_centered = 0; sc.n_rejected = 0; sc.n_tried = 0; sc.returning = false;
    // 自动半径：一条命令从任意位姿自启 —— 先把臂摆到“看得见环”的已知好几何。
    // 顺序必须是先转臂过 100° 再下降（互锁：ψ<100° 时升降拒绝下降）。
    sc.prep = false;
    sc.auto_radius = (d_scan < 0);
    if (d_scan < 0) {
        if (!arm_rot_set_deg(sc.psi)) { return false; }
        if (!arm_move(ARM_AXIS_LIFT, ARM_LIFT_GROUND_CONTACT_COUNTS, ARM_MOVE_RPM)) return false;
        if (!arm_move(ARM_AXIS_EXTEND, ARM_VIS_D_PRESET_COUNTS, ARM_MOVE_RPM)) return false;
        sc.prep = true;
        Serial.printf("[AS] 自启准备：ψ=%.1f / z=%d / d=%d，之后自动选半径\n",
                      (double)sc.psi, (int)ARM_LIFT_GROUND_CONTACT_COUNTS,
                      (int)ARM_VIS_D_PRESET_COUNTS);
    }
    sc.state = ARM_SCAN_SETTLE; sc.t0 = sc.t_state = millis(); sc.settled = false;
    arm_cam_set_capture_mode(ARM_CAP_PERIODIC);
    arm_cam_clear_queue();
    if (fabsf(arm_rot_command_deg() - sc.psi) > 0.5f && !arm_rot_set_deg(sc.psi)) {
        arm_cam_set_capture_mode(ARM_CAP_STANDBY);
        sc.state = ARM_SCAN_FAIL; sc.reason = ARM_SCAN_R_MOVE_FAIL;
        publish(sc.t0);
        return false;
    }
    publish(sc.t0);
    Serial.printf("[AS] 启动 区间[%.1f,%.1f] 步%.1f° dir=%d 起点ψ=%.1f\n",
                  (double)psi_lo, (double)psi_hi, (double)step_deg, (int)dir, (double)sc.psi);
    return true;
}

void arm_scan_abort(void) {
    if (!arm_scan_active()) return;
    // 正处在“就地对中”里：对中是独立状态机，扫描中止要一并停掉它，不能只丢下自己。
    if (sc.state == ARM_SCAN_CENTER) arm_vis_abort();
    arm_cam_set_capture_mode(ARM_CAP_STANDBY);
    finish(ARM_SCAN_R_ABORTED, millis());
}

bool arm_scan_active(void) {
    return sc.state == ARM_SCAN_STEP || sc.state == ARM_SCAN_SETTLE ||
           sc.state == ARM_SCAN_CENTER;
}

const arm_scan_status_t *arm_scan_status(void) { return &sc_pub; }

void arm_scan_tick(void) {
    if (!arm_scan_active()) return;
    const uint32_t now = millis();
    if (now - sc.last_tick < ARM_SCAN_TICK_MS) return;
    sc.last_tick = now;
    // 安全：任一步轴故障/离线即保护性停车（保留已记录结果，不假装成功）。
    if (!arm_is_present()) { finish(ARM_SCAN_R_OFFLINE, now); return; }
    if (arm_axis_failed(ARM_AXIS_LIFT) || arm_axis_failed(ARM_AXIS_EXTEND)) {
        finish(ARM_SCAN_R_MOVE_FAIL, now); return;
    }
    // 每拍取最新帧并喂给跟踪器（ESP32 侧只取最新帧，帧号会跳，跟踪器已容忍）。
    // ⛔ 就地对中期间**不喂跟踪器**：那几秒相机被对中带着满场走，帧与扫描姿态无关，
    //    喂进去会把已确认的环冲散（实测第三环因此再也记录不到：seen 从 3 掉到 2）。
    if (sc.state != ARM_SCAN_CENTER && arm_cam_pop(s_items, &s_n, &s_age, &s_fid)) {
        arm_scan_multi_update(&s_multi, s_items, s_n, s_fid);
        // ⛔ 只在**停稳窗口内**记录：转臂还在走时帧还对应上一个姿态，把它贴上当前
        //    （新命令）ψ 会让同一环算出两个方位角 —— 实测同一框被记成 θ=150.3 与
        //    θ=140.0（差一个步长），rel 因此在 0.126 与 0.458 之间乱跳。
        //    跟踪照喂（像素域连续），只是不给它标错角度。
        if (sc.state == ARM_SCAN_SETTLE && sc.settled) {
            arm_scan_record_sightings(&s_multi, sc.psi);
            if (sc.obs_frames < 255) ++sc.obs_frames;
        }
    }
    switch (sc.state) {
    case ARM_SCAN_STEP: {
        // 自启准备段：等三轴都停稳才开始取帧（这几秒的帧与最终姿态无关）。
        if (sc.prep) {
            if (arm_axis_busy(ARM_AXIS_LIFT) || arm_axis_busy(ARM_AXIS_EXTEND) || arm_rot_busy()) break;
            sc.prep = false;
            arm_cam_set_capture_mode(ARM_CAP_PERIODIC);
            arm_cam_clear_queue();
            sc.state = ARM_SCAN_SETTLE; sc.settled = false; sc.obs_frames = 0;
            sc.t_state = now;
            publish(now);
            break;
        }
        // 判据成立即成功；但“一趟走完”模式下还要把没对过的环对完再收工。
        if (evaluate() == 3 && (sc.d_scan <= 0 || sc.n_centered >= 3)) {
            publish(now); finish(ARM_SCAN_R_OK, now); return;
        }
        // “一趟走完”：先看有没有“确实是个环”的候选要就地交给对中。
        if (!sc.returning) {
            float b = 0.0f;
            if (pick_center(&b) >= 0) {
                if (!arm_vis_start_at(b, sc.d_scan)) {
                    // 对中当场被拒（忙/未校准/越界）：不是任务中断，继续扫，下一轮再看。
                    Serial.printf("[AS] 就地对中被拒 B=%.1f ⇒ 继续扫\n", (double)b);
                } else {
                    sc.center_bearing = b;
                    if (sc.n_tried < ARM_SCAN_MAX_TRIED) sc.tried_psi[sc.n_tried++] = b;
                    sc.state = ARM_SCAN_CENTER;
                    sc.t_state = now;
                    Serial.printf("[AS] 就地对中 B=%.1f（扫描半径 d=%d）\n",
                                  (double)b, (int)sc.d_scan);
                    publish(now);
                    break;
                }
            }
        } else {
            // 回半径/回扫描角的过渡段：等两轴静下来再继续扫。
            if (arm_axis_busy(ARM_AXIS_EXTEND) || arm_axis_busy(ARM_AXIS_LIFT)) break;
            sc.returning = false;
            sc.state = ARM_SCAN_SETTLE; sc.settled = false; sc.obs_frames = 0;
            sc.t_state = now;
            publish(now);
            break;
        }
        const float next = sc.psi + (float)sc.dir * sc.step;
        if (at_end() || (sc.dir > 0 ? next > sc.psi_hi + 0.05f : next < sc.psi_lo - 0.05f)) {
            // 走到边界：若三环判据其实已经成立（记录里就是三个环），如实报成功而不是边界。
            finish(evaluate() == 3 ? ARM_SCAN_R_OK : ARM_SCAN_R_BOUNDARY, now);
            return;
        }
        if (!arm_rot_set_deg(next)) { finish(ARM_SCAN_R_MOVE_FAIL, now); return; }
        sc.psi = next; ++sc.steps;
        sc.state = ARM_SCAN_SETTLE; sc.t_state = now; sc.settled = false; sc.obs_frames = 0;
        publish(now);
        break;
    }
    case ARM_SCAN_CENTER: {
        // “一趟走完”的就地对中：把环交给 arm_vis，本状态只轮询，不碰任何控制量。
        const arm_vis_status_t *vs = arm_vis_status();
        const uint8_t stt = vs ? vs->state : ARM_VIS_IDLE;
        if (stt == ARM_VIS_DONE) {
            const float cpsi = arm_rot_command_deg();
            const int32_t cd = vs ? vs->d_counts : arm_get_pos(ARM_AXIS_EXTEND);
            if (sc.n_centered < 3) {
                sc.centered_psi[sc.n_centered] = cpsi;
                sc.centered_d[sc.n_centered] = cd;
                ++sc.n_centered;
            }
            Serial.printf("[AS] 对中完成 #%u B=%.1f → ψ=%.1f d=%d\n",
                          (unsigned)sc.n_centered, (double)sc.center_bearing,
                          (double)cpsi, (int)cd);
            // 自动半径 = **滚动**：每对中一个环就用它收敛出的 d 重定半径（+余量）。
            // 代价为零（本来就要回半径续扫），但几何始终贴着“刚看见的环有多远”，
            // 比一开始用第一个环定死更稳（实测定死会让 rel 从 ~0.1 劣化到 0.39）。
            if (sc.auto_radius) {
                sc.d_scan = cd + ARM_SCAN_RADIUS_MARGIN_COUNTS;
                Serial.printf("[AS] 滚动扫描半径 = %d（对中 d=%d + %d）\n",
                              (int)sc.d_scan, (int)cd, (int)ARM_SCAN_RADIUS_MARGIN_COUNTS);
            }
            // 回扫描角 + 扫描半径，然后续扫（对中把 ψ 和 d 都带走了）。
            if (fabsf(sc.psi - cpsi) > 0.5f) arm_rot_set_deg(sc.psi);
            if (sc.d_scan > 0) arm_move(ARM_AXIS_EXTEND, sc.d_scan, ARM_MOVE_RPM);
            // 自动半径模式：半径就在上面这个分支里由首个环的收敛 d 定出来，所以
            // 走到这里 d_scan 必然 >0；回半径的命令不会落空。
            // 自动半径还没定出来时（首个环可能在半径定出前就交过一次手？不会：
            // 半径在本次 DONE 里就定了）此处 d_scan 必 >0。
            // ⛔ 对中 finish() 会把相机落回 STANDBY —— 不重新拉起周期流，剩下的半程
            //    扫描就是**瞎的**（实测：交接一次后 ψ190~220 一个环都记不到，
            //    seen 从 3 掉到 2、第三环永远不出现）。必须显示地拉回 PERIODIC。
            arm_cam_set_capture_mode(ARM_CAP_PERIODIC);
            arm_cam_clear_queue();
            // ⛔ 必须离开 CENTER 状态：只置 returning 会每拍重复锁存同一结果
            //（实测 n_centered 被加到 3、且永远卡在 CENTER）。
            sc.state = ARM_SCAN_STEP;
            sc.returning = true; sc.t_state = now;
            publish(now);
            break;
        }
        if (stt == ARM_VIS_FAIL) {
            // 对不上 ⇒ 这个候选不是环。如实记录并**继续扫**（这就是恢复路径），
            // 不静默丢弃剩余步骤 —— 该候选已进 tried_psi，不会再交手第二次。
            if (sc.n_rejected < 255) ++sc.n_rejected;
            Serial.printf("[AS] 就地对中未成 reason=%u B=%.1f ⇒ 不算环，继续扫\n",
                          vs ? (unsigned)vs->reason : 0u, (double)sc.center_bearing);
            // 失败路径同样要拉回周期流（finish() 也会落 STANDBY）。
            arm_cam_set_capture_mode(ARM_CAP_PERIODIC);
            arm_cam_clear_queue();
            sc.state = ARM_SCAN_STEP; sc.t_state = now;
            publish(now);
            break;
        }
        break;   // 还在对中：只等，不动任何轴
    }
    case ARM_SCAN_SETTLE: {
        // 两段式：第一段等“转臂停 + 稳定窗”（帧丢弃，不记录），第二段才是**取帧窗**
        // （记满 ARM_SCAN_TRACK_CONFIRM 个新帧才确认一条跟踪）。两段都是采样参数，
        // 不是失败门 —— 超时照样往下走，只有真实故障才终止。
        if (!sc.settled) {
            if (arm_rot_busy() || now - sc.t_state < ARM_SCAN_MOTION_GUARD_MS) break;
            sc.settled = true; sc.t_state = now; sc.obs_frames = 0;
            break;
        }
        // 按帧驱动：够 ARM_SCAN_OBSERVE_FRAMES 帧立刻走下一步；只有在没帧可消费时
        // 才等到 ARM_SCAN_SETTLE_MS 上限（上限也只是采样参数，不是失败门）。
        if (sc.obs_frames < ARM_SCAN_OBSERVE_FRAMES &&
            now - sc.t_state < ARM_SCAN_SETTLE_MS) break;
        sc.state = ARM_SCAN_STEP;
        publish(now);
        break;
    }
    default: break;
    }
}
