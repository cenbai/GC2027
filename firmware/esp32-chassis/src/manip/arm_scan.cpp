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
}
static void finish(arm_scan_reason_t reason, uint32_t now) {
    sc.reason = reason;
    sc.state = reason == ARM_SCAN_R_OK ? ARM_SCAN_DONE : ARM_SCAN_FAIL;
    publish(now);
    Serial.printf("[AS] %s reason=%u psi=%.1f steps=%u seen=%u ok=%u rel=%.3f\n",
                  reason == ARM_SCAN_R_OK ? "DONE" : "STOP", reason,
                  (double)sc.psi, (unsigned)sc.steps,
                  (unsigned)sc_pub.rings_seen, (unsigned)sc_pub.rings_ok,
                  (double)sc_pub.rel_dev);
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
    if (arm_scan_active()) return false;
    if (!arm_is_calibrated() || !arm_is_present() || arm_is_busy() || arm_rot_busy()) return false;
    if (!(psi_lo >= ARM_ROT_MIN_DEG && psi_hi <= ARM_ROT_MAX_DEG)) return false;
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
    arm_cam_set_capture_mode(ARM_CAP_STANDBY);
    finish(ARM_SCAN_R_ABORTED, millis());
}

bool arm_scan_active(void) {
    return sc.state == ARM_SCAN_STEP || sc.state == ARM_SCAN_SETTLE;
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
    if (arm_cam_pop(s_items, &s_n, &s_age, &s_fid)) {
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
        if (evaluate() == 3) { publish(now); finish(ARM_SCAN_R_OK, now); return; }
        const float next = sc.psi + (float)sc.dir * sc.step;
        if (at_end() || (sc.dir > 0 ? next > sc.psi_hi + 0.05f : next < sc.psi_lo - 0.05f)) {
            finish(ARM_SCAN_R_BOUNDARY, now); return;
        }
        if (!arm_rot_set_deg(next)) { finish(ARM_SCAN_R_MOVE_FAIL, now); return; }
        sc.psi = next; ++sc.steps;
        sc.state = ARM_SCAN_SETTLE; sc.t_state = now; sc.settled = false; sc.obs_frames = 0;
        publish(now);
        break;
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
