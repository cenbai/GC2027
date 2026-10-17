// ── getring 实现：定位协调骨架 ──────────────────────────────────────
// 旧策略（扫描一次 → 列出全部候选逐个对齐 → 环号筛选 / 空结果反复扫描）已删除。
// 现存流程（骨架，供新策略替换/扩展）：
//   发现（scan 给定窗口）→ 取第一条观测 → align 精对齐 → 交付一个已验证位姿。
// 结果交付语义不变（pending 一次一个，取走即消费）；新策略的多环链式交付在此扩展。
// 本模块不做任何视觉换算：像素/bearing → 位姿只在 align 内发生一次。

#include "manip/arm/getring/getring.h"

#include <Arduino.h>
#include <string.h>

#include "chassis_config.h"
#include "manip/arm/ctrl/ctrl.h"

static getring_status_t s;
static getring_request_t req;
static arm_ring_hint_t  s_hint;      // 本轮候选观测（骨架：扫描取到的第一条）
static bool             s_hint_valid;
static bool             active;
static bool             aligning;    // 当前是否已把候选交给 align
static uint8_t          s_delivered; // 已交付位姿数（骨架：0/1）
static arm_ring_pose_result_t pending;   // 已算出但尚未被取走的结果
static bool             pending_valid;
static uint32_t         t0;

// 已定位环表（本轮；不跨轮持久化）。表项在结果"通过最终确认"时写入。
static getring_ring_t s_rings[GETRING_RING_SLOTS];
static uint8_t        s_ring_n;

static void ring_table_clear(void) {
    memset(s_rings, 0, sizeof(s_rings));
    s_ring_n = 0;
}
static void ring_table_add(const arm_ring_pose_result_t &res) {
    if (s_ring_n >= GETRING_RING_SLOTS) return;   // 满：不覆盖已定位结果
    getring_ring_t &r = s_rings[s_ring_n];
    r.ring_no = res.ring_no;
    r.pose = res.pose;
    r.verified = res.verified;
    ++s_ring_n;
}

bool getring_init(void) {
    memset(&s, 0, sizeof(s));
    memset(&req, 0, sizeof(req));
    memset(&s_hint, 0, sizeof(s_hint));
    s.state = GETRING_IDLE;
    active = false; aligning = false; s_hint_valid = false;
    s_delivered = 0; pending_valid = false;
    ring_table_clear();
    return true;
}

static void update_elapsed(void) {
    s.elapsed_ms = active ? (millis() - t0) : s.elapsed_ms;
    s.poses_verified = s_delivered;
}

static void fail(uint8_t reason) {
    s.state = GETRING_FAILED;
    s.reason = reason;
    active = false;
    aligning = false;
}

static bool axes_ready(void) {
    return !ctrl_is_faulted() && ctrl_is_present() && ctrl_is_calibrated();
}
static bool axes_idle(void) { return !ctrl_is_busy() && !ctrl_rotate_busy(); }

// 进入"发现"阶段：起窗口扫描（轴/器件前置条件不满足才失败；轴忙则下拍再试）。
static void scan_step(void) {
    if (!axes_ready()) { fail(3); return; }
    if (!axes_idle()) return;
    if (!arm_scan_start(&req.scan)) {
        Serial.println("[GR!] 发现扫描启动被拒（窗口/构型/器件准入）");
        fail(3);
        return;
    }
    s.state = GETRING_SCANNING;
    s_hint_valid = false;
}

// 把一条观测交给 align（唯一换算入口是 align，本模块不碰像素/坐标）。
static bool start_align(const arm_ring_hint_t *h) {
    if (!axes_ready()) { fail(3); return false; }
    if (!axes_idle()) return false;            // 忙 → 下拍再试
    align_request_t ar;
    memset(&ar, 0, sizeof(ar));
    ar.hint = *h;
    ar.track_id = h->track_id;
    // 目标角 = 该观测的臂系方位角；半径 = 观测时的伸缩位置（保半径就地起对中）。
    ar.rotate_cmd_deg = h->bearing_deg;
    ar.retract_mm = h->observe_retract_mm;
    if (!align_start(&ar)) {
        Serial.println("[GR!] 精对齐启动被拒（构型/器件准入）");
        fail(3);
        return false;
    }
    return true;
}

static void aligning_step(void) {
    if (pending_valid) { s.state = GETRING_RESULT_READY; return; }

    if (!aligning) {
        // 骨架：只处理"刚发现的那条观测"；没有观测 ⇒ 重新扫描（恢复路径，不是失败）。
        if (!s_hint_valid) { scan_step(); return; }
        if (!start_align(&s_hint)) return;
        aligning = true;
        s.state = GETRING_ALIGNING;
        return;
    }

    if (align_busy()) return;
    if (align_result_available()) {
        arm_ring_pose_result_t res;
        if (align_take_result(&res) && res.pose_valid && res.verified) {
            pending = res;
            pending_valid = true;
            ring_table_add(res);      // 已验证位姿入表（几何递推/多环交付用）
            Serial.printf("[GR] 环%d 精确坐标 ψ=%.2f° z=%.2fmm d=%.2fmm\n",
                          (unsigned)res.ring_no, (double)res.pose.rotate_cmd_deg,
                          (double)res.pose.lower_mm, (double)res.pose.retract_mm);
            aligning = false;
            s.state = GETRING_RESULT_READY;
        } else {
            // 位姿未通过最终确认：这不是器件故障，丢弃该观测重新发现（恢复路径）。
            Serial.println("[GR] 精对齐结果未通过确认 ⇒ 重新发现");
            aligning = false; s_hint_valid = false; scan_step();
        }
        return;
    }
    const align_status_t *as = align_get_status();
    if (as->reason == ALIGN_R_OFFLINE || as->reason == ALIGN_R_MOVE_FAIL ||
        as->reason == ALIGN_R_ABORTED) {
        Serial.printf("[GR!] 精对齐真实故障（state=%u reason=%u）\n",
                      (unsigned)as->state, (unsigned)as->reason);
        fail(3);
        return;
    }
    // 候选不成立（NO_RING 等观测类失败）：不是器件故障 ⇒ 丢弃观测、重新发现。
    Serial.printf("[GR] 观测未对齐成（state=%u reason=%u）⇒ 重新发现\n",
                  (unsigned)as->state, (unsigned)as->reason);
    aligning = false; s_hint_valid = false; scan_step();
}

void getring_tick(void) {
    if (!active) return;
    update_elapsed();

    if (s.state == GETRING_SCANNING) {
        if (arm_scan_busy()) return;            // 扫描自己按状态机走，这里只等它结束
        arm_scan_status_t scan_status = {};
        arm_scan_get_status(&scan_status);
        if (scan_status.state == SCAN_FAIL && scan_status.reason != ARM_SCAN_R_BOUNDARY) {
            fail(3);
            return;
        }
        if (arm_scan_pop_hint(&s_hint)) {
            s_hint_valid = true;
            s.hints_found = 1;
        } else if (scan_status.state == SCAN_DONE) {
            // 扫描已完成"入口姿态 + 一次开环粗定位"：环3已被拉到画面中心附近，
            // 就地起对中（保持当前半径），成功即得到环3的精确坐标（已验证位姿）。
            memset(&s_hint, 0, sizeof(s_hint));
            s_hint.bearing_deg = scan_status.psi_cmd;
            s_hint.observe_retract_mm = 0.0f;   // <=0：保持当前半径
            s_hint_valid = true;
            s.hints_found = 1;
            Serial.printf("[GR] 粗定位完成 → 对中环3（ψ=%.1f，保半径）\n",
                          (double)scan_status.psi_cmd);
        } else {
            return;   // 扫描尚未结束
        }
        // 进入"精对齐"阶段：轴若还在收尾就下拍重试（不要退回重新扫描丢观测）。
        aligning = false;
        s.state = GETRING_ALIGNING;
        aligning_step();
        return;
    }

    if (s.state == GETRING_ALIGNING || s.state == GETRING_RESULT_READY) aligning_step();
}

bool getring_make_pick_request(uint8_t ring_no, getring_request_t *out) {
    if (!out || ring_no > 3) return false;
    *out = {};
    out->requested_ring_no = ring_no;
    // 骨架默认发现窗口：从扫描初始入口姿态起扫（实机示教：ψ135° / 62.52mm / 65.64mm）。
    // 新策略由上层按预测方位/半径下发自己的窗口。
    out->scan.rotate_start_deg = ARM_SCAN_ENTRY_PSI_DEG;
    out->scan.rotate_end_deg   = 220.0f;
    out->scan.step_deg         = 10.0f;
    out->scan.lower_mm   = ARM_SCAN_ENTRY_LIFT_COUNTS / ARM_LIFT_COUNTS_PER_MM;
    out->scan.retract_mm = ARM_SCAN_ENTRY_RETRACT_COUNTS / ARM_EXTEND_COUNTS_PER_MM;
    return true;
}

bool getring_start(const getring_request_t *r) {
    if (active || pending_valid || arm_scan_busy() || align_busy() || !r) return false;
    if (r->requested_ring_no > 3) return false;
    req = *r;
    active = true;
    aligning = false; s_hint_valid = false;
    s_delivered = 0; pending_valid = false;
    memset(&s_hint, 0, sizeof(s_hint));
    ring_table_clear();
    s.state = GETRING_SCANNING;
    s.reason = 0;
    s.hints_found = 0;
    s.poses_verified = 0;
    t0 = millis();
    s.elapsed_ms = 0;
    scan_step();
    if (s.state == GETRING_FAILED) { active = false; return false; }
    return true;
}

void getring_abort(void) {
    arm_scan_abort();
    align_abort();
    s.state = GETRING_FAILED;
    s.reason = 2;
    active = false;
    aligning = false;
    pending_valid = false;
}

bool getring_busy(void) {
    return active || arm_scan_busy() || align_busy();
}

bool getring_get_status(getring_status_t *out) {
    update_elapsed();
    if (out) *out = s;
    return true;
}

// ── 单观测直接精对齐（新策略的"几何预测 → 精对齐"接入点）──────────────
// 与"发现"流程互斥：扫描/对齐在跑时拒绝，避免两条链同时驱动机械臂。
// 成功受理后，结果同样走 pending/结果队列，语义一致（已验证位姿）。
bool getring_locate_hint(const arm_ring_hint_t *hint) {
    if (!hint) return false;
    if (active || arm_scan_busy() || align_busy()) return false;
    if (pending_valid) return false;         // 上一结果还没被取走：不覆盖

    s_hint = *hint;
    s_hint_valid = true;
    aligning = false;
    if (!start_align(&s_hint)) return false;

    memset(&req, 0, sizeof(req));
    active = true;
    aligning = true;
    pending_valid = false;
    s_delivered = 0;
    ring_table_clear();
    s.state = GETRING_ALIGNING;
    s.reason = 0;
    s.hints_found = 1;
    s.poses_verified = 0;
    t0 = millis();
    s.elapsed_ms = 0;
    return true;
}

bool getring_locate_busy(void) {
    return active && s.state == GETRING_ALIGNING;
}

bool getring_result_available(void) {
    return pending_valid;
}

uint8_t getring_ring_count(void) { return s_ring_n; }

bool getring_ring_get(uint8_t idx, getring_ring_t *out) {
    if (idx >= s_ring_n) return false;
    if (out) *out = s_rings[idx];
    return true;
}

bool getring_take_result(arm_ring_pose_result_t *out) {
    if (!pending_valid) return false;
    if (out) *out = pending;
    pending_valid = false;
    if (++s_delivered > 255) s_delivered = 255;
    // 骨架：一次流程交付一个位姿；新策略的多环链式交付在多目标状态机里扩展。
    if (active) { s.state = GETRING_DONE; active = false; }
    return true;
}
