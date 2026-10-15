// ── getring 实现：单轮 scan → 逐个 align → 交付可执行位姿 ────────────
// 状态推进全部由 getring_tick 驱动（arm 顶层每拍调用）。
// 不在这里做任何视觉换算：像素/bearing → 位姿只在 align 内发生一次。

#include "manip/arm/getring/getring.h"

#include <Arduino.h>
#include <string.h>

#include "chassis_config.h"
#include "manip/arm/ctrl/ctrl.h"

#define GETRING_MAX_HINTS 8      // 与扫描提示队列容量一致（见 scan.cpp）

static getring_status_t s;
static getring_request_t req;
static arm_ring_hint_t hints[GETRING_MAX_HINTS];
static uint8_t hn;               // 已收集的候选数
static bool    active;           // 本轮是否在进行
static bool    single_hint;      // task 单候选直达；失败不能偷偷退回全区间扫描
static bool    aligning;         // 当前是否已把某个候选交给 align
static uint8_t aligned;          // 已处理（试过）的候选游标
static uint8_t delivered;        // 已交付的精确位姿数（与"试过几个"是两件事：
                                 // 候选对不上会被跳过，试过 ≠ 交付）
static uint8_t max_align;        // 本轮最多处理几个候选
static arm_ring_pose_result_t pending;   // 已算出但尚未被取走的结果
static bool pending_valid;
static uint32_t t0;

bool getring_init(void) {
    memset(&s, 0, sizeof(s));
    memset(&req, 0, sizeof(req));
    s.state = GETRING_IDLE;
    hn = 0; active = false; single_hint = false; aligning = false; aligned = 0; delivered = 0;
    max_align = 0; pending_valid = false;
    return true;
}


static void update_elapsed(void) {
    s.elapsed_ms = active ? (millis() - t0) : s.elapsed_ms;
    s.hints_found = hn;
    s.poses_verified = delivered;    // 只统计真正交付的位姿
    s.next_hint = aligned;
}

// 扫描结束后把提示全部收进本地队列（scan 的队列是弹出一个少一个）。
static void drain_hints(void) {
    while (arm_scan_hint_available() && hn < GETRING_MAX_HINTS) {
        arm_scan_pop_hint(&hints[hn]);
        ++hn;
    }
}

// 逐个对齐的推进（扫描结束后由 getring_tick 调，结果取走后也回到这里）。
// 语义：每轮扫描完成后逐个候选 align；仅当整轮都未定位到目标才重新扫描，
// 单个对不上不终止整轮（那是"观测不确定"而不是故障，必须继续推进剩余候选）。
static void restart_scan_when_ready(void) {
    // 停止未 ACK / 前段闭环仍忙不是观测失败：保留同一轮任务，下一拍再试。
    if (ctrl_is_faulted() || !ctrl_is_present() || !ctrl_is_calibrated()) {
        s.state = GETRING_FAILED; s.reason = 3; active = false; return;
    }
    if (ctrl_is_busy() || ctrl_rotate_busy()) return;
    if (!arm_scan_start(&req.scan)) {
        s.state = GETRING_FAILED; s.reason = 3; active = false;
    } else {
        hn = aligned = max_align = 0;
        s.state = GETRING_SCANNING;
    }
}

static void aligning_step(void) {
    // ① 有结果待取：不再推进（避免覆盖还没被消费的结果）。
    if (pending_valid) { s.state = GETRING_RESULT_READY; return; }

    // 候选全试过但目标仍未找到：重新扫描而不是把观测不确定当作故障。
    if (delivered >= max_align || aligned >= hn) {
        if (delivered == 0 && !single_hint) {
            restart_scan_when_ready();
        } else {
            s.state = (single_hint && delivered == 0) ? GETRING_FAILED : GETRING_DONE;
            s.reason = (single_hint && delivered == 0) ? 3 : 0;
            active = false;
        }
        return;
    }

    // ③ 正在对齐：等它出结果或失败。
    if (aligning) {
        if (align_busy()) return;
        if (align_result_available()) {
            if (align_take_result(&pending)) {
                if (!pending.pose_valid || !pending.verified ||
                    (req.requested_ring_no && pending.ring_no != req.requested_ring_no)) {
                    aligning = false;
                    ++aligned;
                    return;
                }
                // 该候选已交付：同时清 aligning——否则下一拍会把它当成
                // "对齐失败"再记一次，等于白白跳过下一个候选（真机上表现为漏环）。
                aligning = false;
                pending_valid = true;
                ++aligned;
                ++delivered;
                s.state = GETRING_RESULT_READY;
                return;
            }
        }
        // 器件故障/用户中止不能伪装成坏候选并继续下一个：保留失败状态供上层处理。
        const align_status_t *as = align_get_status();
        if (as->reason == ALIGN_R_OFFLINE || as->reason == ALIGN_R_MOVE_FAIL ||
            as->reason == ALIGN_R_ABORTED) {
            s.state = GETRING_FAILED;
            s.reason = 3;
            active = false;
            aligning = false;
            return;
        }
        // 对齐失败 ⇒ 该候选不是环（或观测条件不满足）。如实记录并试下一个，
        // 不把它当整轮失败：扫描队列里还有别的候选（这就是恢复路径）。
        Serial.printf("[GR] 候选 %u 对齐未成（state=%u reason=%u）⇒ 试下一个\n",
                      (unsigned)aligned, (unsigned)align_get_status()->state,
                      (unsigned)align_get_status()->reason);
        aligning = false;
        ++aligned;
        return;
    }

    // ④ 取下一个候选交给 align。
    const uint8_t i = aligned;
    if (req.requested_ring_no && hints[i].ring_no &&
        hints[i].ring_no != req.requested_ring_no) {
        ++aligned;
        return;
    }
    align_request_t ar;
    memset(&ar, 0, sizeof(ar));
    ar.hint = hints[i];
    ar.track_id = hints[i].track_id;
    // 目标角 = 该候选的臂系方位角；半径 = 观测时的伸缩位置（保半径就地起对中）。
    ar.rotate_cmd_deg = hints[i].bearing_deg;
    ar.retract_mm = hints[i].observe_retract_mm;
    // scan 结束后的停止 ACK、旧运动闭环收尾都不代表当前候选无效。
    if (ctrl_is_faulted() || !ctrl_is_present() || !ctrl_is_calibrated()) {
        s.state = GETRING_FAILED; s.reason = 3; active = false; return;
    }
    if (ctrl_is_busy() || ctrl_rotate_busy()) return;
    if (!align_start(&ar)) {
        // 构型被拒是真实边界问题，不把它当作观测失败。
        Serial.printf("[GR!] 候选 %u 对齐启动被拒（构型/器件准入）\n", (unsigned)i);
        s.state = GETRING_FAILED; s.reason = 3; active = false;
        return;
    }
    aligning = true;
    Serial.printf("[GR] 对齐候选 %u：B=%.1f° 回缩=%.1fmm\n",
                  (unsigned)i, (double)ar.rotate_cmd_deg, (double)ar.retract_mm);
}


void getring_tick(void) {
    if (!active) return;
    update_elapsed();

    if (s.state == GETRING_SCANNING) {
        if (arm_scan_busy()) return;            // 扫描自己按状态机走，这里只等它结束
        drain_hints();
        arm_scan_status_t scan_status = {};
        arm_scan_get_status(&scan_status);
        if (scan_status.state == SCAN_FAIL && scan_status.reason != ARM_SCAN_R_BOUNDARY) {
            s.state = GETRING_FAILED;
            s.reason = 3;
            active = false;
            return;
        }
        if (hn == 0) {
            // 观测未发现环不是机械故障：保持任务活跃，重新采样扫描。
            restart_scan_when_ready();
            return;
        }
        // 期望对几个：请求指定优先，其次按候选数，最多到预期环数。
        max_align = req.max_align ? req.max_align : hn;
        if (req.expected_count && max_align > req.expected_count) max_align = req.expected_count;
        if (max_align > hn) max_align = hn;
        aligning = false;
        s.state = GETRING_ALIGNING;
        // 同一拍就发起第一个候选的对齐：状态转换不额外占一个控制拍。
    }

    // ALIGNING 与 RESULT_READY 用同一段推进逻辑：结果取走（take_result 把状态
    // 拨回 ALIGNING）后，下一拍自然继续下一个候选。
    if (s.state == GETRING_ALIGNING || s.state == GETRING_RESULT_READY) aligning_step();
}

bool getring_make_pick_request(uint8_t ring_no, getring_request_t *out) {
    if (!out || ring_no > 3) return false;
    *out = {};
    out->requested_ring_no = ring_no;
    out->expected_count = 1;
    out->max_align = 1; // 仅限制成功交付数，不限制尝试候选数
    out->scan.rotate_start_deg = 140.0f;
    out->scan.rotate_end_deg = 220.0f;
    out->scan.step_deg = 10.0f;
    // 低位扫描构型：半径必须在实测底盘包络内（Rm(185°)=38.891mm）；
    // 71.65mm 在 [140,230] 全程超包络 ⇒ 用 21.91mm（实测发现过三环且满足包络）。
    out->scan.lower_mm = ARM_LIFT_GROUND_CONTACT_COUNTS / ARM_LIFT_COUNTS_PER_MM;
    out->scan.retract_mm = ARM_SCAN_RADIUS_COUNTS / ARM_EXTEND_COUNTS_PER_MM;
    out->scan.expected_ring_count = 3;
    out->scan.max_hints = GETRING_MAX_HINTS;
    return true;
}

bool getring_start(const getring_request_t *r) {
    if (active || pending_valid || arm_scan_busy() || align_busy() || !r ||
        r->requested_ring_no > 3) return false;
    req = *r;
    single_hint = false;
    hn = 0;
    aligned = 0;
    delivered = 0;
    max_align = 0;
    aligning = false;
    pending_valid = false;
    s.state = GETRING_SCANNING;
    s.reason = 0;
    s.hints_found = 0;
    s.poses_verified = 0;
    t0 = millis();
    s.elapsed_ms = 0;
    active = arm_scan_start(&req.scan);
    if (!active) s.state = GETRING_FAILED;
    return active;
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

// ── 单候选直接定位（已有可靠粗提示的独立路径）──────────────────────
// 与整轮流程互斥：整轮扫描/对齐在跑时拒绝，避免两条链同时驱动机械臂。
// 成功受理后，结果同样走 pending/结果队列，语义与整轮流程一致（已验证位姿）。
bool getring_locate_hint(const arm_ring_hint_t *hint) {
    if (!hint) return false;
    if (active || arm_scan_busy() || align_busy()) return false;
    if (pending_valid) return false;         // 上一结果还没被取走：不覆盖

    align_request_t ar;
    memset(&ar, 0, sizeof(ar));
    ar.hint = *hint;
    ar.track_id = hint->track_id;
    // 目标角 = 该候选的臂系方位角；半径 = 观测时的伸缩位置（保半径就地起对中）。
    ar.rotate_cmd_deg = hint->bearing_deg;
    ar.retract_mm = hint->observe_retract_mm;
    if (!align_start(&ar)) return false;

    // 复用整轮流程的状态机：max_align=1，只交付这一个候选。
    memset(&req, 0, sizeof(req));
    single_hint = true;
    hn = 1;
    hints[0] = *hint;
    aligned = 0;
    delivered = 0;
    max_align = 1;
    aligning = true;
    s.state = GETRING_ALIGNING;
    s.reason = 0;
    active = true;
    t0 = millis();
    return true;
}

bool getring_locate_busy(void) {
    return active && s.state == GETRING_ALIGNING;
}

bool getring_result_available(void) {
    return pending_valid;
}

bool getring_take_result(arm_ring_pose_result_t *out) {
    if (!pending_valid) return false;
    if (out) *out = pending;
    pending_valid = false;
    // 取走一个 ⇒ 继续下一个候选（或本轮结束）。
    if (active && s.state == GETRING_RESULT_READY) s.state = GETRING_ALIGNING;
    return true;
}