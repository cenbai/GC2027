// ── getring 实现：串起 scan → align，并缓存扫描提示 ───────────────────
// ⚠ 迁移状态（如实记录，不要当成已完成）：
//   本轮只实现了"扫描一次并收集 hint"这一段；align 的逐个推进与结果交付
//   （take_result）尚未接线，因此 poses_verified 恒为 0、take_result 恒返回 false。
//   这不影响当前实机：实机执行链仍由旧 arm/manip 后端承担，getring 尚未被协议调用。

#include "manip/arm/getring/getring.h"

#include <string.h>

// 提示缓存：本轮扫描到的全部 hint 先收在这里，供后续逐个交给 align。
static arm_next_getring_status_t s;
static arm_next_getring_request_t req;
static arm_ring_hint_t hints[8];
static uint8_t hn;          // 已收集的 hint 数（同时是 result_available 的判据）
static bool    active;      // 本轮是否在进行

bool arm_next_getring_init(void) {
    memset(&s, 0, sizeof(s));
    s.state = GETRING_IDLE;
    active = false;
    return true;
}

void arm_next_getring_tick(void) {
    if (!active) return;
    // 扫描期间不抢推进：scan 自己按状态机走，这里只等它结束。
    if (arm_next_scan_busy()) return;

    // 扫描结束 ⇒ 把全部提示收进本地队列（scan 的队列是弹出一个少一个）。
    while (arm_next_scan_hint_available() && hn < 8) {
        arm_next_scan_pop_hint(&hints[hn++]);
    }

    if (s.state == GETRING_SCANNING) {
        if (hn == 0) {
            // 一个候选都没发现：如实报失败，不硬凑、不重试掩盖。
            s.state = GETRING_FAILED;
            s.reason = 1;
            active = false;
            return;
        }
        s.hints_found = hn;
        s.state = GETRING_DONE;
        s.poses_verified = 0;
        active = false;
    }
}

bool arm_next_getring_start(const arm_next_getring_request_t *r) {
    if (active || !r) return false;
    req = *r;
    hn = 0;
    s.state = GETRING_SCANNING;
    s.reason = 0;
    s.hints_found = 0;
    s.poses_verified = 0;
    active = arm_next_scan_start(&req.scan);
    return active;
}

void arm_next_getring_abort(void) {
    arm_next_scan_abort();
    s.state = GETRING_FAILED;
    s.reason = 2;
    active = false;
}

bool arm_next_getring_busy(void) {
    return active || arm_next_scan_busy();
}

bool arm_next_getring_get_status(arm_next_getring_status_t *out) {
    if (out) *out = s;
    return true;
}

bool arm_next_getring_result_available(void) {
    return hn > 0;
}

// 迁移期：结果交付未实现（需要先接通 align 的逐个推进）。
// 返回 false 是如实上报"还不能交付"，不是静默丢结果。
bool arm_next_getring_take_result(arm_ring_pose_result_t *out) {
    (void)out;
    return false;
}
