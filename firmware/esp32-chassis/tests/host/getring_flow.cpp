#include "Arduino.h"
#include <cassert>
#include <cstring>
#include <cstdio>
// getring 协调器回归：只编 getring.cpp，桩掉 scan / align / ctrl。
// 验证的是**新设计的核心行为**：扫一次 → 逐个对齐 → 逐个交付；
// 对齐失败不拖垮整轮（继续下一个候选），结果取走即消费。
#include "../../src/manip/arm/getring/getring.cpp"

FakeSerial Serial;
static uint32_t clock_ms = 1000;
uint32_t millis() { return clock_ms; }

// ── scan 桩：可控地产出 N 条提示 ─────────────────────────────────
static bool sw_busy = false;
static bool sw_have = false;
static int  sw_start = 0, sw_abort = 0;
static arm_ring_hint_t sw_q[8];
static int sw_n = 0;
static bool sw_start_ok = true;

bool arm_scan_busy(void) { return sw_busy; }
bool arm_scan_get_status(arm_scan_status_t *out) {
    if (out) { *out = {}; out->state = sw_busy ? SCAN_STEP : SCAN_DONE; }
    return true;
}
bool arm_scan_start(const scan_config_t *) { ++sw_start; return sw_start_ok; }
void arm_scan_abort(void) { ++sw_abort; sw_busy = false; }
bool arm_scan_hint_available(void) { return sw_n > 0; }
bool arm_scan_pop_hint(arm_ring_hint_t *out) {
    if (!sw_n) return false;
    if (out) *out = sw_q[0];
    memmove(sw_q, sw_q + 1, (sw_n - 1) * sizeof(sw_q[0]));
    --sw_n; return true;
}

// ── align 桩：按脚本给出"成功/失败/启动被拒" ──────────────────────
static int  aw_start = 0, aw_abort = 0, aw_take = 0;
static bool aw_busy = false, aw_avail = false, aw_start_ok = true;
static float aw_last_psideg = 0;
static float aw_last_retract_mm = 0;
// 脚本（按"第几次尝试"索引）：0=成功 1=失败 2=启动被拒
static int aw_script[16] = {}; static int aw_cursor = 0;

bool align_start(const align_request_t *req) {
    ++aw_start;
    aw_last_psideg = req->rotate_cmd_deg;
    aw_last_retract_mm = req->retract_mm;
    const int mode = aw_script[aw_cursor < 16 ? aw_cursor : 15];
    ++aw_cursor;                        // 每次尝试消耗一格
    if (mode == 2) return false;
    aw_busy = true; aw_avail = false;
    return aw_start_ok;
}
void align_abort(void) { ++aw_abort; aw_busy = false; aw_avail = false; }
bool align_busy(void) { return aw_busy; }
bool align_result_available(void) { return aw_avail; }
bool align_take_result(arm_ring_pose_result_t *out) {
    if (!aw_avail) return false;
    ++aw_take; aw_avail = false; aw_busy = false;
    if (out) {
        memset(out, 0, sizeof(*out));
        out->pose.lower_mm = 144.81f; out->pose.retract_mm = 62.5f; out->pose.rotate_cmd_deg = 172.2f;
        out->pose_valid = true; out->verified = true;
        out->ring_no = 1;
    }
    return true;
}
const align_status_t *align_get_status(void) {
    static align_status_t s; s.state = aw_busy ? ALIGN_FINE : ALIGN_FAIL; s.reason = 1; return &s;
}
// 让当前对齐以"失败"结束（脚本已按尝试次数消耗）
static void aw_fail_now(void) { aw_busy = false; aw_avail = false; }
// 对齐完成：真实 align 先结束 busy，再置结果可取。
static void aw_ok_now(void) { aw_busy = false; aw_avail = true; }

static void reset_all(void) {
    sw_busy = false; sw_have = false; sw_start = sw_abort = 0; sw_n = 0; sw_start_ok = true;
    aw_start = aw_abort = aw_take = 0; aw_busy = false; aw_avail = false; aw_start_ok = true;
    aw_cursor = 0; memset(aw_script, 0, sizeof(aw_script));
    getring_init();
    clock_ms += 1000;
}
static void add_hint(uint8_t ring, float bearing, float d_mm) {
    arm_ring_hint_t &h = sw_q[sw_n++];
    memset(&h, 0, sizeof(h));
    h.track_id = (uint16_t)sw_n; h.ring_no = ring;
    h.bearing_deg = bearing;
    h.observe_lower_mm = 144.81f; h.observe_retract_mm = d_mm;
    h.width_px = h.height_px = 220;
}
static bool start_round(int hints) {
    getring_request_t req = {};
    req.scan.rotate_start_deg = 145.0f; req.scan.rotate_end_deg = 220.0f; req.scan.step_deg = 10.0f;
    req.expected_count = (uint8_t)hints;
    const bool ok = getring_start(&req);
    sw_busy = true;             // 扫描立刻"在跑"
    return ok;
}
static void tick(void) { clock_ms += 20; getring_tick(); }

int main() {
    arm_ring_pose_result_t res = {};

    // ① scan 结束但一个候选都没有 ⇒ 如实失败，不硬凑
    reset_all(); assert(start_round(3)); sw_busy = false; tick();
    getring_status_t st = {}; getring_get_status(&st);
    assert(st.state == GETRING_SCANNING && getring_busy() && sw_start == 2);
    add_hint(1, 150.0f, 62.5f); sw_busy = false; tick();
    assert(aw_start == 1);
    aw_ok_now(); tick(); assert(getring_take_result(&res));
    tick(); assert(!getring_busy());

    // ② 三个候选：对齐成功 ⇒ 逐个交付，取走一个继续下一个
    reset_all(); add_hint(1, 150.0f, 62.5f); add_hint(2, 170.0f, 61.0f); add_hint(3, 190.0f, 60.0f);
    assert(start_round(3)); sw_busy = false;
    tick();                                   // 收集提示 → 进 ALIGNING，启动第一个对齐
    assert(aw_start == 1);
    assert(aw_last_psideg > 149.9f && aw_last_psideg < 150.1f);          // 用该候选的方位角
    assert(aw_last_retract_mm > 62.49f && aw_last_retract_mm < 62.51f); // 保半径
    aw_ok_now(); tick();
    assert(getring_result_available());
    assert(getring_take_result(&res) && res.verified && res.pose_valid);
    assert(res.pose.lower_mm > 144.0f && res.pose.lower_mm < 146.0f);
    tick(); assert(aw_start == 2);            // 取走后继续下一个候选
    aw_ok_now(); tick(); assert(getring_take_result(&res));
    tick(); assert(aw_start == 3);
    aw_ok_now(); tick(); assert(getring_take_result(&res));
    tick();
    st = {}; getring_get_status(&st);
    assert(st.poses_verified == 3 && !getring_busy());   // 三个都交付完，本轮结束

    // ③ 对齐失败不拖垮整轮：中间的候选对不上 ⇒ 继续下一个（这就是恢复路径）
    reset_all(); add_hint(1, 150.0f, 62.5f); add_hint(2, 170.0f, 61.0f);
    aw_script[0] = 1;                          // 第一个候选对齐失败
    assert(start_round(2)); sw_busy = false;
    tick(); assert(aw_start == 1);
    // 失败 ⇒ 下一拍推进到下一个候选（不是整轮失败，也不额外占两拍）
    aw_fail_now(); tick(); assert(getring_busy());   // 本拍判定失败并记账
    tick(); assert(aw_start == 2 && getring_busy()); // 下一拍发起第二个候选
    aw_ok_now(); tick(); assert(getring_result_available());
    assert(getring_take_result(&res));
    tick();                                    // 取走后：aligned 已达 max_align ⇒ 本轮收工
    st = {}; getring_get_status(&st);
    assert(st.poses_verified == 1 && !getring_busy());

    // ④ 对齐启动被拒 ⇒ 跳过该候选，继续其余的（不静默丢弃剩余步骤）
    reset_all(); add_hint(1, 150.0f, 62.5f); add_hint(2, 170.0f, 61.0f);
    aw_script[0] = 2;
    assert(start_round(2)); sw_busy = false;
    tick(); assert(aw_start == 1);             // 第一次被拒（本拍记账并跳过）
    tick();                                    // 下一拍发起第二个候选
    assert(aw_start == 2);
    aw_ok_now(); tick(); assert(getring_result_available());
    assert(getring_take_result(&res));
    tick();
    st = {}; getring_get_status(&st);
    assert(st.poses_verified == 1 && !getring_busy());

    // ⑤ abort：扫描与对齐一起停，不留"只有等待没有恢复路径"的状态
    reset_all(); add_hint(1, 150.0f, 62.5f);
    assert(start_round(1)); sw_busy = false; tick(); assert(aw_start == 1);
    getring_abort();
    assert(sw_abort == 1 && aw_abort == 1 && !getring_busy());
    st = {}; getring_get_status(&st); assert(st.state == GETRING_FAILED && st.reason == 2);

    // ⑥ max_align 限制成功交付数：失败候选不占额度。
    reset_all(); add_hint(1, 150.0f, 62.5f); add_hint(2, 170.0f, 61.0f); add_hint(3, 190.0f, 60.0f);
    {
        getring_request_t req = {};
        req.scan.rotate_start_deg = 145.0f; req.scan.rotate_end_deg = 220.0f; req.scan.step_deg = 10.0f;
        req.expected_count = 3; req.max_align = 1;
        assert(getring_start(&req)); sw_busy = false;
    }
    tick(); aw_ok_now(); tick(); assert(getring_take_result(&res));
    tick();
    st = {}; getring_get_status(&st);
    assert(st.poses_verified == 1 && !getring_busy() && aw_start == 1);

    reset_all(); add_hint(1, 150.0f, 62.5f); add_hint(2, 170.0f, 61.0f);
    aw_script[0] = 1;
    {
        getring_request_t req = {};
        req.scan.rotate_start_deg = 145.0f; req.scan.rotate_end_deg = 220.0f; req.scan.step_deg = 10.0f;
        req.expected_count = 3; req.max_align = 1;
        assert(getring_start(&req)); sw_busy = false;
    }
    tick(); aw_fail_now(); tick(); tick(); assert(aw_start == 2);
    aw_ok_now(); tick(); assert(getring_take_result(&res)); tick();
    assert(!getring_busy() && sw_start == 1); // 不重新扫描；第二个成功即达到配额

    puts("PASS: getring scan-once/align-per-hint/deliver-one-by-one/align-failure-recovers/abort/max_align");
    return 0;
}
