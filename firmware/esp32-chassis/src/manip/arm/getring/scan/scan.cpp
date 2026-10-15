// ── scan：单向步进转臂 + 逐帧跟踪记录 + 三环几何判据，输出粗略方位 ────────
// 从旧 arm_scan.cpp 迁入。**去掉**的就一件事：旧版"一趟走完"（ARM_SCAN_CENTER）
// 会在扫描过程中就地启动完整对中、对完再回扫描半径续扫 —— 新设计里那是 align 的
// 职责，scan 只管发现。其余判据（跟踪去重、跨姿态方位角一致、三环共线等间距、
// 帧驱动的停稳/取帧窗）一律保留。

#include "manip/arm/getring/scan/scan.h"

#include <Arduino.h>
#include <math.h>
#include <string.h>

#include "chassis_config.h"
#include "link/arm_cam.h"
#include "manip/arm/ctrl/ctrl.h"   // 唯一允许的外部依赖面（几何查询也经它）
#include "manip/arm/getring/scan/scan_observe.h"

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

#define SCAN_HINT_CAP 8                // 提示队列容量（不覆盖：满了不再记录新提示）

typedef struct {
    uint8_t  state;
    uint8_t  reason;
    float    psi_lo, psi_hi, step, psi;
    float    lower_mm, retract_mm;
    int8_t   dir;
    uint32_t t0, t_state, last_tick;
    uint8_t  steps;
    bool     settled;      // 当前 ψ 已真正停稳，此后的帧才归属本 ψ
    uint8_t  obs_frames;   // 本姿态已在取帧窗内消费的帧数
} ScanCtx;

static ScanCtx sc;
static arm_scan_status_t sc_pub;
static arm_scan_multi_t s_multi;
static arm_cam_item_t s_items[ARM_CAM_MAX_ITEMS];
static uint8_t s_n;
static uint32_t s_age, s_fid;

// 提示队列：每个已确认环一条（用它的"最清晰观测"），FIFO 交给 getring。
static arm_ring_hint_t s_hints[SCAN_HINT_CAP];
static uint8_t s_hint_n = 0;
static bool    s_hint_sent[ARM_SCAN_MAX_TRACKS + ARM_SCAN_MAX_RETIRED] = {false};

bool arm_scan_init(void) {
    memset(&sc, 0, sizeof(sc));
    memset(&sc_pub, 0, sizeof(sc_pub));
    sc.state = SCAN_IDLE;
    s_hint_n = 0;
    return true;
}

static void publish(uint32_t now) {
    sc_pub.state = sc.state;
    sc_pub.reason = sc.reason;
    sc_pub.psi_cmd = sc.psi;
    sc_pub.psi_lo = sc.psi_lo;
    sc_pub.psi_hi = sc.psi_hi;
    sc_pub.step_deg = sc.step;
    sc_pub.steps = sc.steps;
    sc_pub.rings_seen = arm_scan_confirmed_count(&s_multi);
    sc_pub.z_counts = ctrl_axis_counts(ARM_AXIS_LIFT);
    sc_pub.d_counts = ctrl_axis_counts(ARM_AXIS_EXTEND);
    sc_pub.elapsed_ms = now - sc.t0;
}

// 把每个已确认环（含退役）的最清晰观测转成一条提示。**同一个环只发一条**：
// 用记录槽号去重，来回扫过同一环不会重复交付。
static void collect_hints(void) {
    for (uint8_t i = 0; i < s_multi.n_best; ++i) {
        if (s_hint_sent[i]) continue;
        arm_scan_candidate_t c;
        if (!arm_scan_best(&s_multi, i, &c)) continue;
        if (s_hint_n >= SCAN_HINT_CAP) break;
        arm_ring_hint_t &h = s_hints[s_hint_n];
        memset(&h, 0, sizeof(h));
        h.track_id  = (uint16_t)(i + 1);
        h.ring_no   = c.box.ring_no;
        h.bearing_deg = arm_scan_bearing_deg(c);
        h.observe_rotate_cmd_deg = c.psi_deg;
        h.observe_lower_mm   = (float)sc_pub.z_counts / ARM_LIFT_COUNTS_PER_MM;
        h.observe_retract_mm = (float)sc_pub.d_counts / ARM_EXTEND_COUNTS_PER_MM;
        h.center_u_px = c.box.cu_px;
        h.center_v_px = c.box.cv_px;
        h.width_px  = c.box.w_px;
        h.height_px = c.box.h_px;
        h.score_pct = c.box.score_pct;
        h.edge_flags = c.box.flags & ARM_CAM_IF_EDGE_MASK;
        h.frame_id  = s_fid;
        ++s_hint_n;
        s_hint_sent[i] = true;
    }
}

static void finish(arm_scan_reason_t reason, uint32_t now) {
    sc.reason = reason;
    // 到边界只表示本轮视野采完，不是器件或任务故障。
    sc.state = (reason == ARM_SCAN_R_OK || reason == ARM_SCAN_R_BOUNDARY) ? SCAN_DONE : SCAN_FAIL;
    collect_hints();      // 无论成功/边界/中止，已记录的观测都不丢
    arm_cam_set_capture_mode(ARM_CAP_STANDBY);
    publish(now);
    Serial.printf("[AS] %s reason=%u psi=%.1f steps=%u seen=%u ok=%u rel=%.3f hints=%u\n",
                  reason == ARM_SCAN_R_OK ? "DONE" : "STOP", reason,
                  (double)sc.psi, (unsigned)sc.steps,
                  (unsigned)sc_pub.rings_seen, (unsigned)sc_pub.rings_ok,
                  (double)sc_pub.rel_dev, (unsigned)s_hint_n);
    // 记录可见化 + 每条提示为什么发/不发：判据没过时必须能看见"记录了什么"。
    for (uint8_t i = 0; i < s_multi.n_best; ++i) {
        arm_scan_candidate_t c;
        if (!arm_scan_best(&s_multi, i, &c)) { Serial.printf("[AS] 槽%u 无记录\n", (unsigned)i); continue; }
        Serial.printf("[AS] 槽%u B=%.1f %ux%u 一致=%u 强=%u ψrec=%.0f\n",
                      (unsigned)i, (double)arm_scan_bearing_deg(c),
                      (unsigned)c.box.w_px, (unsigned)c.box.h_px,
                      arm_scan_bearing_ok(&s_multi, i) ? 1u : 0u,
                      arm_scan_strong_record(&s_multi, i) ? 1u : 0u,
                      (double)c.psi_deg);
    }
}

// 记录剔除结果 → 近似共线等间距判据。返回通过判据的环数（0 或 3）。
static uint8_t evaluate(void) {
    arm_scan_candidate_t cand[ARM_SCAN_MAX_TRACKS + ARM_SCAN_MAX_RETIRED];
    uint8_t nc = 0;
    for (uint8_t i = 0; i < s_multi.n_best && nc < (uint8_t)(sizeof(cand) / sizeof(cand[0])); ++i) {
        arm_scan_candidate_t c;
        if (arm_scan_best(&s_multi, i, &c)) cand[nc++] = c;
    }
    uint8_t idx[3];
    float rel = 0.0f;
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

bool arm_scan_start(const scan_config_t *cfg) {
    if (arm_scan_busy()) return false;
    if (!cfg || ctrl_is_busy() || ctrl_rotate_busy()) return false;
    if (!ctrl_is_calibrated()) return false;

    // 区间必须显式给成"起点 < 终点"：本设计是**单向递增**扫描（实测去重前提），
    // 不替调用方猜测方向。反序/相等一律拒绝，避免"以为从 220 扫到 145"而实际反向。
    const float psi_lo = cfg->rotate_start_deg;
    const float psi_hi = cfg->rotate_end_deg;
    // 上端用软件上限（不是映射量程 ARM_ROT_MAX_DEG）：扫描区间同样不得越过它。
    if (!(psi_lo >= ARM_ROT_MIN_DEG && psi_hi <= ARM_ROT_SOFT_MAX_DEG)) return false;
    if (!(psi_hi > psi_lo)) return false;
    if (!(cfg->step_deg > 0.0f) || cfg->step_deg > (psi_hi - psi_lo)) return false;
    if (!isfinite(cfg->lower_mm) || !isfinite(cfg->retract_mm) ||
        cfg->lower_mm < 0.0f || cfg->retract_mm < 0.0f ||
        cfg->lower_mm > ARM_LIFT_MAX_PULSES / ARM_LIFT_COUNTS_PER_MM ||
        cfg->retract_mm > ARM_EXTEND_MAX_PULSES / ARM_EXTEND_COUNTS_PER_MM ||
        (cfg->lower_mm > ARM_LIFT_PSI_GUARD_COUNTS / ARM_LIFT_COUNTS_PER_MM &&
         psi_lo < ARM_LIFT_PSI_GUARD_DEG)) return false;

    // 安全地图（实测底盘包络）：扫描以固定半径扫过 [psi_lo, psi_hi]。
    // ⚠ 依赖边界：几何地图是 ctrl 私有的实现细节，本模块**只能经 ctrl 的对外入口**
    //   询问（ctrl_sweep_geometry_ok），不得直接 include safe_geometry.h，
    //   否则依赖图会从树变成网（历史问题）。
    {
        const char *why_text = NULL;
        if (!ctrl_sweep_geometry_ok(cfg->lower_mm, cfg->retract_mm, psi_lo, psi_hi,
                                    &why_text)) {
            Serial.printf("[AS!] 扫描构型未过安全地图（z=%.1f d=%.1f ψ=%.1f/%.1f）：%s\n",
                          (double)cfg->lower_mm, (double)cfg->retract_mm,
                          (double)psi_lo, (double)psi_hi,
                          why_text ? why_text : "未过");
            return false;
        }
    }

    // 起扫前依次建立横移高度、半径、入口角和工作高度；拒绝即停车。
    // 起点取行进方向的反侧端点：**先把臂真正转过去**再起扫，否则起点只是账面值
    // （臂还在别处），实扫区间与命令区间不一致（实测：臂停 210° 起 [140,220] 递增
    // 只会扫到 210→220）。本设计是单向递增扫描（dir=+1，与实测去重口径一致）。
    memset(&sc, 0, sizeof(sc));
    arm_scan_multi_reset(&s_multi);
    memset(s_hint_sent, 0, sizeof(s_hint_sent));
    s_hint_n = 0;

    // 先升至横移护栏高度。不能直接让当前深位臂横摆至扫描起点，
    // 也不能在低角先降至工作高度；每段动作必须等待轴停止再推进。
    const float clearance_mm = ARM_LIFT_PSI_GUARD_COUNTS / ARM_LIFT_COUNTS_PER_MM;
    arm_state_t current = {};
    if (!ctrl_get_arm_state(&current)) return false;
    float clearance = cfg->lower_mm < clearance_mm ? cfg->lower_mm : clearance_mm;
    // 已在更高位时先保持当前高度：不为“横移”反而先降到护栏线。
    // 例外：零点就压在上端定位块上（实测顶住持续堵转 1692~1860mA，见设计 §9.5），
    // 必须先退到收拢余量位卸载，否则会带着载荷在定位块上伸缩/转臂。
    if (current.measured_pose.lower_mm < clearance) {
        clearance = current.measured_pose.lower_mm;
        const float unload_mm = ARM_LIFT_STOW_PULSES / ARM_LIFT_COUNTS_PER_MM;
        if (clearance < unload_mm) clearance = unload_mm;
    }
    if (!ctrl_lower_to_mm(clearance)) {
        ctrl_stop();
        return false;
    }

    sc.state = SCAN_PREPARE;
    sc.lower_mm = cfg->lower_mm;
    sc.retract_mm = cfg->retract_mm;
    sc.psi_lo = psi_lo;
    sc.psi_hi = psi_hi;
    sc.step = cfg->step_deg;
    sc.dir = 1;                     // 单向递增：实测去重前提
    sc.psi = psi_lo;
    sc.t0 = sc.t_state = millis();
    sc.settled = false;
    sc.obs_frames = 0;
    publish(sc.t0);
    Serial.printf("[AS] 启动 区间[%.1f,%.1f] 步%.1f° 起点ψ=%.1f z=%.1f d=%.1f\n",
                  (double)psi_lo, (double)psi_hi, (double)cfg->step_deg,
                  (double)sc.psi, (double)cfg->lower_mm, (double)cfg->retract_mm);
    return true;
}

void arm_scan_abort(void) {
    if (!arm_scan_busy()) return;
    ctrl_stop();
    finish(ARM_SCAN_R_ABORTED, millis());
}

bool arm_scan_busy(void) {
    return sc.state == SCAN_STEP || sc.state == SCAN_SETTLE ||
           (sc.state >= SCAN_PREPARE && sc.state <= SCAN_LOWER_LAST);
}

bool arm_scan_get_status(arm_scan_status_t *out) {
    if (out) *out = sc_pub;
    return true;
}

bool arm_scan_hint_available(void) { return s_hint_n > 0; }

bool arm_scan_pop_hint(arm_ring_hint_t *out) {
    if (!s_hint_n) return false;
    if (out) *out = s_hints[0];
    memmove(s_hints, s_hints + 1, (s_hint_n - 1) * sizeof(s_hints[0]));
    --s_hint_n;
    return true;
}

void arm_scan_tick(void) {
    if (!arm_scan_busy()) return;
    const uint32_t now = millis();
    if (now - sc.last_tick < ARM_SCAN_TICK_MS) return;
    sc.last_tick = now;

    // 安全：任一步轴故障/离线即保护性停车（保留已记录结果，不假装成功）。
    // 这是真实故障，不是"等了太久"。
    if (!ctrl_axis_present(ARM_AXIS_LIFT) || !ctrl_axis_present(ARM_AXIS_EXTEND)) {
        ctrl_stop(); finish(ARM_SCAN_R_OFFLINE, now); return;
    }
    if (ctrl_axis_failed(ARM_AXIS_LIFT) || ctrl_axis_failed(ARM_AXIS_EXTEND)) {
        ctrl_stop(); finish(ARM_SCAN_R_MOVE_FAIL, now); return;
    }

    // 每拍取最新帧喂给跟踪器（ESP32 侧只取最新帧，帧号会跳，跟踪器已容忍）。
    if (arm_cam_pop(s_items, &s_n, &s_age, &s_fid)) {
        arm_scan_multi_update(&s_multi, s_items, s_n, s_fid);
        // 只在**停稳窗口内**记录：转臂还在走时帧还对应上一个姿态，把它贴上当前
        // （新命令）ψ 会让同一环算出两个方位角。跟踪照喂（像素域连续），
        // 只是不给它标错角度。
        if (sc.state == SCAN_SETTLE && sc.settled) {
            arm_scan_record_sightings(&s_multi, sc.psi);
            if (sc.obs_frames < 255) ++sc.obs_frames;
        }
    }

    switch (sc.state) {
    case SCAN_PREPARE:
        if (ctrl_axis_busy(ARM_AXIS_LIFT)) break;
        if (!ctrl_retract_to_mm(sc.retract_mm)) {
            ctrl_stop(); finish(ARM_SCAN_R_MOVE_FAIL, now); return;
        }
        sc.state = SCAN_RADIUS;
        break;
    case SCAN_RADIUS:
        if (ctrl_axis_busy(ARM_AXIS_EXTEND)) break;
        if (!ctrl_rotate_to_deg(sc.psi_lo)) {
            ctrl_stop(); finish(ARM_SCAN_R_MOVE_FAIL, now); return;
        }
        sc.state = SCAN_ROTATE_START;
        break;
    case SCAN_ROTATE_START:
        if (ctrl_rotate_busy()) break;
        if (!ctrl_lower_to_mm(sc.lower_mm)) {
            ctrl_stop(); finish(ARM_SCAN_R_MOVE_FAIL, now); return;
        }
        sc.state = SCAN_LOWER_LAST;
        break;
    case SCAN_LOWER_LAST:
        if (ctrl_axis_busy(ARM_AXIS_LIFT)) break;
        sc.state = SCAN_SETTLE;
        sc.t_state = now;
        arm_cam_set_capture_mode(ARM_CAP_PERIODIC);
        arm_cam_clear_queue();
        break;
    case SCAN_SETTLE: {
        // 两段式：第一段等"转臂停 + 稳定窗"（帧丢弃，不记录），第二段才是**取帧窗**
        // （记满 ARM_SCAN_TRACK_CONFIRM 个新帧才确认一条跟踪）。两段都是采样参数，
        // 不是失败门 —— 取帧窗走满照样往下走，只有真实故障才终止。
        if (!sc.settled) {
            if (ctrl_rotate_busy() || ctrl_axis_busy(ARM_AXIS_LIFT) ||
                ctrl_axis_busy(ARM_AXIS_EXTEND) || now - sc.t_state < ARM_SCAN_MOTION_GUARD_MS) break;
            sc.settled = true; sc.t_state = now; sc.obs_frames = 0;
            break;
        }
        if (sc.obs_frames < ARM_SCAN_OBSERVE_FRAMES &&
            now - sc.t_state < ARM_SCAN_SETTLE_MS) break;
        sc.state = SCAN_STEP;
        publish(now);
        break;
    }
    case SCAN_STEP: {
        // 判据成立即成功：三环共线等间距。
        if (evaluate() == 3) { publish(now); finish(ARM_SCAN_R_OK, now); return; }
        // 走到区间终点就结束。
        const float next = sc.psi + sc.step;
        if (at_end() || next > sc.psi_hi + 0.05f) {
            // 边界处若判据其实已经成立（记录里就是三个环），如实报成功。
            finish(evaluate() == 3 ? ARM_SCAN_R_OK : ARM_SCAN_R_BOUNDARY, now);
            return;
        }
        // 扫描期间只动转臂：单轴提交，升降/伸缩保持不动。
        if (!ctrl_rotate_to_deg(next)) { ctrl_stop(); finish(ARM_SCAN_R_MOVE_FAIL, now); return; }
        sc.psi = next;
        ++sc.steps;
        sc.state = SCAN_SETTLE;
        sc.t_state = now;
        sc.settled = false;
        sc.obs_frames = 0;
        publish(now);
        break;
    }
    default:
        break;
    }
}
