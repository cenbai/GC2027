// ── scan 实现：单向转臂步进 + 逐帧记录提示 ──────────────────────────
// 本文件是"新设计版"扫描：只发现、只记录、只输出提示。
// 旧版的跨姿态方位角一致性、三环几何判据、就地交接对中等都留在旧 arm_scan.cpp，
// 不搬进来——那些逻辑属于判据与对齐，不属于"发现"。
//
// 迁移状态：当前是可用但最简的一版——记录每个有效环类检出框，
// 未做轨迹跟踪与去重。升级跟踪/去重时只改本文件，不动接口。

#include "manip/arm/getring/scan/scan.h"

#include "manip/arm/ctrl/ctrl.h"     // 唯一运动入口
#include "link/arm_cam.h"            // VISION_RESULT 消费（臂端相机）
#include "chassis_config.h"          // ARM_VIS_* 中心与转臂增益模型
#include <Arduino.h>
#include <string.h>

// 提示队列容量：8 条足够覆盖三个环在多个姿态上的观测；满了就不再记录新提示
// （不覆盖旧提示、不丢已有观测）。升级跟踪/去重时再评估是否需要扩容。
static arm_next_scan_status_t s;
static arm_next_scan_config_t c;
static arm_ring_hint_t q[8];
static uint8_t  qn;        // 队列内提示数（也是 track_id 的发放序号）
static bool     moving;    // 本步命令是否已下发、正在等停
static uint32_t t0;        // 本轮起点（elapsed 统计用）

bool arm_next_scan_init(void) {
    memset(&s, 0, sizeof(s));
    s.state = SCAN_IDLE;
    return true;
}

void arm_next_scan_tick(void) {
    if (s.state != SCAN_MOVING && s.state != SCAN_OBSERVING) return;

    // ⚠ 这里显式推进 ctrl：scan 需要"轴是否停稳"的实时状态；
    //    ctrl_tick 是幂等的（只刷新器件状态 + 推进 MOVING→HOLDING），重复调用无害。
    arm_next_ctrl_tick();
    if (arm_next_ctrl_pose_busy()) return;   // 转臂还在走：不取帧、不下一步

    if (!moving) {
        s.state = SCAN_OBSERVING;
        moving = true;
    }

    // ── 消费最新一帧，记录提示 ──────────────────────────────────
    // 只取最新帧，且必须是新鲜的：过期帧对应的是旧位姿，拿它记录等于把
    // "当时在哪里看见的"这一前提弄错（align 会以此为起点）。
    arm_cam_item_t items[ARM_CAM_MAX_ITEMS];
    uint8_t  n = 0;
    uint32_t age = 0, id = 0;
    if (arm_cam_pop(items, &n, &age, &id) && age <= ARM_CAM_FRAME_TTL_MS) {
        for (uint8_t i = 0; i < n && qn < 8; i++) {
            const arm_cam_item_t &it = items[i];
            // 只收"有效且不是物料球"的项：球不是环；环号读不出也不影响发现。
            if (!(it.flags & ARM_CAM_IF_VALID) || (it.flags & ARM_CAM_IF_IS_BALL)) continue;

            arm_ring_hint_t &h = q[qn++];
            h.track_id  = qn;                 // 队列序号即本轮内的临时 id
            h.ring_no   = it.ring_no;
            h.center_u_px = it.cu_px;
            h.center_v_px = it.cv_px;
            h.width_px  = it.w_px;
            h.height_px = it.h_px;
            h.score_pct = it.score_pct;
            h.edge_flags = it.flags & ARM_CAM_IF_EDGE_MASK;
            h.frame_id  = id;
            h.observe_lower_mm       = c.lower_mm;
            h.observe_retract_mm     = c.retract_mm;
            h.observe_rotate_cmd_deg = s.current_rotate_cmd_deg;

            // 臂系粗略方位角：B = ψ − (cu − 画面中心) / k_ψ(w)
            // k_ψ 随框尺度变化，取 max(w,h)：环是圆的，被贴边裁掉的那一维
            // 不是真实直径，用小宽度会低估直径、放大 k、把方位角拉偏。
            // ⚠ 符号是"减"：对中粗修对 u>0 是减 ψ（实机实测方向）；加号会把
            //    方位角反向，历史上让方向敏感的判据系统性失效。
            // 框尺度为 0 时 k=0（除零）⇒ 此时不修方位角，直接用当前命令角。
            const float side = (float)(it.w_px > it.h_px ? it.w_px : it.h_px);
            const float k = ARM_VIS_K_PSI * side / ARM_VIS_CAL_W_PX;
            h.bearing_deg = (k > 1.0f)
                          ? s.current_rotate_cmd_deg - (it.cu_px - ARM_VIS_CX_PX) / k
                          : s.current_rotate_cmd_deg;
        }
    }

    // ── 走到区间终点就结束（没有"凑够三环"之类的提前成功判据）──
    if (s.current_rotate_cmd_deg >= c.rotate_end_deg - 0.01f) {
        s.state = SCAN_DONE;
        return;
    }

    // ── 下一步：单向步进，不越过区间上端 ────────────────────────
    s.current_rotate_cmd_deg += c.step_deg;
    if (s.current_rotate_cmd_deg > c.rotate_end_deg) s.current_rotate_cmd_deg = c.rotate_end_deg;
    if (!arm_next_ctrl_rotate_to_deg(s.current_rotate_cmd_deg)) {
        // 转臂被拒（越界/未校准/离线/轴忙）：如实置失败，不假装扫描完成。
        s.state = SCAN_FAILED;
        return;
    }
    moving = false;
    ++s.steps;
    s.state = SCAN_MOVING;
}

bool arm_next_scan_start(const arm_next_scan_config_t *cfg) {
    if (!cfg || cfg->step_deg <= 0.0f || cfg->rotate_end_deg < cfg->rotate_start_deg) {
        return false;
    }

    // 先把构型摆到"扫描位姿"（固定 lower/retract + 起始角）：这一步过安全校验，
    // 被拒就直接不启动，避免扫描状态机带着非法构型空转。
    const arm_pose_t p = { cfg->lower_mm, cfg->retract_mm, cfg->rotate_start_deg };
    if (!arm_next_ctrl_pose_start(&p)) return false;

    c = *cfg;
    memset(&s, 0, sizeof(s));
    s.state = SCAN_MOVING;
    s.current_rotate_cmd_deg = c.rotate_start_deg;
    s.elapsed_ms = 0;
    t0 = millis();
    qn = 0;
    moving = false;
    return true;
}

void arm_next_scan_abort(void) {
    arm_next_ctrl_stop();
    s.state = SCAN_FAILED;
}

bool arm_next_scan_busy(void) {
    return s.state == SCAN_MOVING || s.state == SCAN_OBSERVING;
}

bool arm_next_scan_get_status(arm_next_scan_status_t *out) {
    if (out) {
        *out = s;
        out->elapsed_ms = millis() - t0;   // 真实耗时：只作统计，不作失败判据
    }
    return true;
}

bool arm_next_scan_hint_available(void) {
    return qn > 0;
}

bool arm_next_scan_pop_hint(arm_ring_hint_t *out) {
    if (!qn) return false;
    if (out) *out = q[0];
    memmove(q, q + 1, (qn - 1) * sizeof(q[0]));
    --qn;
    return true;
}
