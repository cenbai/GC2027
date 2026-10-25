// ── raw_turn_wait：原料区转盘停窗判定（纯逻辑，无硬件依赖）──────────────
// 职责：把臂端相机的连续观测序列判成"在转 / 停稳 / 未知"；不做运动、不发命令、不判失败。
// 单位：角度 deg，时间 ms（由调用方给时刻，本文件不取时钟）。
// 依赖：仅本模块头（含 config/manip.h 的编译期兜底宏）。
// 禁止：状态机式流程控制、运行时安全网、失败配额、按时间判失败。

#include "manip/arm/getring/raw_turn_wait.h"

#include <math.h>

#include "chassis_config.h"

// ── 角度差取最短弧（±180 归一）────────────────────────────────────────
// 物料绕盘心连续转，跨 ±180 时必须走最短弧，否则 179°→-179° 会被算成 358° 的跳变，
// 一次正常转动被误判成"剧烈运动"，静止判据永远不成立。
static float raw_wrap180_deg(float d) {
    while (d > 180.0f)  d -= 360.0f;
    while (d < -180.0f) d += 360.0f;
    return d;
}

void arm_raw_turn_wait_init(arm_raw_turn_wait_t *w) {
    if (!w) return;
    w->sample_min_ms  = (uint32_t)ARM_RAW_TURN_SAMPLE_MIN_MS;
    w->moving_deg     = (float)ARM_RAW_TURN_MOVING_DEG;
    w->still_deg      = (float)ARM_RAW_TURN_STILL_DEG;
    w->still_samples  = (uint32_t)ARM_RAW_TURN_STILL_SAMPLES;
    w->moving_samples = (uint32_t)ARM_RAW_TURN_MOVING_SAMPLES;
    w->miss_max       = (uint32_t)ARM_RAW_TURN_MISS_MAX;
    w->still_px       = (float)ARM_RAW_TURN_STILL_PX;
    arm_raw_turn_wait_reset(w);
}

void arm_raw_turn_wait_reset(arm_raw_turn_wait_t *w) {
    if (!w) return;
    w->started        = false;
    w->last_ms        = 0;
    w->last_by_angle  = false;
    w->last_angle_deg = 0.0f;
    w->last_cu_px     = 0.0f;
    w->last_cv_px     = 0.0f;
    w->still_run      = 0;
    w->moving_run     = 0;
    w->miss_run       = 0;
    w->still_since_ms = 0;
    w->state          = ARM_RAW_TURN_UNKNOWN;
}

arm_raw_turn_state_t arm_raw_turn_wait_feed(arm_raw_turn_wait_t *w,
                                            const arm_raw_turn_obs_t *obs) {
    if (!w || !obs) return ARM_RAW_TURN_UNKNOWN;

    // ── 无有效观测：只记账，不推翻已有判定 ──────────────────────────
    // 断帧不等于"转盘动了"；此时保持上一次判定，由调用方决定要不要继续等。
    if (!obs->has_angle && !obs->has_px) {
        if (w->miss_run < 0xFFFFFFFFu) w->miss_run++;
        return w->state;
    }
    w->miss_run = 0;

    // ── 首个有效样本：只建立基准 ──────────────────────────────────
    if (!w->started) {
        w->started       = true;
        w->last_ms       = obs->now_ms;
        w->last_by_angle = obs->has_angle;
        w->last_angle_deg = obs->has_angle ? obs->angle_deg : 0.0f;
        w->last_cu_px    = obs->cu_px;
        w->last_cv_px    = obs->cv_px;
        w->still_run = 0;
        w->moving_run = 0;
        w->state = ARM_RAW_TURN_UNKNOWN;
        return w->state;
    }

    // ── 采样间隔不足：不参与判据（避免高频噪声当运动）─────────────
    // 注意这里只"跳过判据"，不更新末样本：否则高频帧会把真实位移稀释掉。
    const uint32_t dt = (obs->now_ms >= w->last_ms) ? (obs->now_ms - w->last_ms) : 0u;
    if (dt < w->sample_min_ms) return w->state;

    // ── 本样本位移（两条通道各用自己的物理量，不互相换算）─────────
    // 通道必须一致：上一帧是角度、这一帧只有像素（或反之）无法比较 ⇒ 重新建立基准。
    bool comparable = false;
    bool is_moving  = false;
    bool is_still   = false;

    if (obs->has_angle && w->last_by_angle) {
        // 主通道：物料相对盘心的极角差（对车体微动免疫）
        const float moved_deg = fabsf(raw_wrap180_deg(obs->angle_deg - w->last_angle_deg));
        comparable = true;
        is_moving  = (moved_deg > w->moving_deg);
        is_still   = (moved_deg <= w->still_deg);
    } else if (obs->has_px && !w->last_by_angle) {
        // 退化通道：只有物料像素（盘心不可得）。用像素门判"动/不动"，
        // 只做二值，不换算成角度——没有外参就不该凭空造一个换算率。
        const float dpx = hypotf(obs->cu_px - w->last_cu_px, obs->cv_px - w->last_cv_px);
        comparable = true;
        is_moving  = (dpx > w->still_px);
        is_still   = (dpx <= w->still_px);
    }

    if (!comparable) {
        // 通道切换：重建基准，判定不变。
        w->last_ms       = obs->now_ms;
        w->last_by_angle = obs->has_angle;
        w->last_angle_deg = obs->has_angle ? obs->angle_deg : 0.0f;
        w->last_cu_px    = obs->cu_px;
        w->last_cv_px    = obs->cv_px;
        return w->state;
    }

    // ── 更新基准与连续计数 ────────────────────────────────────────
    w->last_ms        = obs->now_ms;
    w->last_by_angle  = obs->has_angle;
    w->last_angle_deg = obs->has_angle ? obs->angle_deg : w->last_angle_deg;
    w->last_cu_px     = obs->cu_px;
    w->last_cv_px     = obs->cv_px;

    if (is_moving) {
        if (w->moving_run < 0xFFFFFFFFu) w->moving_run++;
        w->still_run = 0;
    } else if (is_still) {
        if (w->still_run < 0xFFFFFFFFu) w->still_run++;
        w->moving_run = 0;
    } else {
        // 落在"既不算动也不算静"的中间带：说明在缓慢蠕动，两个计数都清零，
        // 既不宣布停稳、也不宣布已开始转（保持原判定）。
        w->moving_run = 0;
        w->still_run  = 0;
        return w->state;
    }

    // ── 状态迁移（只按"连续 N 个同类样本"确认，单样本不改判）─────────
    if (w->moving_run >= w->moving_samples) {
        // 一旦确认在转，本轮"停稳起点"作废：下次停稳要重新计时，
        // 不能把两次停窗的时间累加（那是两个不同的停位，料可能不一样）。
        w->still_since_ms = 0;
        w->state = ARM_RAW_TURN_MOVING;
    } else if (w->still_run >= w->still_samples) {
        if (w->state != ARM_RAW_TURN_STILL) {
            // 刚从"非停稳"进入停稳：用**判出停稳的那一拍的样本时刻**作为计时起点。
            // 用 last_ms 而不是 now_ms：本样本就是触发确认的样本，两者相同，
            // 但语义上"从这一刻起已稳"，后续按时间累加才不会把一个采样周期算漏。
            w->still_since_ms = w->last_ms;
        }
        w->state = ARM_RAW_TURN_STILL;
    }
    return w->state;
}

bool arm_raw_turn_wait_angle(const arm_raw_turn_wait_t *w, float *angle_deg_out) {
    if (!w || !angle_deg_out) return false;
    if (w->state != ARM_RAW_TURN_STILL) return false;
    if (!w->last_by_angle) return false;   // 像素通道给不出极角
    *angle_deg_out = w->last_angle_deg;
    return true;
}

uint32_t arm_raw_turn_wait_still_ms(const arm_raw_turn_wait_t *w, uint32_t now_ms) {
    if (!w) return 0;
    if (w->state != ARM_RAW_TURN_STILL) return 0;
    if (now_ms < w->still_since_ms) return 0;   // 时钟回绕/非法输入：不当成"稳了很久"
    return now_ms - w->still_since_ms;
}

arm_raw_grab_state_t arm_raw_turn_wait_grab_ready(const arm_raw_turn_wait_t *w,
                                                  uint32_t now_ms,
                                                  uint32_t grab_settle_ms,
                                                  float *angle_deg_out) {
    if (!w) return ARM_RAW_GRAB_NOT_STILL;
    if (w->state != ARM_RAW_TURN_STILL) return ARM_RAW_GRAB_NOT_STILL;

    // 时长门：把"停多久才算稳"交给调用方给的物理时长，不用样本数近似时间。
    if (arm_raw_turn_wait_still_ms(w, now_ms) < grab_settle_ms) return ARM_RAW_GRAB_TOO_SHORT;

    // 停稳但没有极角（只有像素通道）：不能说"可以抓"——抓哪个角度未知。
    if (!w->last_by_angle) return ARM_RAW_GRAB_NO_ANGLE;

    if (angle_deg_out) *angle_deg_out = w->last_angle_deg;
    return ARM_RAW_GRAB_OK;
}
