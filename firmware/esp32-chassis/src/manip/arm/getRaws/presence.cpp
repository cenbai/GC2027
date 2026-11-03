#include "manip/arm/getRaws/presence.h"

#include <math.h>

#include <Arduino.h>       // usb_tx.h 依赖 Arduino 的 Serial
#include "config/manip.h"
#include "link/arm_cam.h"
#include "link/usb_tx.h"    // LOG（诊断行与全局日志同一条通路）

// 窗口与稳定性口径（与 getRaws 停稳判据同源：样本数 + 离散度）
#define ARM_PRESENCE_MIN_FRAMES 4     // 至少这么多帧稳定框才算"稳定检出"
#define ARM_PRESENCE_MAX_FRAMES 12    // 窗口容量（再多也不影响判定）
// 离散上限与框尺寸成比例：黑色等低对比料边缘抖，绝对像素门会把"稳定但略抖"的框判死。
// 取 max(绝对值, 比例·框宽)：小框仍严，大框（w≈120）放宽到 ~10px/~12px。
#define ARM_PRESENCE_MAX_DPX    6.0f  // 框中心离散下限（px）
#define ARM_PRESENCE_MAX_DW     8.0f  // 框宽离散下限（px）
#define ARM_PRESENCE_DPX_FRAC   0.08f // 中心离散上限 = max(下限, 8% 框宽)
#define ARM_PRESENCE_DW_FRAC    0.10f // 框宽离散上限 = max(下限, 10% 框宽)
#define ARM_PRESENCE_HOLD_DPX   30.0f // "手里有料"：框中心距工具轴的上限（px）
                                      // 放置后件留在环里会偏离工具轴/离开视野 ⇒ 不算"手里有料"

typedef struct {
    float cu, cv, w, h;
    uint8_t color;    // YOLO 框的物料颜色 ID（LAB 配对结果）；0 = 未知，**不参与"有没有料"**
} presence_sample_t;

static presence_sample_t s_smp[ARM_PRESENCE_MAX_FRAMES];
static uint8_t  s_n;
static uint8_t  s_expect;
static uint32_t s_seen_vision;
static bool     s_active;
static bool     s_holding;
static uint16_t s_grasp_ok, s_grasp_all, s_place_ok, s_place_all;
static uint16_t s_gen;

// 物料项 = YOLO 检出为物料球（IS_BALL）且本帧有效。**颜色 ID 允许 0**：
// "有没有料"只看框，不看颜色；颜色只用来核对"这颗是不是我要的那颗"。
static bool presence_is_material(const arm_cam_item_t &it) {
    return (it.flags & ARM_CAM_IF_VALID) != 0 && (it.flags & ARM_CAM_IF_IS_BALL) != 0;
}

// 判据：窗口内的物料框是否**稳定存在**（不突变）且靠近工具轴。
// 颜色不参与这个判定——黑色等低色度料的 LAB 配对可能失败（target_slot=0），但框照样稳定。
static void presence_eval(void) {
    s_holding = false;
    if (s_n < ARM_PRESENCE_MIN_FRAMES) return;
    float mu = 0.0f, mv = 0.0f, mw = 0.0f;
    for (uint8_t i = 0; i < s_n; ++i) {
        mu += s_smp[i].cu; mv += s_smp[i].cv; mw += s_smp[i].w;
    }
    mu /= (float)s_n; mv /= (float)s_n; mw /= (float)s_n;
    // 必须靠近工具轴：手里握着时物料就在视野中央；放到环里/盘里之后会偏离或出画。
    if (fabsf(mu - ARM_VIS_CX_PX) > ARM_PRESENCE_HOLD_DPX) return;
    if (fabsf(mv - ARM_VIS_CY_PX) > ARM_PRESENCE_HOLD_DPX) return;
    // 判据只用**框中心**：尺寸抖动主要来自边缘（黑色低对比料尤甚），中心点对
    // 对称抖动不敏感，是更稳健的"框稳定"口径。尺寸只进日志、不作判据。
    const float tol_px = fmaxf(ARM_PRESENCE_MAX_DPX, ARM_PRESENCE_DPX_FRAC * mw);
    float dmax = 0.0f, wmax = 0.0f;
    for (uint8_t i = 0; i < s_n; ++i) {
        const float du = fabsf(s_smp[i].cu - mu), dv = fabsf(s_smp[i].cv - mv);
        const float dw = fabsf(s_smp[i].w - mw);
        if (du > dmax) dmax = du;
        if (dv > dmax) dmax = dv;
        if (dw > wmax) wmax = dw;
    }
    LOG.printf("[P] 稳定性：n=%u dmax=%.1f wmax=%.1f tol=%.1f\n",
               (unsigned)s_n, (double)dmax, (double)wmax, (double)tol_px);
    if (dmax > tol_px) return;
    s_holding = true;
}

// 窗口里出现最多的颜色 ID（0 也算一类，用于报告"颜色未知"）。
static uint8_t presence_dominant_color(void) {
    uint8_t cnt[7] = {0};
    for (uint8_t i = 0; i < s_n; ++i) {
        if (s_smp[i].color <= 6u) ++cnt[s_smp[i].color];
    }
    uint8_t dom = 0;
    for (uint8_t c = 1; c <= 6u; ++c) {
        if (cnt[c] > cnt[dom]) dom = c;
    }
    return dom;
}

void arm_presence_grasp_begin(uint8_t expect_color) {
    s_n = 0;
    s_expect = expect_color;
    s_active = true;
    s_holding = false;
    // 判据窗口必须自己把相机拉成周期流：动作间隙相机在 STANDBY，UART 不送帧，
    // 窗口里一帧都收不到就会被判成"抓空"（2026-11-04 台架首测实测）。
    arm_cam_set_capture_mode(ARM_CAP_PERIODIC);
    arm_cam_clear_queue();
    s_seen_vision = arm_cam_stats()->vision;
}

void arm_presence_place_begin(void) { arm_presence_grasp_begin(0u); }

arm_presence_t arm_presence_tick(void) {
    if (!s_active) return ARM_PRESENCE_PENDING;
    const uint32_t v = arm_cam_stats()->vision;
    if (v == s_seen_vision) return s_holding ? ARM_PRESENCE_HOLDING : ARM_PRESENCE_PENDING;
    s_seen_vision = v;
    arm_cam_item_t items[ARM_CAM_MAX_ITEMS];
    uint8_t n_items = 0;
    uint32_t age_ms = 0;
    if (arm_cam_latest(items, &n_items, &age_ms)) {
        int best = -1;
        uint32_t best_area = 0;
        for (uint8_t i = 0; i < n_items; ++i) {
            if (!presence_is_material(items[i])) continue;
            const uint32_t area = (uint32_t)items[i].w_px * (uint32_t)items[i].h_px;
            if (area >= best_area) { best_area = area; best = (int)i; }
        }
        if (best >= 0 && s_n < ARM_PRESENCE_MAX_FRAMES) {
            s_smp[s_n].cu = (float)items[best].cu_px;
            s_smp[s_n].cv = (float)items[best].cv_px;
            s_smp[s_n].w  = (float)items[best].w_px;
            s_smp[s_n].h  = (float)items[best].h_px;
            s_smp[s_n].color = items[best].target_slot;
            ++s_n;
            presence_eval();
        }
    }
    return s_holding ? ARM_PRESENCE_HOLDING : ARM_PRESENCE_PENDING;
}

arm_grasp_result_t arm_presence_grasp_end(uint8_t *color_out) {
    presence_eval();
    const uint8_t dom = s_holding ? presence_dominant_color() : 0u;
    if (color_out) *color_out = dom;
    arm_grasp_result_t res;
    if (!s_holding) {
        res = ARM_GRASP_RESULT_EMPTY;
    } else if (s_expect != 0u && dom != 0u && dom != s_expect) {
        res = ARM_GRASP_RESULT_WRONG;
    } else {
        // 框稳定 = 抓到了。颜色未知（dom=0，LAB 未配上）时按"抓到"计正确：
        // 抓取正确性的主判据是"有没有料"，颜色核对只在配对成功时生效。
        res = ARM_GRASP_RESULT_OK;
    }
    LOG.printf("[P] 判据窗口：n=%u hold=%d exp=%u seen=%u\n",
               (unsigned)s_n, (int)s_holding, (unsigned)s_expect, (unsigned)dom);
    ++s_grasp_all;
    if (res == ARM_GRASP_RESULT_OK) ++s_grasp_ok;
    ++s_gen;
    s_active = false;
    arm_cam_set_capture_mode(ARM_CAP_STANDBY);   // A5：判定窗口结束即回 STANDBY
    return res;
}

bool arm_presence_place_end(void) {
    presence_eval();
    const bool placed = !s_holding;
    ++s_place_all;
    if (placed) ++s_place_ok;
    ++s_gen;
    s_active = false;
    arm_cam_set_capture_mode(ARM_CAP_STANDBY);
    return placed;
}

uint16_t arm_presence_grasp_ok(void)    { return s_grasp_ok; }
uint16_t arm_presence_grasp_all(void)   { return s_grasp_all; }
uint16_t arm_presence_place_ok(void)    { return s_place_ok; }
uint16_t arm_presence_place_all(void)   { return s_place_all; }

bool arm_presence_counts_changed(uint16_t *gen) {
    if (!gen) return false;
    if (*gen == s_gen) return false;
    *gen = s_gen;
    return true;
}
