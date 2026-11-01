#ifndef MANIP_ARM_GETRAWS_H
#define MANIP_ARM_GETRAWS_H

#include <stdbool.h>
#include <stdint.h>
#include "manip/arm/arm_types.h"
#include "manip/arm/vision_servo/vision_servo_session.h"

#ifdef __cplusplus
extern "C" {
#endif

// 停稳窗：ref_* 是本窗锚点，win_samples 是窗内独立样本数（丢帧不算）。
typedef struct {
    bool active;
    float u_px, v_px;
    float ref_u_px, ref_v_px;
    uint32_t stable_since_ms;
    uint16_t win_samples;
} arm_raw_track_t;

void arm_raws_track_reset(arm_raw_track_t *track);
// 推进停稳窗。true = 这一帧可以用来测量（窗口时间够 + 独立样本够）。
bool arm_raws_track_update(arm_raw_track_t *track, float u_px, float v_px, uint32_t now_ms);
void arm_raws_track_miss(arm_raw_track_t *track);

// 在示教位上等目标色停稳：只看不动，不下发任何运动命令。
// POSE_READY = *color 可采信；STOPPED = 0x02；其它 = 本拍没有观测，调用方继续。
vision_servo_result_t arm_raws_peek_stable(uint8_t *color);

// 一次轻量定位：按 color_id（1..6；0=不限色）选料，交付"当前命令位姿 + 残余"反算的目标位姿。
// 阻塞到交付或 STOP。UNREACHABLE = 需求量在可达带外（可达性事实，不是故障）。
vision_servo_result_t arm_raws_locate_target(arm_pose_t *out, uint8_t color_id);
// 最近一次观测到的那颗料的颜色 ID（0=未知）。
uint8_t arm_raws_last_observed_color(void);

// 本批 palette（0x3F）：条数 = 批次件数（action=12 规格）。按相机回执校验，缺失重发。
bool arm_raws_set_palette(const uint8_t *colors, uint8_t n);
bool arm_raws_get_palette(uint8_t *out, uint8_t *n);
uint8_t arm_raws_palette_count(void);
bool arm_raws_palette_ensure(void);

// 原料动作收尾把臂端相机拉回 STANDBY（非动作窗口不上行）。
void arm_raws_cam_idle(void);

#ifdef __cplusplus
}
#endif
#endif
