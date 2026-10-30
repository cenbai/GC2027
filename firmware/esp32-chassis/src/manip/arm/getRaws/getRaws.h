#ifndef MANIP_ARM_GETRAWS_H
#define MANIP_ARM_GETRAWS_H

#include <stdbool.h>
#include <stdint.h>
#include "manip/arm/arm_types.h"
#include "manip/arm/vision_servo/vision_servo_session.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct { float u_px, v_px; } arm_raw_target_t;
typedef struct {
    bool active;
    float u_px, v_px;
    uint32_t stable_since_ms;
} arm_raw_track_t;

void arm_raws_track_reset(arm_raw_track_t *track);
bool arm_raws_track_update(arm_raw_track_t *track, float u_px, float v_px, uint32_t now_ms);
void arm_raws_track_miss(arm_raw_track_t *track);
bool arm_raws_aligned(const arm_raw_target_t *target);

// 阻塞执行公共二维会话；返回实际位姿，不做环半径反算。
// STOPPED 与真实故障/不可达严格区分，调用方据结果决定是否发 0x29。
vision_servo_result_t arm_raws_align_target(arm_pose_t *out);

#ifdef __cplusplus
}
#endif
#endif
