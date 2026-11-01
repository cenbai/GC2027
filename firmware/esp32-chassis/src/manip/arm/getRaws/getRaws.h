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
    float u_px, v_px;         // 上一帧观测（帧间关联用）
    float ref_u_px, ref_v_px; // 本轮停稳窗口的锚点（窗口内累计位移判据用）
    uint32_t stable_since_ms;
} arm_raw_track_t;

void arm_raws_track_reset(arm_raw_track_t *track);
bool arm_raws_track_update(arm_raw_track_t *track, float u_px, float v_px, uint32_t now_ms);
void arm_raws_track_miss(arm_raw_track_t *track);

// 阻塞执行公共观测会话；交付“当前位姿 + 残余”估计出的原料目标位姿。
// color_id：1..6=命题任务码颜色，0=调试不限色。只选该颜色，找不到继续等。
// 不要求机械臂实际对齐；STOPPED 与真实故障/不可达严格区分。
vision_servo_result_t arm_raws_locate_target(arm_pose_t *out, uint8_t color_id);

#ifdef __cplusplus
}
#endif
#endif
