#ifndef MANIP_ARM_NEXT_TYPES_H
#define MANIP_ARM_NEXT_TYPES_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// 公共位姿：校准零点坐标下的绝对目标。
// lower_mm 增大=下降；retract_mm 增大=回缩；rotate_cmd_deg 是命令角而非实测角。
typedef struct {
    float lower_mm;
    float retract_mm;
    float rotate_cmd_deg;
} arm_pose_t;

typedef struct {
    uint8_t lift_hit;
    uint8_t lift_reason;
    uint8_t rot_ok;
    uint8_t ext_hit;
    uint8_t ext_reason;
    uint8_t zeroed;
    uint32_t elapsed_ms;
} arm_next_calib_result_t;

typedef struct {
    arm_pose_t commanded_pose;
    arm_pose_t measured_pose;
    bool lower_feedback_valid;
    bool retract_feedback_valid;
    bool rotate_command_valid;
    bool rotate_busy;
    bool lower_busy;
    bool retract_busy;
    bool lower_present;
    bool retract_present;
    bool lower_fault;
    bool retract_fault;
    bool calibrated;
    bool released;
    bool stop_pending;
} arm_state_t;

typedef struct {
    uint16_t track_id;
    uint8_t ring_no;
    float bearing_deg;
    float observe_rotate_cmd_deg;
    float observe_lower_mm;
    float observe_retract_mm;
    float center_u_px;
    float center_v_px;
    uint16_t width_px;
    uint16_t height_px;
    uint8_t score_pct;
    uint8_t edge_flags;
    uint32_t frame_id;
} arm_ring_hint_t;

typedef struct {
    uint16_t track_id;
    uint8_t ring_no;
    arm_pose_t pose;
    bool pose_valid;
    bool verified;
    float residual_u_px;
    float residual_v_px;
    uint16_t final_width_px;
    uint16_t final_height_px;
    uint8_t final_ring_count;
    uint32_t source_frame_id;
    uint32_t elapsed_ms;
} arm_ring_pose_result_t;

#ifdef __cplusplus
}
#endif

#endif
