#ifndef MANIP_ARM_NEXT_ALIGN_H
#define MANIP_ARM_NEXT_ALIGN_H

#include <stdbool.h>
#include <stdint.h>
#include "manip/arm/arm_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    arm_ring_hint_t hint;
    // 允许 align 在对应机构自由度上修正；false 时保持 hint 的观测位姿分量。
    bool allow_lower_adjust;
    bool allow_retract_adjust;
    bool allow_rotate_adjust;
} arm_next_align_request_t;

typedef enum {
    ALIGN_IDLE = 0,
    ALIGN_APPROACH,
    ALIGN_OBSERVE,
    ALIGN_CORRECT,
    ALIGN_VERIFY,
    ALIGN_DONE,
    ALIGN_FAILED,
} arm_next_align_state_t;

typedef struct {
    arm_next_align_state_t state;
    uint8_t reason;
    arm_pose_t predicted_pose;
    arm_pose_t final_pose;
    float residual_u_px;
    float residual_v_px;
    uint16_t width_px;
    uint16_t height_px;
    uint8_t ring_count;
    uint32_t elapsed_ms;
} arm_next_align_status_t;

bool arm_next_align_init(void);
void arm_next_align_tick(void);
bool arm_next_align_start(const arm_next_align_request_t *request);
void arm_next_align_abort(void);
bool arm_next_align_busy(void);
bool arm_next_align_get_status(arm_next_align_status_t *out);
bool arm_next_align_result_available(void);
bool arm_next_align_take_result(arm_ring_pose_result_t *out);

#ifdef __cplusplus
}
#endif

#endif