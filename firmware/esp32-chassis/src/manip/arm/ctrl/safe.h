#ifndef MANIP_ARM_NEXT_SAFE_H
#define MANIP_ARM_NEXT_SAFE_H

#include <stdbool.h>
#include <stdint.h>
#include "manip/arm/arm_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    ARM_SAFE_OK = 0,
    ARM_SAFE_NOT_CALIBRATED,
    ARM_SAFE_RELEASED,
    ARM_SAFE_LOWER_RANGE,
    ARM_SAFE_RETRACT_RANGE,
    ARM_SAFE_ROTATE_RANGE,
    ARM_SAFE_AXIS_OFFLINE,
    ARM_SAFE_AXIS_FAULT,
    ARM_SAFE_STOP_PENDING,
    ARM_SAFE_MECHANICAL_GUARD,
    ARM_SAFE_BUSY,
} arm_safe_error_t;

bool arm_next_safe_validate_pose(const arm_pose_t *pose, const arm_state_t *state,
                        arm_safe_error_t *error);
bool arm_next_safe_validate_lower(float lower_mm, const arm_state_t *state,
                         arm_safe_error_t *error);
bool arm_next_safe_validate_retract(float retract_mm, const arm_state_t *state,
                           arm_safe_error_t *error);
bool arm_next_safe_validate_rotate(float rotate_cmd_deg, const arm_state_t *state,
                          arm_safe_error_t *error);
bool arm_next_safe_validate_gripper(bool close, const arm_state_t *state,
                           arm_safe_error_t *error);
bool arm_next_safe_validate_tray(uint8_t slot, const arm_state_t *state,
                        arm_safe_error_t *error);

#ifdef __cplusplus
}
#endif

#endif