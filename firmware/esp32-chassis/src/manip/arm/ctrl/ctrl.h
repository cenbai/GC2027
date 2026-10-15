#ifndef MANIP_ARM_NEXT_CTRL_H
#define MANIP_ARM_NEXT_CTRL_H

#include <stdbool.h>
#include <stdint.h>
#include "manip/arm/arm_types.h"
#include "manip/arm/ctrl/safe.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    CTRL_IDLE = 0,
    CTRL_MOVING,
    CTRL_HOLDING,
    CTRL_STOPPING,
    CTRL_FAILED,
} arm_next_ctrl_state_t;

typedef struct {
    arm_next_ctrl_state_t state;
    arm_pose_t target_pose;
    arm_state_t arm_state;
    arm_safe_error_t error;
} arm_next_ctrl_status_t;

bool arm_next_ctrl_init(void);
void arm_next_ctrl_tick(void);
bool arm_next_ctrl_pose_start(const arm_pose_t *pose);
bool arm_next_ctrl_pose_busy(void);
bool arm_next_ctrl_pose_get_status(arm_next_ctrl_status_t *out);
bool arm_next_ctrl_lower_to_mm(float lower_mm);
bool arm_next_ctrl_retract_to_mm(float retract_mm);
bool arm_next_ctrl_rotate_to_deg(float rotate_cmd_deg);
bool arm_next_ctrl_lower_by_mm(float delta_mm);
bool arm_next_ctrl_raise_by_mm(float delta_mm);
bool arm_next_ctrl_retract_by_mm(float delta_mm);
bool arm_next_ctrl_extend_by_mm(float delta_mm);
bool arm_next_ctrl_gripper_open(void);
bool arm_next_ctrl_gripper_close(void);
bool arm_next_ctrl_tray_select(uint8_t slot);
bool arm_next_ctrl_stop(void);

#ifdef __cplusplus
}
#endif

#endif