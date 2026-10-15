#ifndef MANIP_ARM_NEXT_TASK_H
#define MANIP_ARM_NEXT_TASK_H

#include <stdbool.h>
#include <stdint.h>
#include "manip/arm/arm_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    ARM_TASK_PICK_RING = 1,
    ARM_TASK_PICK_ONBOARD,
    ARM_TASK_PLACE_RING,
    ARM_TASK_STORE_TRAY,
    ARM_TASK_TAKE_TRAY,
    ARM_TASK_STOW,
    ARM_TASK_HOME,
} arm_task_type_t;

typedef struct {
    arm_task_type_t type;
    uint8_t ring_no;
    uint8_t tray_slot;
    arm_ring_pose_result_t ring_result;
} arm_task_request_t;

typedef enum {
    TASK_IDLE = 0,
    TASK_LOCATING,
    TASK_APPROACHING,
    TASK_GRIPPING,
    TASK_TRANSFERRING,
    TASK_TRAY_SELECTING,
    TASK_RELEASING,
    TASK_CLEARING,
    TASK_DONE,
    TASK_FAILED,
    TASK_FROZEN,
} arm_next_task_state_t;

typedef struct {
    arm_next_task_state_t state;
    uint8_t reason;
    uint8_t tray_slot;
    bool gripper_closed;
    bool payload_expected;
    uint32_t elapsed_ms;
} arm_next_task_status_t;

bool arm_next_task_init(void);
void arm_next_task_tick(void);
bool arm_next_task_start(const arm_task_request_t *request);
void arm_next_task_abort_freeze(void);
bool arm_next_task_busy(void);
bool arm_next_task_get_status(arm_next_task_status_t *out);

#ifdef __cplusplus
}
#endif

#endif