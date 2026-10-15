#ifndef MANIP_ARM_NEXT_DEVICE_H
#define MANIP_ARM_NEXT_DEVICE_H

#include <stdbool.h>
#include <stdint.h>
#include "zdt_motor.h"
#include "manip/arm/arm_types.h"

#ifdef __cplusplus
extern "C" {
#endif

bool arm_next_device_init(void);
void arm_next_device_tick(void);
void arm_next_device_handle_zdt_event(const zdt_event_t *event);

bool arm_next_device_lower_to_mm(float lower_mm);
bool arm_next_device_retract_to_mm(float retract_mm);
bool arm_next_device_rotate_to_deg(float rotate_cmd_deg);
bool arm_next_device_lower_velocity(float mm_s);
bool arm_next_device_retract_velocity(float mm_s);
bool arm_next_device_release_lower_velocity(void);
bool arm_next_device_release_retract_velocity(void);

bool arm_next_device_gripper_open(void);
bool arm_next_device_gripper_close(void);
bool arm_next_device_tray_select(uint8_t slot);
bool arm_next_device_stop_all(void);
bool arm_next_device_get_state(arm_state_t *out);

#ifdef __cplusplus
}
#endif

#endif