#include "manip/arm/ctrl/device.h"
#include "manip/arm/ctrl/device.h"
#include "manip/arm/arm_types.h"
#include "manip/arm.h"
#include "devices/servo/servo.h"
#include "manip/tray.h"
#include "chassis_config.h"
#include <math.h>

static arm_state_t s_state = {};
static inline int32_t lower_counts(float mm){ return (int32_t)lroundf(mm * ARM_LIFT_COUNTS_PER_MM); }
static inline int32_t retract_counts(float mm){ return (int32_t)lroundf(mm * ARM_EXTEND_COUNTS_PER_MM); }
static void refresh(){
    s_state.commanded_pose.lower_mm = arm_get_target(ARM_AXIS_LIFT) / ARM_LIFT_COUNTS_PER_MM;
    s_state.commanded_pose.retract_mm = arm_get_target(ARM_AXIS_EXTEND) / ARM_EXTEND_COUNTS_PER_MM;
    s_state.commanded_pose.rotate_cmd_deg = arm_rot_command_deg();
    s_state.measured_pose.lower_mm = arm_get_pos_mm(ARM_AXIS_LIFT);
    s_state.measured_pose.retract_mm = arm_get_pos_mm(ARM_AXIS_EXTEND);
    s_state.measured_pose.rotate_cmd_deg = arm_rot_command_deg();
    s_state.lower_feedback_valid = arm_axis_present(ARM_AXIS_LIFT);
    s_state.retract_feedback_valid = arm_axis_present(ARM_AXIS_EXTEND);
    s_state.rotate_command_valid = s_state.commanded_pose.rotate_cmd_deg >= 0.0f;
    s_state.rotate_busy = arm_rot_busy();
    s_state.lower_busy = arm_axis_busy(ARM_AXIS_LIFT);
    s_state.retract_busy = arm_axis_busy(ARM_AXIS_EXTEND);
    s_state.lower_present = arm_axis_present(ARM_AXIS_LIFT);
    s_state.retract_present = arm_axis_present(ARM_AXIS_EXTEND);
    s_state.lower_fault = arm_axis_failed(ARM_AXIS_LIFT);
    s_state.retract_fault = arm_axis_failed(ARM_AXIS_EXTEND);
    s_state.calibrated = arm_is_calibrated();
    s_state.released = arm_is_released();
}
bool arm_next_device_init(void){ refresh(); return true; }
void arm_next_device_tick(void){ refresh(); }
void arm_next_device_handle_zdt_event(const zdt_event_t *event){ (void)event; refresh(); }
bool arm_next_device_lower_to_mm(float mm){ return arm_move(ARM_AXIS_LIFT, lower_counts(mm), ARM_MOVE_RPM); }
bool arm_next_device_retract_to_mm(float mm){ return arm_move(ARM_AXIS_EXTEND, retract_counts(mm), ARM_MOVE_RPM); }
bool arm_next_device_rotate_to_deg(float deg){ return arm_rot_set_deg(deg); }
bool arm_next_device_lower_velocity(float mm_s){ return arm_servo_velocity(ARM_AXIS_LIFT, mm_s); }
bool arm_next_device_retract_velocity(float mm_s){ return arm_servo_velocity(ARM_AXIS_EXTEND, mm_s); }
bool arm_next_device_release_lower_velocity(void){ arm_servo_release(ARM_AXIS_LIFT); return true; }
bool arm_next_device_release_retract_velocity(void){ arm_servo_release(ARM_AXIS_EXTEND); return true; }
bool arm_next_device_gripper_open(void){ return servo_set_deg(SERVO_GRIPPER, SERVO_GRIPPER_OPEN_DEG); }
bool arm_next_device_gripper_close(void){ return servo_set_deg(SERVO_GRIPPER, SERVO_GRIPPER_CLOSE_DEG); }
bool arm_next_device_tray_select(uint8_t slot){ float d=tray_slot_deg(slot); return d>=0.0f && servo_set_deg(SERVO_TRAY,d); }
bool arm_next_device_stop_all(void){ arm_stop_all(); return true; }
bool arm_next_device_get_state(arm_state_t *out){ refresh(); if(out)*out=s_state; return true; }
