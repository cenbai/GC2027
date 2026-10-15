#ifndef MANIP_ARM_NEXT_H
#define MANIP_ARM_NEXT_H

#include <stdbool.h>
#include <stdint.h>
#include "zdt_motor.h"
#include "manip/arm_vis_internal.h"
#include "manip/arm_scan.h"
#include "manip/arm/arm_types.h"
#include "manip/arm/getring/getring.h"
#include "manip/arm/task/task.h"

#ifdef __cplusplus
extern "C" {
#endif

bool arm_next_init(void);
void arm_next_tick(void);
void arm_next_handle_zdt_event(const zdt_event_t *event);

bool arm_next_calibrate(arm_next_calib_result_t *out);
bool arm_next_stop(void);
bool arm_next_is_busy(void);
bool arm_next_is_faulted(void);
bool arm_next_is_calibrated(void);
bool arm_next_get_status(arm_state_t *out);

bool arm_next_locate_start(const arm_next_getring_request_t *request);
void arm_next_locate_abort(void);
bool arm_next_locate_busy(void);
bool arm_next_locate_take_result(arm_ring_pose_result_t *out);

bool arm_next_action_start(const arm_task_request_t *request);
void arm_next_action_abort_freeze(void);
bool arm_next_action_busy(void);
bool arm_next_action_get_status(arm_next_task_status_t *out);

// 迁移期协议门面：内部暂复用已验证旧视觉状态机，外部入口不再直接引用旧符号。
bool arm_next_visual_start(float rotate_cmd_deg);
bool arm_next_visual_start_at(float rotate_cmd_deg, int32_t retract_counts);
void arm_next_visual_abort(void);
bool arm_next_visual_active(void);
bool arm_next_scan_legacy_start(float lo_deg, float hi_deg, float step_deg, int8_t dir);
bool arm_next_scan_legacy_start_center(float lo_deg, float hi_deg, float step_deg, int8_t dir, int32_t retract_counts, float seed_deg);
void arm_next_scan_legacy_abort(void);

// 迁移期协议/调试门面：公共入口不直接依赖旧 arm/manip 符号。
bool arm_next_servo_set_deg(uint8_t id, float deg);
bool arm_next_move_mm(uint8_t dir, uint16_t mm);
bool arm_next_release(bool released);
bool arm_next_tray_select(uint8_t slot);
bool arm_next_calibrate_wire(arm_next_calib_result_t *out);
int32_t arm_next_axis_counts(uint8_t axis);
float arm_next_axis_mm(uint8_t axis);
bool arm_next_axis_present(uint8_t axis);
bool arm_next_axis_busy(uint8_t axis);
bool arm_next_axis_failed(uint8_t axis);
const arm_vis_status_t *arm_next_visual_status(void);
const arm_scan_status_t *arm_next_scan_status(void);
bool arm_next_action_start_wire(uint8_t action, uint8_t param);
bool arm_next_action_busy_wire(void);
void arm_next_action_freeze_wire(void);

#ifdef __cplusplus
}
#endif

#endif