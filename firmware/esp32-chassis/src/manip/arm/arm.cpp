#include "manip/arm/arm.h"
#include "chassis_config.h"
#include "manip/arm/ctrl/ctrl.h"
#include "manip/arm/ctrl/device.h"
#include "manip/arm/getring/getring.h"
#include "manip/arm/task/task.h"
#include "manip/arm/getring/scan/scan.h"
#include "manip/arm_scan.h"
#include "manip/arm.h"
#include "manip/manip.h"
#include "manip/tray.h"
#include "devices/servo/servo.h"
#include <string.h>

static bool s_inited=false;
bool arm_next_init(void){
    s_inited=arm_init();
    arm_next_scan_init(); arm_next_align_init(); arm_next_getring_init(); arm_next_task_init();
    return s_inited;
}
void arm_next_tick(void){
    if(!s_inited)return;
    // 迁移阶段由旧已验证执行链提供轴反馈、视觉伺服和取放执行；新模块仅在显式调用时推进。
    arm_tick();
    manip_tick();
}
void arm_next_handle_zdt_event(const zdt_event_t *e){arm_handle_zdt_event(e);}
bool arm_next_calibrate(arm_next_calib_result_t*out){arm_calib_result_t old={};bool ok=arm_calibrate(&old);if(out){out->lift_hit=old.lift_hit;out->lift_reason=old.lift_reason;out->rot_ok=old.rot_ok;out->ext_hit=old.ext_hit;out->ext_reason=old.ext_reason;out->zeroed=old.zeroed;out->elapsed_ms=old.elapsed_ms;}return ok;}
bool arm_next_stop(void){arm_stop_all();return true;}
bool arm_next_is_busy(void){return arm_is_busy()||manip_is_busy()||arm_vis_active();}
bool arm_next_is_faulted(void){return arm_axis_failed(ARM_AXIS_LIFT)||arm_axis_failed(ARM_AXIS_EXTEND);}
bool arm_next_is_calibrated(void){return arm_is_calibrated();}
bool arm_next_get_status(arm_state_t*out){if(!out)return false;memset(out,0,sizeof(*out));out->commanded_pose.lower_mm=arm_get_target(ARM_AXIS_LIFT)/ARM_LIFT_COUNTS_PER_MM;out->commanded_pose.retract_mm=arm_get_target(ARM_AXIS_EXTEND)/ARM_EXTEND_COUNTS_PER_MM;out->commanded_pose.rotate_cmd_deg=arm_rot_command_deg();out->measured_pose.lower_mm=arm_get_pos_mm(ARM_AXIS_LIFT);out->measured_pose.retract_mm=arm_get_pos_mm(ARM_AXIS_EXTEND);out->measured_pose.rotate_cmd_deg=arm_rot_command_deg();out->lower_feedback_valid=arm_axis_present(ARM_AXIS_LIFT);out->retract_feedback_valid=arm_axis_present(ARM_AXIS_EXTEND);out->lower_busy=arm_axis_busy(ARM_AXIS_LIFT);out->retract_busy=arm_axis_busy(ARM_AXIS_EXTEND);out->rotate_busy=arm_rot_busy();out->lower_present=arm_axis_present(ARM_AXIS_LIFT);out->retract_present=arm_axis_present(ARM_AXIS_EXTEND);out->lower_fault=arm_axis_failed(ARM_AXIS_LIFT);out->retract_fault=arm_axis_failed(ARM_AXIS_EXTEND);out->calibrated=arm_is_calibrated();return true;}
bool arm_next_locate_start(const arm_next_getring_request_t*r){return arm_next_getring_start(r);}
void arm_next_locate_abort(void){arm_next_getring_abort();}
bool arm_next_locate_busy(void){return arm_next_getring_busy();}
bool arm_next_locate_take_result(arm_ring_pose_result_t*out){return arm_next_getring_take_result(out);}
bool arm_next_action_start(const arm_task_request_t*r){return arm_next_task_start(r);}
void arm_next_action_abort_freeze(void){arm_next_task_abort_freeze();}
bool arm_next_action_busy(void){return arm_next_task_busy();}
bool arm_next_action_get_status(arm_next_task_status_t*out){return arm_next_task_get_status(out);}
bool arm_next_visual_start(float deg){return arm_vis_start(deg);}
bool arm_next_visual_start_at(float deg,int32_t retract_counts){return arm_vis_start_at(deg,retract_counts);}
void arm_next_visual_abort(void){arm_vis_abort();}
bool arm_next_visual_active(void){return arm_vis_active();}
bool arm_next_scan_legacy_start(float lo,float hi,float step,int8_t dir){return arm_scan_start(lo,hi,step,dir);}
bool arm_next_scan_legacy_start_center(float lo,float hi,float step,int8_t dir,int32_t d,float seed){return arm_scan_start_center(lo,hi,step,dir,d,seed);}
void arm_next_scan_legacy_abort(void){arm_scan_abort();}
bool arm_next_servo_set_deg(uint8_t id,float deg){return id<SERVO_COUNT ? (id==SERVO_ARM_ROTATE?arm_rot_set_deg(deg):servo_set_deg((servo_id_t)id,deg)):false;}
bool arm_next_move_mm(uint8_t dir,uint16_t mm){return dir<4&&arm_move_mm((arm_move_dir_t)dir,mm);}
bool arm_next_release(bool released){return arm_release(released);}
bool arm_next_tray_select(uint8_t slot){return tray_set_slot(slot);}
bool arm_next_calibrate_wire(arm_next_calib_result_t*out){return arm_next_calibrate(out);}
int32_t arm_next_axis_counts(uint8_t axis){return axis<ARM_AXIS_COUNT?arm_get_pos((arm_axis_t)axis):0;}
float arm_next_axis_mm(uint8_t axis){return axis<ARM_AXIS_COUNT?arm_get_pos_mm((arm_axis_t)axis):0.0f;}
bool arm_next_axis_present(uint8_t axis){return axis<ARM_AXIS_COUNT&&arm_axis_present((arm_axis_t)axis);}
bool arm_next_axis_busy(uint8_t axis){return axis<ARM_AXIS_COUNT&&arm_axis_busy((arm_axis_t)axis);}
bool arm_next_axis_failed(uint8_t axis){return axis<ARM_AXIS_COUNT&&arm_axis_failed((arm_axis_t)axis);}
const arm_vis_status_t *arm_next_visual_status(void){return arm_vis_status();}
const arm_scan_status_t *arm_next_scan_status(void){return arm_scan_status();}
bool arm_next_action_start_wire(uint8_t action,uint8_t param){return manip_start(action,param);}
bool arm_next_action_busy_wire(void){return manip_is_busy();}
void arm_next_action_freeze_wire(void){manip_abort_freeze();}
