#include "manip/arm/ctrl/ctrl.h"
#include "manip/arm/ctrl/device.h"
static arm_next_ctrl_status_t s={};
bool arm_next_ctrl_init(void){s.state=CTRL_IDLE;arm_next_device_init();return true;}
void arm_next_ctrl_tick(void){arm_next_device_tick();arm_next_device_get_state(&s.arm_state);if(s.state==CTRL_MOVING&&!s.arm_state.lower_busy&&!s.arm_state.retract_busy&&!s.arm_state.rotate_busy)s.state=CTRL_HOLDING;}
bool arm_next_ctrl_pose_start(const arm_pose_t*p){arm_safe_error_t e;if(!p)return false;arm_state_t st;arm_next_device_get_state(&st);if(!arm_next_safe_validate_pose(p,&st,&e)){s.error=e;s.state=CTRL_FAILED;return false;}bool ok=arm_next_device_lower_to_mm(p->lower_mm)&&arm_next_device_retract_to_mm(p->retract_mm)&&arm_next_device_rotate_to_deg(p->rotate_cmd_deg);if(ok){s.target_pose=*p;s.state=CTRL_MOVING;s.error=ARM_SAFE_OK;}else{s.state=CTRL_FAILED;}return ok;}
bool arm_next_ctrl_pose_busy(void){return s.state==CTRL_MOVING||s.state==CTRL_STOPPING;}
bool arm_next_ctrl_pose_get_status(arm_next_ctrl_status_t*out){arm_next_device_get_state(&s.arm_state);if(out)*out=s;return true;}
bool arm_next_ctrl_lower_to_mm(float v){arm_pose_t p=s.target_pose;p.lower_mm=v;return arm_next_ctrl_pose_start(&p);}
bool arm_next_ctrl_retract_to_mm(float v){arm_pose_t p=s.target_pose;p.retract_mm=v;return arm_next_ctrl_pose_start(&p);}
bool arm_next_ctrl_rotate_to_deg(float v){arm_pose_t p=s.target_pose;p.rotate_cmd_deg=v;return arm_next_ctrl_pose_start(&p);}
bool arm_next_ctrl_lower_by_mm(float v){arm_state_t st;arm_next_device_get_state(&st);return arm_next_ctrl_lower_to_mm(st.measured_pose.lower_mm+v);}
bool arm_next_ctrl_raise_by_mm(float v){arm_state_t st;arm_next_device_get_state(&st);return arm_next_ctrl_lower_to_mm(st.measured_pose.lower_mm-v);}
bool arm_next_ctrl_retract_by_mm(float v){arm_state_t st;arm_next_device_get_state(&st);return arm_next_ctrl_retract_to_mm(st.measured_pose.retract_mm+v);}
bool arm_next_ctrl_extend_by_mm(float v){arm_state_t st;arm_next_device_get_state(&st);return arm_next_ctrl_retract_to_mm(st.measured_pose.retract_mm-v);}
bool arm_next_ctrl_gripper_open(void){arm_state_t st;arm_next_device_get_state(&st);arm_safe_error_t e;if(!arm_next_safe_validate_gripper(false,&st,&e)){s.error=e;return false;}return arm_next_device_gripper_open();}
bool arm_next_ctrl_gripper_close(void){arm_state_t st;arm_next_device_get_state(&st);arm_safe_error_t e;if(!arm_next_safe_validate_gripper(true,&st,&e)){s.error=e;return false;}return arm_next_device_gripper_close();}
bool arm_next_ctrl_tray_select(uint8_t slot){arm_state_t st;arm_next_device_get_state(&st);arm_safe_error_t e;if(!arm_next_safe_validate_tray(slot,&st,&e)){s.error=e;return false;}return arm_next_device_tray_select(slot);}
bool arm_next_ctrl_stop(void){s.state=CTRL_STOPPING;bool ok=arm_next_device_stop_all();s.state=ok?CTRL_HOLDING:CTRL_FAILED;return ok;}
