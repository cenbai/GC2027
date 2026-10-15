#include "manip/arm/ctrl/safe.h"
#include "chassis_config.h"
#include "manip/tray.h"
#include <math.h>
static bool fail(arm_safe_error_t *e, arm_safe_error_t v){if(e)*e=v;return false;}
static bool base(const arm_state_t *s, arm_safe_error_t *e){
 if(!s)return fail(e,ARM_SAFE_BUSY); if(!s->calibrated)return fail(e,ARM_SAFE_NOT_CALIBRATED);
 if(s->released)return fail(e,ARM_SAFE_RELEASED); if(s->stop_pending)return fail(e,ARM_SAFE_STOP_PENDING);
 if(s->lower_fault||s->retract_fault)return fail(e,ARM_SAFE_AXIS_FAULT);
 if(!s->lower_present||!s->retract_present)return fail(e,ARM_SAFE_AXIS_OFFLINE); return true;
}
bool arm_next_safe_validate_lower(float mm,const arm_state_t*s,arm_safe_error_t*e){if(!base(s,e))return false; if(!isfinite(mm)||mm<0.0f||mm>ARM_LIFT_MAX_PULSES/ARM_LIFT_COUNTS_PER_MM)return fail(e,ARM_SAFE_LOWER_RANGE); return true;}
bool arm_next_safe_validate_retract(float mm,const arm_state_t*s,arm_safe_error_t*e){if(!base(s,e))return false; if(!isfinite(mm)||mm<0.0f||mm>ARM_EXTEND_MAX_PULSES/ARM_EXTEND_COUNTS_PER_MM)return fail(e,ARM_SAFE_RETRACT_RANGE); return true;}
bool arm_next_safe_validate_rotate(float deg,const arm_state_t*s,arm_safe_error_t*e){if(!base(s,e))return false; if(!isfinite(deg)||deg<ARM_ROT_MIN_DEG||deg>ARM_ROT_SOFT_MAX_DEG)return fail(e,ARM_SAFE_ROTATE_RANGE); return true;}
bool arm_next_safe_validate_pose(const arm_pose_t*p,const arm_state_t*s,arm_safe_error_t*e){if(!p||!arm_next_safe_validate_lower(p->lower_mm,s,e))return false;if(!arm_next_safe_validate_retract(p->retract_mm,s,e))return false;return arm_next_safe_validate_rotate(p->rotate_cmd_deg,s,e);}
bool arm_next_safe_validate_gripper(bool close,const arm_state_t*s,arm_safe_error_t*e){(void)close;return base(s,e);}
bool arm_next_safe_validate_tray(uint8_t slot,const arm_state_t*s,arm_safe_error_t*e){if(slot<1||slot>TRAY_SLOT_COUNT)return fail(e,ARM_SAFE_RETRACT_RANGE);return base(s,e);}
