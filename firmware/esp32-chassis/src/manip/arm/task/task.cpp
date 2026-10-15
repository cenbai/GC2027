#include "manip/arm/task/task.h"
#include "manip/arm/ctrl/ctrl.h"
#include <string.h>
static arm_next_task_status_t s; static arm_task_request_t req; static bool active;
bool arm_next_task_init(void){memset(&s,0,sizeof(s));s.state=TASK_IDLE;active=false;return true;}
void arm_next_task_tick(void){if(!active)return;if(s.state==TASK_APPROACHING&&!arm_next_ctrl_pose_busy()){s.state=TASK_DONE;active=false;}}
bool arm_next_task_start(const arm_task_request_t*r){if(active||!r)return false;if(r->type==ARM_TASK_PICK_RING&&!r->ring_result.verified)return false;req=*r;s.tray_slot=r->tray_slot;s.payload_expected=true;s.state=TASK_APPROACHING;s.elapsed_ms=0;active=true;if(r->ring_result.verified&&!arm_next_ctrl_pose_start(&r->ring_result.pose)){s.state=TASK_FAILED;active=false;return false;}return true;}
void arm_next_task_abort_freeze(void){arm_next_ctrl_stop();s.state=TASK_FROZEN;active=true;}
bool arm_next_task_busy(void){return active;}
bool arm_next_task_get_status(arm_next_task_status_t*out){if(out)*out=s;return true;}
