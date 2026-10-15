#include "manip/arm/getring/align/align.h"
#include <Arduino.h>
#include <math.h>
#include "manip/arm/ctrl/ctrl.h"
#include "link/arm_cam.h"
#include "chassis_config.h"
#include <string.h>
static arm_next_align_status_t s;static arm_ring_pose_result_t r;static bool have=false;
bool arm_next_align_init(void){memset(&s,0,sizeof(s));s.state=ALIGN_IDLE;have=false;return true;}
void arm_next_align_tick(void){if(s.state==ALIGN_APPROACH){if(arm_next_ctrl_pose_busy())return;s.state=ALIGN_OBSERVE;}if(s.state!=ALIGN_OBSERVE&&s.state!=ALIGN_CORRECT)return;arm_cam_item_t it[ARM_CAM_MAX_ITEMS];uint8_t n=0;uint32_t age=0,id=0;if(!arm_cam_pop(it,&n,&age,&id)||age>ARM_CAM_FRAME_TTL_MS)return;for(uint8_t i=0;i<n;i++){if(!(it[i].flags&ARM_CAM_IF_VALID)||it[i].flags&ARM_CAM_IF_IS_BALL)continue;s.residual_u_px=it[i].cu_px-ARM_VIS_CX_PX;s.residual_v_px=it[i].cv_px-ARM_VIS_CY_PX;s.width_px=it[i].w_px;s.height_px=it[i].h_px;s.ring_count=1;if(fabsf(s.residual_u_px)<=2.0f&&fabsf(s.residual_v_px)<=2.0f&&it[i].w_px>=198&&it[i].h_px>=198){s.final_pose=s.predicted_pose;r.pose=s.final_pose;r.pose_valid=true;r.verified=true;r.residual_u_px=s.residual_u_px;r.residual_v_px=s.residual_v_px;r.final_width_px=it[i].w_px;r.final_height_px=it[i].h_px;r.final_ring_count=1;r.source_frame_id=id;r.elapsed_ms=millis();have=true;s.state=ALIGN_DONE;return;}s.state=ALIGN_CORRECT;arm_pose_t p=s.predicted_pose;p.rotate_cmd_deg-=s.residual_u_px/(ARM_VIS_K_PSI*((it[i].w_px>it[i].h_px?it[i].w_px:it[i].h_px)/(float)ARM_VIS_CAL_W_PX));p.retract_mm+=s.residual_v_px/2.7f;s.predicted_pose=p;arm_next_ctrl_pose_start(&p);s.state=ALIGN_APPROACH;return;}}
bool arm_next_align_start(const arm_next_align_request_t*q){if(!q||arm_next_align_busy())return false;memset(&s,0,sizeof(s));have=false;s.predicted_pose.lower_mm=q->hint.observe_lower_mm;s.predicted_pose.retract_mm=q->hint.observe_retract_mm;s.predicted_pose.rotate_cmd_deg=q->hint.bearing_deg;s.state=ALIGN_APPROACH;s.elapsed_ms=millis();return arm_next_ctrl_pose_start(&s.predicted_pose);}
void arm_next_align_abort(void){arm_next_ctrl_stop();s.state=ALIGN_FAILED;}
bool arm_next_align_busy(void){return s.state==ALIGN_APPROACH||s.state==ALIGN_OBSERVE||s.state==ALIGN_CORRECT;}
bool arm_next_align_get_status(arm_next_align_status_t*out){if(out)*out=s;return true;}
bool arm_next_align_result_available(void){return have;}
bool arm_next_align_take_result(arm_ring_pose_result_t*out){if(!have)return false;if(out)*out=r;have=false;return true;}
