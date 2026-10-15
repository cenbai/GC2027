#include "Arduino.h"
#include <cassert>
#include <cstdio>
#include <initializer_list>
#include "../../src/manip/arm/task/task.cpp"
FakeSerial Serial;uint32_t clock_ms=1000;
align_status_t visual={};
bool axis_busy[2]={},axis_failed[2]={},servo_is_busy=false;
int starts=0,stops=0,reports=0;uint8_t result=255;
uint32_t millis(){return clock_ms;}
void delay(uint32_t x){clock_ms+=x;}
// ── ctrl / align / getring / effector 桩（task 只经这几条依赖，不碰器件）──
// 末端与物料盘已从 ctrl 迁入 task/effector：桩名随之改为 effector_*。
bool ctrl_servo_busy(uint8_t){return servo_is_busy;}
bool effector_gripper_open(){return true;}
bool effector_gripper_set_deg(float){return true;}
bool ctrl_is_present(){return true;}
bool ctrl_lower_to_mm(float){return true;}
bool ctrl_retract_to_mm(float){return true;}
bool ctrl_rotate_to_deg(float){return true;}
float ctrl_rotate_command_deg(){return 175;}
bool ctrl_axis_busy(uint8_t a){return axis_busy[a];}
bool ctrl_axis_failed(uint8_t a){return axis_failed[a];}
bool effector_tray_set_deg(float){return true;}
float effector_tray_slot_deg(uint8_t slot){return slot<=3?30.0f:-1;}
bool ctrl_stop(){++stops;return true;}
// task 的取环路径经 getring（这是新设计的调用面），桩 getring 的两个入口。
static bool gr_locate_busy=false, gr_avail=false, gr_locate_ok=true, gr_other_busy=false;
static getring_request_t last_request={};
bool getring_make_pick_request(uint8_t ring, getring_request_t *out){
 if(!out||ring>3)return false; *out={};out->requested_ring_no=ring;out->max_align=1;
 out->scan.rotate_start_deg=140;out->scan.rotate_end_deg=220;out->scan.step_deg=10;return true;
}
bool getring_start(const getring_request_t *req){
 ++starts;last_request=*req;gr_locate_busy=gr_locate_ok;return gr_locate_ok;
}
bool getring_busy(){return gr_locate_busy||gr_other_busy;}
bool getring_result_available(){return gr_avail;}
void getring_abort(){gr_locate_busy=false;gr_avail=false;}
static bool gr_verified=true;static float gr_lower_mm=ARM_LIFT_GROUND_CONTACT_COUNTS/ARM_LIFT_COUNTS_PER_MM;
bool getring_take_result(arm_ring_pose_result_t*out){
  if(!gr_avail) return false;
  gr_avail=false; gr_locate_busy=false;
  if(out){ *out={}; out->pose.lower_mm=gr_lower_mm;
    out->pose.retract_mm=43000.0f/ARM_EXTEND_COUNTS_PER_MM; out->pose.rotate_cmd_deg=175.0f;
    out->pose_valid=true; out->verified=gr_verified; }
  return true;
}
void report(uint8_t,uint8_t r){++reports;result=r;}
void setup_step(uint8_t type){
 s_running=false;gr_locate_busy=gr_avail=gr_other_busy=false;assert(arm_task_start(ARM_TASK_PICK_ONBOARD,0));
 s_count=1;s_idx=0;s_steps[0]={type,0,0,0,0};s_issued=false;
 reports=stops=starts=0;result=255;servo_is_busy=false;gr_locate_busy=false;gr_avail=false;gr_locate_ok=true;gr_other_busy=false;gr_verified=true;gr_lower_mm=ARM_LIFT_GROUND_CONTACT_COUNTS/ARM_LIFT_COUNTS_PER_MM;axis_busy[0]=axis_busy[1]=false;axis_failed[0]=axis_failed[1]=false;
}
void tick(uint32_t ms=20){clock_ms+=ms;arm_task_tick();}
int main(){
 arm_task_set_result_cb(report);
 gr_other_busy=true;assert(!arm_task_start(ARM_TASK_PICK_ONBOARD,0));gr_other_busy=false;
 setup_step(ARM_TASK_STEP_ALIGN);tick();assert(starts==1 && last_request.max_align==1 && last_request.scan.rotate_start_deg==140);
 for(uint32_t dt : {12001u,60001u,3600000u}){tick(dt);assert(arm_task_busy() && s_idx==0 && reports==0 && !s_ring_pose_valid);}
 gr_avail=true;
 tick();assert(s_ring_pose_valid && arm_task_busy());tick(151);assert(!arm_task_busy() && reports==1 && result==ARM_TASK_RES_OK);
 setup_step(ARM_TASK_STEP_ALIGN);tick();gr_locate_busy=false;gr_avail=false;tick();assert(!arm_task_busy() && result==ARM_TASK_RES_ARM_ERR && stops>0);
 setup_step(ARM_TASK_STEP_ALIGN);tick();gr_avail=true;gr_verified=false;tick();
 assert(!arm_task_busy() && result==ARM_TASK_RES_ARM_ERR && !s_ring_pose_valid && stops>0);
 setup_step(ARM_TASK_STEP_ALIGN);tick();gr_avail=true;gr_lower_mm=ARM_ONBOARD_TRANSFER_PULSES/ARM_LIFT_COUNTS_PER_MM - 1.0f;tick();
 assert(!arm_task_busy() && result==ARM_TASK_RES_ARM_ERR && !s_ring_pose_valid && stops>0);
 s_running=false;assert(!arm_task_start(ARM_TASK_PICK_ONBOARD,4));
 s_running=false;assert(arm_task_start(ARM_TASK_PICK_ONBOARD,2));
 s_count=1;s_idx=0;s_steps[0]={ARM_TASK_STEP_ALIGN,0,0,0,0};s_issued=false;
 gr_avail=false;gr_locate_busy=false;reports=0;tick();assert(last_request.requested_ring_no==2);
 arm_task_abort_freeze();assert(reports==0);
 setup_step(ARM_TASK_STEP_ALIGN);tick();tick(60001);arm_task_abort_freeze();tick(60001);assert(!arm_task_busy() && reports==0);
 setup_step(ARM_TASK_STEP_EXTEND);axis_busy[1]=true;tick();tick(60001);assert(arm_task_busy() && reports==0);axis_failed[1]=true;tick();assert(!arm_task_busy() && result==ARM_TASK_RES_ARM_ERR);
 setup_step(ARM_TASK_STEP_SERVO);servo_is_busy=true;tick();tick(60001);assert(arm_task_busy() && reports==0);servo_is_busy=false;tick();tick(151);assert(result==ARM_TASK_RES_OK);
 setup_step(ARM_TASK_STEP_WAIT);s_steps[0].wait_ms=400;tick();tick(399);assert(!s_step_settled);tick(1);assert(s_step_settled);tick(151);assert(result==ARM_TASK_RES_OK);
 puts("PASS: task full scan->align request, ring selection, long wait, verified pose, STOP, faults");
}
