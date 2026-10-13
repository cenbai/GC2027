#include "Arduino.h"
#include <cassert>
#include <cstdio>
#include <initializer_list>
#include "../../src/manip/manip.cpp"
FakeSerial Serial;uint32_t clock_ms=1000;
arm_vis_status_t visual={};
bool axis_busy[2]={},axis_failed[2]={},servo_is_busy=false;
int starts=0,stops=0,reports=0;uint8_t result=255;
uint32_t millis(){return clock_ms;}
void delay(uint32_t x){clock_ms+=x;}
bool servo_busy(servo_id_t){return servo_is_busy;}
bool servo_set_deg(servo_id_t,float){return true;}
bool arm_is_present(){return true;}
bool arm_move(arm_axis_t,int32_t,uint16_t){return true;}
bool arm_rot_set_deg(float){return true;}
float arm_rot_command_deg(){return 175;}
bool arm_axis_busy(arm_axis_t a){return axis_busy[a];}
bool arm_axis_failed(arm_axis_t a){return axis_failed[a];}
bool arm_vis_start(float){++starts;visual.state=ARM_VIS_FINE;return true;}
const arm_vis_status_t* arm_vis_status(){return &visual;}
void arm_vis_abort(){visual.state=ARM_VIS_FAIL;}
void arm_stop_all(){++stops;}
float tray_slot_deg(uint8_t slot){return slot<=3?30.0f:-1;}
void report(uint8_t,uint8_t r){++reports;result=r;}
void setup_step(uint8_t type){
 s_running=false;assert(manip_start(MANIP_ACT_PICK_ONBOARD,0));
 s_count=1;s_idx=0;s_steps[0]={type,0,0,0,0};s_issued=false;
 reports=stops=starts=0;result=255;servo_is_busy=false;axis_busy[0]=axis_busy[1]=false;axis_failed[0]=axis_failed[1]=false;
}
void tick(uint32_t ms=20){clock_ms+=ms;manip_tick();}
int main(){
 manip_set_result_cb(report);
 setup_step(MANIP_STEP_VIS_CENTER);tick();assert(starts==1);
 for(uint32_t dt : {12001u,60001u,3600000u}){tick(dt);assert(manip_is_busy() && s_idx==0 && reports==0 && !s_ring_pose_valid);}
 visual.state=ARM_VIS_DONE;visual.z_counts=ARM_LIFT_GROUND_CONTACT_COUNTS;visual.d_counts=43000;
 tick();assert(s_ring_pose_valid && manip_is_busy());tick(151);assert(!manip_is_busy() && reports==1 && result==MANIP_RES_OK);
 setup_step(MANIP_STEP_VIS_CENTER);tick();visual.state=ARM_VIS_FAIL;visual.reason=ARM_VIS_R_MOVE_FAIL;tick();assert(!manip_is_busy() && result==MANIP_RES_ARM_ERR && stops>0);
 setup_step(MANIP_STEP_VIS_CENTER);tick();tick(60001);manip_abort_freeze();tick(60001);assert(!manip_is_busy() && reports==0);
 setup_step(MANIP_STEP_EXTEND);axis_busy[1]=true;tick();tick(60001);assert(manip_is_busy() && reports==0);axis_failed[1]=true;tick();assert(!manip_is_busy() && result==MANIP_RES_ARM_ERR);
 setup_step(MANIP_STEP_SERVO);servo_is_busy=true;tick();tick(60001);assert(manip_is_busy() && reports==0);servo_is_busy=false;tick();tick(151);assert(result==MANIP_RES_OK);
 setup_step(MANIP_STEP_WAIT);s_steps[0].wait_ms=400;tick();tick(399);assert(!s_step_settled);tick(1);assert(s_step_settled);tick(151);assert(result==MANIP_RES_OK);
 puts("PASS: real manip >12s/>60s/>1h stays busy, DONE advances, true fault reports, STOP freezes, WAIT preserved");
}
