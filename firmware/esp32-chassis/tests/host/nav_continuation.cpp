#include "Arduino.h"
#include <cassert>
#include <cstdio>
#include "../../src/nav/nav.cpp"
FakeSerial Serial;uint32_t clock_ms=10000;
mecanum_odom_t odom={};int32_t mx=1200,my=1200;float head=0;bool send_ok=true;int reports=0;uint8_t reason=255;
uint32_t millis(){return clock_ms;}void delay(uint32_t x){clock_ms+=x;}
void map_get(int32_t* x,int32_t* y,int16_t* h){*x=mx;*y=my;*h=(int16_t)(head*100);}
float map_heading_deg(const mecanum_odom_t*){return head;}
void mecanum_get_odom(mecanum_odom_t* p){*p=odom;}
bool mecanum_nav_speed(int32_t,int32_t,float){return send_ok;}
float mecanum_enc_rot_arc_mm(){return 0;}
void report(uint8_t r,int32_t,int32_t,int16_t){++reports;reason=r;}
void reset(){nav_disarm();clock_ms+=1000;mx=my=1200;head=0;odom={};send_ok=true;reports=0;reason=255;}
void tick(uint32_t ms=50){clock_ms+=ms;nav_tick();}
int main(){
 nav_set_arrived_cb(report);
 reset();assert(nav_move_to(1800,1200,50));for(int i=0;i<2000;++i){odom.x+=3;tick();assert(nav_is_busy() && reports==0);} // >100s, actual progress
 mx=1800;tick();tick(NAV_ARRIVE_SETTLE_MS+1);assert(!nav_is_busy() && reason==0);
 reset();assert(nav_turn_to(9000));for(int i=0;i<1000;++i){head+=(i%2?-.6f:.6f);tick();assert(nav_is_busy() && reports==0);} // >50s meaningful yaw changes
 reset();assert(nav_move_to(1800,1200,50));assert(nav_turn_to(9000));assert(!nav_move_to(1900,1200,50));assert(pending_cmd==CMD_TURN && pend_target_c==9000);
 mx=1800;tick();tick(NAV_ARRIVE_SETTLE_MS+1);assert(nav_state==NAV_TURN && nav_yaw_target_c==9000);
 reset();assert(nav_move_to(1800,1200,50));mx=1800;for(int i=0;i<100;++i){head=(i%2)?5:6;tick();assert(nav_is_busy() && reports==0);} // yaw-only endgame not translation stall
 reset();assert(nav_move_to(1800,1200,50));tick(NAV_STALL_TIMEOUT_MS+1);assert(reason==2 && !nav_is_busy());
 reset();assert(nav_move_to(1800,1200,50));mx=NAV_FIELD_MIN_MM-1;tick();assert(reason==2 && !nav_is_busy());
 reset();assert(nav_move_to(1800,1200,50));send_ok=false;tick();assert(reason==2 && !nav_is_busy());
 reset();assert(nav_move_to(1800,1200,50));assert(nav_turn_to(9000));nav_disarm();tick(60000);assert(reports==0 && pending_cmd==CMD_NONE);
 puts("PASS: real NAV >100s progress continues, arrival, no queue overwrite, stall/boundary/TX safety, STOP clears");
}
