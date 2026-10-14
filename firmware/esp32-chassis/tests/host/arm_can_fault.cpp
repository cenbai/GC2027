#include "Arduino.h"
#include <cassert>
#include <cstring>
#include <cstdio>
#define ARM_CAL_AUTO_EN 0
// 臂模块已按职责拆成三个实现文件；本测试直接编源码，故按固件同一组全部包含。
#include "../../src/manip/arm_axis.cpp"
#include "../../src/manip/arm_home.cpp"
#include "../../src/manip/arm.cpp"
FakeSerial Serial;
uint32_t clock_ms=1000;
bool tx_ok=true, auto_ack=false, feedback_on_read=false;
int read_calls=0, speed_calls=0, stop_calls=0, reads_by_axis[2]={};
uint32_t millis(){return clock_ms;}
void delay(uint32_t ms){clock_ms+=ms;}
void arm_vis_tick(){}
void arm_vis_abort(){}
bool arm_vis_active(){return false;}
// 连续扫描状态机（arm_tick 会推进它）：本测试只关心轴级闭环，桩掉即可。
void arm_scan_tick(){}
void arm_scan_abort(){}
bool arm_scan_active(){return false;}
float servo_get_deg(servo_id_t){return 180;}
// 桩复刻真驱动的"越量程拒绝"：arm_rot_set_deg 只负责软件上限（230°），
// 下端与映射量程（0..ARM_ROT_MAX_DEG）仍由 servo_set_deg 把关，两边责任要分清。
int servo_set_calls=0; float servo_set_last=-1.0f;
bool servo_set_deg(servo_id_t,float deg){
 if(deg<ARM_ROT_MIN_DEG||deg>ARM_ROT_MAX_DEG) return false;
 ++servo_set_calls;servo_set_last=deg;return true;}
bool servo_busy(servo_id_t){return false;}
float servo_quantized_deg(servo_id_t,float deg){return deg;}
// arm_release（维护态失能）依赖的桩：本测试不验证失能通道。
bool servo_release(bool){return true;}
bool mecanum_enable(){return true;}
bool zdt_send_command(zdt_addr_t,uint8_t,const uint8_t*,uint16_t){return tx_ok;}
bool zdt_read_position(zdt_addr_t addr){
 ++read_calls;++reads_by_axis[addr==ARM_ZDT_ADDR_LIFT?0:1];
 if(feedback_on_read){++clock_ms;servo_note_pos(axis_of(addr));}
 return tx_ok;
}
bool zdt_read_motor_status(zdt_addr_t){return tx_ok;}
bool zdt_read_heartbeat_timeout(zdt_addr_t){return tx_ok;}
bool zdt_set_heartbeat_timeout(zdt_addr_t,uint32_t,bool){return tx_ok;}
bool zdt_zero_current_position(zdt_addr_t){return tx_ok;}
bool zdt_clear_fault(zdt_addr_t){return tx_ok;}
bool zdt_read_system_state(zdt_addr_t){return tx_ok;}
bool zdt_set_speed(zdt_addr_t,zdt_direction_t,uint16_t,uint8_t,bool){++speed_calls;return tx_ok;}
bool zdt_stop(zdt_addr_t addr,bool){
 ++stop_calls;
 if(tx_ok && auto_ack){zdt_event_t e={};e.type=ZDT_EVENT_ACK;e.addr=addr;e.function=0xFE;arm_handle_zdt_event(&e);}
 return tx_ok;
}
void reset(){
 reads_by_axis[0]=reads_by_axis[1]=0;clock_ms+=1000;tx_ok=true;auto_ack=false;feedback_on_read=false;read_calls=speed_calls=stop_calls=0;s_calibrated=true;
 for(int i=0;i<ARM_AXIS_COUNT;++i){s_srv[i]={};s_stop[i]={};s_feedback_ms[i].store(clock_ms);s_stop_ack[i].store(0);s_motor_fault[i].store(false);s_ax[i].pos=10000;s_ax[i].present=true;s_ax[i].fail=false;s_ax[i].moving=false;s_ax[i].last_resp_ms=clock_ms;}
}
void tick(){clock_ms+=20;arm_servo_tick();}
void ack(int axis,uint8_t function=0xFE){zdt_event_t e={};e.type=ZDT_EVENT_ACK;e.addr=s_ax[axis].addr;e.function=function;arm_handle_zdt_event(&e);}
int main(){
 assert(arm_feedback_age_ms(100,101)==0);assert(arm_feedback_age_ms(121,0)==121);assert(arm_feedback_age_ms(10,0xfffffff0u)==26);
 reset();feedback_on_read=true;assert(arm_move(ARM_AXIS_EXTEND,20000,40));tick();assert(!arm_axis_failed(ARM_AXIS_EXTEND)); // RX timestamp after tick now
 reset();assert(arm_move(ARM_AXIS_LIFT,20000,40));assert(arm_move(ARM_AXIS_EXTEND,20000,40));
 clock_ms+=121;arm_servo_tick();assert(s_ax[0].fail && s_stop[0].pending && s_stop[1].pending);assert(!s_srv[0].active && !s_srv[1].active); // stale protects both
 reset();assert(arm_move(ARM_AXIS_EXTEND,20000,40));tx_ok=false;feedback_on_read=true;tick();assert(s_ax[1].fail && s_stop[1].pending);
 assert(!arm_move(ARM_AXIS_EXTEND,21000,40));assert(!arm_servo_velocity(ARM_AXIS_EXTEND,2));assert(!arm_home(ARM_AXIS_EXTEND));assert(arm_axis_busy(ARM_AXIS_EXTEND));
 const int before=stop_calls;tick();assert(stop_calls>before && s_stop[1].pending);tx_ok=true;tick();assert(s_stop[1].pending); // queued != ACK
 ack(1,0xF6);tick();assert(s_stop[1].pending);ack(1);tick();assert(!s_stop[1].pending && !arm_axis_busy(ARM_AXIS_EXTEND));
 reset();tx_ok=false;assert(!arm_stop_axis(ARM_AXIS_LIFT));assert(arm_is_busy());
 const int reads=reads_by_axis[0];clock_ms+=200;arm_tick();assert(s_stop[0].pending && reads_by_axis[0]==reads); // ordinary polling suppressed for pending axis
 tx_ok=true;auto_ack=true;tick();tick();assert(!s_stop[0].pending);
 reset();assert(arm_move(ARM_AXIS_EXTEND,20000,40));zdt_event_t fault={};fault.type=ZDT_EVENT_MOTOR_STATUS;fault.addr=s_ax[1].addr;fault.value.flags=0x08;
 arm_handle_zdt_event(&fault);assert(stop_calls==0);tick();assert(s_ax[1].fail && stop_calls>0); // RX never blocks TX
 reset();assert(arm_servo_velocity(ARM_AXIS_EXTEND,2));tx_ok=false;arm_servo_release(ARM_AXIS_EXTEND);assert(s_stop[1].pending && arm_axis_busy(ARM_AXIS_EXTEND));
 reset();tx_ok=false;assert(!arm_move(ARM_AXIS_EXTEND,10000,40));assert(s_ax[1].fail && s_stop[1].pending);
 reset();feedback_on_read=true;assert(arm_move(ARM_AXIS_EXTEND,20000,40));
 s_srv[1].start_ms=clock_ms-60001;s_ax[1].pos=11000;tick();assert(s_srv[1].active && !s_ax[1].fail);
 reset();feedback_on_read=true;assert(arm_move(ARM_AXIS_EXTEND,20000,40));tick();clock_ms+=901;arm_servo_tick();assert(s_ax[1].fail && s_stop[1].pending); // fresh feedback but no physical progress still stops
 reset();feedback_on_read=true;assert(arm_servo_velocity(ARM_AXIS_EXTEND,2));clock_ms+=301;arm_servo_tick();assert(!s_srv[1].active); // command TTL retained
 // ── 转臂软件上限 ARM_ROT_SOFT_MAX_DEG（2026-10-14 定案 230°）──────────────
 // 上限的语义是"准不准许驱动到"，与映射量程 ARM_ROT_MAX_DEG(270°) 分离：
 // 上端点本身必须放行（=230.0 允许），越界与 NaN 一律拒绝且**不得抵达 servo_set_deg**。
 reset();servo_set_calls=0;
 assert(arm_rot_set_deg(ARM_ROT_SOFT_MAX_DEG) && servo_set_calls==1 && servo_set_last==ARM_ROT_SOFT_MAX_DEG);
 assert(!arm_rot_set_deg(ARM_ROT_SOFT_MAX_DEG+0.1f) && servo_set_calls==1);
 assert(!arm_rot_set_deg(240.0f) && servo_set_calls==1);
 assert(!arm_rot_set_deg(270.0f) && servo_set_calls==1);          // 旧量程上端已被软上限挡住
 volatile float vzero=0.0f; const float nan_deg=vzero/vzero;      // 运行期造 NaN，避免常量折叠告警
 assert(!arm_rot_set_deg(nan_deg) && servo_set_calls==1);         // NaN 不得漏到脉宽换算
 assert(!arm_rot_set_deg(-1.0f) && servo_set_calls==1);
 assert(arm_rot_set_deg(0.0f) && servo_set_calls==2);             // 下端不受影响
 reset();s_calibrated=false;servo_set_calls=0;
 assert(!arm_rot_set_deg(100.0f) && servo_set_calls==0);          // 未校准仍然先拒，与上限无关
 puts("PASS: real arm feedback race/stale protection/paired stop/TX rejection/retry until ACK/motion gate/RX nonblocking/rot soft cap");
}
