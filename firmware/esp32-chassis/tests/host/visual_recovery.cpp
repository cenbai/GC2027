#include "Arduino.h"
#include <cassert>
#include <cmath>
#include <cstring>
#include <cstdio>
#include <utility>
#include <initializer_list>
// align 已按职责拆成四个实现文件；本测试直接编源码，故按固件同一组全部包含。
// 运动下发统一经 ctrl：本测试桩掉 ctrl（保留"命令被拒/越界拒绝"的真实语义），
// 于是 align 的控制律与判据被逐条验证，而器件边界不在本测试范围内。
#include "../../src/manip/arm/getring/align/align_core.cpp"
#include "../../src/manip/arm/getring/align/align_coarse.cpp"
#include "../../src/manip/arm/getring/align/align_fine.cpp"
#include "../../src/manip/arm/getring/align/align.cpp"
FakeSerial Serial;
uint32_t clock_ms = 1000, received_ms = 0;
arm_cam_stats_t cam = {};
int32_t positions[2] = {};
float speeds[2] = {};
bool busy[2] = {}, failed[2] = {}, calibrated = true, present = true, reject = false;
float angle = 0;
int rot_calls = 0, stop_calls = 0;
uint32_t millis() { return clock_ms; }
// ── ctrl 桩：只保留 align 需要的入口，语义与真 ctrl 一致
bool ctrl_is_calibrated() { return calibrated; }
bool ctrl_is_present() { return present; }
bool ctrl_is_busy() { return busy[0] || busy[1]; }
bool ctrl_axis_busy(uint8_t a) { return busy[a]; }
bool ctrl_axis_failed(uint8_t a) { return failed[a]; }
bool ctrl_axis_present(uint8_t) { return present; }
int32_t ctrl_axis_counts(uint8_t a) { return positions[a]; }
bool rot_busy=false;
bool ctrl_rotate_busy() { return rot_busy; }
float ctrl_rotate_command_deg() { return angle; }
float ctrl_rotate_quantized_deg(float deg) { return (std::round((500+deg/270*2000)/20000*16383)/16383*20000-500)*270/2000; }
bool ctrl_rotate_to_deg(float v) { angle=v; ++rot_calls; return !reject; }
// 单轴 mm 绝对目标：counts 语义与 device 一致（升降增大=下降、伸缩增大=回缩）。
static int32_t to_counts(uint8_t a, float mm) {
  // 与 device 的真实换算一致：lroundf（截断会让 counts→mm→counts 往返少 1）
  return (int32_t)lroundf(mm * (a==ARM_AXIS_LIFT ? ARM_LIFT_COUNTS_PER_MM : ARM_EXTEND_COUNTS_PER_MM));
}
int lower_calls=0;
bool ctrl_lower_to_mm(float mm) { if(reject) return false; ++lower_calls; positions[0]=to_counts(0,mm); return true; }
bool ctrl_retract_to_mm(float mm) { if(reject) return false; positions[1]=to_counts(1,mm); return true; }
bool ctrl_lower_velocity(float v) { if(reject) return false; speeds[0]=v; return true; }
bool ctrl_retract_velocity(float v) { if(reject) return false; speeds[1]=v; return true; }
void ctrl_release_lower_velocity(void) { speeds[0]=0; }
void ctrl_release_retract_velocity(void) { speeds[1]=0; }
void ctrl_release_velocities(void) { speeds[0]=speeds[1]=0; }
bool ctrl_stop(void) { ++stop_calls; busy[0]=busy[1]=false; speeds[0]=speeds[1]=0; return true; }
bool cap_reject=false; int cap_calls=0;
bool arm_cam_set_capture_mode(uint8_t mode) { ++cap_calls; cam.last_cap_mode=mode; return !cap_reject; }
const arm_cam_stats_t* arm_cam_stats() { return &cam; }
bool arm_cam_vision_ready(uint32_t ttl) { return cam.vision && clock_ms-received_ms<=ttl; }
static uint32_t fake_pop_id=0;
void arm_cam_clear_queue(){fake_pop_id=cam.vision;}
bool arm_cam_pop(arm_cam_item_t* out,uint8_t* n,uint32_t* age,uint32_t* id){
 if(fake_pop_id==cam.vision)return false;fake_pop_id=cam.vision;*id=cam.vision;
 *n=cam.n_items;*age=clock_ms-received_ms;memcpy(out,cam.items,cam.n_items*sizeof(*out));return true;
}
bool arm_cam_latest(arm_cam_item_t* out,uint8_t* n,uint32_t* age) {
 if(!cam.vision) return false; *n=cam.n_items; *age=clock_ms-received_ms;
 memcpy(out,cam.items,cam.n_items*sizeof(*out)); return true;
}
void reset() {
 memset(&s,0,sizeof(s)); memset(&s_pub,0,sizeof(s_pub)); memset(&cam,0,sizeof(cam));
 positions[0]=positions[1]=0; speeds[0]=speeds[1]=0; busy[0]=busy[1]=false;
 failed[0]=failed[1]=false; calibrated=present=true; reject=false; angle=0;
 rot_calls=stop_calls=cap_calls=lower_calls=0;cap_reject=false;rot_busy=false; fake_pop_id=0;clock_ms+=1000;
}
arm_cam_item_t ring(int x=130,int y=155,int w=220,uint8_t flags=ARM_CAM_IF_VALID,int score=95) {
 arm_cam_item_t t={}; t.cu_px=x; t.cv_px=y; t.w_px=t.h_px=w; t.flags=flags; t.score_pct=score; return t;
}
void frame(arm_cam_item_t t,int n=1) {
 cam.n_items=n; cam.items[0]=t; if(n>1) cam.items[1]=ring(300,80,40,ARM_CAM_IF_VALID|ARM_CAM_IF_BOX_AT_EDGE,20);
 ++cam.vision; received_ms=clock_ms;
}
void frame_pair(arm_cam_item_t a,arm_cam_item_t b) { cam.n_items=2; cam.items[0]=a; cam.items[1]=b; ++cam.vision; received_ms=clock_ms; }
void tick(int dt=30) { clock_ms+=dt; align_tick(); }
void state(uint8_t st) { s.state=st; s.psi_deg=angle=180; s.t0=s.t_state=s.last_target_ms=s.stream_retry_ms=clock_ms; s.last_tick=0; }
int main() {
 // 曾被6次/60次/4次像素无改善截断的路径：第7次及之后仍允许修正。
 reset();state(ALIGN_FINE);s.scale_ready=true;s.fine_b_est=ARM_VIS_PSI_BACKLASH_DEG;
 s.iters=255;s.fine_stall=4;s.fine_scan_dir=1;s.fine_mu_prev=-4.8f;
 for(int step=0;step<9;++step){
   const int before=rot_calls;
   for(int i=0;i<45 && rot_calls==before;++i){frame(ring(125,155,255));tick(20);}
   assert(s.state==ALIGN_FINE && rot_calls==before+1 && s.iters==255);
 }
 // 超过原次数门后恢复居中，仍须完整终验才能DONE。
 for(int i=0;i<90 && s.state!=ALIGN_DONE;++i){frame(ring(130,155,255));tick(20);}
 assert(s.state==ALIGN_DONE && s.reason==ALIGN_R_OK);
 // 复现本次最终mu=+2.60：必须发下一条修正，不能因第6次结束或假装成功。
 reset();state(ALIGN_FINE);s.scale_ready=true;s.fine_b_est=1.1f;s.iters=60;
 for(int i=0;i<45 && rot_calls==0;++i){auto t=ring(132,155,255);t.cu_px=ARM_VIS_CX_PX+2.60f;frame(t);tick(20);}
 assert(rot_calls==1 && s.state==ALIGN_FINE);
 // 预置停止残差重修超过2次继续，最终仍可进入获取；不改目标，不重新校准。
 reset();state(ALIGN_PRESET);s.preset_step=3;
 for(int i=0;i<5;++i){positions[0]=ARM_LIFT_GROUND_CONTACT_COUNTS+1000;positions[1]=ARM_VIS_D_PRESET_COUNTS;tick(100);assert(s.state==ALIGN_PRESET);}
 assert(s.preset_retries==5);tick(100);assert(s.state==ALIGN_ACQUIRE);
 // 首次抓帧TX失败不立即结束；随后模式可重发。
 reset();state(ALIGN_PRESET);s.preset_step=3;positions[0]=ARM_LIFT_GROUND_CONTACT_COUNTS;positions[1]=ARM_VIS_D_PRESET_COUNTS;
 cap_reject=true;tick(100);assert(s.state==ALIGN_ACQUIRE);cap_reject=false;
 const int failed_cap_calls=cap_calls;tick(700);assert(cap_calls==failed_cap_calls+1 && s.state==ALIGN_ACQUIRE);
 // 缺帧超过3秒仍停住等恢复；700ms节流防止四拍耗尽重试次数。
 reset();state(ALIGN_ACQUIRE);
 for(int i=0;i<200;++i){tick(20);assert(s.state==ALIGN_ACQUIRE && speeds[0]==0 && speeds[1]==0);}
 assert(cap_calls>=2 && cap_calls<=4 && s.stream_wd_n>=1 && s.stream_wd_phase<=1);
 frame(ring());tick(20);assert(s.state==ALIGN_SELECT);
 // 目标关联丢失超3秒不盲换环；原目标回归后继续。
 reset();state(ALIGN_RANGE);frame(ring(130,155,160));tick();
 for(int i=0;i<120;++i){frame(ring(300,155,160));tick(30);assert(s.state==ALIGN_RANGE && s.cu==130 && speeds[0]==0);}
 frame(ring(130,155,160));tick();assert(s.state==ALIGN_RANGE && speeds[0]>0);
 // 小角度没有2px视觉响应不作为电机故障；仍保留观察等待。
 reset();state(ALIGN_FINE);s.psi_pending=true;s.psi_ms=clock_ms;s.psi_seen=false;
 clock_ms+=ARM_VIS_PSI_RESPONSE_TIMEOUT_MS+1;rot_busy=true;assert(!psi_ready(clock_ms) && s.psi_pending);
 rot_busy=false;assert(psi_ready(clock_ms));assert(s.state==ALIGN_FINE);
 // 异常框超过12秒/60秒/1小时仍停止等待，恢复后完成。
 reset();state(ALIGN_FINE);s.scale_ready=true;const auto t0=s.t0;
 for(int i=0;i<120;++i){auto t=ring();t.h_px=160;frame(t);tick(30);assert(s.state==ALIGN_FINE && speeds[0]==0 && speeds[1]==0);}
 assert(s.t0==t0);
 for(uint32_t elapsed : {12001u,60001u,3600000u}) {clock_ms=s.t0+elapsed;auto t=ring();t.h_px=160;frame(t);align_tick();assert(align_busy() && speeds[0]==0 && speeds[1]==0);}
 for(int i=0;i<90 && s.state!=ALIGN_DONE;++i){frame(ring(130,155,255));tick(20);}
 assert(s.state==ALIGN_DONE && s.reason==ALIGN_R_OK);
 reset();state(ALIGN_FINE);s.scale_ready=true;s.fine_b_est=1.1f;clock_ms=s.t0+60001;
 for(int i=0;i<50 && rot_calls==0;++i){frame(ring(134,155,255));tick(20);}
 assert(rot_calls>0 && s.state==ALIGN_FINE);
 reset();state(ALIGN_ACQUIRE);clock_ms=s.t0+3600000;align_tick();assert(align_busy() && speeds[0]==0 && speeds[1]==0);
 frame(ring());tick();assert(s.state==ALIGN_SELECT);
 // 硬保护不得被恢复逻辑吞掉：离线、轴故障、目标越界、命令拒绝、人工中止。
 reset();state(ALIGN_FINE);present=false;tick();assert(s.state==ALIGN_FAIL && s.reason==ALIGN_R_OFFLINE);
 reset();state(ALIGN_FINE);failed[0]=true;tick();assert(s.state==ALIGN_FAIL && s.reason==ALIGN_R_MOVE_FAIL);
 reset();state(ALIGN_FINE);assert(!command_psi(300,true,true));assert(s.state==ALIGN_FAIL && rot_calls==0);
 puts("PASS: >6 corrections/255 telemetry/>2 preset retries/no-frame retry pacing/target recovery/response wait/no elapsed deadline/hard safety");
 reset(); calibrated=false; assert(!align_start_rotate(-1.0f)); assert(rot_calls==0);
 reset(); positions[0]=-100; positions[1]=0; assert(align_start_rotate(-1.0f));
 for(int i=0;i<10 && s.state==ALIGN_PRESET;i++) tick(200);
 assert(s.state==ALIGN_ACQUIRE && positions[0]==ARM_LIFT_GROUND_CONTACT_COUNTS && positions[1]==ARM_VIS_D_PRESET_COUNTS && angle==ARM_VIS_PSI_TARGET_DEG);
 assert(cam.last_cap_mode==ARM_CAP_PERIODIC);
 reset(); state(ALIGN_RANGE); frame(ring(130,155,150),2); tick();
 assert(s.state!=ALIGN_FINE && speeds[0]>0 && rot_calls==0);
 // 第二个环必须"尺寸相当"：低位剔除小环会把两个方向都小15px以上的检出剔掉（见下一条）。
 for (int w=160; w<=225; w+=5) { frame_pair(ring(130,155,w),ring(60,60,w)); tick(); }
 assert(s.state==ALIGN_EXCLUSIVE && speeds[0]>0);
 // 低位剔除小环：本帧最大框已到测量尺度，第二检出(40px)两个方向都小>15px ⇒ 剔除，计数=1。
 reset(); state(ALIGN_RANGE); frame(ring(130,155,225),2); tick(); assert(s.state==ALIGN_FINE);
 frame(ring(130,155,225)); tick(); assert(s.state==ALIGN_FINE && speeds[0]==0);
 for(int i=0;i<60 && s.state==ALIGN_FINE;i++){frame(ring(130,155,224));tick(30);} // 24样本/600ms窗口
 assert(s.state==ALIGN_SETTLE); tick(450); assert(s.state!=ALIGN_DONE && s.hold==0);
 for(int i=0;i<60 && s.state!=ALIGN_DONE;i++) {frame(ring(130,155,224));tick(30);}
 assert(s.state==ALIGN_DONE && s_pub.state==ALIGN_DONE);
 reset(); state(ALIGN_EXCLUSIVE); frame(ring(),0); tick(); assert(s.state!=ALIGN_FINE && speeds[0]==0);
 // 多环在"已降到上限"时才失败；单帧闪烁先停轴等下一帧（2026-10-11 改），持续ALIGN_MULTI_HOLD_MS才判。
 reset(); state(ALIGN_RANGE); frame_pair(ring(130,155,230),ring(60,60,230)); tick();
 for(int i=0;i<20 && s.state!=ALIGN_FAIL;i++){frame_pair(ring(130,155,230),ring(60,60,230));tick(50);}
 assert(s.state!=ALIGN_FAIL && speeds[0]==0); // 多环边界保持停止，等恢复
 for(int i=0;i<20;i++){frame(ring(130,155,255));tick(30);}
 assert(s.state!=ALIGN_FAIL);
 reset(); state(ALIGN_FINE);
 for(int i=0;i<40 && rot_calls==0;i++){frame(ring(134,155,220));tick(30);} // 24样本/600ms窗口
 assert(rot_calls==1 && angle<180.0f); // 单向扫描：u>0 ⇒ 只减角一条，不做高侧预置（预置换向会跳13px）
 {int rc0=rot_calls; for(int i=0;i<5;i++){frame(ring(134,155,220));tick(30);} assert(rot_calls==rc0);} // 观测期不重发
 // 正向精修也只发一条实际位移命令，250ms 之后不得再发零位移预置命令。
 reset(); state(ALIGN_FINE); assert(begin_approach(180.8f));
 assert(rot_calls==1 && s.approach_phase==0 && s.psi_pending);
 clock_ms+=ARM_VIS_PSI_OBSERVE_MS-1; assert(!psi_ready(clock_ms));
 ++clock_ms; assert(psi_ready(clock_ms) && rot_calls==1 && !s.psi_pending);
 // 重放 t493_6 的误判：|u|未改善，但 -2.75→+3.35px 越零，机构确实移动。
 reset(); state(ALIGN_FINE); s.scale_ready=true; s.fine_stall=3;
 s.fine_scan_dir=1; s.fine_mu_prev=-2.75f; s.fine_horiz_u0=2.75f;
 s.fine_step_mu=-2.75f; s.fine_horiz_pending=true; s.quiet_ms=clock_ms-500;
 for(int i=0;i<40 && rot_calls==0 && s.state!=ALIGN_FAIL;i++){
     frame(ring(133,155,255));tick(30);
 }
 assert(s.state==ALIGN_FINE && s.fine_stall==0 && rot_calls==1);
 reset(); state(ALIGN_RANGE); frame(ring(130,150,160)); tick();
 frame(ring(300,150,160)); tick(); assert(s.cu==130 && speeds[0]==0); // 不换目标
 reset(); state(ALIGN_RANGE); frame(ring(130,155,160)); tick(); assert(speeds[0]>0);
 tick(250); assert(speeds[0]==0); // 过期停车
 reset(); state(ALIGN_PRESET); busy[0]=true; align_abort(); assert(stop_calls==1 && !busy[0] && s_pub.state==ALIGN_FAIL);
 reset(); state(ALIGN_RANGE); reject=true; frame(ring(130,155,160)); tick(); assert(s.state==ALIGN_FAIL);
 reset(); state(ALIGN_SETTLE); s.hold=4; s.t_state=clock_ms-500;
 frame(ring()); frame(ring()); tick(); assert(s.state!=ALIGN_DONE && s.hold==0); //批量跨帧重新稳定窗
 reset(); state(ALIGN_RANGE); frame(ring(130,155,240)); tick(); assert(s.state==ALIGN_FINE && speeds[0]==0);
 reset(); state(ALIGN_COARSE); frame(ring(130,155,220,ARM_CAM_IF_VALID|ARM_CAM_IF_BOX_AT_EDGE));
 tick(); assert(s.state==ALIGN_RANGE); // 单bit3近边预警不误挡正常形状
 reset(); state(ALIGN_FINE); s.scale_ready=true; frame(ring(130,155,218)); tick();
 assert(s.state==ALIGN_FINE && speeds[0]==0); // 高度建立后框宽量化变化不追升降
 // 四边中心即使达标也先恢复视野，禁止DONE。
 auto clipped = [](int x,int y,int w,int h,uint8_t side) {
     auto t=ring(x,y,w,ARM_CAM_IF_VALID|ARM_CAM_IF_BOX_AT_EDGE|side); t.h_px=h; return t;
 };
 reset(); state(ALIGN_SETTLE); s.scale_ready=true; s.hold=4;
 frame(clipped(130,155,100,220,ARM_CAM_IF_EDGE_RIGHT)); tick();
 assert(s.state==ALIGN_COARSE && angle<180 && speeds[0]==0 && !s.scale_ready);
 frame(clipped(130,155,100,220,ARM_CAM_IF_EDGE_RIGHT)); tick(); assert(rot_calls==1);
 reset(); state(ALIGN_FINE);frame(clipped(130,155,100,220,ARM_CAM_IF_EDGE_LEFT));tick();
 assert(s.state==ALIGN_COARSE && angle>180 && speeds[0]==0);
 reset(); state(ALIGN_FINE);frame(clipped(130,155,220,100,ARM_CAM_IF_EDGE_TOP));tick();
 assert(s.state==ALIGN_COARSE && speeds[1]<0 && rot_calls==0 && speeds[0]==0);
 reset(); state(ALIGN_SETTLE);frame(clipped(130,155,220,100,ARM_CAM_IF_EDGE_BOTTOM));tick();
 assert(s.state==ALIGN_COARSE && speeds[1]>0 && rot_calls==0);
 // 角落改"纵向优先"：伸缩位移会显著推歪 u（t100 实测 d 走30mm 让 u 漂 15..30px），
 // 先把纵向做完再转臂，避免两边互相追。故此处期望动伸缩、不动转臂。
 // 形状合格(100x100)+尺寸合格的框现在直接算完整环、不再走回收（用户口径），
 // 所以这里用形状不合格(100x220)的框来测"角落纵向优先"。
 reset(); state(ALIGN_RANGE);frame(clipped(270,270,100,220,ARM_CAM_IF_EDGE_RIGHT|ARM_CAM_IF_EDGE_BOTTOM));tick();
 assert(rot_calls==0 && speeds[1]!=0);
 reset(); state(ALIGN_FINE);frame(clipped(130,155,220,220,ARM_CAM_IF_EDGE_LEFT|ARM_CAM_IF_EDGE_RIGHT));tick();
 assert(s.state!=ALIGN_FAIL && rot_calls==0 && speeds[1]==0);
 reset(); state(ALIGN_COARSE); frame(clipped(270,155,100,220,0));tick();
 assert(angle<180);
 reset(); state(ALIGN_SETTLE); s.scale_ready=true;s.hold=4;auto rectangle=ring();rectangle.h_px=110;frame(rectangle);tick();
 assert(s.state==ALIGN_SETTLE && s.hold==0 && speeds[0]==0 && speeds[1]==0);
 reset(); state(ALIGN_SETTLE);s.scale_ready=true;s.hold=4;frame(ring(130,155,40));tick();
 assert(s.state!=ALIGN_DONE && !single_large());
 reset();state(ALIGN_RANGE); auto tall=ring();tall.h_px=240;frame(tall);tick();assert(s.state==ALIGN_FINE && speeds[0]==0);
 reset();state(ALIGN_COARSE); frame(clipped(270,155,100,220,ARM_CAM_IF_EDGE_RIGHT));tick();
 frame(ring(245,155,220));tick();assert(s.cu==245 && s.w_px==220);
 reset(); state(ALIGN_FINE);s.scale_ready=true;auto normal=ring();normal.h_px=200;frame(normal);tick();assert(single_large());
 reset(); state(ALIGN_SETTLE);s.scale_ready=true;auto too_flat=ring();too_flat.h_px=180;frame(too_flat);tick();assert(s.state!=ALIGN_DONE && speeds[0]==0 && speeds[1]==0);
 // 形状合格的方框现在直接算完整环（用户口径），回收只服务"不合格框"；
 // 故这几条改用形状不合格(100x220)的框来测"源端漏报时几何仍识别方向"。
 reset(); state(ALIGN_FINE);frame(clipped(270,155,100,220,0));tick();assert(s.state==ALIGN_COARSE && angle<180);
 reset(); state(ALIGN_FINE);frame(clipped(50,155,100,220,0));tick();assert(s.state==ALIGN_COARSE && angle>180);
 reset(); state(ALIGN_FINE);frame(clipped(130,50,100,220,0));tick();assert(speeds[1]<0);
 reset(); state(ALIGN_FINE);frame(clipped(130,270,100,220,0));tick();assert(speeds[1]>0);
 // 当前真实框：旧bit3左近边，长宽接近相等，当前参考误差达标应能验收。
 for (auto dims : {std::pair<int,int>{255,250}, {255,250}, {252,252}, {255,251}}) {
   reset(); state(ALIGN_SETTLE);s.scale_ready=true;
   auto current=ring(130,155,dims.first,ARM_CAM_IF_VALID|ARM_CAM_IF_BOX_AT_EDGE|ARM_CAM_IF_EDGE_LEFT);current.h_px=dims.second;
   for(int i=0;i<90 && s.state!=ALIGN_DONE;i++){frame(current);tick(30);} // 需先过FINE窗口再进SETTLE
   assert(s.state==ALIGN_DONE && rot_calls==0 && speeds[0]==0 && speeds[1]==0);
 }
 // 方形完整框贴边**不再**恢复（用户 2026-10-11 口径：形状+尺寸合格就是完整环；
 // 参考点在129.65偏左，框宽254时正确对中的左距本来就只有2.15px，贴边不是缺陷）。
 reset();state(ALIGN_FINE);auto hard=ring(110,155,220);frame(hard);tick();assert(rot_calls==0 && s.state!=ALIGN_COARSE);
 reset();state(ALIGN_FINE); auto near_bad=ring(52,155,100,ARM_CAM_IF_VALID|ARM_CAM_IF_BOX_AT_EDGE);near_bad.h_px=220;frame(near_bad);tick();assert(angle>180); // 距边2px但半环长方形必须恢复
 reset();state(ALIGN_RANGE);auto current_range=ring(130,155,255,ARM_CAM_IF_VALID|ARM_CAM_IF_BOX_AT_EDGE);current_range.h_px=251;frame(current_range);tick();assert(s.state==ALIGN_FINE && speeds[0]==0 && rot_calls==0);
 // 参数网格：近边半环长方形一律不能因中心或scale_ready通过，恢复中必须停升降。
 for(int w=60;w<=255;w+=15) for(int h=60;h<=255;h+=15) {
   if((float)(w>h?w:h)/(float)(w<h?w:h)<1.5f)continue;
   for(uint8_t side : {ARM_CAM_IF_EDGE_LEFT,ARM_CAM_IF_EDGE_RIGHT,ARM_CAM_IF_EDGE_TOP,ARM_CAM_IF_EDGE_BOTTOM}) {
     reset();state(ALIGN_SETTLE);s.scale_ready=true;s.hold=4;
     auto partial=ring(130,155,w,ARM_CAM_IF_VALID|ARM_CAM_IF_BOX_AT_EDGE|side);partial.h_px=h;
     frame(partial);tick();assert(s.state!=ALIGN_DONE && !single_large() && speeds[0]==0);
   }
 }
 reset();state(ALIGN_FINE);auto invalid_shape=ring();invalid_shape.h_px=160;
 for(int i=0;i<110 && s.state!=ALIGN_FAIL;i++){frame(invalid_shape);tick();}
 assert(s.state!=ALIGN_FAIL && speeds[0]==0 && speeds[1]==0);
 reset();state(ALIGN_RANGE);frame(ring(135,165,129));tick();
 auto bogus=ring(170,200,160);bogus.h_px=210;frame(bogus);tick();assert(s.w_px==129 && s.cu==135 && speeds[0]==0);
 frame(ring(135,165,126));tick();assert(s.w_px==126 && s.cu==135);
 // 单个离群帧不踢回；反复越带已无法验收时重启精修，不能在 SETTLE 空耗数秒。
 reset();state(ALIGN_SETTLE);s.scale_ready=true;s.fine_scan_dir=-1;s.psi_run=-1;
 for(int i=0;i<35 && s.state==ALIGN_SETTLE;i++){
   frame(ring(i%2 ? 127 : 130,155,255));tick(30);
 }
 assert(s.state==ALIGN_FINE && s.fine_scan_dir==0 && s.psi_run==0 && rot_calls==0);
 // 静止达标轨迹依然按五个独立新帧和 250ms 终态窗放行。
 reset();state(ALIGN_SETTLE);s.scale_ready=true;s.fine_margin_ok=true;
 for(int i=0;i<30 && s.state!=ALIGN_DONE;i++){frame(ring(130,155,255));tick(30);}
 assert(s.state==ALIGN_DONE && rot_calls==0);
 // ── 交接启动 + 唯一裁切大环：必须能锁住（实测 2026-10-13 人工偏移后 ψ140° 空转 118s）──
 // 唯一候选 255×119（宽高比 2.14 > 完整框门 1.15）被判“半环”，而交接只认完整框
 // ⇒ best<0 ⇒ read_target 永远 false、ACQUIRE 空转。裁切框中心偏但方向不偏，
 // 必须先锁住交给粗段拉回画面，进框后再升级为完整框。
 reset();state(ALIGN_ACQUIRE);s.handoff=true;s.handoff_full_locked=false;
 arm_cam_item_t half=ring(128,60,255,ARM_CAM_IF_VALID|ARM_CAM_IF_EDGE_TOP,97);
 half.h_px=119;
 for(int i=0;i<80 && !s.have_target;i++){frame(half);tick(20);}
 assert(s.have_target);        // 不再空转
 assert(s.target_edge);        // 仍按贴边目标对待：不允许拿截断中心精修
 // 对照：同帧存在两个候选时，仍然只认完整框 —— 不许在交接角锁错环。
 reset();state(ALIGN_ACQUIRE);s.handoff=true;s.handoff_full_locked=false;
 for(int i=0;i<80 && !s.have_target;i++){
   frame_pair(half,ring(300,80,60,ARM_CAM_IF_VALID|ARM_CAM_IF_EDGE_RIGHT,90));tick(20);
 }
 assert(!s.have_target);
 // 扫描结束在深位，目标角跨环大摆：必须先抬升并等升降停稳才发转臂命令。
 reset(); positions[ARM_AXIS_LIFT]=ARM_LIFT_GROUND_CONTACT_COUNTS;
 angle=210.0f; assert(align_start_at(140.0f,11641)); tick(100);
 assert(s.preset_swing && lower_calls==1 && positions[0]==ARM_LIFT_STOW_PULSES && rot_calls==0);
 busy[0]=true;tick(100);assert(rot_calls==0);
 busy[0]=false;tick(100);assert(rot_calls==1);
 // 已在深位但只做小角局部对中则不强行上抬（保留视觉微调性能）。
 reset(); positions[ARM_AXIS_LIFT]=ARM_LIFT_GROUND_CONTACT_COUNTS;
 angle=175.0f; assert(align_start_at(172.2f,11641));tick(100);
 assert(!s.preset_swing && lower_calls==0);
 // ── 交接带半径启动：扫描在某半径上看见环，对中必须在同半径起来 ──
 // 实机（2026-10-13）ψ210° 的环在示教 d=38072 下 ACQUIRE 环=0 锁不上，
 // 而扫描是在 d=11641 发现它的 —— 半径不带过来，环就丢了。
 reset(); positions[ARM_AXIS_LIFT]=240000; positions[ARM_AXIS_EXTEND]=1000;
 assert(align_start_at(210.0f,11641)); for(int i=0;i<10;i++) tick(50);
 assert(positions[ARM_AXIS_EXTEND]==11641);          // 预置走到指定半径
 // d<=0 = 保持当前半径：不许发伸缩命令，就地起对中。
 reset(); positions[ARM_AXIS_LIFT]=240000; positions[ARM_AXIS_EXTEND]=7777;
 assert(align_start_at(210.0f,0)); for(int i=0;i<10;i++) tick(50);
 assert(positions[ARM_AXIS_EXTEND]==7777 && align_busy());
 // 原入口行为不变：不带半径 ⇒ 预置仍走示教 d。
 reset(); positions[ARM_AXIS_LIFT]=240000; positions[ARM_AXIS_EXTEND]=1000;
 assert(align_start_rotate(-1.0f)); for(int i=0;i<10;i++) tick(50);
 assert(positions[ARM_AXIS_EXTEND]==(int32_t)ARM_VIS_D_PRESET_COUNTS);
 puts("PASS: calibration/preset/stage order/multi-ring/zero-ring/new-frame hold/precision/no-retarget/stale/abort/rejection/settle-rescue/handoff-lone-clipped-ring/handoff-radius");
 return 0;
}
