#include <cassert>
#include <cstdio>
#include <cstring>
#include <cmath>
// 扫描准入现在经 ctrl 的对外几何入口（ctrl_geometry_ok / ctrl_sweep_geometry_ok）。
// ctrl 本体依赖较重，本测试只提供这两个入口的等价桩——判据仍由 safe_geometry 真实执行。
#include "../../src/manip/arm/ctrl/safe_geometry.cpp"
static bool ctrl_sweep_geometry_ok(float z,float d,float lo,float hi,const char**why){
  const float rm=safe_geometry_edge_radius_over_range(lo,hi);
  if(rm>0.0f&&d>rm){if(why)*why="扫描半径超出区间最紧包络";return false;}
  arm_geo_result_t w=ARM_GEO_OK;
  if(!safe_geometry_check_pose(z,d,lo,&w)||!safe_geometry_check_pose(z,d,hi,&w)){
    if(why)*why="扫描构型超出安全地图";return false;}
  (void)why; return true;
}
#include "../../src/manip/arm/getring/scan/scan_observe.cpp"
#include "../../src/manip/arm/getring/scan/scan.cpp"
FakeSerial Serial;
static uint32_t clock_ms=1000;
uint32_t millis(){return clock_ms;}
static bool calibrated=true,present=true,rot_busy=false,axis_fail[2]={false,false};
static char commands[32]={};static int command_n=0;
static void recorded(char c){if(command_n<31){commands[command_n++]=c;commands[command_n]=0;}}
static float cmd_deg=150.0f;
static int set_calls=0;
static bool set_reject=false;
static int lower_calls=0,retract_calls=0,stops=0;
static bool lower_reject=false;
bool ctrl_is_calibrated(){return calibrated;}
bool ctrl_is_present(){return present;}
bool ctrl_is_busy(){return false;}
bool ctrl_rotate_busy(){return rot_busy;}
float ctrl_rotate_command_deg(){return cmd_deg;}
bool ctrl_rotate_to_deg(float d){if(set_reject)return false;cmd_deg=d;++set_calls;recorded('R');return true;}
bool ctrl_axis_failed(uint8_t a){return axis_fail[a];}
static int32_t axis_pos[2]={0,0};
static bool axis_busy[2]={false,false};
int32_t ctrl_axis_counts(uint8_t a){return axis_pos[a];}
bool ctrl_get_arm_state(arm_state_t *out){if(out){*out={};out->measured_pose.lower_mm=axis_pos[0]/ARM_LIFT_COUNTS_PER_MM;out->measured_pose.retract_mm=axis_pos[1]/ARM_EXTEND_COUNTS_PER_MM;out->calibrated=calibrated;out->lower_present=out->retract_present=present;}return true;}
bool ctrl_axis_busy(uint8_t a){return axis_busy[a];}
bool ctrl_axis_present(uint8_t){return present;}
bool ctrl_lower_to_mm(float mm){++lower_calls;recorded('L');if(lower_reject)return false;axis_pos[0]=(int32_t)(mm*ARM_LIFT_COUNTS_PER_MM);return true;}
bool ctrl_retract_to_mm(float mm){++retract_calls;recorded('D');axis_pos[1]=(int32_t)(mm*ARM_EXTEND_COUNTS_PER_MM);return true;}
bool ctrl_rotate_to_deg_stub_unused(float);
// "摆到扫描起点构型"= 一次提交三轴（扫描的实际用法）
static bool ctrl_pose_start(const arm_pose_t *p){
  if(!p) return false;
  if(!ctrl_lower_to_mm(p->lower_mm)) return false;
  if(!ctrl_retract_to_mm(p->retract_mm)) return false;
  return ctrl_rotate_to_deg(p->rotate_cmd_deg);
}
bool ctrl_stop(){++stops;return true;}
// 相机：无帧（扫描的去重/判据在 scan_observe 回归里覆盖）
static arm_cam_item_t items[ARM_CAM_MAX_ITEMS];static uint8_t nitems=0;
bool arm_cam_pop(arm_cam_item_t*o,uint8_t*n,uint32_t*a,uint32_t*id){o[0]=items[0];*n=nitems;*a=10;*id=++clock_ms;return nitems>0;}
bool arm_cam_set_capture_mode(uint8_t){return true;}
void arm_cam_clear_queue(){}
// 测试辅助：按新 scan 的配置入口启动（下/伸缩取工作构型，区间与步长由参数给定）
static bool arm_scan_start_cfg(float lo,float hi,float step){
  scan_config_t c={};
  c.rotate_start_deg=lo; c.rotate_end_deg=hi; c.step_deg=step;
  c.lower_mm=ARM_LIFT_GROUND_CONTACT_COUNTS/ARM_LIFT_COUNTS_PER_MM;
  c.retract_mm=ARM_SCAN_RADIUS_COUNTS/ARM_EXTEND_COUNTS_PER_MM;
  c.expected_ring_count=3; c.max_hints=8;
  return arm_scan_start(&c);
}
static const arm_scan_status_t *scan_status_ptr(void){
  static arm_scan_status_t s; arm_scan_get_status(&s); return &s;
}
static void reset_all(){memset(&sc,0,sizeof(sc));axis_pos[0]=axis_pos[1]=0;axis_busy[0]=axis_busy[1]=false;arm_scan_multi_reset(&s_multi);clock_ms+=1000;calibrated=present=true;rot_busy=false;axis_fail[0]=axis_fail[1]=false;cmd_deg=150;set_calls=lower_calls=retract_calls=stops=0;set_reject=lower_reject=false;nitems=0;command_n=0;memset(commands,0,sizeof(commands));}
static void run(uint32_t ms){uint32_t end=clock_ms+ms;while(clock_ms<end){clock_ms+=20;arm_scan_tick();}}
int main(){
 // 区间/步长非法当场拒绝
 reset_all();assert(!arm_scan_start_cfg(220,145,10));
 reset_all();assert(!arm_scan_start_cfg(10,300,10));
 reset_all();assert(!arm_scan_start_cfg(145,220,0));
 // 起点越软上限（新设计上端同样不得越过 ARM_ROT_SOFT_MAX_DEG）拒绝
 reset_all();assert(!arm_scan_start_cfg(220,240,10));
 // ── 实测底盘安全包络（低位：收回读数 r <= Rm(ψ)）准入 ──
 // ψ=140/230 ⇒ 55mm（实测临界）；ψ=185 ⇒ 38.891mm（最紧）。
 // 生产扫描半径 ARM_SCAN_RADIUS_COUNTS=21.91mm 在包络内 ⇒ 放行。
 reset_all();assert(arm_scan_start_cfg(140,230,10));
 // 区间 [140,220] 覆盖不到 185 ⇒ 用较近端点 140 的 55mm 判定，仍须 <=55。
 {scan_config_t c={};c.rotate_start_deg=140;c.rotate_end_deg=220;c.step_deg=10;
  c.lower_mm=ARM_LIFT_GROUND_CONTACT_COUNTS/ARM_LIFT_COUNTS_PER_MM;
  c.retract_mm=ARM_VIS_D_PRESET_COUNTS/ARM_EXTEND_COUNTS_PER_MM;   // 71.65mm 超 55
  c.expected_ring_count=3;c.max_hints=8;
  reset_all();assert(!arm_scan_start(&c));assert(stops==0 && set_calls==0);}
 // 覆盖 185 时按最紧的 38.891mm 判：56mm 也必须拒。
 {scan_config_t c={};c.rotate_start_deg=140;c.rotate_end_deg=230;c.step_deg=10;
  c.lower_mm=ARM_LIFT_GROUND_CONTACT_COUNTS/ARM_LIFT_COUNTS_PER_MM;
  c.retract_mm=56.0f;
  c.expected_ring_count=3;c.max_hints=8;
  reset_all();assert(!arm_scan_start(&c));assert(set_calls==0);}
 // 区间外（转盘 15° 站位）不套用该直线模型：不得因包络误拒。
 // 低位扫描必须配浅高度（否则先被"ψ<100° 不得深下降"护栏拒，与包络无关）。
 {scan_config_t c={};c.rotate_start_deg=10;c.rotate_end_deg=30;c.step_deg=10;
  c.lower_mm=ARM_LIFT_STOW_PULSES/ARM_LIFT_COUNTS_PER_MM;
  c.retract_mm=ARM_VIS_D_PRESET_COUNTS/ARM_EXTEND_COUNTS_PER_MM;
  c.expected_ring_count=3;c.max_hints=8;
  reset_all();assert(arm_scan_start(&c));}
 // 未校准拒绝；准备动作当场被拒则保护性停车，不激活扫描。
 reset_all();calibrated=false;assert(!arm_scan_start_cfg(145,220,10));
 reset_all();lower_reject=true;assert(!arm_scan_start_cfg(145,220,10));
 assert(stops>0 && !arm_scan_busy() && retract_calls==0 && set_calls==0);
 // 安全构型：低位先抬，高位保持；等停后摆半径、转入口角，最后才下降。
 // 已在收拢余量位以下（离定位块不足 stow 余量）⇒ 退到 stow 位；只发一条升降命令。
 reset_all();axis_pos[0]=10000;assert(arm_scan_start_cfg(145,220,10));
 assert(axis_pos[0]==ARM_LIFT_STOW_PULSES && strcmp(commands,"L")==0);
 // 零点压在上端定位块（实测 278 counts）⇒ 必须先进到收拢余量位卸载，不能就地伸缩/转臂。
 reset_all();axis_pos[0]=278;assert(arm_scan_start_cfg(145,220,10));
 assert(axis_pos[0]==ARM_LIFT_STOW_PULSES && strcmp(commands,"L")==0);
 reset_all();assert(arm_scan_start_cfg(145,220,10));
 assert(strcmp(commands,"L")==0 && lower_calls==1 && retract_calls==0 && set_calls==0);
 axis_busy[0]=true;run(300);assert(strcmp(commands,"L")==0);
 axis_busy[0]=false;run(20);assert(strcmp(commands,"LD")==0);
 axis_busy[1]=true;run(300);assert(strcmp(commands,"LD")==0);
 axis_busy[1]=false;run(20);assert(strcmp(commands,"LDR")==0 && cmd_deg==145);
 rot_busy=true;run(300);assert(strcmp(commands,"LDR")==0);
 rot_busy=false;run(20);assert(strcmp(commands,"LDRL")==0 && lower_calls==2);
 axis_busy[0]=true;run(300);assert(sc.state==SCAN_LOWER_LAST);
 axis_busy[0]=false;run(40);assert(sc.state==SCAN_SETTLE);
 run(6000);                                      // 每步 = 运动停稳窗 + 取帧窗，两段都是采样参数
 assert(arm_scan_busy()==false);              // 到边界必须自己停
 assert(scan_status_ptr()->state==SCAN_DONE || scan_status_ptr()->reason!=0);
 assert(cmd_deg<=220.0f+0.05f);
 assert(set_calls==8);                          // 1 步入区 + 145→215 共 7 步
 // 反序区间一律拒绝（单向递增是去重前提，不替调用方猜方向）
 reset_all();cmd_deg=150;assert(!arm_scan_start_cfg(220,145,10));
 assert(cmd_deg>=149.95f && cmd_deg<=150.05f);   // 不得因被拒而动了臂
 // 起点在区间外：先把臂转回区间内（入口角），绝不从区间外起转
 reset_all();cmd_deg=100;assert(arm_scan_start_cfg(145,220,10));
 assert(cmd_deg==100 && strcmp(commands,"L")==0);
 run(60);assert(cmd_deg>=144.95f && cmd_deg<=145.05f);
 assert(scan_status_ptr()->psi_cmd>=145.0f-0.05f);
 // 转臂命令被拒 ⇒ 保护性停车（不是静默继续）
 reset_all();assert(arm_scan_start_cfg(145,220,10));set_reject=true;run(700);
 assert(!arm_scan_busy() && scan_status_ptr()->state==SCAN_FAIL);
 // 轴故障 ⇒ 立即停并如实上报
 reset_all();assert(arm_scan_start_cfg(145,220,10));run(100);axis_fail[0]=true;run(100);
 assert(!arm_scan_busy() && scan_status_ptr()->reason==ARM_SCAN_R_MOVE_FAIL && stops>0);
 // ── 帧归属：转臂还在走时的帧绝不能贴当前 ψ 记录 ──
 // 实测同一个环被记成 θ=150.3 与 θ=140.0（差一个步长），rel 在 0.126/0.458 之间乱跳。
 reset_all();
 items[0]={}; items[0].flags=ARM_CAM_IF_VALID; items[0].cu_px=130; items[0].cv_px=155;
 items[0].w_px=items[0].h_px=200; nitems=1;
 assert(arm_scan_start_cfg(145,220,10));
 auto records=[&](){int k=0;arm_scan_candidate_t c;
   for(uint8_t i=0;i<s_multi.n_best;i++) if(arm_scan_best(&s_multi,i,&c)) ++k; return k;};
 rot_busy=true;  run(600);
 assert(records()==0);                          // 运动中：帧照喂跟踪(槽会确认)，但不许进**记录**
 rot_busy=false; run(600);
 assert(records()>0);                           // 停稳取帧窗内才记
 // ── 按帧驱动：有帧就提前走下一步（减少空等），没帧才走满取帧窗上限 ──
 auto run_until_done=[&](uint32_t cap){uint32_t t=clock_ms,end=clock_ms+cap;
   while(clock_ms<end && arm_scan_busy()){clock_ms+=20;arm_scan_tick();} return clock_ms-t;};
 reset_all();nitems=1;items[0]={};items[0].flags=ARM_CAM_IF_VALID;
 items[0].cu_px=130;items[0].cv_px=155;items[0].w_px=items[0].h_px=200;
 assert(arm_scan_start_cfg(145,215,10));const uint32_t with_frames=run_until_done(9000);
 reset_all();nitems=0;
 assert(arm_scan_start_cfg(145,215,10));const uint32_t no_frames=run_until_done(9000);
 assert(with_frames < no_frames);          // 有帧 ⇒ 提前退出取帧窗，总时长更短
 // 离线 ⇒ 同上
 reset_all();assert(arm_scan_start_cfg(145,220,10));run(100);present=false;run(100);
 assert(!arm_scan_busy() && scan_status_ptr()->reason==ARM_SCAN_R_OFFLINE);
 // 中止可用
 reset_all();assert(arm_scan_start_cfg(145,220,10));run(200);arm_scan_abort();
 assert(!arm_scan_busy());
 // ── 新设计：扫描只发现，输出提示（hint），**不启动任何精确对齐** ──
 // 旧"一趟走完"在扫描中就地 arm_vis_start_at，是耗时失控的结构性来源；
 // 新 scan 的可见行为就是"跑完只留下 hint 队列"，由 getring 决定何时对齐。
 reset_all();nitems=1;items[0]={};items[0].flags=ARM_CAM_IF_VALID;
 items[0].cu_px=130;items[0].cv_px=155;items[0].w_px=items[0].h_px=200;items[0].ring_no=2;
 assert(arm_scan_start_cfg(145,175,10));
 run(6000);
 assert(!arm_scan_busy());
 int hints=0; arm_ring_hint_t h={};
 while(arm_scan_hint_available()){ assert(arm_scan_pop_hint(&h)); ++hints; assert(h.ring_no==2); }
 assert(hints>=1);                     // 确实交付了粗略方位提示
 assert(h.bearing_deg>140.0f && h.bearing_deg<180.0f);
 puts("PASS: scan range/step rejection, unidirectional sweep, motion-gated frame attribution, frame-driven pacing, boundary/abort, hint-only output");
 return 0;
}
