#include <cassert>
#include <cstdio>
#include <cstring>
#include <cmath>
#include "../../src/manip/arm_scan_observe.cpp"
#include "../../src/manip/arm_scan.cpp"
FakeSerial Serial;
static uint32_t clock_ms=1000;
uint32_t millis(){return clock_ms;}
static bool calibrated=true,present=true,rot_busy=false,axis_fail[2]={false,false};
static float cmd_deg=150.0f;
static int set_calls=0;
static bool set_reject=false;
bool arm_is_calibrated(){return calibrated;}
bool arm_is_present(){return present;}
bool arm_is_busy(){return false;}
bool arm_rot_busy(){return rot_busy;}
float arm_rot_command_deg(){return cmd_deg;}
bool arm_rot_set_deg(float d){if(set_reject)return false;cmd_deg=d;++set_calls;return true;}
bool arm_axis_failed(arm_axis_t a){return axis_fail[a];}
static int32_t axis_pos[2]={0,0};
static bool axis_busy[2]={false,false};
int32_t arm_get_pos(arm_axis_t a){return axis_pos[a];}
bool arm_axis_busy(arm_axis_t a){return axis_busy[a];}
bool arm_move(arm_axis_t a,int32_t t,uint16_t){axis_pos[a]=t;return true;}
// 相机：无帧（扫描的去重/判据在 scan_observe 回归里覆盖）
static arm_cam_item_t items[ARM_CAM_MAX_ITEMS];static uint8_t nitems=0;
bool arm_cam_pop(arm_cam_item_t*o,uint8_t*n,uint32_t*a,uint32_t*id){o[0]=items[0];*n=nitems;*a=10;*id=++clock_ms;return nitems>0;}
bool arm_cam_set_capture_mode(uint8_t){return true;}
void arm_cam_clear_queue(){}
// ── arm_vis 桩（扫到就地对中的交接）──
static arm_vis_status_t vis_st = {};
static bool vis_start_ok = true;
static int vis_starts = 0;
static float vis_target_psi = 0; static int32_t vis_target_d = 0;
bool arm_vis_start_at(float psi,int32_t d){if(!vis_start_ok)return false;
  ++vis_starts;vis_target_psi=psi;vis_target_d=d;vis_st.state=ARM_VIS_COARSE;return true;}
const arm_vis_status_t *arm_vis_status(){return &vis_st;}
void arm_vis_abort(){vis_st.state=ARM_VIS_FAIL;}
static void reset_all(){memset(&sc,0,sizeof(sc));axis_pos[0]=axis_pos[1]=0;axis_busy[0]=axis_busy[1]=false;vis_st={};arm_scan_multi_reset(&s_multi);clock_ms+=1000;calibrated=present=true;rot_busy=false;axis_fail[0]=axis_fail[1]=false;cmd_deg=150;set_calls=0;set_reject=false;nitems=0;}
static void run(uint32_t ms){uint32_t end=clock_ms+ms;while(clock_ms<end){clock_ms+=20;arm_scan_tick();}}
int main(){
 // 区间/步长非法当场拒绝
 reset_all();assert(!arm_scan_start(220,145,10,1));
 reset_all();assert(!arm_scan_start(10,300,10,1));
 reset_all();assert(!arm_scan_start(145,220,0,1));
 reset_all();assert(!arm_scan_start(145,220,10,0));
 // 未校准拒绝
 reset_all();calibrated=false;assert(!arm_scan_start(145,220,10,1));
 // 正常单向递增：**先真正转到入口角**，再走一步等停稳再下一步，且从不越出区间
 reset_all();assert(arm_scan_start(145,220,10,1));
 assert(cmd_deg>=144.95f && cmd_deg<=145.05f);  // 入口角被真实下发，不是账面值
 run(6000);                                      // 每步 = 运动停稳窗 + 取帧窗，两段都是采样参数
 assert(arm_scan_active()==false);              // 到边界必须自己停
 assert(arm_scan_status()->state==ARM_SCAN_DONE || arm_scan_status()->reason!=0);
 assert(cmd_deg<=220.0f+0.05f);
 assert(set_calls==8);                          // 1 步入区 + 145→215 共 7 步
 // 递减方向同样不越界，入口角=区间上端
 reset_all();cmd_deg=150;assert(arm_scan_start(145,220,10,-1));
 assert(cmd_deg>=219.95f && cmd_deg<=220.05f);
 run(6000);
 assert(cmd_deg>=145.0f-0.05f && cmd_deg<=220.05f);
 // 起点在区间外：先把臂转回区间内（入口角），绝不从区间外起转
 reset_all();cmd_deg=100;assert(arm_scan_start(145,220,10,1));
 assert(cmd_deg>=144.95f && cmd_deg<=145.05f);
 assert(arm_scan_status()->psi_cmd>=145.0f-0.05f);
 // 转臂命令被拒 ⇒ 保护性停车（不是静默继续）
 reset_all();assert(arm_scan_start(145,220,10,1));set_reject=true;run(700);
 assert(!arm_scan_active() && arm_scan_status()->state==ARM_SCAN_FAIL);
 // 轴故障 ⇒ 立即停并如实上报
 reset_all();assert(arm_scan_start(145,220,10,1));run(100);axis_fail[0]=true;run(100);
 assert(!arm_scan_active() && arm_scan_status()->reason==ARM_SCAN_R_MOVE_FAIL);
 // ── 帧归属：转臂还在走时的帧绝不能贴当前 ψ 记录 ──
 // 实测同一个环被记成 θ=150.3 与 θ=140.0（差一个步长），rel 在 0.126/0.458 之间乱跳。
 reset_all();
 items[0]={}; items[0].flags=ARM_CAM_IF_VALID; items[0].cu_px=130; items[0].cv_px=155;
 items[0].w_px=items[0].h_px=200; nitems=1;
 assert(arm_scan_start(145,220,10,1));
 auto records=[&](){int k=0;arm_scan_candidate_t c;
   for(uint8_t i=0;i<s_multi.n_best;i++) if(arm_scan_best(&s_multi,i,&c)) ++k; return k;};
 rot_busy=true;  run(600);
 assert(records()==0);                          // 运动中：帧照喂跟踪(槽会确认)，但不许进**记录**
 rot_busy=false; run(600);
 assert(records()>0);                           // 停稳取帧窗内才记
 // ── 按帧驱动：有帧就提前走下一步（减少空等），没帧才走满取帧窗上限 ──
 auto run_until_done=[&](uint32_t cap){uint32_t t=clock_ms,end=clock_ms+cap;
   while(clock_ms<end && arm_scan_active()){clock_ms+=20;arm_scan_tick();} return clock_ms-t;};
 reset_all();nitems=1;items[0]={};items[0].flags=ARM_CAM_IF_VALID;
 items[0].cu_px=130;items[0].cv_px=155;items[0].w_px=items[0].h_px=200;
 assert(arm_scan_start(145,215,10,1));const uint32_t with_frames=run_until_done(9000);
 reset_all();nitems=0;
 assert(arm_scan_start(145,215,10,1));const uint32_t no_frames=run_until_done(9000);
 assert(with_frames < no_frames);          // 有帧 ⇒ 提前退出取帧窗，总时长更短
 // 离线 ⇒ 同上
 reset_all();assert(arm_scan_start(145,220,10,1));run(100);present=false;run(100);
 assert(!arm_scan_active() && arm_scan_status()->reason==ARM_SCAN_R_OFFLINE);
 // ── 一趟走完：扫到真环就地交对中，完成后回半径/回扫描角续扫 ──
 // 相机桩按“固定方位角 B=170° 的真环”生成像素：cu = CX + k(ψ−B)。方位角跨姿态一致
 // ⇒ 过 bearing_ok ⇒ 值得交手；垃圾目标（cu 不随 ψ 走）过不了这一关，不会被交出去。
 reset_all(); vis_st={}; vis_start_ok=true; vis_starts=0;
 nitems=1; items[0]={}; items[0].flags=ARM_CAM_IF_VALID;
 items[0].cv_px=155; items[0].w_px=items[0].h_px=74;   // k=4.66·74/148=2.33
 assert(arm_scan_start_center(145,215,10,1,12000,-1.0f));
 int latched=0; int guard=0;
 while(arm_scan_active() && ++guard<2000){
   items[0].cu_px = 129.65f + 2.33f*(cmd_deg-170.0f);
   clock_ms+=20; arm_scan_tick();
   if(vis_st.state==ARM_VIS_COARSE){ vis_st.state=ARM_VIS_DONE; vis_st.d_counts=9000; ++latched; }
 }
 assert(vis_starts>0 && latched>0);                 // 确实交手过
 assert(arm_scan_status()->n_centered>0);           // 锁存了对中结果
 assert(!arm_scan_active());                        // 最终收工（边界也如实报）
 // 同一个环只交一次手：tried 表挡住重复（否则会无限循环）
 assert(vis_starts<=3);
 // ── 强观测通道：只在一个姿态出现过的未裁切大框也必须能就地交接 ──
 // 实测第三环常在扫描末段才以 255×255 满屏未裁切框出现一次 ⇒ 跨姿态一致性不成立，
 // 只靠 bearing_ok 会把它挡在交接之外（实测 对中=2 而非 3）。
 reset_all(); vis_st={}; vis_start_ok=true; vis_starts=0;
 nitems=1; items[0]={}; items[0].flags=ARM_CAM_IF_VALID;
 items[0].cv_px=155; items[0].w_px=items[0].h_px=200;      // 面积 40000 且不贴边 = 强观测
 assert(arm_scan_start_center(145,215,10,1,12000,-1.0f));
 bool handed=false; int guard2=0;
 while(arm_scan_active() && ++guard2<2000){
   // 框恒在画面正中 ⇒ B=ψ，跨姿态一致性**永远**不成立（唯一通道只剩“强观测”）。
   items[0].cu_px = 129.65f;
   clock_ms+=20; arm_scan_tick();
   if(vis_st.state==ARM_VIS_COARSE){ handed=true; vis_st.state=ARM_VIS_DONE; vis_st.d_counts=9000; }
 }
 assert(handed);                                          // 强观测也能交接
 // 中止要一并停掉正在跑的对中
 reset_all(); vis_st={}; vis_starts=0;
 nitems=1; items[0]={}; items[0].flags=ARM_CAM_IF_VALID;
 items[0].cv_px=155; items[0].w_px=items[0].h_px=74;
 assert(arm_scan_start_center(145,215,10,1,12000,-1.0f));
 for(int i=0;i<200 && vis_starts==0;i++){items[0].cu_px=129.65f+2.33f*(cmd_deg-170.0f);clock_ms+=20;arm_scan_tick();}
 assert(vis_starts>0 && arm_scan_active());
 arm_scan_abort();
 assert(!arm_scan_active() && vis_st.state==ARM_VIS_FAIL); // 对中也被停掉，不是丢下它自己跑
 // 中止可用
 reset_all();assert(arm_scan_start(145,220,10,1));run(200);arm_scan_abort();
 assert(!arm_scan_active());
 return 0;
}
