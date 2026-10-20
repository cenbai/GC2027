// ── 执行协调层实现：执行域互斥 + 全机急停 ────────────────────
// exec_nav_allowed / exec_manip_allowed 是互斥锁不是安全网：
// 运动状态机与操纵序列不允许并发执行（互相踩踏，机制性后果）。
// 曾经的"臂未收拢"判据已彻底移除（2026-10-04）：固件无从得知臂装没装，
// 该判据无任何实机事故背书，只会误伤无臂调试。
//
// 边界：本文件是**全机**仲裁（导航↔操纵互斥、急停）；臂域内部的机械安全
// （校准/行程/离线/故障）在 ctrl/safe 与器件边界，不下沉到这里也不上提到这里。

#include "exec.h"

#include "nav/nav.h"          // nav_is_busy
#include "nav/station_align.h" // station_align_busy（精定位运行期与外部运动互斥）
#include "manip/arm/arm.h"    // 臂域唯一门面
#include "mecanum.h"          // mecanum_stop
#include "map.h"              // map_nav_disarm

bool exec_nav_allowed(void) {
    // 任何臂域活动（含独立扫描、定位、对齐与停止待 ACK）均与底盘运动互斥。
    // 站点精定位闭环运行期它自己在驱动底盘：外部运动命令一律拒绝。
    // （闭环内部直接调 nav_move_to，不经过本门。）
    return !arm_is_busy() && !station_align_busy();
}

bool exec_manip_allowed(void) {
    // 导航忙 / 臂域有动作 / 站点闭环在跑（臂必须保持观测位姿不动）→ 拒绝。
    return !nav_is_busy() && !arm_is_busy() && !station_align_busy();
}

bool exec_estop(void) {
    map_nav_disarm();            // 中断移动到位跟踪（不触发 ARRIVED）
    arm_action_abort_freeze();   // 冻结取放序列（不触发 ACTION_RESULT）
    arm_locate_abort();          // 中止定位协调及其扫描/对中
    arm_scan_stop();             // 独立扫描调试路径同样必须终止
    arm_align_abort();           // 独立对中调试路径同样必须终止
    arm_stop();                  // 停臂电机 + 停止补发
    return mecanum_stop();       // 停四轮（速度模式）
}
