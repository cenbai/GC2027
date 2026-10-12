// ── 执行协调层实现：执行域互斥 + 全机急停 ────────────────────
// exec_nav_allowed / exec_manip_allowed 是互斥锁不是安全网：
// 运动状态机与操纵序列不允许并发执行（互相踩踏，机制性后果）。
// 曾经的"臂未收拢"判据已彻底移除（2026-10-04）：固件无从得知臂装没装，
// 该判据无任何实机事故背书，只会误伤无臂调试。

#include "exec.h"

#include "nav/nav.h"          // nav_is_busy
#include "manip/manip.h"      // manip_is_busy / manip_abort_freeze
#include "manip/arm.h"        // arm_stop_all
#include "mecanum.h"          // mecanum_stop
#include "map.h"              // map_nav_disarm

bool exec_nav_allowed(void) {
    return !manip_is_busy() && !arm_vis_active();   // 操纵/视觉忙 → 运动入口拒绝ACK0，不替上层排队
}

bool exec_manip_allowed(void) {
    return !nav_is_busy() && !arm_vis_active();     // 车在动 → 操纵命令拒绝（ACK=0）
}

bool exec_estop(void) {
    map_nav_disarm();      // 中断移动到位跟踪（不触发 ARRIVED）
    manip_abort_freeze();  // 冻结取放序列（不触发 ACTION_RESULT）
    arm_vis_abort();       // 中止视觉伺服对中（停轴 + 相机回 STANDBY，A5）
    arm_stop_all();        // 停臂电机（位置模式急停）
    return mecanum_stop(); // 停四轮（速度模式）
}
