// ── 执行协调层实现：互锁判定 + 全机急停 ──────────────────────
// 设计全文见 docs/操纵子系统设计.md §三。

#include "exec.h"

#include "chassis_config.h"   // MANIP_INTERLOCK_EN 等宏（config/manip.h 统一入口）
#include "nav/nav.h"          // nav_is_busy（ additive 查询）
#include "manip/manip.h"      // manip_is_busy / manip_is_stowed / manip_abort_freeze
#include "manip/arm.h"        // arm_stop_all
#include "mecanum.h"          // mecanum_stop
#include "map.h"              // map_nav_disarm

bool exec_nav_allowed(void) {
#if MANIP_INTERLOCK_EN
    return !manip_is_busy() && manip_is_stowed();
#else
    return true;   // 纯底盘调试编参旁路（-DMANIP_INTERLOCK_EN=0）
#endif
}

bool exec_manip_allowed(void) {
#if MANIP_INTERLOCK_EN
    return !nav_is_busy();
#else
    return true;
#endif
}

bool exec_estop(void) {
    map_nav_disarm();      // 中断移动到位跟踪（不触发 ARRIVED）
    manip_abort_freeze();  // 冻结取放序列（不触发 ACTION_RESULT）
    arm_stop_all();        // 停臂电机（位置模式急停）
    return mecanum_stop(); // 停四轮（速度模式）
}
