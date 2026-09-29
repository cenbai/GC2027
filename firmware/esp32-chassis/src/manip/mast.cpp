// ── 雷达收放实现：单舵机 up/down ──────────────────────────────
// 设计全文见 docs/操纵子系统设计.md §二。

#include "mast.h"

#include "chassis_config.h"      // MAST_UP_DEG / MAST_DOWN_DEG
#include "devices/servo/servo.h"

static bool s_up = false;   // 按最近一次命令

bool mast_set(bool up) {
    if (!servo_set_deg(SERVO_MAST, up ? MAST_UP_DEG : MAST_DOWN_DEG)) return false;
    s_up = up;
    return true;
}

bool mast_is_up(void) {
    return s_up;
}
