// ── 物料盘实现：槽位角度表 → 舵机 ──────────────────────────────
// 设计全文见 docs/操纵子系统设计.md §二。

#include "tray.h"

#include "chassis_config.h"      // TRAY_SLOTn_DEG
#include "devices/servo/servo.h"

static const float s_slot_deg[TRAY_SLOT_COUNT] = {
    TRAY_SLOT1_DEG, TRAY_SLOT2_DEG, TRAY_SLOT3_DEG,
};

static uint8_t s_slot = 0;   // 0 = 未命令过

bool tray_set_slot(uint8_t slot) {
    if (slot < 1 || slot > TRAY_SLOT_COUNT) return false;
    if (!servo_set_deg(SERVO_TRAY, s_slot_deg[slot - 1])) return false;
    s_slot = slot;
    return true;
}

uint8_t tray_slot(void) {
    return s_slot;
}

float tray_slot_deg(uint8_t slot) {
    if (slot < 1 || slot > TRAY_SLOT_COUNT) return -1.0f;
    return s_slot_deg[slot - 1];
}
