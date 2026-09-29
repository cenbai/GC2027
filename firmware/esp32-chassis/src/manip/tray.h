#ifndef MANIP_TRAY_H
#define MANIP_TRAY_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// ── 物料盘：舵机槽位角度表 ────────────────────────────────────
// 设计全文见 docs/操纵子系统设计.md §二：本模块只知"槽位编号"，
// 不知颜色——颜色语义全在底盘 MaixCAM #1（决策核）。
// 槽位角在 config/manip.h（TRAY_SLOT1/2/3_DEG，待实机标定）。

#define TRAY_SLOT_COUNT 3

// 转到槽位 slot（1..TRAY_SLOT_COUNT）。越界返回 false。
// 到位判据：servo_busy(SERVO_TRAY) 转 false（斜坡限速后）。
bool tray_set_slot(uint8_t slot);

// 槽位 angle（°）：供 manip 序列展开步表时代入。slot 越界返回 -1。
float tray_slot_deg(uint8_t slot);

// 当前槽位（最近一次命令；1..3，未命令过返回 0）。
uint8_t tray_slot(void);

#ifdef __cplusplus
}
#endif

#endif // MANIP_TRAY_H
