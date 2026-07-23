#ifndef XBOX_CONTROLLER_H
#define XBOX_CONTROLLER_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

// ── Xbox BLE 手柄输入 ────────────────────────────────────────
// 负责固定 MAC 自动连接、摇杆归一化，并将速度输入积分为底盘位置增量。
// 不包含 CAN 或 ZDT 电机协议知识。

bool xbox_controller_init(void);
void xbox_controller_update(void);
bool xbox_controller_connected(void);

#ifdef __cplusplus
}
#endif

#endif // XBOX_CONTROLLER_H
