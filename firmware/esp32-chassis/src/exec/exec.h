#ifndef EXEC_EXEC_H
#define EXEC_EXEC_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

// ── 执行协调层：命令仲裁 + 移动⇔操纵互锁 + 全机急停 ────────────
// 设计全文见 docs/操纵子系统设计.md §三。互锁是固件硬规则，
// 不靠上位机自觉，与"未标定拒绝"同级。
//
// ┌─────────────────────┬───────────────────────────────┐
// │ 条件                │ 拒绝/动作                     │
// ├─────────────────────┼───────────────────────────────┤
// │ calib_done = false  │ 拒绝 MOVE_TO/TURN_TO（map 层既有，不动）│
// │ 臂未收拢 not stowed │ 拒绝 MOVE_TO/TURN_TO          │
// │ nav 忙（车在动）    │ 拒绝一切 manip 动作           │
// │ manip 忙（在取放）  │ 拒绝 MOVE_TO/TURN_TO          │
// │ 0x02 STOP           │ 全机急停（本模块 exec_estop） │
// └─────────────────────┴───────────────────────────────┘

// 运动命令（0x01/0x04/0x07/0x08）许可：manip 空闲 且 臂已收拢。
// false 时 main 必须拒绝并 ACK=0（403 语义）。
bool exec_nav_allowed(void);

// 操纵命令（0x20/0x22/0x23/0x24）许可：nav 空闲。
// false 时 main 必须拒绝并 ACK=0。
bool exec_manip_allowed(void);

// 0x02 STOP 全机急停：停轮 + 停臂电机 + 冻结 manip 序列。
// 不发 ARRIVED / ACTION_RESULT（设计 §三）。返回 mecanum_stop 结果。
bool exec_estop(void);

#ifdef __cplusplus
}
#endif

#endif // EXEC_EXEC_H
