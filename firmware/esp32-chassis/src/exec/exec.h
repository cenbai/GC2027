#ifndef EXEC_EXEC_H
#define EXEC_EXEC_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

// ── 执行协调层：执行域互斥 + 全机急停 ────────────────────────
// exec_nav_allowed / exec_manip_allowed 是互斥锁不是安全网：运动状态机
// 与操纵序列不许并发执行。曾经的"臂未收拢"判据已彻底移除（2026-10-04，
// 无实机事故背书、固件无从判断臂装没装，只会误伤无臂调试）。
//
// ┌────────────────────┬────────────────────────────────┐
// │ 条件               │ 拒绝/动作                      │
// ├────────────────────┼────────────────────────────────┤
// │ calib_done = false │ 拒绝 MOVE_TO/TURN_TO（map 层） │
// │ manip 忙（序列中） │ 拒绝 MOVE/TURN                 │
// │ nav 忙（车在动）   │ 拒绝一切 manip 动作            │
// │ 0x02 STOP          │ 全机急停（本模块 exec_estop）  │
// └────────────────────┴────────────────────────────────┘

// 运动命令（0x01/0x04/0x07/0x08）许可：操纵序列空闲。
// false 时 main 必须拒绝并 ACK=0（403 语义）。
bool exec_nav_allowed(void);

// 操纵命令（0x20/0x22/0x23/0x24）许可：nav 空闲。
// false 时 main 必须拒绝并 ACK=0。
bool exec_manip_allowed(void);

// 0x02 STOP 全机急停：停轮 + 停臂电机 + 冻结 manip 序列。
// 不发 ARRIVED / ACTION_RESULT。返回 mecanum_stop 结果。
bool exec_estop(void);

#ifdef __cplusplus
}
#endif

#endif // EXEC_EXEC_H
