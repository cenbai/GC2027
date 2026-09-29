#ifndef MANIP_MAST_H
#define MANIP_MAST_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

// ── 雷达收放：单舵机 up/down ──────────────────────────────────
// 设计全文见 docs/操纵子系统设计.md §二：与导航/取放的联动由 manip
// 序列显式编排，本模块只提供 up/down 两个动作，不搞隐式联动。
// 角度在 config/manip.h（MAST_UP_DEG / MAST_DOWN_DEG，待实机标定）。

// up=true 收起雷达（直立），false 放下。总是返回 true（角度限幅在 servo 层）。
bool mast_set(bool up);

// 当前状态：true=收，false=放（按最近一次命令；未命令过返回 false）。
bool mast_is_up(void);

#ifdef __cplusplus
}
#endif

#endif // MANIP_MAST_H
