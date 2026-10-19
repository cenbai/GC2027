#ifndef MANIP_MAST_H
#define MANIP_MAST_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

// ── 雷达收放：单舵机 up/down ──────────────────────────────────
// 设计全文见 docs/机械臂模块设计.md §二：与导航/取放的联动由 manip
// 序列显式编排，本模块只提供 up/down 两个动作，不搞隐式联动。
// 角度在 config/manip.h（MAST_UP_DEG / MAST_DOWN_DEG，待实机标定）。

// 上电初始化：把雷达收放舵机驱动到确定默认位（= MAST_BOOT_DEG，展开位）。
// 【2026-10-06 用户定案】该舵机无型号手册，悬空(duty=0)时雷达安装角任意 ⇒ 外参失效
// 且可能产生稳定假障碍（实机 R7）。必须由 setup() 调用，不要依赖上层先发命令。
bool mast_init(void);

// up=true 收起雷达（直立），false 放下。总是返回 true（角度限幅在 servo 层）。
bool mast_set(bool up);

// 当前状态：true=收，false=放（按最近一次命令；未初始化过返回 false）。
bool mast_is_up(void);

// 状态是否已确定（已驱动到收或放的确定位）。未确定 ⇒ 雷达外参不可信。
bool mast_state_known(void);
// 是否仍在斜坡行进（刚命令完的一小段时间）：此期间雷达角度在变，外参不成立。
bool mast_is_settling(void);

#ifdef __cplusplus
}
#endif

#endif // MANIP_MAST_H
