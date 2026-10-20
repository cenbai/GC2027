#ifndef NAV_PATH_H
#define NAV_PATH_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// ── 路径执行器：桥下发点位序列，ESP 编译并执行 ─────────────────────
//
// 接缝（与桥 planner）：桥只发点位——场地系 (x,y) + STOP/VIA + 限速；
// 不传时间、速度剖面、段划分。执行序列由 ESP 用 traj 模块编译生成。
//
// 协议（0xAA 帧）：
//   0x0C PATH_BEGIN  [ver][n][flags]                     len=5
//   0x0D PATH_POINT  [ver][idx][x_i16][y_i16][flags][speed_u16]  len=11
//   0x0E PATH_COMMIT [ver]                               len=3
//   0x0F PATH_ABORT  [ver]                               len=3
// 点位 flags：bit0=STOP（到点停稳），其余保留。
//
// 与 nav 的关系：
//   · nav_path 运行期，nav_tick 把控制权交给 nav_path_tick；
//   · nav_is_busy() 把路径运行算作忙（操纵命令被互锁拒绝）；
//   · nav_disarm()（0x02 STOP）同时中止路径；
//   · 路径运行期拒绝新的 MOVE_TO/TURN_TO（避免两条执行链混跑）。
//
// 到位语义：路径执行完（末点停稳）→ nav_report(0)（ARRIVED）；
//           越界/停滞/发送失败 → 停车 + nav_report(2)。

bool nav_path_begin(uint8_t ver, uint8_t n);
bool nav_path_point(uint8_t ver, uint8_t idx, int16_t x, int16_t y,
                    uint8_t flags, uint16_t speed_cap_mm_s);
bool nav_path_commit(uint8_t ver);
void nav_path_abort(void);
bool nav_path_running(void);
uint8_t nav_path_version(void);

// 由 nav_tick 调用（内部按 NAV_CTRL_PERIOD_MS 节流）。
void nav_path_tick(uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif // NAV_PATH_H
