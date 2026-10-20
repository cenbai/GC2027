#ifndef NAV_STATION_ALIGN_H
#define NAV_STATION_ALIGN_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// ── 站点精定位：到站后按环心像素微调底盘（0x16 启动 / 0x3B 结果）───────
// 与参考队站点视觉伺服同形态：一个动作函数 + 一个 tick，参数只有 J/tol/速度。
// 流程：开臂端相机上行（A5 动作窗口）→ 取 KF 滤波后的环心误差 e →
//       按 J 反解车体系修正量 → nav_move_to 走一小步 → 再测；|修正量|≤tol 收手。
// 相机没有帧就不动，如实上报；改不动了就上报残余，不做"最多几次/最多多少毫米"这类
// 自造配额——那些只会把"没调好"伪装成"保护"。

bool station_align_start(void);      // true = 已起来；false = 车在动/已在跑/J 坏
void station_align_tick(void);       // 主循环入口
void station_align_abort(void);      // 中止（0x02 STOP / 0x16 op=2）
bool station_align_busy(void);       // 互锁查询
void station_align_on_calibrate(void);
bool station_align_set_param(uint8_t id, float value);   // 0..3=J 4=tol 5=speed

#ifdef __cplusplus
}
#endif
#endif // NAV_STATION_ALIGN_H