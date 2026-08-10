#ifndef MECANUM_H
#define MECANUM_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// ── 麦轮底盘运动 ────────────────────────────────────────────
// 坐标系固定在底盘自身：+X 为车头前方，+Y 为车体左侧。

// 初始化：使能全部四轮电机（锁轴），并逐台读 3A 状态标志自检。
// 自检结果经 zdt 事件回调打印（使能=0 或堵转保护=1 即故障轮）。
bool mecanum_init(void);

// 使能全部四轮电机（锁轴）。停用用 mecanum_stop()。
bool mecanum_enable(void);

// 立即停止全部四轮电机。急停和正常停机均使用此接口。
bool mecanum_stop(void);

// 沿底盘坐标系中的 (x_mm, y_mm) 完成相对平移。
// speed_mm_s 为平移速度上限，单位 mm/s。
bool mecanum_move(int32_t x_mm, int32_t y_mm, uint16_t speed_mm_s);

// 原地完成相对转角。正值逆时针，负值顺时针，单位为度。
bool mecanum_turn(int32_t omega_deg);

#ifdef __cplusplus
}
#endif

#endif // MECANUM_H
