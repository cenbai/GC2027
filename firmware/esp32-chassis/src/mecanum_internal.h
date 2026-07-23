#ifndef MECANUM_INTERNAL_H
#define MECANUM_INTERNAL_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// 固件内部连续控制接口：一次提交平移和旋转增量，避免两条位置命令互相打断。
bool mecanum_move_combined(int32_t x_mm, int32_t y_mm, int32_t omega_deg,
                           uint32_t duration_ms);

// 固件内部速度模式接口：把车体速度逆解为四轮 RPM，用 ZDT 速度命令(0xF6)
// 同步下发。电机持续匀速旋转，不存在位置模式"走完一小段就停"的顿挫。
// 用于摇杆连续控制。全归零时下发停止。
//   vx_mm_s  车体 +X 前进速度 mm/s
//   vy_mm_s  车体 +Y 左移速度 mm/s
//   omega_deg_s  正值逆时针 deg/s
bool mecanum_drive_velocity(int32_t vx_mm_s, int32_t vy_mm_s,
                            int32_t omega_deg_s);

#ifdef __cplusplus
}
#endif

#endif // MECANUM_INTERNAL_H
