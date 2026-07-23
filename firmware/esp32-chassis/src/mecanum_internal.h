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

#ifdef __cplusplus
}
#endif

#endif // MECANUM_INTERNAL_H
