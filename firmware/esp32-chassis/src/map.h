#ifndef MAP_H
#define MAP_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// ── 地图定位层（场地坐标系：x 右、y 下，原点=场地左上角 (0,0)，2400×2400）─
// 依赖 mecanum 的里程计数据（mecanum_get_odom）与运动执行（mecanum_move）。
// 职责：里程计 → 场地系换算、位置标定、目标点移动换算、周期状态帧。

// 标定：地图系 (map_x, map_y) = 小车当前位置（不触发移动）。
// 之后所有换算以该点为基准，消除里程计累积误差。
void map_calibrate(int32_t map_x, int32_t map_y);

// 移动到地图系目标点 (tx, ty)：换算成车体系相对位移后走位置模式。
bool map_move_to(int32_t tx, int32_t ty, uint16_t speed_mm_s);

// 查询当前地图坐标与航向（heading 单位 0.01°，场地系 y 下视觉角）。
void map_get(int32_t *mx, int32_t *my, int16_t *heading_c);

// 主循环周期入口：按 ODOM_PERIOD_MS 发送状态帧到 USB CDC
// （0xAA 0x0D 0xFE 0x05 [map_x_i32][map_y_i32][yaw_i16 0.01°][flags]）。
void map_tick(void);

#ifdef __cplusplus
}
#endif

#endif // MAP_H
