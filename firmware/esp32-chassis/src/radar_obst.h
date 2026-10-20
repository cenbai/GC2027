#ifndef RADAR_OBST_H
#define RADAR_OBST_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// ── 雷达障碍物识别：场地系聚类 + 近场剔除 + 上报 ──────────────────
// 消费 x3_lidar 的点云，用 Map_RadarToField() 换算到场地系，按角度跳变并簇，
// 多圈确认后经 link_tx_usb 上报（0x2C 每条障碍一帧 + 0x2D 统计一帧）。
// 帧布局见 src/radar_obst.cpp 头注；换算/坐标只归 Map（本模块不另存基准）。
void radar_obst_tick(void);          // 主循环周期调用（内部按 RADAR_OBST_PERIOD_MS 节流）

// 清空多圈累积栅格。场地系基准变化（标定/搬车）后必须调用：累积格按旧基准投的，
// 基准一变旧格即错位。
void radar_obst_accum_clear(void);

// 供调试/上层读取最近一次结果（场地系，mm）
uint8_t radar_obst_count(void);
bool    radar_obst_get(uint8_t idx, int32_t *fx, int32_t *fy,
                       uint16_t *w, uint16_t *h, uint16_t *n, uint16_t *dist);

#ifdef __cplusplus
}
#endif

#endif // RADAR_OBST_H
