#ifndef RADAR_OBST_H
#define RADAR_OBST_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// ── 雷达障碍物识别：场地系聚类 + 近场剔除 + 上报 ──────────────────
// 消费 x3_lidar 的点云，用 map_radar_to_field_at() 换算到场地系，按角度跳变并簇，
// 多圈确认后经 link_tx_usb 上报（0x2C 每条障碍一帧 + 0x2D 统计一帧）。
// 上报格式见 src/radar_obst.cpp 顶部注释与 src/radar_obst.cpp 头注。
//
// 双核分工（RADAR_TASK_EN=1 默认）：聚类在 core0 后台任务里跑（点云消费游标
// x3_lidar_take_scan 单消费者随之在 core0）；core1 的 radar_obst_tick() 只读
// 结果快照并按 0x2C/0x2D 发帧（USB 发送走 usb_tx 队列单写者，避免跨核插帧）。任务创建
// 在 setup 里调 radar_obst_init()（x3_lidar_init 之后）；创建失败自动回退为
// 单核内联计算（行为与旧实现一致）。
void radar_obst_init(void);          // setup：创建 core0 聚类任务（RADAR_TASK_EN=0/RAWDUMP 时为空）
void radar_obst_tick(void);          // 主循环周期调用（只发帧；未下放时内联聚类）

// 清空多圈累积栅格。**标定/搬车后必须调用**：累积格是按当时的场地系基准投的，
// 基准一变，旧格全部错位（会变成幽灵障碍）。
void radar_obst_accum_clear(void);

// 供调试/上层读取最近一次结果（场地系，mm）
uint8_t radar_obst_count(void);
bool    radar_obst_get(uint8_t idx, int32_t *fx, int32_t *fy,
                       uint16_t *w, uint16_t *h, uint16_t *n, uint16_t *dist);

#ifdef __cplusplus
}
#endif

#endif // RADAR_OBST_H
