#ifndef EST_KF_REGISTRY_H
#define EST_KF_REGISTRY_H

// ── 卡尔曼滤波器注册表 + 统一入口（0x15 KF_PARAM / [KF] 1Hz 日志）──────────
// 为什么要有注册表：滤波器会增长（站点像素、航向融合…），而调参协议只认
// (filter_id, param_id) 两个整数。新增滤波器只在 k_entries 登记一行，命令层
// 与桥侧不用关心它的模型；id 0 保留为非法，分配表如下：
//   1 = station_align  站点环心像素误差（est/station_kf，参数 id 见该头文件）
// 未登记的 id 一律 ACK=0，避免桥侧把拼错的 id 当成"调参成功"。

#include <stdint.h>

#include "kf.h"

#define KF_ID_STATION_ALIGN 1   // 1 = 站点环心像素误差（est/station_kf）

// 按 id 取滤波器；未登记返回 NULL。
KalmanFilter *kf_find(uint8_t id);

// 0x15 KF_PARAM 语义层：找滤波器 → 交给它解释 param_id；返回 false 时命令层 ACK=0。
bool kf_set_param(uint8_t filter_id, uint8_t param_id, float value);

// 主循环 1Hz 入口：统一 predict(dt) 推进时间 + 每个滤波器打一行 [KF] 日志。
// predict 放在这里而不是量测入口：dt 的唯一可信来源是主循环时钟；量测入口
// （arm_cam 回调）频率由相机决定且与主循环共用同一拍，不该各自算时间。
void kf_tick(void);

#endif // EST_KF_REGISTRY_H
