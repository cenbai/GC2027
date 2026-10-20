#pragma once

// ── IMU 数据泵双核配置（实现见 src/imu.cpp 的 core0 泵任务）──────────────
// 默认 0 = 保持 core1 loop 内直接 poll（当前行为）；1 = 后端 poll / UART 解析
// 下放 core0 泵任务，core1 的 imu_update 只读样本快照（零偏/投影/航向积分仍在
// core1，航向唯一写者不变）。
// A/B 方法：-DIMU_PUMP_EN=1 构建，对比 loop 间隔、imu_update 耗时、静止/转向
// yaw 漂移与 0x05 航向一致性；实机验证通过前不要改默认值。
#ifndef IMU_PUMP_EN
#define IMU_PUMP_EN 0
#endif
#ifndef IMU_PUMP_CORE
#define IMU_PUMP_CORE 0            // core0（背景域，与 x3lidar/radar/usbtx 同核）
#endif
#ifndef IMU_PUMP_PRIO
#define IMU_PUMP_PRIO 6            // 高于 x3lidar(5)/radar(3)：100Hz 泵不被 core0 批处理任务延迟
#endif
#ifndef IMU_PUMP_STACK
#define IMU_PUMP_STACK 4096
#endif
#ifndef IMU_PUMP_PERIOD_MS
#define IMU_PUMP_PERIOD_MS 1       // UART RX 环 1KB≈310ms；1ms 泵余量极大（tick=1000Hz ⇒ 1ms=1tick）
#endif
