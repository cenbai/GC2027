#pragma once

// ── IMU 后端接口：策略层（src/imu.cpp）与硬件面之间的唯一缝合面 ──────────
// 分层职责（2026-09-29 抽象重构，此前策略代码在两个后端里各复制一份）：
//   后端（本接口的实现者）：总线/协议收发、模块行为补偿（E56 I2C 的采样保持、
//         欧拉间歇回零过滤等）、官方校准命令的发送。
//   策略层（src/imu.cpp，唯一一份）：零偏采样、安装方向判定、垂直轴投影、
//         航向积分、运行时可调标度、frame_cnt 25Hz 语义、诊断。
// 后端选择 = platformio.ini 的 build_src_filter：
//   默认 env            → src/imu_e56.cpp（+ devices/imu_e56_i2c/）
//   env:*-iwt603        → src/imu_iwt603.cpp（+ devices/imu_iwt603/）
// 两后端产出的样本语义一致，策略层与 mecanum/map 对后端零感知。

#include <stdint.h>
#include <stdbool.h>

// 后端原始测量样本（一次 poll 的最新观测）。
// 坐标/单位：acc g、gyr °/s、euler rad，均为模块原始坐标，【未乘任何标度】
// （coarse/cw/ccw 是策略层的运行时状态，不属于硬件面）。
typedef struct {
    float    acc[3];      // 加速度 g
    float    gyr[3];      // 角速度 °/s
    float    euler[3];    // 姿态角 rad [roll pitch yaw]
    bool     acc_new;     // 本次 poll acc 有新样本
    bool     gyr_new;     // 本次 poll 有新陀螺样本（策略层积分/零偏的节拍源）
    bool     euler_new;   // 本次 poll euler 有新样本
    uint32_t bad_cnt;     // 后端累计校验/读失败计数（策略层镜像到 imu.bad_cnt）
} imu_sample_t;

typedef struct {
    const char *name;     // 后端名（日志用）

    // 硬件初始化 + 模块上电配置。返回 false = 硬件无响应。
    bool (*init)(void);

    // 非阻塞泵：尽快返回；把最近一次观测填进 s（各 _new 标志标明哪些是新样本）。
    // 返回 false 且无 _new = 本次无新数据（调用方下个节拍再来）。
    bool (*poll)(imu_sample_t *s);

    // 官方陀螺零偏校准（0x11 命令）：车必须完全静止。
    // vert_bias_dps = 策略层当前测得的投影垂直轴残差（°/s），供需要写数值
    // 的后端使用（IWT603 写 GZOFFSET）；自采样型后端（E56 0x70）可忽略。
    bool (*calibrate_gyro)(float vert_bias_dps);
} imu_backend_t;

// 由被选中的后端实现（src/imu_e56.cpp 或 src/imu_iwt603.cpp）。
const imu_backend_t *imu_backend_get(void);
