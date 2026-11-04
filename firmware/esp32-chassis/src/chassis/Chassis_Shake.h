#ifndef CHASSIS_CHASSIS_SHAKE_H
#define CHASSIS_CHASSIS_SHAKE_H

#include <stdint.h>

// 晃动幅度统计（IMU 加速度计口径）
// 职责：把 IMU 0x51 加速度按滚动窗统计成"车体晃动幅度"，作为 ZDT 速度环 PID 调参的反馈源。
// 单位：g（1g = 9.80665 m/s²）；窗口默认 96×20ms ≈ 1.92s。
// 依赖：devices/imu_iwt603（只读 acc[]）。
// 禁止：参与任何控制/判据（纯观测）；不得用角速度或轮位置替代。
//
// 口径（为什么这么定义）：
//  车体有静态倾角时水平面里本来含重力投影 ⇒ 直接取模长会把"一个倾角"算成永久晃动。
//  因此水平量取**去直流**后的 RMS / 峰峰值：先求窗内均值，再算 E[x²]−mean² 与 max−min。
//  z 轴同口径（判断上下颠簸）。

typedef struct {
    float ah_rms_g;   // 水平合矢量去直流 RMS（g）
    float ah_p2p_g;   // 水平合矢量峰峰值（g）
    float az_rms_g;   // 垂直轴去直流 RMS（g）
    float ah_mean_g;  // 水平合矢量均值（g）——只是静态倾角证据，不是晃动
    uint8_t n;        // 窗内样本数
    bool valid;       // n 达到下限才置位
} chassis_shake_t;

void Chassis_Shake_Init(void);
// 20ms 采样一拍（由底盘控制任务调用；不驱动、不判据，只统计）
void Chassis_Shake_Tick(void);
const chassis_shake_t *Chassis_Shake_Get(void);

#endif // CHASSIS_CHASSIS_SHAKE_H
