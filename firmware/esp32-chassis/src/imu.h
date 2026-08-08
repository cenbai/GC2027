#pragma once

// yahboom E56 高精度 IMU 姿态传感器（串口 TTL，115200 8N1，内置姿态解算）
// 接线：GPIO6(TX)→IMU RX，GPIO7(RX)←IMU TX，共地
// 协议：0x7E 0x23 LENGTH FUNCTION DATA... SUM（SUM=帧头到校验位前累加低8位）
// 功能码：0x04 原始数据 / 0x16 四元数 / 0x26 欧拉角(弧度) / 0x32 气压，默认 25Hz 自动上报
// 协议来源：yahboom 官网 IMU_Sensor 资料包 Communication Protocol.xlsx + ESP32 官方源码

#include <stdint.h>

typedef struct {
    float acc[3];      // 加速度 g
    float gyr[3];      // 角速度 °/s
    float mag[3];      // 磁力计（相对值）
    float quat[4];     // 四元数 w x y z
    float euler[3];    // 欧拉角 弧度 [roll pitch yaw]
    float baro[4];     // 高度m 温度℃ 气压Pa 气压差Pa
    uint8_t version[3];
    uint32_t frame_cnt; // 有效帧计数
    uint32_t bad_cnt;   // 校验失败/未知帧计数
} imu_data_t;

bool imu_init(void);
void imu_update(void);                 // 主循环轮询：读串口+解析
const imu_data_t *imu_get(void);
