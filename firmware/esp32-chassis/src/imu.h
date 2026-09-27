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

// ── 纯陀螺仪 Z 轴积分航向（弧度，连续，无回绕）──────────────
// 参考 zpclyn 河北冠 HWT101 方案：E56 融合欧拉角混入磁力计，
// 电机电流磁场干扰下假漂（实测：直线移动假漂 -28°、停止后回漂 6°+）；
// 陀螺仪积分不受磁场影响，静止零漂由开机静止采样校准。
// 比赛流程中 map_calibrate / TURN_TO 锚定会周期重置基准（等价 HWT101_AngleCheck）。
float imu_yaw_gyro_rad(void);

// ── E56 官方校准（UART2 直发命令）─────────────────────────────
// 陀螺仪/加速度计校准（协议 0x70）：车必须完全静止时触发。
// 校准将 IMU 内部零偏/标度写入 EEPROM——从未校准过的 IMU 标度可能
// 偏差 1.5%（实测 2026-08-16：360° 转向原始积分仅 354.68°）。
// 返回：true=命令已发送（结果经串口打印 0x81 应答）。
bool imu_calibrate_gyro(void);

// ── 运行时可调陀螺标度（0x12 SET_GYRO_SCALE，调试台/页面微调用）──────
// 三个标度都是【陀螺原始角速度 → 实际使用的角速度】的乘数：
//   coarse = 全局量程补偿（模块量程被写坏后的兜底）
//   cw/ccw = 方向相关细标度（物理顺时针/逆时针各一条）
// 编译期宏是初值；运行时改的值只存 RAM，ESP32 复位即回到宏值——所以每次
// 改完和每次 BOOT 都由固件主动上报 0x0B（桥/httpd 的 /status 里回读）。
// 超界参数被逐项忽略（保持原值），不会把标度打成离谱值。
void imu_set_gyro_scale(float cw, float ccw, float coarse);
void imu_get_gyro_scale(float *cw, float *ccw, float *coarse);
