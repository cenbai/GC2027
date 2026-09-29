#ifndef PINS_H
#define PINS_H

// ── 引脚表：GC2027PCB-v260921 原理图 ─────────────────────────────
// 网络名以"对端模块的脚名"命名：TX-<对端> = 对端发、本机收。
//   TX-底盘 = GPIO15 → UART_RX_PIN      RX-底盘 = GPIO16 → UART_TX_PIN
//   TX-CAN  = GPIO17 → CAN_TX_PIN       RX-CAN  = GPIO18 → CAN_RX_PIN
// 注意：CAN 收发器的 TXD 是输入脚，故 TX-CAN 直接由本机 TX 驱动（同常见
// TJA1050/SN65HVD230 模块的 TXD 命名）。若实测仍无 ACK，先怀疑这一对反过来。
//
// ⚠ 读原理图规则：核心板符号每行有两个数字——框外(22/21/20/19…)是引脚编号，
//   **框内(GND/5Vin/14/13/12…)才是 ESP32 功能脚号**。本表一律是功能脚号。
//
// 已实现（均已实机验证）：
//   TX-底盘   GPIO15   UART_RX_PIN    底盘 MaixCAM 串口（UART1 备用链路）
//   RX-底盘   GPIO16   UART_TX_PIN
//   TX-CAN    GPIO17   CAN_TX_PIN      ZDT 电机 CAN 总线（500kbps，TWAI 专用外设）
//   RX-CAN    GPIO18   CAN_RX_PIN
//   IWT603 IMU GPIO5   UART0 重映射 RX ← 模块 TX（旧 SCL-IMU 焊盘改接，E56 已移除）
//           GPIO4      UART0 重映射 TX → 模块 RX（旧 SDA-IMU 焊盘；焊盘带 I2C 上拉，
//                      UART 推挽可容忍）。WIT 私有协议，见 devices/imu_iwt603/
//
// 新板新增、尚未实现（仅按原理图登记，模块未插、未经实机验证）：
//   夹爪 SIG    GPIO14   舵机信号
//   物料 SIG    GPIO13   舵机信号
//   雷达 SIG    GPIO12   舵机信号
//   机械臂 SIG  GPIO11   舵机信号
//   RX-机械臂   GPIO7    臂端 MaixCAM 串口（对端发、本机收）
//   TX-机械臂   GPIO6    臂端 MaixCAM 串口（本机发、对端收）
//   TX-雷达/RX-雷达      原理图另处标注，脚位待核实
//   LCD SCL/SDA          原理图走线密集、读图不确定，待 LCD 插上实测
//
// 串口资源盘点（2026-09-29，决策暂缓）：S3 共 3 个硬件 UART，USB 烧录/MaixCAM
// 主链路走原生 USB 不占 UART。UART2=雷达、UART1=MaixCAM 备用链路、UART0=IMU。
// 若 UART0 不可用再议让 UART1（权宜之计，见 devices/imu_iwt603/imu_iwt603.h 注释）。
//
// 实机探测（2026-09-26，板上只插 IMU+CAN；内部上拉/下拉回读）：
//   GPIO4/5 = 有外部上拉（当时 IMU 的 I2C 上拉；IWT603 改 UART 后上拉仍在，可容忍）
//   GPIO17/18 = 有外部上拉（CAN 收发器）  → 确认 TX/RX-CAN
//   GPIO1/2/3/6~16/21 = 悬空（对应模块未插）；GPIO38~42、45~48 = 待查
//
// 构建注意：模组是 ESP32-S3-N16R8，flash/PSRAM 配置见 platformio.ini
//   （Arduino 框架下按 4MB 构建会"上电即复位循环、串口无输出"）。

#define UART_RX_PIN  15
#define UART_TX_PIN  16
#define CAN_TX_PIN   17
#define CAN_RX_PIN   18

#endif // PINS_H
