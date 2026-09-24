# LuckFox Pico Ultra 引脚分配表（赛时配置）

| 管脚 | GPIO | 功能 | 方向 | 片上资源 | 备注 |
|---|---|---|---|---|---|
| 72 | GPIO2_B0_d | 雷达 RX | IN | UART0_RX_M1 | ← YDLidar X3 TX |
| 73 | GPIO2_B1_d | 雷达 TX | OUT | UART0_TX_M1 | → YDLidar X3 RX |
| 32 | GPIO1_A0_d | 底盘 MaixCAM TX | OUT | UART3_TX_M0 | |
| 33 | GPIO1_A1_d | 底盘 MaixCAM RX | IN | UART3_RX_M0 | |
| 53 | GPIO1_C5_d | 臂端 MaixCAM TX | OUT | UART4_TX_M1 | |
| 52 | GPIO1_C4_d | 臂端 MaixCAM RX | IN | UART4_RX_M1 | |
| 59 | GPIO1_D3_d | ESP32 TX | OUT | UART5_TX_M1 | 唯一控制链路 |
| 58 | GPIO1_D2_d | ESP32 RX | IN | UART5_RX_M1 | |
| 71 | GPIO2_A7_d | IMU SCL | OUT | I2C3_SCL_M0 | E56 走 I2C |
| 70 | GPIO2_A6_d | IMU SDA | I/O | I2C3_SDA_M0 | |
| 25 / 26 | GPIO1_B2_d / GPIO1_B3_u | 调试控制台 | — | UART2_M1 | 板载 2pin 排针，不接外设 |

| 分类 | 管脚 | 说明 |
|---|---|---|
| 已用 | 见上表 | **10 脚** |
| 保留 | 25, 26 | UART2 控制台 |
| 板载占用（不可挪用） | SDIO 组（WiFi）、ETH、CSI、I2S/CODEC（喇叭+麦克风）、eMMC | |
| 停用 | UART1 组 | 板载蓝牙占用 M0，排针 M1 要用需先停蓝牙 |
| 空闲 | LCD_D0~D17 组、SPI0 组（48~51）、GPIO1_C7_d(55)、GPIO1_D0/D1(56/57)、GPIO2_A2/A3(66/67)、GPIO4_C0/C1(144/145, SARADC)、其余 PWM | 可扩展 |

资源占用：**UART 4/6**（UART0 雷达 / UART3 底盘 / UART4 臂端 / UART5 ESP32；UART2 控制台、UART1 蓝牙）、**I2C 1/5**（I2C3 → IMU）、SPI 0/2、USB Host 1（ESP32 烧录）。

## 接线注意

- 雷达、两块 MaixCAM 走 **5V** 供电，IMU 走 **3V3**；大电流外设不要从 3V3 取电。
- 雷达与 IMU 在排针上是连续四脚（70~73），可并成一组线束。
- 设备树里 `uart0/uart3/uart4` 同时列了 M0 与 M1 两组 pinctrl，启用时**只保留要用的那一组**。
- UART0 只用 TX/RX，**不要启用 CTS/RTS**，否则会占掉 70/71，与 IMU 的 I2C3 冲突。
- ESP32 烧录经 USB，需确认 LuckFox 该 USB 口工作在 **Host 模式**（当前设备树是 `dr_mode = "peripheral"`）。
