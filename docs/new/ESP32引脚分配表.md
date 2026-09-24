# ESP32-S3 引脚分配表（赛时配置）

| GPIO | 功能 | 方向 | 片上资源 | 备注 |
|---|---|---|---|---|
| 38 | LCD SCLK | OUT | SPI2（GPIO 矩阵） | |
| 39 | LCD MOSI | OUT | SPI2 | |
| 40 | LCD CS | OUT | | 屏侧 CE0（26P 排座第 24 脚） |
| 41 | LCD DC | OUT | | |
| 48 | LCD RST | OUT | | |
| 47 | LCD BL(PWM) | OUT | LEDC | 接 3V3 常亮则可省此脚 |
| 4 | 主链路 TX | OUT | UART | → LuckFox |
| 5 | 主链路 RX | IN | UART | ← LuckFox |
| 6 | CAN TX | OUT | TWAI | 经 6P 收发器 |
| 7 | CAN RX | IN | TWAI | 经 6P 收发器 |
| 11 | 舵机 1 | OUT | LEDC | |
| 12 | 舵机 2 | OUT | LEDC | |
| 13 | 舵机 3 | OUT | LEDC | |

ESP32调试通过USB与LuckFox相连进行。

不接在 ESP32 上：IMU、YDLidar X3、两块 MaixCAM、决策/建图/HMI（均在 LuckFox Pico Ultra）。
