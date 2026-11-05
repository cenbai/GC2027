#ifndef PINS_H
#define PINS_H

// ── 引脚表：GC2027PCB-v260921 原理图（CAN 已按新板改到 GPIO3/4）─────
// 网络名以"对端模块的脚名"命名：TX-<对端> = 对端发、本机收。
//   TX-CAN  = GPIO4  → CAN_TX_PIN       RX-CAN  = GPIO5  → CAN_RX_PIN
// 注意：CAN 收发器的 TXD 是输入脚，故 TX-CAN 直接由本机 TX 驱动（同常见
// TJA1050/SN65HVD230 模块的 TXD 命名）。若实测仍无 ACK，先怀疑这一对反过来。
//
// ⚠ 读原理图规则：核心板符号每行有两个数字——框外(22/21/20/19…)是引脚编号，
//   **框内(GND/5Vin/14/13/12…)才是 ESP32 功能脚号**。本表一律是功能脚号。
//
// ── 串口资源分配（2026-09-30 用户定案，取代 09-29"决策暂缓"状态）──────────
// 原生 USB（USB CDC）= 唯一上位机链路：PC 烧录与底盘 MaixCAM 调试桥共用，
// 分时插拔，不占 UART。三个硬件 UART 分配：
//   UART1 = IWT603 IMU   GPIO15(RX ← 模块TX) / GPIO16(TX → 模块RX)
//           宏在 devices/imu_iwt603/imu_iwt603.h（IWT603_RX_PIN/TX_PIN）
//   UART2 = YDLIDAR X3 雷达  GPIO6(RX ← 雷达Tx) / GPIO7(M_CTR PWM 输出)
//           宏在 devices/x3_lidar/x3_lidar.h（X3_RX_PIN/X3_MCTR_PIN；X3 无 RX 线)
//           ⚠ 2026-10-06 边沿探针实测定案：本板 TX=GPIO6、M_CTR=GPIO7，
//             推翻 09-30"RX 收 7 / M_CTR 占 6"的对调定案（旧案实测反了）
//   UART0 = 臂端 MaixCAM（已实现，2026-10-08 实机双向打通）
//           GPIO44(RX ← 相机TX) / GPIO43(TX → 相机RX)，宏见下 ARM_CAM_*
//           （UART0 原生脚位，Serial0 不需重映射）；驱动 src/link/arm_link.{h,cpp}
//
// 已实现（均已实机验证）：
//   TX-CAN    GPIO4    CAN_TX_PIN      ZDT 电机 CAN 总线（500kbps，TWAI 专用外设）
//   RX-CAN    GPIO5    CAN_RX_PIN      （2026-11-03 新板改线；方向由探针回环实测，见下）
//   IMU RX    GPIO15   IWT603_RX_PIN   UART1（原 MaixCAM 备用链路让出，2026-09-30 bringup 实测）
//   IMU TX    GPIO16   IWT603_TX_PIN
//   雷达 RX   GPIO6    X3_RX_PIN       UART2（2026-10-06 边沿探针定案，09-30 定案实测反了）
//   雷达 PWM  GPIO7    X3_MCTR_PIN     LEDC 转速控制（与 RX 对调，随 10-06 定案）
//
// 舵机 SIG（当前接线；宏定义在 src/config/manip.h，物理负载与原理图网络名相反）：
//   转臂 SIG    GPIO14   舵机信号（原理图网络名"夹爪 SIG"）
//   物料 SIG    GPIO13   舵机信号
//   雷达收放 SIG GPIO12  舵机信号（mast，注意与"雷达 X3"是两回事）
//   夹爪 SIG    GPIO11   舵机信号（原理图网络名"机械臂 SIG"）
//   ⚠ 2026-10-08 起转臂/夹爪两路与原理图网络名对调；以 config/manip.h 的 SERVO_PIN_* 为准
//   LCD SCL/SDA          原理图走线密集、读图不确定，待 LCD 插上实测
//
// 实机探测（2026-09-26，板上只插 IMU+CAN；内部上拉/下拉回读）：
//   GPIO4/5 = 有外部上拉（当时 IMU 的 I2C 上拉）；现 GPIO4 = CAN TX、GPIO5 = CAN RX
//   GPIO17/18 = 有外部上拉（CAN 收发器）  → 当时确认 TX/RX-CAN（旧板网络）
//   GPIO1/2/3/6~16/21 = 悬空（对应模块未插）；GPIO38~42、45~48 = 待查
//
// 2026-11-03 新板 CAN 引脚实测（探针固件，SN65HVD230 模块）：
//   回环判据：把候选 TX 脚驱动低（显性），看候选 RX 脚是否跟随。
//   GPIO4 → GPIO5：drive1=1 / drive0=0（跟随）  ⇒ GPIO4 = 收发器 TXD = 本机 TX
//                                                  GPIO5 = 收发器 RXD = 本机 RX
//   GPIO3 → GPIO4：drive0 时 GPIO4 恒为 1（不跟随）⇒ 3/4 那一组不是收发器所在
//   电平参考：GPIO4/GPIO5 悬空与内部上下拉都读 1（外部上拉 + 收发器输出）。
//
// 任务码显示装置（TJC8048X270_011N 串口屏，2026-11-03 定案）：
//   TX-HMI    GPIO43    TJC_HMI_TX_PIN   宏在 devices/tjc_hmi/tjc_hmi.h（本机发 → 屏 RX）
//   RX-HMI    （未接）   TJC_HMI_SCREEN_TX_PIN  屏 TX；本模块只写不读
//            ⚠ 三个硬件 UART 已满（UART0=臂相机 / UART1=IMU / UART2=雷达），
//              屏只写不读，故在 GPIO43 上**位操作**产生 UART 波形（9600 8N1，CPU 周期
//              计数器定时 240MHz/9600=25000 周期/位），不占 UART。
//   引脚分配（2026-11-03 用户定案）：GPIO17/18 让给臂端相机（TX=17 / RX=18），
//   屏 RX 挪到 GPIO43。屏要读回执时再把它的 TX 接到一个空闲脚。
//   面板 R/B 通道相反（送 31 显红），模块内 TJC_HMI_RB_SWAP 统一交换。
//
// 构建注意：模组是 ESP32-S3-N16R8，flash/PSRAM 配置见 platformio.ini
//   （Arduino 框架下按 4MB 构建会"上电即复位循环、串口无输出"）。

#define CAN_TX_PIN   4
#define CAN_RX_PIN   5

// 臂端 MaixCAM（UART0 重映射到 GPIO17/18）：**本机 TX=GPIO17 → 对端 RX，对端 TX → 本机 RX=GPIO18**。
// 2026-11-03 用户定案：43/44 让给串口屏（屏 RX 在 43），相机挪到 17/18（原屏 TX/RX 那两个脚）。
// UART0 通过 GPIO 矩阵重映射，引脚在 arm_link 的 Serial0.begin() 里显式传入。
// ⚠ 相机侧的坑在对端：MaixCAM 的 UART0 默认被系统 maix comm protocol 占用
//   （sys_conf.ini [comm] method=uart），必须置 none，否则整帧被它吞掉。
#define ARM_CAM_RX_PIN 17
#define ARM_CAM_TX_PIN 18

#endif // PINS_H
