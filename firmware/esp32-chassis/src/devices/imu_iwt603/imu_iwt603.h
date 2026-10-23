// ── 维特智能 IWT603 IMU —— WIT 私有协议层（UART 传输 + 帧解析 + 寄存器命令）──
// 资料来源与坑记录见 temp/wit_iwt603/PROTOCOL_NOTES.md（WZSTATIC 静默归零、
// 命令帧间隔等）。本层只做"硬件面"：UART 收发、0x55 帧解析、寄存器读写命令序列。
// 零偏采样/安装方向/垂直轴投影/航向积分等"策略面"在 chassis/Imu.cpp（唯一策略层）。
//
// 接线：模块 TX → ESP32 RX（IWT603_RX_PIN=GPIO15），模块 RX ← ESP32 TX
// （IWT603_TX_PIN=GPIO16），VCC=5V，共地。Molex 6P 注意 TX/RX 交叉。
//
// ── 串口资源分配（2026-09-30 用户定案）────────────────────────────────────
// ESP32-S3 共 3 个硬件 UART，原生 USB（USB CDC）= 唯一上位机链路（PC 烧录与
// 底盘 MaixCAM 调试桥共用，分时插拔）。分配：UART1=IMU（本驱动，GPIO15/16，
// 原 MaixCAM 备用链路已让出）、UART2=雷达（x3_lidar，RX=GPIO6 / M_CTR=GPIO7，
// 2026-10-06 边沿探针定案——09-30 的 7/6 对调实测反了）、
// UART0=臂端相机（GPIO43=TX/44=RX，预留，驱动未写）。
//
// 协议要点（WIT Standard Communication Protocol）：
//   上报帧：0x55 TYPE + 8 数据字节 + SUM（低 8 位累加和），固定 11 字节，
//           小端有符号 short。我们用 0x51(acc)/0x52(gyro)/0x53(angle)/0x5F(读回)。
//   写命令：FF AA ADDR DATAL DATAH；任何写操作必须先解锁
//           （FF AA 69 88 B5，10s 超时自动锁）再保存（FF AA 00 00 00）。
//   ⚠ 命令帧间必须留 ≥50ms 间隔（IWT_CMD_GAP_MS）：连发会被模块解析器整体吞掉。
//   陀螺量程固定 ±2000°/s（不可设），gyro = raw/32768*2000 °/s。

#pragma once

#include <stdint.h>

#ifndef IWT603_RX_PIN
#define IWT603_RX_PIN 15  // ESP32 收 ← 模块 TX（UART1，原 MaixCAM 备用链路 RX 脚）
#endif
#ifndef IWT603_TX_PIN
#define IWT603_TX_PIN 16  // ESP32 发 → 模块 RX（UART1，原 MaixCAM 备用链路 TX 脚）
#endif

#ifndef IWT603_BAUD
#define IWT603_BAUD 115200            // 目标工作波特率
#endif
#define IWT603_ONLINE_TIMEOUT_MS 1500 // 等首帧超时

// 模块输出配置（上电写入，保存到模块 Flash）
#ifndef IWT603_RSW
#define IWT603_RSW 0x000E   // RSW：ACC(bit1)|GYRO(bit2)|ANGLE(bit3)；关 TIME/MAG 省带宽
#endif
#ifndef IWT603_RRATE
#define IWT603_RRATE 0x09   // 输出率 100Hz（0x0B=200Hz 三帧并行 ~6.6KB/s，115200 余量小，先 100）
#endif

// WIT 寄存器地址
#define IWT_REG_SAVE       0x00
#define IWT_REG_CALSW      0x01
#define IWT_REG_RSW        0x02
#define IWT_REG_RRATE      0x03
#define IWT_REG_BAUD       0x04
#define IWT_REG_GXOFFSET   0x08
#define IWT_REG_GYOFFSET   0x09
#define IWT_REG_GZOFFSET   0x0A
#define IWT_REG_READADDR   0x27
#define IWT_REG_VERSION    0x2E
#define IWT_REG_WZTIME     0x6E
#define IWT_REG_WZSTATIC   0x6F

// WIT 波特率寄存器值 ↔ bps（写 BAUD 寄存器用）
#define IWT_BAUD_VAL_9600    0x02
#define IWT_BAUD_VAL_115200  0x06

typedef struct {
    float    acc[3];        // g
    float    gyr[3];        // °/s（已按固定量程 ±2000°/s 换算，未乘任何标度）
    float    euler_deg[3];  // 姿态角 ° [roll pitch yaw]（0x53 帧原始值）
    uint32_t rx_frames;     // 收到合法帧总数（诊断）
    uint32_t rx_bad;        // 校验失败帧数（诊断）
    bool     gyro_fresh;    // 自上次读取后收到过新陀螺帧
    bool     acc_fresh;
    bool     angle_fresh;
} iwt603_data_t;

// UART 初始化 + 等首帧（波特率自适应：115200 → 921600 → 9600 逐档探测，
// 非目标档按官方流程 解锁→写BAUD→切换→再解锁→保存 升级，保存必须在新波特率下发）。
// 返回 false = 模块无响应（检查接线/供电/波特率）。
bool iwt603_begin(void);

// 主循环泵：排空接收缓冲 + 解析帧。每收到一帧合法 0x52 置 gyro_fresh。
// 返回 true = 本次调用收到了新陀螺帧（策略层据此推进积分）。
bool iwt603_pump(void);

const iwt603_data_t *iwt603_get(void);

// ── 寄存器命令（内部自动 解锁→写→保存；多寄存器在一次解锁会话内完成）────────
// 写后立即 SAVE 到模块 Flash。返回 false = 串口发送失败。
bool iwt603_write_reg(uint8_t addr, uint16_t val);
bool iwt603_write_regs(const uint8_t *addr_val_pairs, uint8_t pair_count);  // {addr,val} 交替
// 读寄存器：FF AA 27 addr 00 → 0x5F 帧回 4 个寄存器。超时无应答返回 false。
// out 至少 4 个元素（从 addr 起的 4 个寄存器值，未收到的为 0）。
bool iwt603_read_reg(uint8_t addr, uint16_t *out4, uint32_t timeout_ms);
