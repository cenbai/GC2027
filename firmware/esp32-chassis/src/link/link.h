#ifndef LINK_H
#define LINK_H

#include <stdbool.h>
#include <stdint.h>

#include "crc8.h"

#ifdef __cplusplus
extern "C" {
#endif

// ── 上位机链路层：0xAA 帧解析（USB CDC 单通道）与成帧发送 ──────────────
// 帧格式（docs/底盘固件架构与编码规范.md §八）：
//     0xAA  [len]  [payload...]  [crc8]
//   · len = **len 字节之后到帧尾（含 CRC）的字节数** = payload 长度 + 1；
//     线长 = len + 2（最小 3 字节帧 = 1B payload + CRC）。
//   · payload[0]=0xFE 为命令/上报帧体；payload[0]=0x01 为 ACK（见 link_ack）。
//   · crc8 = CRC-8/ATM（poly=0x07, init=0x00, 不反射, xorout=0），覆盖
//     **len 字节 + 整个 payload**（即除 0xAA 与 CRC 自身外的全部字节）。
// 本层只做成帧/解帧、CRC 校验与 ACK，不含命令语义（命令分发在 main 注册回调）。
// 单通道定案：USB CDC（Serial）是唯一上位机链路——PC 烧录与底盘 MaixCAM 调试桥
// 共用原生 USB 通路（分时插拔）；UART1=IMU、UART2=雷达、UART0=臂端相机。
//
// 为什么加 CRC（2026-10-28 实测）：桥侧 /status 读到过 (2250,43533)、
// (2250,11144702)、heading −4.5/156.2 这类垃圾值，而 ESP 侧日志里标定值一直是
// (2250,2250,180) —— 0x05 状态帧在 USB 串口上被错位/丢字节。旧协议无校验，
// 于是错帧被当成有效帧。现在：CRC 不通过的帧**整帧丢弃并计数**，绝不交给命令/上报
// 消费方；桥侧对反方向的帧做同样的事（protocol.py 的 crc8/wrap/split_reports_ex）。
// ⚠ 这不是安全护栏：只做帧完整性判断，不加心跳/重发/超时/配额。
//
// 线程约定（新架构两个任务都要发帧，必须遵守）：
//   · 收：只有 USB RX 任务读 Serial 并 link_feed() 喂解析器（单写者）；
//     main.cpp 的命令任务不得碰 Serial 输入，否则字节会被两个任务抢。
//   · 发：link_tx_usb() 组完整帧（含 CRC）后单次 Serial.write，保证跨任务整帧原子
//     （状态帧任务 0x05/0x0B/0x3D 与命令任务 ACK/0x09/0x3B 并发发送时不交错）。

// 64 = 解析缓冲上限（与桥 protocol.MAX_PAYLOAD 同值，两侧同口径）：当前最长命令是
// 0x38 扫描（payload 11B），余量留给后续命令。上限变大只加解析缓冲，ACK/上报帧格式不变。
// 上限只服务"接收缓冲容量"，不约束任何命令的具体长度。
#define LINK_MAX_PAYLOAD 64
// len 字段上限：payload + CRC（len 是 1 字节且含 CRC ⇒ payload ≤ 63 时恒成立）
#define LINK_MAX_FRAME_LEN (LINK_MAX_PAYLOAD + 1)
// 帧开销：0xAA + len + crc8
#define LINK_FRAME_OVERHEAD 3

// 上报帧 payload 定长 = 0xFE + cmd + 11B 数据（帧内 len 字段 = 14，线上 16 字节）
#define LINK_REPORT_PAYLOAD 13
#define LINK_REPORT_LEN     14
// ACK payload = {0x01, status}（帧内 len 字段 = 3，线上 5 字节）
#define LINK_ACK_PAYLOAD    2
#define LINK_ACK_LEN        3

// 帧 CRC：对「len 字节 + payload」求 CRC-8/ATM。成帧（link_tx_usb）与校验
// （link_feed）共用本函数，不许各自再写一遍循环。
uint8_t link_frame_crc8(uint8_t len_field, const uint8_t *payload, uint8_t payload_len);

// 解析器实例（main 里静态分配，只由 USB RX 任务使用）。
typedef struct {
    uint8_t st; uint8_t flen; uint8_t fdata[LINK_MAX_FRAME_LEN];
    uint8_t fidx; uint32_t last_byte_ms;
} link_parser_t;

// 静态初始化用（st=0 即 ST_HDR）。
#define LINK_PARSER_INIT {0, 0, {0}, 0, 0}

// 完整命令帧回调：payload（首字节 0xFE）、payload 长度（**不含 CRC**，等于帧内
// len 字段 − 1）。只有 CRC 校验通过才会调用。在 USB RX 任务上下文。
typedef void (*link_cmd_cb_t)(const uint8_t *payload, uint8_t len);

void link_set_cmd_handler(link_cmd_cb_t cb);

// 喂字节与半帧超时复位（超时丢弃，防半帧卡死解析器）。
void link_feed(link_parser_t *p, uint8_t b);
void link_parser_timeout(link_parser_t *p);

// 0xAA 成帧 + CRC 后整帧一次 Serial.write（USB CDC），跨任务原子。
void link_tx_usb(const uint8_t *payload, uint8_t len);

// 命令 ACK（payload {0x01,status}），单通道固定回 USB。
void link_ack(uint8_t status);

// 链路计数（诊断用）：CRC 失败/bad len/超时丢弃的帧数。只读，不加任何动作。
typedef struct {
    uint32_t rx_frames;    // CRC 通过的完整帧（命令）
    uint32_t crc_err;      // CRC 校验失败 ⇒ 整帧丢弃
    uint32_t bad_len;      // len 字段非法（<2 或 >LINK_MAX_FRAME_LEN）
    uint32_t timeout_drop; // 半帧超时复位丢弃
} link_stats_t;

const link_stats_t *link_stats(void);
void link_reset_stats(void);   // 主机回归用；固件不调用

// 协议帧内多字节大端量的读取。
int32_t  link_read_i32(const uint8_t *p);
uint16_t link_read_u16(const uint8_t *p);
int16_t  link_read_i16(const uint8_t *p);
// 大端 IEEE754 f32：0x16 op=1 精定位参数用，桥侧 struct.pack('>f')。
float    link_read_f32(const uint8_t *p);

#ifdef __cplusplus
}
#endif

#endif // LINK_H
