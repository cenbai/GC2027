#ifndef LINK_H
#define LINK_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// ── 上位机链路层：0xAA 帧解析（USB CDC 单通道）与成帧发送 ──────────────
// 协议格式：0xAA <len 1B> <payload len B>，payload[0]=0xFE 为命令帧。
// 本层只做成帧/解帧与 ACK，不含命令语义（命令分发在 main 注册回调）。
// 单通道定案：USB CDC（Serial）是唯一上位机链路——PC 烧录与底盘 MaixCAM 调试桥
// 共用原生 USB 通路（分时插拔）；UART1=IMU、UART2=雷达、UART0=臂端相机。
//
// 线程约定（新架构两个任务都要发帧，必须遵守）：
//   · 收：只有 USB RX 任务读 Serial 并 link_feed() 喂解析器（单写者）；
//     main.cpp 的命令任务不得碰 Serial 输入，否则字节会被两个任务抢。
//   · 发：link_tx_usb() 组完整帧后单次 Serial.write，保证跨任务整帧原子
//     （状态帧任务 0x05/0x0B 与命令任务 ACK/0x09/0x3B 并发发送时不交错）。

// 64：容纳单帧连续路径命令（0x0C PATH_LEG：n≤14 点位 = 5+4n ≤ 61 字节）。
// 上限变大只加解析缓冲，ACK/上报帧格式不变。
#define LINK_MAX_PAYLOAD 64

// 解析器实例（main 里静态分配，只由 USB RX 任务使用）。
typedef struct {
    uint8_t st; uint8_t flen; uint8_t fdata[LINK_MAX_PAYLOAD];
    int fidx; uint32_t last_byte_ms;
} link_parser_t;

// 静态初始化用（st=0 即 ST_HDR）。
#define LINK_PARSER_INIT {0, 0, {0}, 0, 0}

// 完整命令帧回调：payload（首字节 0xFE）、payload 长度。在 USB RX 任务上下文调用。
typedef void (*link_cmd_cb_t)(const uint8_t *payload, uint8_t len);

void link_set_cmd_handler(link_cmd_cb_t cb);

// 喂字节与半帧超时复位（超时丢弃，防半帧卡死解析器）。
void link_feed(link_parser_t *p, uint8_t b);
void link_parser_timeout(link_parser_t *p);

// 0xAA 成帧发送：整帧一次 Serial.write（USB CDC），跨任务原子。
void link_tx_usb(const uint8_t *payload, uint8_t len);

// 命令 ACK（0x01 status），单通道固定回 USB。
void link_ack(uint8_t status);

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