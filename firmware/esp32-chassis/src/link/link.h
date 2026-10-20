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
// 单通道定案（2026-09-30 串口资源分配）：USB CDC（Serial）是唯一上位机链路——
// PC 烧录与底盘 MaixCAM 调试桥共用原生 USB 通路（分时插拔），UART1 已让给 IMU，
// UART2=雷达、UART0=臂端相机（预留）。历史双通道（UART1 备用链路）已删除，
// git 历史可查；勿再加回 UART 通道。

#define LINK_MAX_PAYLOAD 32

// 解析器实例（main 里静态分配）。
typedef struct {
    uint8_t st; uint8_t flen; uint8_t fdata[LINK_MAX_PAYLOAD];
    int fidx; uint32_t last_byte_ms;
} link_parser_t;

// 静态初始化用（st=0 即 ST_HDR）。
#define LINK_PARSER_INIT {0, 0, {0}, 0, 0}

// 完整命令帧回调：payload（首字节 0xFE）、payload 长度。
typedef void (*link_cmd_cb_t)(const uint8_t *payload, uint8_t len);

void link_set_cmd_handler(link_cmd_cb_t cb);

// 喂字节与半帧超时复位（超时丢弃，防半帧卡死解析器）。
void link_feed(link_parser_t *p, uint8_t b);
void link_parser_timeout(link_parser_t *p);

// 0xAA 成帧发送：USB CDC（Serial）。
void link_tx_usb(const uint8_t *payload, uint8_t len);

// 命令 ACK（0x01 status），单通道固定回 USB。
void link_ack(uint8_t status);

// 协议帧内多字节大端量的读取。
int32_t  link_read_i32(const uint8_t *p);
uint16_t link_read_u16(const uint8_t *p);
int16_t  link_read_i16(const uint8_t *p);
// 大端 IEEE754 f32：浮点调参命令（如 0x15 KF_PARAM）用，桥侧 struct.pack('>f')。
// 放在 link 层是为了让"协议字节序"只有一个维护点，命令层不再各写一份移位。
float    link_read_f32(const uint8_t *p);

#ifdef __cplusplus
}
#endif

#endif // LINK_H
