#ifndef LINK_H
#define LINK_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// ── 上位机链路层：0xAA 帧解析（USB CDC + UART1 双通道共用协议）与成帧发送 ──
// 协议格式：0xAA <len 1B> <payload len B>，payload[0]=0xFE 为命令帧。
// 本层只做成帧/解帧与回源 ACK，不含命令语义（命令分发在 main 注册回调）。
// USB CDC（Serial）是主链路（MaixCAM 调试桥），UART1 是备用链路。

#define LINK_MAX_PAYLOAD 32

// 解析器实例（双通道各持一个，main 里静态分配）。
typedef struct {
    uint8_t st; uint8_t flen; uint8_t fdata[LINK_MAX_PAYLOAD];
    int fidx; uint32_t last_byte_ms;
} link_parser_t;

// 静态初始化用（st=0 即 ST_HDR）。
#define LINK_PARSER_INIT {0, 0, {0}, 0, 0}

// 完整命令帧回调：payload（首字节 0xFE）、payload 长度、是否来自 USB CDC
//（false = UART1；ACK 需要按源通道回发）。
typedef void (*link_cmd_cb_t)(const uint8_t *payload, uint8_t len, bool from_usb);

// 创建 UART1 发送互斥锁；setup() 最早调用（Serial1.begin 之后）。
// 返回互斥锁是否创建成功（false 时 UART1 发送将无锁保护，需现场处理）。
bool link_init(void);
void link_set_cmd_handler(link_cmd_cb_t cb);

// 喂字节与半帧超时复位（超时丢弃，防半帧卡死解析器）。
void link_feed(link_parser_t *p, uint8_t b, bool from_usb);
void link_parser_timeout(link_parser_t *p);

// 0xAA 成帧发送：USB CDC（Serial）/ UART1（带互斥锁，跨任务调用安全）。
void link_tx_usb(const uint8_t *payload, uint8_t len);
void link_tx_uart1(const uint8_t *payload, uint8_t len);

// ACK 回源通道：USB 命令的 ACK 回 USB（MaixCAM 遥控），UART 命令回 UART1。
void link_ack(uint8_t status, bool to_usb);

// 协议帧内多字节大端量的读取。
int32_t  link_read_i32(const uint8_t *p);
uint16_t link_read_u16(const uint8_t *p);
int16_t  link_read_i16(const uint8_t *p);

#ifdef __cplusplus
}
#endif

#endif // LINK_H
