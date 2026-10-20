#ifndef USB_TX_H
#define USB_TX_H

// ── USB CDC 发送队列 + core0 单写者任务（双核主线第二块下放）────────────
// 为什么要有它：USB CDC 写是固件里唯一"主机不读就会被拖住"的出口。此前 loop
// 内的 printf、CAN 事件处理里的打印以及将来的 core0 任务都直接 Serial.write/printf：
//   · 多写者（loop / CAN 事件处理 / 各类 tick）会把二进制帧拆开：同一帧的字节
//     之间挤进文本或另一帧，桥会解码错位；
//   · 写者在 HWCDC 里被 tx_timeout(10ms)/次拖住时，调用它的实时任务跟着停更。
// 现在：所有输出（二进制协议帧 + 文本日志）只做**非阻塞入队**，由 core0 的
// usbtx 任务独占 Serial 发送——core1 实时路径不再进入 USB 写路径；固件侧帧按
// 整帧入队、帧之间不会被文本/他帧插断。Serial.available()/read() 仍在 core1
// 直读，接收路径不受影响。
//
// ⚠ 端到端边界（HWCDC 自身行为，非本队列引入）：Arduino core 2.0.17 的
// HWCDC::write 在 CDC 未连接/停读超过 tx_timeout 时走内部 flushTXBuffer——
// **丢最旧字节并返回请求长度**（不返回 0）。所以写者不直接灌 HWCDC：
//  · 未连接（!Serial）时数据留在本队列等，恢复后按序补发（开机日志得以保留）；
//  · 已连接时按 availableForWrite() 节流，只写有空位的部分，避免灌满 1KB TX 环
//    触发框架的停读超时/flush。
// 仍无法覆盖的残余：USB 断链瞬间 HWCDC 环里的字节可能丢（含帧中间），桥端按
// 4B tag 扫描重同步；本队列保证的是不阻塞生产者、消除多写者插帧、固件侧整帧。
//
// 队列语义：
//  · 协议帧（usb_tx_frame）优先于文本；整帧入队/整帧发送，队列满丢最旧帧并计数。
//  · 文本（LOG.*）队列满丢最旧字节并计数（保留最新日志）。
//  · 生产者永不阻塞（临界区只有一次 memcpy，几十 µs 级）；消费者（usbtx）独自承担
//    HWCDC 写的耗时/等待（主机慢或未连接时只拖慢自己，不回传到 core1）。
//  · 任务创建失败时自动回退为直写（功能不变，回到阻塞语义）。

#include <Arduino.h>
#include <stddef.h>
#include <stdint.h>

typedef struct {
    uint32_t frames_sent;    // 已发送协议帧数
    uint32_t frame_drops;    // 队列满丢弃的帧数
    uint32_t text_bytes;     // 已发送文本字节数
    uint32_t text_drops;     // 队列满丢弃的文本字节数
    uint32_t stalls;         // 写者因"未连接/无空间"进入等待的次数
} usb_tx_stats_t;

// setup 早期（Serial.begin 之后）调用：创建 core0 写者任务。可重复调用，无副作用。
void usb_tx_init(void);
// 二进制协议帧：整帧入队（帧长上限见 usb_tx.cpp；超过则丢弃并计数）。
void usb_tx_frame(const uint8_t *f, size_t n);
void usb_tx_get_stats(usb_tx_stats_t *out);

// 文本输出端口：printf/println/print 全部经队列（替代直接 Serial.printf 等）。
class UsbLog : public Print {
public:
    size_t write(uint8_t c) override;
    size_t write(const uint8_t *buf, size_t n) override;
};
extern UsbLog LOG;

#endif // USB_TX_H
