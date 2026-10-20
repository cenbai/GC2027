#include "usb_tx.h"

#include <string.h>

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

// ── 队列与写者 ──────────────────────────────────────────────────────
// 两个环：协议帧（高优先级、整帧原子）+ 文本（可丢、保留最新）。
// 大小取 2 的幂，索引用掩码回绕。都在内部 RAM（不用 PSRAM：跨核共享且要快）。
#define USB_TX_TEXT_RING   16384u   // 16KB：主机未连接/读得慢时在这里积压（桥复位后要几秒~几十秒才重连）
#define USB_TX_FRAME_RING  2048u
#define USB_TX_FRAME_MAX   64u      // 单帧上限（LINK_MAX_PAYLOAD+2 = 34，留余量）
#define USB_TX_TASK_STACK  4096u
#define USB_TX_TASK_PRIO   2        // 低于 radar(3)/x3 解析(5)：核心地位是后台清队列
#define USB_TX_TASK_CORE   0

static uint8_t  s_text[USB_TX_TEXT_RING];
static uint16_t s_text_head, s_text_tail;      // 生产者写 head，消费者写 tail
static uint8_t  s_frame[USB_TX_FRAME_RING];
static uint16_t s_frame_head, s_frame_tail;    // 记录格式：[u16 len][payload]

static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static TaskHandle_t s_task;
static volatile bool s_direct;                 // 任务创建失败 ⇒ 回退直写（阻塞语义）
static volatile uint32_t s_frames_sent, s_frame_drops, s_text_bytes, s_text_drops, s_stalls;

static inline uint16_t text_mask(void)  { return (uint16_t)(USB_TX_TEXT_RING - 1u); }
static inline uint16_t frame_mask(void) { return (uint16_t)(USB_TX_FRAME_RING - 1u); }

// 在环内从 head 处写入 n 字节（自动回绕），并推进 head。调用方持锁。
static void ring_put(uint8_t *ring, uint16_t mask, uint16_t *head, const uint8_t *p, size_t n) {
    size_t first = (size_t)((mask + 1u) - *head);
    if (first > n) first = n;
    memcpy(ring + *head, p, first);
    if (n > first) memcpy(ring, p + first, n - first);
    *head = (uint16_t)((*head + n) & mask);
}

// 帧记录头（u16 长度，小端；可能跨环回绕）。调用方持锁。
static uint16_t frame_peek_len(uint16_t pos) {
    const uint16_t m = frame_mask();
    return (uint16_t)((uint16_t)s_frame[pos] | (uint16_t)((uint16_t)s_frame[(pos + 1u) & m] << 8));
}

static void usb_tx_notify(void) {
    if (s_task != NULL) xTaskNotifyGive(s_task);
}

// ── 文本入队（生产者任意核，非阻塞；满则丢最旧字节）────────────────
// 返回本次写入被拒（截断）的字节数：正常路径 0（丢的是旧数据，不是本次的），
// 仅"单次写入超过整环容量"时才非 0。容量按 RING-1 用，避免"满"与"空"索引歧义。
static size_t text_push(const uint8_t *p, size_t n) {
    if (p == NULL || n == 0) return 0;
    if (s_direct) { Serial.write(p, n); return 0; }
    size_t rejected = 0;
    const uint16_t m = text_mask();
    portENTER_CRITICAL(&s_mux);
    if (n > (USB_TX_TEXT_RING - 1u)) {     // 单次超长：只保留尾部
        rejected = n - (USB_TX_TEXT_RING - 1u);
        s_text_drops += (uint32_t)rejected;
        p += rejected;
        n = USB_TX_TEXT_RING - 1u;
    }
    size_t used = (size_t)((s_text_head - s_text_tail) & m);
    size_t freeb = (USB_TX_TEXT_RING - 1u) - used;
    if (n > freeb) {                       // 丢最旧
        const size_t drop = n - freeb;
        s_text_tail = (uint16_t)((s_text_tail + drop) & m);
        s_text_drops += (uint32_t)drop;
    }
    ring_put(s_text, m, &s_text_head, p, n);
    portEXIT_CRITICAL(&s_mux);
    usb_tx_notify();
    return rejected;
}

// ── 帧入队（整帧原子；满则丢最旧帧）────────────────────────────────
void usb_tx_frame(const uint8_t *f, size_t n) {
    if (f == NULL || n == 0) return;
    if (n > USB_TX_FRAME_MAX) {            // 超限帧不拆、不截断：丢弃并计数
        s_frame_drops++;
        return;
    }
    if (s_direct) { Serial.write(f, n); return; }
    const uint16_t m = frame_mask();
    portENTER_CRITICAL(&s_mux);
    const size_t need = n + 2u;
    size_t used = (size_t)((s_frame_head - s_frame_tail) & m);
    size_t freeb = (USB_TX_FRAME_RING - 1u) - used;
    while (freeb < need) {                 // 腾地方：丢最旧整帧
        const uint16_t len = frame_peek_len(s_frame_tail);
        if (len == 0 || len > USB_TX_FRAME_MAX) {   // 坏记录：直接清空
            s_frame_head = s_frame_tail;
            s_frame_drops++;
            freeb = USB_TX_FRAME_RING - 1u;
            break;
        }
        s_frame_tail = (uint16_t)((s_frame_tail + 2u + len) & m);
        s_frame_drops++;
        used = (size_t)((s_frame_head - s_frame_tail) & m);
        freeb = (USB_TX_FRAME_RING - 1u) - used;
    }
    if (freeb >= need) {
        const uint8_t hdr[2] = {(uint8_t)(n & 0xFFu), (uint8_t)((n >> 8) & 0xFFu)};
        ring_put(s_frame, m, &s_frame_head, hdr, 2);
        ring_put(s_frame, m, &s_frame_head, f, n);
    } else {
        s_frame_drops++;                   // 理论上不会到（环已清空）
    }
    portEXIT_CRITICAL(&s_mux);
    usb_tx_notify();
}

// ── 消费者（仅 usbtx 任务）：取一条帧 ───────────────────────────────
static size_t frame_pop(uint8_t *out, size_t cap) {
    const uint16_t m = frame_mask();
    size_t n = 0;
    portENTER_CRITICAL(&s_mux);
    if (s_frame_head != s_frame_tail) {
        const uint16_t len = frame_peek_len(s_frame_tail);
        if (len == 0 || len > USB_TX_FRAME_MAX || len > cap) {   // 坏记录：清空防卡死
            s_frame_head = s_frame_tail;
            s_frame_drops++;
        } else {
            const uint16_t pos = (uint16_t)((s_frame_tail + 2u) & m);
            size_t first = (size_t)((m + 1u) - pos);
            if (first > len) first = len;
            memcpy(out, s_frame + pos, first);
            if (len > first) memcpy(out + first, s_frame, len - first);
            s_frame_tail = (uint16_t)((s_frame_tail + 2u + len) & m);
            n = len;
        }
    }
    portEXIT_CRITICAL(&s_mux);
    return n;
}

// ── 消费者：取一段文本（<=cap）──────────────────────────────────────
static size_t text_pop(uint8_t *out, size_t cap) {
    const uint16_t m = text_mask();
    size_t n = 0;
    portENTER_CRITICAL(&s_mux);
    size_t used = (size_t)((s_text_head - s_text_tail) & m);
    if (used > 0) {
        n = (used < cap) ? used : cap;
        size_t first = (size_t)((m + 1u) - s_text_tail);
        if (first > n) first = n;
        memcpy(out, s_text + s_text_tail, first);
        if (n > first) memcpy(out + first, s_text, n - first);
        s_text_tail = (uint16_t)((s_text_tail + n) & m);
    }
    portEXIT_CRITICAL(&s_mux);
    return n;
}

// ── 写者：独占 Serial，整段写完再取下一条（HWCDC 内部丢弃时无法补救，见头注）──
static void write_all(const uint8_t *p, size_t n) {
    size_t off = 0;
    bool stalled = false;
    while (off < n) {
        // 主机未连接：数据留在本队列里等，绝不进入 HWCDC 的 flushTXBuffer（会丢最旧
        // 字节）路径——桥复位/重连期间的开机日志因此能保住，恢复后按序补发。
        if (!Serial) {
            if (!stalled) { s_stalls++; stalled = true; }
            vTaskDelay(pdMS_TO_TICKS(5));
            continue;
        }
        // 按 HWCDC 当前可用空间节流：只在有空位时写，避免把 1KB TX 环灌满后触发
        // 框架内部的停读超时/flush 丢字节。
        const int space = Serial.availableForWrite();
        if (space <= 0) {
            if (!stalled) { s_stalls++; stalled = true; }
            vTaskDelay(pdMS_TO_TICKS(1));
            continue;
        }
        size_t chunk = n - off;
        if ((size_t)space < chunk) chunk = (size_t)space;
        const size_t w = Serial.write(p + off, chunk);
        if (w == 0) {
            if (!stalled) { s_stalls++; stalled = true; }
            vTaskDelay(pdMS_TO_TICKS(2));
        } else {
            off += w;
        }
    }
}

static void usb_tx_task(void *arg) {
    (void)arg;
    static uint8_t buf[256];
    uint32_t last_rep = 0, rep_frames = 0, rep_text = 0;
    for (;;) {
        size_t n = frame_pop(buf, sizeof buf);       // 协议帧优先
        if (n > 0) {
            write_all(buf, n);
            s_frames_sent++;
            continue;
        }
        n = text_pop(buf, sizeof buf);               // 再清文本（每次最多 256B）
        if (n > 0) {
            write_all(buf, n);
            s_text_bytes += (uint32_t)n;
            continue;
        }
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100));
        const uint32_t now = millis();
        if (now - last_rep >= 5000u) {               // 丢弃只在变化时打（走队列，自身不阻塞）
            last_rep = now;
            if (s_frame_drops != rep_frames || s_text_drops != rep_text) {
                rep_frames = s_frame_drops;
                rep_text = s_text_drops;
                LOG.printf("[U] USB 发送队列溢出丢弃：帧=%lu 文本=%luB（主机不取数/过载；HWCDC 内部还会另丢字节）\n",
                           (unsigned long)rep_frames, (unsigned long)rep_text);
            }
        }
    }
}

void usb_tx_init(void) {
    if (s_task != NULL || s_direct) return;
    if (xTaskCreatePinnedToCore(usb_tx_task, "usbtx", USB_TX_TASK_STACK, nullptr,
                                USB_TX_TASK_PRIO, &s_task, USB_TX_TASK_CORE) != pdPASS) {
        s_task = nullptr;
        s_direct = true;
        Serial.println("[U] !! usbtx 任务创建失败：回退直写（core1 可能被 USB 阻塞）");
    }
}

void usb_tx_get_stats(usb_tx_stats_t *out) {
    if (out == NULL) return;
    out->frames_sent = s_frames_sent;
    out->frame_drops = s_frame_drops;
    out->text_bytes = s_text_bytes;
    out->text_drops = s_text_drops;
    out->stalls = s_stalls;
}

// ── 文本端口 ────────────────────────────────────────────────────────
size_t UsbLog::write(uint8_t c) {
    return 1 - text_push(&c, 1);
}

size_t UsbLog::write(const uint8_t *buf, size_t n) {
    if (buf == NULL || n == 0) return 0;
    return n - text_push(buf, n);
}

UsbLog LOG;
