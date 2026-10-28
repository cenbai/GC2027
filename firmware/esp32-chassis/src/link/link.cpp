#include "link.h"

#include <Arduino.h>
#include <string.h>

// ── 0xAA 帧解析状态机（USB CDC 单通道，USB RX 任务逐字节喂入）──────────
// 帧：0xAA [len] [payload...] [crc8]，len = payload 长度 + 1（含 CRC），
// CRC 覆盖「len 字节 + payload」。解析器把 payload 与 CRC 一起收在 fdata 里，
// 收满 len 字节后校验 CRC：通过才回调（payload 长度 = len − 1），失败整帧丢弃。
enum { ST_HDR, ST_LEN, ST_DAT };
static const uint32_t LINK_FRAME_TIMEOUT_MS = 50;

static link_cmd_cb_t g_cmd_cb = NULL;
static link_stats_t g_stats;

uint8_t link_frame_crc8(uint8_t len_field, const uint8_t *payload, uint8_t payload_len) {
    // CRC 起点是 len 字节本身（它是帧字段，同样可能被串口噪声改写）
    uint8_t crc = link_crc8_update(0x00, len_field);
    for (uint8_t i = 0; i < payload_len; ++i) crc = link_crc8_update(crc, payload[i]);
    return crc;
}

const link_stats_t *link_stats(void) { return &g_stats; }
void link_reset_stats(void) { memset(&g_stats, 0, sizeof g_stats); }

void link_set_cmd_handler(link_cmd_cb_t cb) { g_cmd_cb = cb; }

void link_parser_timeout(link_parser_t *p) {
    if (p->st != ST_HDR && millis() - p->last_byte_ms > LINK_FRAME_TIMEOUT_MS) {
        p->st = ST_HDR;
        p->fidx = 0;
        g_stats.timeout_drop++;
    }
}

void link_feed(link_parser_t *p, uint8_t b) {
    p->last_byte_ms = millis();
    switch (p->st) {
    case ST_HDR: if (b == 0xAA) p->st = ST_LEN; break;
    case ST_LEN:
        // len 最小 2 = 1B payload + CRC；最大 = payload 上限 + CRC
        if (b >= 2 && b <= LINK_MAX_FRAME_LEN) {
            p->flen = b; p->fidx = 0; p->st = ST_DAT;
        } else {
            g_stats.bad_len++;
            p->st = ST_HDR;
        }
        break;
    case ST_DAT:
        p->fdata[p->fidx++] = b;
        if (p->fidx >= p->flen) {
            const uint8_t payload_len = (uint8_t)(p->flen - 1u);
            if (link_frame_crc8(p->flen, p->fdata, payload_len) == p->fdata[payload_len]) {
                g_stats.rx_frames++;
                if (g_cmd_cb != NULL) g_cmd_cb(p->fdata, payload_len);
            } else {
                // 错帧整帧丢弃：绝不交给命令分发（旧协议正是这里静默放行了
                // 错位的 0x05/命令帧）。计数供 5s 降频日志与主机回归断言。
                g_stats.crc_err++;
            }
            p->st = ST_HDR;
        }
        break;
    }
}

void link_tx_usb(const uint8_t *d, uint8_t len) {
    if (d == NULL || len == 0 || len > LINK_MAX_PAYLOAD) return;
    // 先在局部缓冲里组完整帧（含 CRC）再单次 write：状态帧任务与命令任务并发发帧时，
    // 分几次 write 的头/长度/数据/CRC 会被对方插进来，帧流写花。
    uint8_t frame[LINK_MAX_PAYLOAD + LINK_FRAME_OVERHEAD];
    frame[0] = 0xAA;
    frame[1] = (uint8_t)(len + 1u);          // len = payload + CRC
    memcpy(&frame[2], d, len);
    frame[2 + len] = link_frame_crc8(frame[1], d, len);   // 覆盖 len 字节 + payload
    Serial.write(frame, (size_t)len + 3u);
}

void link_ack(uint8_t status) {
    uint8_t buf[LINK_ACK_PAYLOAD] = {0x01, status};
    link_tx_usb(buf, LINK_ACK_PAYLOAD);
}

int32_t link_read_i32(const uint8_t *p) {
    const uint32_t value = ((uint32_t)p[0] << 24) |
                           ((uint32_t)p[1] << 16) |
                           ((uint32_t)p[2] << 8) |
                           (uint32_t)p[3];
    return (int32_t)value;
}
uint16_t link_read_u16(const uint8_t *p) { return ((uint16_t)p[0] << 8) | p[1]; }
int16_t  link_read_i16(const uint8_t *p) { return (int16_t)link_read_u16(p); }

float link_read_f32(const uint8_t *p) {
    // 先按大端拼出 IEEE754 位模式再 memcpy 成 float：不走指针强转，避免
    // 严格别名/对齐问题。
    const uint32_t bits = ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
                          ((uint32_t)p[2] << 8) | (uint32_t)p[3];
    float v;
    memcpy(&v, &bits, sizeof v);
    return v;
}
