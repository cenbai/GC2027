#include "link.h"

#include <Arduino.h>
#include <string.h>

// ── 0xAA 帧解析状态机（USB CDC 单通道，USB RX 任务逐字节喂入）──────────
enum { ST_HDR, ST_LEN, ST_DAT };
static const uint32_t LINK_FRAME_TIMEOUT_MS = 50;

static link_cmd_cb_t g_cmd_cb = NULL;

void link_set_cmd_handler(link_cmd_cb_t cb) { g_cmd_cb = cb; }

void link_parser_timeout(link_parser_t *p) {
    if (p->st != ST_HDR && millis() - p->last_byte_ms > LINK_FRAME_TIMEOUT_MS) {
        p->st = ST_HDR;
        p->fidx = 0;
    }
}

void link_feed(link_parser_t *p, uint8_t b) {
    p->last_byte_ms = millis();
    switch (p->st) {
    case ST_HDR: if (b == 0xAA) p->st = ST_LEN; break;
    case ST_LEN:
        if (b >= 1 && b <= LINK_MAX_PAYLOAD) {
            p->flen = b; p->fidx = 0; p->st = ST_DAT;
        } else {
            p->st = ST_HDR;
        }
        break;
    case ST_DAT:
        p->fdata[p->fidx++] = b;
        if (p->fidx >= p->flen) {
            if (g_cmd_cb != NULL) g_cmd_cb(p->fdata, p->flen);
            p->st = ST_HDR;
        }
        break;
    }
}

void link_tx_usb(const uint8_t *d, uint8_t len) {
    if (d == NULL || len == 0 || len > LINK_MAX_PAYLOAD) return;
    // 先在局部缓冲里组完整帧再单次 write：状态帧任务与命令任务并发发帧时，
    // 分三次 write 的头/长度/数据会被对方插进来，帧流写花（桥侧按 15B 定长切）。
    uint8_t frame[LINK_MAX_PAYLOAD + 2];
    frame[0] = 0xAA;
    frame[1] = len;
    memcpy(&frame[2], d, len);
    Serial.write(frame, (size_t)len + 2);
}

void link_ack(uint8_t status) {
    uint8_t buf[2] = {0x01, status};
    link_tx_usb(buf, 2);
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