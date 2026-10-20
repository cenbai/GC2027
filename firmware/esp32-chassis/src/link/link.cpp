#include "link.h"

#include <Arduino.h>
#include <string.h>

// ── 0xAA 帧解析状态机（USB CDC 单通道，逐字节喂入）──────────────────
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
        if (b >= 1 && b <= LINK_MAX_PAYLOAD) { p->flen = b; p->fidx = 0; p->st = ST_DAT; }
        else p->st = ST_HDR; break;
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
    if (d == NULL || len == 0) return;
    Serial.write(0xAA);
    Serial.write(len);
    Serial.write(d, len);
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
    // 严格别名/对齐问题（ESP32-S3 上 float 也未必按 4 字节对齐访问）。
    const uint32_t bits = ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
                          ((uint32_t)p[2] << 8) | (uint32_t)p[3];
    float v;
    memcpy(&v, &bits, sizeof v);
    return v;
}
