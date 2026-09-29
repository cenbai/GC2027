#include "link.h"

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

// ── 0xAA 帧解析状态机（Serial1 + USB CDC 共用协议，逐字节喂入）────
enum { ST_HDR, ST_LEN, ST_DAT };
static const uint32_t LINK_FRAME_TIMEOUT_MS = 50;

static SemaphoreHandle_t uart_tx_mutex = NULL;
static link_cmd_cb_t g_cmd_cb = NULL;

bool link_init(void) {
    uart_tx_mutex = xSemaphoreCreateMutex();
    return uart_tx_mutex != NULL;
}

void link_set_cmd_handler(link_cmd_cb_t cb) { g_cmd_cb = cb; }

void link_parser_timeout(link_parser_t *p) {
    if (p->st != ST_HDR && millis() - p->last_byte_ms > LINK_FRAME_TIMEOUT_MS) {
        p->st = ST_HDR;
        p->fidx = 0;
    }
}

void link_feed(link_parser_t *p, uint8_t b, bool from_usb) {
    p->last_byte_ms = millis();
    switch (p->st) {
    case ST_HDR: if (b == 0xAA) p->st = ST_LEN; break;
    case ST_LEN:
        if (b >= 1 && b <= LINK_MAX_PAYLOAD) { p->flen = b; p->fidx = 0; p->st = ST_DAT; }
        else p->st = ST_HDR; break;
    case ST_DAT:
        p->fdata[p->fidx++] = b;
        if (p->fidx >= p->flen) {
            if (g_cmd_cb != NULL) g_cmd_cb(p->fdata, p->flen, from_usb);
            p->st = ST_HDR;
        }
        break;
    }
}

void link_tx_uart1(const uint8_t *d, uint8_t len) {
    if (d == NULL || len == 0 || len > LINK_MAX_PAYLOAD) return;
    if (uart_tx_mutex != NULL &&
        xSemaphoreTake(uart_tx_mutex, pdMS_TO_TICKS(100)) != pdTRUE) return;

    Serial1.write(0xAA);
    Serial1.write(len);
    Serial1.write(d, len);
    Serial1.flush();

    if (uart_tx_mutex != NULL) xSemaphoreGive(uart_tx_mutex);
}

void link_tx_usb(const uint8_t *d, uint8_t len) {
    if (d == NULL || len == 0) return;
    Serial.write(0xAA);
    Serial.write(len);
    Serial.write(d, len);
}

void link_ack(uint8_t status, bool to_usb) {
    uint8_t buf[2] = {0x01, status};
    if (to_usb) link_tx_usb(buf, 2);
    else link_tx_uart1(buf, 2);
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
