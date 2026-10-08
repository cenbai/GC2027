// ── 臂端 MaixCAM 链路实现（UART0 / GPIO43 TX、GPIO44 RX）──────────────
// 头注见 arm_link.h：与 USB link/ 分离，成帧同构，bring-up 阶段只跑文本。
//
// 排障注意（历史血泪，见 app/pins.h 与架构梳理与技术债.md §H）：
// GPIO43/44 是 ESP32-S3 的 U0TXD/U0RXD，ROM 上电日志也走这两脚——所以相机侧
// 会先看到非协议文本。反过来说：**别用"相机收到乱码"判链路坏**，只看本模块
// 的 rx_frames 与对端回帧。
//
// 帧前噪声：解析器只在 ST_HDR 认 0xAA，其余字节静默丢弃。不做校验和（与 USB
// 链路同构）；CRC 留待载荷格式定稿时一并加，避免现在改协议。

#include "arm_link.h"

#include <Arduino.h>

#include "app/pins.h"

enum { ST_HDR, ST_LEN, ST_DAT };

static struct {
    uint8_t  st;
    uint8_t  flen;
    uint8_t  fdata[ARM_LINK_MAX_PAYLOAD];
    int      fidx;
    uint32_t last_byte_ms;
} s_p;

static arm_link_stats_t s_st = {0, 0, 0, 0, 0, 0, false};
static arm_link_frame_cb_t s_cb = NULL;

const arm_link_stats_t *arm_link_stats(void) { return &s_st; }
void arm_link_set_handler(arm_link_frame_cb_t cb) { s_cb = cb; }

bool arm_link_init(void) {
    s_p.st = ST_HDR;
    s_p.fidx = 0;
    // UART0 原生脚位（43/44）显式传入：不依赖内核默认映射。
    Serial0.begin(ARM_LINK_BAUD, SERIAL_8N1, ARM_CAM_RX_PIN, ARM_CAM_TX_PIN);
    Serial0.setTimeout(0);   // 非阻塞读取：本模块只用 available()/read()
    s_st.inited = true;
    return true;
}

static void dispatch(const uint8_t *payload, uint8_t len) {
    s_st.rx_frames++;
    s_st.last_rx_len = len;
    s_st.last_rx_ms = millis();
    if (s_cb != NULL) s_cb(payload, len);
}

void arm_link_tick(void) {
    if (!s_st.inited) return;

    // 排空 UART0 收缓冲（一次 tick 读干净，防积压）
    while (Serial0.available() > 0) {
        const int v = Serial0.read();
        if (v < 0) break;
        const uint8_t b = (uint8_t)v;
        s_st.rx_bytes++;
        s_p.last_byte_ms = millis();
        switch (s_p.st) {
        case ST_HDR:
            if (b == 0xAA) s_p.st = ST_LEN;
            break;
        case ST_LEN:
            if (b >= 1 && b <= ARM_LINK_MAX_PAYLOAD) {
                s_p.flen = b; s_p.fidx = 0; s_p.st = ST_DAT;
            } else {
                s_st.rx_drops++;
                s_p.st = ST_HDR;
            }
            break;
        case ST_DAT:
            s_p.fdata[s_p.fidx++] = b;
            if (s_p.fidx >= s_p.flen) {
                dispatch(s_p.fdata, s_p.flen);
                s_p.st = ST_HDR;
            }
            break;
        }
    }

    // 半帧超时：链路抖动不会把解析器永久卡在 ST_DAT
    if (s_p.st != ST_HDR &&
        (uint32_t)(millis() - s_p.last_byte_ms) > ARM_LINK_FRAME_TIMEOUT_MS) {
        s_st.rx_drops++;
        s_p.st = ST_HDR;
        s_p.fidx = 0;
    }
}

void arm_link_send(const uint8_t *payload, uint8_t len) {
    if (!s_st.inited || payload == NULL || len == 0) return;
    if (len > ARM_LINK_MAX_PAYLOAD) len = ARM_LINK_MAX_PAYLOAD;
    Serial0.write(0xAA);
    Serial0.write(len);
    Serial0.write(payload, len);
    s_st.tx_frames++;
}

void arm_link_send_text(const char *text) {
    if (text == NULL) return;
    uint8_t buf[ARM_LINK_MAX_PAYLOAD];
    uint8_t n = 1;
    buf[0] = 0xFE;
    for (const char *p = text; *p != 0 && n < ARM_LINK_MAX_PAYLOAD; ++p) {
        buf[n++] = (uint8_t)*p;
    }
    arm_link_send(buf, n);
}
