// ── 臂端 MaixCAM 链路实现（UART0 / GPIO43 TX、GPIO44 RX）──────────────
// 头注见 arm_link.h：帧格式与消息全集在 docs/机械臂模块设计.md §7.1/§7.2。
//
// 排障注意（历史血泪，见 app/pins.h 与 docs/机械臂模块设计.md §7）：
// GPIO43/44 是 ESP32-S3 的 U0TXD/U0RXD，ROM 上电日志也走这两脚——所以相机侧
// 会先看到非协议文本。反过来说：**别用"相机收到乱码"判链路坏**，只看本模块
// 的 rx_frames / rx_crc_err 与对端回帧。

#include "arm_link.h"

#include <Arduino.h>

#include "app/pins.h"

enum { ST_HDR, ST_LEN, ST_DAT, ST_CRC };

static struct {
    uint8_t  st;
    uint8_t  flen;
    uint8_t  fdata[ARM_LINK_MAX_PAYLOAD];
    int      fidx;
    uint8_t  crc;          // 待比对的对端 CRC
    uint32_t last_byte_ms;
} s_p;

static arm_link_stats_t s_st = {0, 0, 0, 0, 0, 0, 0, false};
static arm_link_frame_cb_t s_cb = NULL;

const arm_link_stats_t *arm_link_stats(void) { return &s_st; }
void arm_link_set_handler(arm_link_frame_cb_t cb) { s_cb = cb; }

// CRC-8/ATM：poly=0x07, init=0x00, refin/refout=false, xorout=0x00
uint8_t arm_link_crc8(const uint8_t *data, uint16_t len) {
    uint8_t crc = 0x00;
    if (data == NULL) return crc;
    for (uint16_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (uint8_t b = 0; b < 8; ++b) {
            crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

// ── 大端读写（§7.1：字节序统一大端）──────────────────────────────────
static inline void put_u16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v >> 8); p[1] = (uint8_t)(v & 0xFF);
}
static inline uint16_t get_u16(const uint8_t *p) {
    return (uint16_t)(((uint16_t)p[0] << 8) | p[1]);
}
static inline uint32_t get_u32(const uint8_t *p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}

bool arm_msg_parse(const uint8_t *payload, uint8_t len, arm_msg_t *out) {
    if (payload == NULL || out == NULL) return false;
    if (len < ARM_MSG_HDR_LEN) return false;          // 太短：文本帧或残帧
    if (payload[0] != 0xFE) return false;
    if (payload[1] >= 0x20) return false;             // ≥0x20 落在可打印区 ⇒ 文本帧
    const uint8_t body_len = payload[12];
    if ((uint16_t)ARM_MSG_HDR_LEN + body_len != (uint16_t)len) return false;
    out->type     = payload[1];
    out->seq      = get_u16(&payload[2]);
    out->ts_ms    = get_u32(&payload[4]);
    out->src      = payload[8];
    out->dst      = payload[9];
    out->flags    = get_u16(&payload[10]);
    out->body_len = body_len;
    out->body     = &payload[ARM_MSG_HDR_LEN];
    return true;
}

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
            if (s_p.fidx >= s_p.flen) s_p.st = ST_CRC;
            break;
        case ST_CRC:
            // CRC 覆盖 payload[0..len-1]：错则整帧丢弃，错误约束在单帧内
            if (arm_link_crc8(s_p.fdata, s_p.flen) == b) {
                dispatch(s_p.fdata, s_p.flen);
            } else {
                s_st.rx_crc_err++;
            }
            s_p.st = ST_HDR;
            break;
        }
    }

    // 半帧超时：链路抖动不会把解析器永久卡在 ST_DAT/ST_CRC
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
    const uint8_t crc = arm_link_crc8(payload, len);
    Serial0.write(0xAA);
    Serial0.write(len);
    Serial0.write(payload, len);
    Serial0.write(crc);
    s_st.tx_frames++;
}

void arm_link_send_msg(uint8_t dst, uint8_t type, uint16_t flags,
                       const uint8_t *body, uint8_t body_len) {
    if (body_len > ARM_MSG_MAX_BODY) return;
    uint8_t buf[ARM_LINK_MAX_PAYLOAD];
    buf[0] = 0xFE;
    buf[1] = type;
    // seq：仅用于对端识别丢帧/重复，本层不自增（无重传，故不引入状态）
    put_u16(&buf[2], 0);
    const uint32_t ts = millis();
    buf[4] = (uint8_t)(ts >> 24); buf[5] = (uint8_t)(ts >> 16);
    buf[6] = (uint8_t)(ts >> 8);  buf[7] = (uint8_t)ts;
    buf[8] = ARM_MSG_SRC_ESP32;
    buf[9] = dst;
    put_u16(&buf[10], flags);
    buf[12] = body_len;
    for (uint8_t i = 0; i < body_len; ++i) buf[ARM_MSG_HDR_LEN + i] = body[i];
    arm_link_send(buf, (uint8_t)(ARM_MSG_HDR_LEN + body_len));
}

void arm_link_send_text(const char *text) {
    if (text == NULL) return;
    uint8_t body[ARM_MSG_MAX_BODY];
    uint8_t n = 0;
    for (const char *p = text; *p != 0 && n < ARM_MSG_MAX_BODY; ++p) {
        body[n++] = (uint8_t)*p;
    }
    arm_link_send_msg(ARM_MSG_SRC_CAMERA, ARM_MSG_LOG, 0, body, n);
}
