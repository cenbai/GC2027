#include <Arduino.h>
#include "link/usb_tx.h"
#include <math.h>
#include "driver/uart.h"
#include "esp_timer.h"
#include "x3_lidar.h"

// ── 内部状态 ─────────────────────────────────────────────────
static bool             s_inited   = false;
static bool             s_pwm_ok   = false;
static int              s_pwm_hz   = 0;
static uint8_t          s_pwm_bits = 11;
static QueueHandle_t    s_evtq     = NULL;
static volatile uint32_t s_duty    = 0;
static volatile uint32_t s_last_byte_ms = 0;

static volatile uint32_t s_bytes, s_pkt, s_samples, s_hits, s_zero, s_chkerr, s_resync, s_junk;
static volatile uint32_t s_ovf, s_buf_full, s_fe, s_pe, s_brk, s_parse_us, s_bufmax, s_drop, s_scans;
static volatile uint32_t s_dmin = 0xFFFFFFFF, s_dmax;
static volatile float    s_sf;
static x3_stats_t        s_st;                  // 快照（x3_lidar_stats 返回它）

// 三缓冲发布：解析任务填 s_fill，消费端 take 已发布的 s_ready
static x3_scan_t         s_scan[3];
static volatile int      s_fill = 0, s_ready = -1;
static volatile uint32_t s_pub_seq = 0;
static uint32_t          s_taken_seq = 0;

// ── 解析状态机（AA55 + 完整 CT 校验 + 失步重同步）─────────────
enum { S_H0, S_H1, S_BODY };
static uint8_t  s_sm = S_H0, s_body[160];
static uint16_t s_blen, s_bneed;
static uint8_t  s_ct, s_lsn;
static uint16_t s_fsa, s_lsa, s_cs;

static inline float ang_corr_deg(uint32_t mm) {      // 三角测距二级角度修正
    return atanf(21.8f * (155.3f - (float)mm) / (155.3f * (float)mm)) * 57.29578f;
}

static void publish_scan(void) {
    x3_scan_t *b = &s_scan[s_fill];
    b->seq  = s_pub_seq++;
    b->t_ms = millis();
    b->sf_hz = s_sf;
    s_ready = s_fill;                                 // 发布
    s_fill = (s_fill + 1) % 3;
    s_scan[s_fill].n = 0;                             // 准备下一圈
}

static void pkt_done(void) {
    // 包体: [0]=CT [1]=LSN [2..3]=FSA [4..5]=LSA [6..7]=CS [8..]=数据(2B/点)
    uint16_t ck = 0x55AA ^ s_fsa ^ s_lsa ^ ((uint16_t)(s_lsn << 8) | s_ct);
    const uint8_t *d = s_body + 8;
    for (uint16_t i = 0; i < s_lsn; i++) ck ^= (uint16_t)d[2*i] | ((uint16_t)d[2*i+1] << 8);
    if (ck != s_cs) { s_chkerr++; return; }

    s_pkt++; s_samples += s_lsn;

    if (s_ct & 0x01) {                                // 零位包 = 一圈结束
        s_zero++; s_sf = (s_ct >> 1) / 10.0f; s_scans++;
        publish_scan();
        return;
    }
    x3_scan_t *b = &s_scan[s_fill];
    int32_t a0 = (int32_t)(((uint32_t)(s_fsa >> 1) * 25u) / 16u);   // 0.01°
    int32_t a1 = (int32_t)(((uint32_t)(s_lsa >> 1) * 25u) / 16u);
    int32_t dd = a1 - a0; if (dd < 0) dd += 36000;    // 原始角在 360° 处回绕
    for (uint16_t i = 0; i < s_lsn; i++) {
        uint16_t w = (uint16_t)d[2*i] | ((uint16_t)d[2*i+1] << 8);
        if (!w) continue;                             // 无回波：不产点（不是 0 距离）
        uint32_t mm = w >> 2;                         // 三角测距: mm = Si/4
        if (mm < X3_MIN_RANGE_MM) continue;           // 近零垃圾
        s_hits++; if (mm < s_dmin) s_dmin = mm; if (mm > s_dmax) s_dmax = mm;
        if (b->n >= X3_SCAN_MAX_POINTS) { s_drop++; continue; }
        int32_t a = a0 + (s_lsn > 1 ? (int32_t)((int64_t)dd * i / (s_lsn - 1)) : 0);
        a += (int32_t)(ang_corr_deg(mm) * 100.0f);
        a %= 36000; if (a < 0) a += 36000;
        b->pts[b->n].ang_cdeg = (uint16_t)a;
        b->pts[b->n].dist_mm  = (uint16_t)(mm > 65535 ? 65535 : mm);
        b->n++;
    }
}

static inline void feed(uint8_t b) {
    switch (s_sm) {
    case S_H0: if (b == 0xAA) s_sm = S_H1; else s_junk++; break;
    case S_H1:
        if (b == 0x55) { s_blen = 0; s_sm = S_BODY; s_resync++; }
        else { s_junk++; s_sm = (b == 0xAA) ? S_H1 : S_H0; }
        break;
    case S_BODY:
        s_body[s_blen++] = b;
        if (s_blen == 2) {
            s_ct = s_body[0]; s_lsn = s_body[1];
            if (s_lsn == 0 || s_lsn > X3_MAX_LSN) { s_junk += s_blen; s_sm = S_H0; break; }
            s_bneed = 8 + 2 * s_lsn;
        }
        if (s_blen == 6) {
            s_fsa = (uint16_t)s_body[2] | ((uint16_t)s_body[3] << 8);
            s_lsa = (uint16_t)s_body[4] | ((uint16_t)s_body[5] << 8);
        }
        if (s_blen == 8) s_cs = (uint16_t)s_body[6] | ((uint16_t)s_body[7] << 8);
        if (s_blen >= s_bneed && s_bneed >= 8) { pkt_done(); s_sm = S_H0; }
        break;
    }
}

static void parser_task(void *) {
    uint8_t buf[256];
    uart_event_t ev;
    for (;;) {
        while (xQueueReceive(s_evtq, &ev, 0) == pdTRUE) {
            switch (ev.type) {
            case UART_FIFO_OVF:    s_ovf++;      break;
            case UART_BUFFER_FULL: s_buf_full++; break;
            case UART_FRAME_ERR:   s_fe++;       break;
            case UART_PARITY_ERR:  s_pe++;       break;
            case UART_BREAK:       s_brk++;      break;
            default: break;
            }
        }
        size_t pend = 0;
        uart_get_buffered_data_len(X3_UART_NUM, &pend);
        if (pend > s_bufmax) s_bufmax = pend;

        int n = uart_read_bytes(X3_UART_NUM, buf, sizeof buf, pdMS_TO_TICKS(20));
        if (n <= 0) continue;
        int64_t t0 = esp_timer_get_time();
        s_bytes += n;
        s_last_byte_ms = millis();
        for (int i = 0; i < n; i++) feed(buf[i]);
        s_parse_us += (uint32_t)(esp_timer_get_time() - t0);
    }
}

// LEDC：S3 上 Arduino 2.0.17 用 XTAL 40MHz 当 LEDC 时钟，12bit@10kHz 需 40.96MHz -> 配不出来。
// 逐档回退，取第一个成功的。
static bool pwm_install(void) {
    struct { uint32_t freq; uint8_t bits; } cand[] = {
        {X3_PWM_FREQ_HZ, 11}, {X3_PWM_FREQ_HZ, 10}, {X3_PWM_FREQ_HZ, 9}, {5000, 12}, {1000, 10},
    };
    for (size_t i = 0; i < sizeof(cand)/sizeof(cand[0]); i++) {
        uint32_t f = ledcSetup(X3_PWM_CHANNEL, cand[i].freq, cand[i].bits);
        if (f) {
            s_pwm_bits = cand[i].bits; s_pwm_hz = (int)f; s_pwm_ok = true;
            ledcAttachPin(X3_MCTR_PIN, X3_PWM_CHANNEL);
            ledcWrite(X3_PWM_CHANNEL, 0);
            return true;
        }
    }
    return false;
}

bool x3_lidar_init(void) {
    if (s_inited) return true;
    s_scan[0].n = s_scan[1].n = s_scan[2].n = 0;

    uart_config_t cfg = {};
    cfg.baud_rate  = X3_BAUD;
    cfg.data_bits  = UART_DATA_8_BITS;
    cfg.parity     = UART_PARITY_DISABLE;
    cfg.stop_bits  = UART_STOP_BITS_1;
    cfg.flow_ctrl  = UART_HW_FLOWCTRL_DISABLE;
    cfg.source_clk = UART_SCLK_APB;
    if (uart_driver_install((uart_port_t)X3_UART_NUM, X3_RX_RING, 0, 32, &s_evtq, 0) != ESP_OK) return false;
    if (uart_param_config((uart_port_t)X3_UART_NUM, &cfg) != ESP_OK) return false;
    uart_set_rx_full_threshold((uart_port_t)X3_UART_NUM, X3_RX_FIFO_THRESH);
    uart_set_rx_timeout((uart_port_t)X3_UART_NUM, 8);
    uart_set_pin((uart_port_t)X3_UART_NUM, UART_PIN_NO_CHANGE, X3_RX_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);

    if (xTaskCreatePinnedToCore(parser_task, "x3lidar", X3_TASK_STACK, nullptr,
                                X3_TASK_PRIO, nullptr, X3_TASK_CORE) != pdPASS) return false;

    pwm_install();
    x3_lidar_set_duty(X3_DUTY_DEFAULT);

    LOG.printf("[X3] UART%d RX=%d @%d, 环缓=%d, 任务 core%d/prio%d\n",
                  X3_UART_NUM, X3_RX_PIN, X3_BAUD, X3_RX_RING, X3_TASK_CORE, X3_TASK_PRIO);
    if (s_pwm_ok) LOG.printf("[X3] M_CTR=GPIO%d LEDC %dHz/%dbit duty=%d%%\n",
                                X3_MCTR_PIN, s_pwm_hz, s_pwm_bits, (int)s_duty);
    else          LOG.printf("[X3] !! LEDC 配置失败：M_CTR 无输出（雷达将按悬空默认 ~6Hz 运行）\n");

    s_inited = true;
    return true;
}

void x3_lidar_set_duty(uint8_t pct) {
    if (pct > 100) pct = 100;
    s_duty = pct;
    if (s_pwm_ok) ledcWrite(X3_PWM_CHANNEL, (uint32_t)((uint64_t)((1u << s_pwm_bits) - 1) * pct / 100));
}
bool    x3_lidar_inited(void)   { return s_inited; }
uint8_t x3_lidar_get_duty(void) { return (uint8_t)s_duty; }
bool    x3_lidar_pwm_ok(void)   { return s_pwm_ok; }
int     x3_lidar_pwm_hz(void)   { return s_pwm_hz; }

// 主循环周期调用：把内部计数器汇总成快照，供上层读（不打印、不阻塞）
void x3_lidar_tick(void) {
    x3_stats_t *t = &s_st;
    t->bytes = s_bytes; t->pkt = s_pkt; t->samples = s_samples; t->hits = s_hits;
    t->zero = s_zero;   t->chkerr = s_chkerr; t->resync = s_resync; t->junk = s_junk;
    t->ovf = s_ovf;     t->buf_full = s_buf_full; t->frame_err = s_fe; t->parity_err = s_pe;
    t->brk = s_brk;     t->parse_us = s_parse_us; t->bufmax = s_bufmax;
    t->drop_pts = s_drop; t->dmin = s_dmin; t->dmax = s_dmax; t->scans = s_scans;
    t->sf_hz = s_sf;
}

const x3_stats_t *x3_lidar_stats(void) { return &s_st; }

void x3_lidar_stats_reset(void) {
    s_bytes = s_pkt = s_samples = s_hits = s_zero = s_chkerr = s_resync = s_junk = 0;
    s_ovf = s_buf_full = s_fe = s_pe = s_brk = s_parse_us = s_bufmax = s_drop = 0;
    s_dmin = 0xFFFFFFFF; s_dmax = 0;
}

uint32_t x3_lidar_ms_since_data(void) {
    if (!s_last_byte_ms) return 0xFFFFFFFF;
    return millis() - s_last_byte_ms;
}

bool x3_lidar_take_scan(x3_scan_t *out) {
    if (!out) return false;
    int r = s_ready;
    if (r < 0) return false;
    uint32_t seq = s_scan[r].seq;
    if (seq == s_taken_seq) return false;             // 没有新圈
    s_taken_seq = seq;
    uint16_t n = s_scan[r].n;
    if (n > X3_SCAN_MAX_POINTS) n = X3_SCAN_MAX_POINTS;
    out->n = n; out->seq = seq; out->t_ms = s_scan[r].t_ms; out->sf_hz = s_scan[r].sf_hz;
    memcpy(out->pts, s_scan[r].pts, (size_t)n * sizeof(x3_point_t));
    return true;
}

// 只读最新已发布的一圈，【不推进 take 游标】：给"旁路消费者"用（诊断判读行）。
// 背景：take_scan 用单一 s_taken_seq 游标，多个消费者会互相抢圈——2026-10-06
// 障碍物聚类（200ms 周期）接入后，2s 周期的 [RD] 判读行整段消失，根因就是这个。
// 旁路消费者用 peek，主消费者（聚类）继续用 take。
bool x3_lidar_peek_scan(x3_scan_t *out) {
    if (!out) return false;
    const int r = s_ready;
    if (r < 0) return false;
    uint16_t n = s_scan[r].n;
    if (n > X3_SCAN_MAX_POINTS) n = X3_SCAN_MAX_POINTS;
    out->n = n; out->seq = s_scan[r].seq; out->t_ms = s_scan[r].t_ms; out->sf_hz = s_scan[r].sf_hz;
    memcpy(out->pts, s_scan[r].pts, (size_t)n * sizeof(x3_point_t));
    return true;
}
