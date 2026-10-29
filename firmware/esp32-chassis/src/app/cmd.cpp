// app/cmd.cpp — 命令域实现：队列 + 流水账 + 内部动作排队
//
// 契约见 app/cmd.h。实现要点：
//   · 单生产者（USB RX 任务）/ 单消费者（命令任务）靠临界区保护计数，无动态内存；
//   · 满队列丢**最旧**并计数（丢谁都要留痕，不再静默）；
//   · 每条执行打一行流水账，wait 超阈值才打（避免刷屏），但 max_wait_ms 永远记最大值。
#include "cmd.h"

#include <Arduino.h>
#include <string.h>

#include "freertos/FreeRTOS.h"

#define CMD_LOG_WAIT_MS  200u   // 入队→执行超过此值就打一行（长阻塞的现场证据）

static cmd_item_t  s_q[CMD_QUEUE_DEPTH];
static uint32_t    s_q_due[CMD_QUEUE_DEPTH];   // 内部动作的生效时刻（0 = 立即/USB 命令）
static uint8_t     s_head = 0;
static uint8_t     s_tail = 0;
static uint8_t     s_count = 0;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static cmd_stats_t s_stats;
static void (*s_handler)(const cmd_item_t *) = NULL;

void Cmd_Init(void (*handler)(const cmd_item_t *cmd)) {
    taskENTER_CRITICAL(&s_mux);
    s_handler = handler;
    s_head = s_tail = s_count = 0;
    memset(&s_stats, 0, sizeof(s_stats));
    taskEXIT_CRITICAL(&s_mux);
    if (!handler) Serial.println("[Q!] Cmd_Init: handler=NULL（命令不会被执行）");
}

static bool cmd_enqueue(const uint8_t *payload, uint8_t len, uint8_t src, uint32_t delay_ms) {
    if (!payload || len == 0 || len > LINK_MAX_PAYLOAD) return false;
    const uint32_t now = millis();
    bool dropped_now = false;
    taskENTER_CRITICAL(&s_mux);
    if (s_count == CMD_QUEUE_DEPTH) {          // 满：丢最旧，并计数
        s_tail = (uint8_t)((s_tail + 1) % CMD_QUEUE_DEPTH);
        s_count--;
        s_stats.dropped++;
        dropped_now = true;
    }
    cmd_item_t *it = &s_q[s_head];
    it->len = len;
    it->src = src;
    it->t_enq_ms = now;
    memcpy(it->data, payload, len);
    s_q_due[s_head] = (delay_ms > 0) ? (now + delay_ms) : 0;
    s_head = (uint8_t)((s_head + 1) % CMD_QUEUE_DEPTH);
    s_count++;
    s_stats.rx++;
    s_stats.depth = s_count;
    const uint32_t drops = s_stats.dropped;
    taskEXIT_CRITICAL(&s_mux);
    if (dropped_now && (drops % 16u) == 1u) {
        Serial.printf("[Q!] 队列满：丢最旧（累计 %lu）\n", (unsigned long)drops);
    }
    return true;
}

bool Cmd_Push(const uint8_t *payload, uint8_t len) {
    return cmd_enqueue(payload, len, CMD_SRC_USB, 0);
}

void Cmd_PushInternal(uint8_t internal_code, uint32_t delay_ms) {
    uint8_t buf[2] = { 0xFE, internal_code };
    (void)cmd_enqueue(buf, 2, CMD_SRC_INTERNAL, delay_ms);
    Serial.printf("[Q] 内部动作 0x%02X 入场（延迟 %lums）\n",
                  (unsigned)internal_code, (unsigned long)delay_ms);
}

bool Cmd_Poll(void) {
    const uint32_t now = millis();
    cmd_item_t item;
    void (*handler)(const cmd_item_t *) = NULL;
    uint32_t wait_ms = 0;
    uint8_t depth = 0;
    taskENTER_CRITICAL(&s_mux);
    if (s_count > 0) {
        const uint32_t due = s_q_due[s_tail];
        if (due == 0 || (int32_t)(now - due) >= 0) {   // 到期（或 USB 命令）
            item = s_q[s_tail];
            s_q_due[s_tail] = 0;
            s_tail = (uint8_t)((s_tail + 1) % CMD_QUEUE_DEPTH);
            s_count--;
            wait_ms = now - item.t_enq_ms;
            s_stats.exec++;
            s_stats.last_wait_ms = wait_ms;
            if (wait_ms > s_stats.max_wait_ms) s_stats.max_wait_ms = wait_ms;
            s_stats.depth = s_count;
            depth = s_count;
            handler = s_handler;
        }
    }
    taskEXIT_CRITICAL(&s_mux);
    if (!handler) return false;
    // 流水账：只有长等待才打（正常路径不刷屏），但 max_wait_ms 一直记着
    if (wait_ms >= CMD_LOG_WAIT_MS) {
        Serial.printf("[Q] exec cmd=0x%02X wait=%lums q=%u%s\n",
                      (unsigned)item.data[1], (unsigned long)wait_ms, (unsigned)depth,
                      (item.src == CMD_SRC_INTERNAL) ? "（内部）" : "");
    }
    handler(&item);
    return true;
}

const cmd_stats_t *Cmd_Stats(void) { return &s_stats; }
