#include <Arduino.h>
#include <string.h>
#include <TFT_eSPI.h>
#include "display_task.h"

// ── 背光 ───────────────────────────────────────────────────
// BL 接 3V3 常亮则保持 -1；接 GPIO 调光时取消注释填引脚
#define DSPY_BL_PIN -1

static TFT_eSPI tft = TFT_eSPI();
static QueueHandle_t dspy_q = NULL;

typedef struct {
    uint8_t type;      // 0=任务码 1=状态
    char a[13];        // 12 位任务码 或 第一行
    char b[13];        // 第二行
} dspy_msg_t;

// ── 任务码界面：标题 + 2行×6位（FONT4 26px）──────────────
static void draw_task_code(const char *code) {
    char l[7];
    tft.fillScreen(TFT_BLACK);
    tft.setTextColor(TFT_WHITE, TFT_BLACK);
    tft.setTextFont(2);
    tft.setTextDatum(TC_DATUM);
    tft.drawString("TASK CODE", 120, 14);
    tft.setTextFont(4);
    memcpy(l, code, 6); l[6] = 0;
    tft.drawString(l, 120, 70);
    memcpy(l, code + 6, 6); l[6] = 0;
    tft.drawString(l, 120, 118);
}

// ── 状态页：两行文本 ───────────────────────────────────────
static void draw_status(const char *s1, const char *s2) {
    tft.fillScreen(TFT_BLACK);
    tft.setTextColor(TFT_WHITE, TFT_BLACK);
    tft.setTextFont(2);
    tft.setTextDatum(TC_DATUM);
    tft.drawString(s1, 120, 90);
    tft.drawString(s2, 120, 130);
}

// ── 显示任务：core0 + 最低优先级，避免和主循环实时性抢时间 ──
static void display_task_fn(void *arg) {
    dspy_msg_t m;
    tft.begin();
    tft.setRotation(2);  // 0=0° 1=90° 2=180° 3=270°（屏物理装反，用 180°）
    tft.fillScreen(TFT_BLACK);
    if (DSPY_BL_PIN >= 0) {
        pinMode(DSPY_BL_PIN, OUTPUT);
        digitalWrite(DSPY_BL_PIN, HIGH);
    }
    while (1) {
        if (xQueueReceive(dspy_q, &m, portMAX_DELAY)) {
            if (m.type == 0) draw_task_code(m.a);
            else draw_status(m.a, m.b);
        }
    }
}

void display_init(void) {
    dspy_q = xQueueCreate(4, sizeof(dspy_msg_t));
    xTaskCreatePinnedToCore(display_task_fn, "dspy", 4096, NULL, 1, NULL, 0);
}

void display_show_task_code(const char *code12) {
    dspy_msg_t m = {0};
    m.type = 0;
    strncpy(m.a, code12 ? code12 : "------------", 12);
    m.a[12] = 0;
    if (dspy_q) xQueueSend(dspy_q, &m, 0);
}

void display_show_status(const char *s1, const char *s2) {
    dspy_msg_t m = {0};
    m.type = 1;
    strncpy(m.a, s1 ? s1 : "", 12); m.a[12] = 0;
    strncpy(m.b, s2 ? s2 : "", 12); m.b[12] = 0;
    if (dspy_q) xQueueSend(dspy_q, &m, 0);
}
