#include "kf_registry.h"

#include <Arduino.h>
#include <stdarg.h>
#include <stdio.h>

#include "station_kf.h"

#include "app/chassis_events.h"   // 0x3C 状态帧（KF 状态的机读出口）

// ── 注册表 ────────────────────────────────────────────────────────────────
// 新增滤波器 = 加一行（id + 取实例函数）；日志/调参/后续遍历自动覆盖它。
typedef KalmanFilter *(*kf_getter_t)(void);
typedef struct {
    uint8_t id;
    kf_getter_t get;
} kf_entry_t;

static const kf_entry_t k_entries[] = {
    {KF_ID_STATION_ALIGN, station_kf_filter},
};

#define KF_ENTRY_COUNT (sizeof(k_entries) / sizeof(k_entries[0]))

KalmanFilter *kf_find(uint8_t id) {
    for (size_t i = 0; i < KF_ENTRY_COUNT; ++i)
        if (k_entries[i].id == id) return k_entries[i].get();
    return NULL;
}

bool kf_set_param(uint8_t filter_id, uint8_t param_id, float value) {
    KalmanFilter *f = kf_find(filter_id);
    if (f == NULL) {
        Serial.printf("[KF] set id=%u -> 未注册（ACK=0）\n", (unsigned)filter_id);
        return false;
    }
    const bool ok = f->set_param(param_id, value);
    float now = 0.0f;
    if (ok && f->get_param(param_id, &now)) {
        Serial.printf("[KF] set id=%u %s param=%u val=%g -> ok（当前 %g）\n",
                      (unsigned)filter_id, f->name(), (unsigned)param_id,
                      (double)value, (double)now);
    } else {
        Serial.printf("[KF] set id=%u %s param=%u val=%g -> reject\n",
                      (unsigned)filter_id, f->name(), (unsigned)param_id,
                      (double)value);
    }
    return ok;
}

// 拼一行日志：只依赖统一接口，新增滤波器不用改日志代码。
static void kf_str(char *buf, size_t cap, size_t *used, const char *fmt, ...) {
    if (*used >= cap) return;
    va_list ap;
    va_start(ap, fmt);
    const int n = vsnprintf(buf + *used, cap - *used, fmt, ap);
    va_end(ap);
    if (n < 0) return;
    *used += (size_t)n;
    if (*used >= cap) *used = cap - 1;   // 截断时仍保证 0 结尾（vsnprintf 已写）
}

static void kf_log_line(KalmanFilter *f, uint8_t id) {
    char buf[256];
    size_t used = 0;
    kf_str(buf, sizeof buf, &used, "[KF] id=%u %s x=[", (unsigned)id, f->name());
    for (uint8_t i = 0; i < f->state_dim(); ++i)
        kf_str(buf, sizeof buf, &used, "%s%.2f", (i == 0) ? "" : ",", (double)f->state(i));
    kf_str(buf, sizeof buf, &used, "] Pdiag=[");
    for (uint8_t i = 0; i < f->state_dim(); ++i)
        kf_str(buf, sizeof buf, &used, "%s%.4f", (i == 0) ? "" : ",", (double)f->cov(i, i));
    kf_str(buf, sizeof buf, &used, "] upd=%lu inn=[", (unsigned long)f->updates());
    for (uint8_t i = 0; i < f->meas_dim(); ++i)
        kf_str(buf, sizeof buf, &used, "%s%.2f", (i == 0) ? "" : ",", (double)f->innovation(i));
    kf_str(buf, sizeof buf, &used, "] ok=%u\n", f->healthy() ? 1u : 0u);
    Serial.print(buf);
}

// 0x3C：把状态按 0.01 量化上报（x 是 px、P 是 px²）。只取前两维/对角——
// 当前所有滤波器都是 2 维 2 量测；将来维度变大时按需扩帧，不要悄悄改语义。
static void kf_send_report(KalmanFilter *f, uint8_t id) {
    float x0 = f->state(0), x1 = f->state_dim() > 1 ? f->state(1) : 0.0f;
    float p0 = f->cov(0, 0);
    if (!kf_detail::finite(x0)) x0 = 0.0f;
    if (!kf_detail::finite(x1)) x1 = 0.0f;
    if (!kf_detail::finite(p0) || p0 < 0.0f) p0 = 0.0f;
    long v0 = (long)(x0 * 100.0f + (x0 >= 0.0f ? 0.5f : -0.5f));
    long v1 = (long)(x1 * 100.0f + (x1 >= 0.0f ? 0.5f : -0.5f));
    if (v0 > 32767) v0 = 32767; else if (v0 < -32768) v0 = -32768;
    if (v1 > 32767) v1 = 32767; else if (v1 < -32768) v1 = -32768;
    long p = (long)(p0 * 100.0f + 0.5f);
    if (p > 65535) p = 65535;
    app_send_kf_report(id, f->healthy() ? 1u : 0u, (uint16_t)f->updates(),
                       (int16_t)v0, (int16_t)v1, (uint16_t)p);
}

void kf_tick(void) {
    static bool inited = false;
    static uint32_t last_ms = 0, next_ms = 0;
    const uint32_t now = millis();
    if (!inited) {                    // 首拍只对齐时基，避免 dt 取到开机时间
        inited = true;
        last_ms = now;
        next_ms = now + 1000;
        return;
    }
    if ((int32_t)(now - next_ms) < 0) return;
    const float dt = (float)(now - last_ms) / 1000.0f;
    last_ms = now;
    next_ms = now + 1000;

    for (size_t i = 0; i < KF_ENTRY_COUNT; ++i) {
        KalmanFilter *f = k_entries[i].get();
        if (f == NULL) continue;
        // 时间推进放在日志之前：日志里的 P 就是"当前拍"的值。1Hz 对随机游走足够
        // （Q*dt 远小于 R）；将来出现 F≠I 的运动学滤波器时，把推进频率提到控制拍，
        // 日志仍保持 1Hz——不要在量测入口里再 predict 一次，否则 dt 会被重复计。
        f->predict(dt);
        kf_log_line(f, k_entries[i].id);
        kf_send_report(f, k_entries[i].id);
    }
}
