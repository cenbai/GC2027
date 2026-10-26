#pragma once
// ── 主机回归公共桩：伪时钟 + FreeRTOS 替身 + 串口替身 ──────────────────────
// 只是"让真实固件源码能在 g++ 下跑"的最小替身，不含任何被测逻辑。
// 伪时钟：vTaskDelay 推进 host_us；阻塞动作读 micros()/millis() 看到的就是它。
// 逃生机制：无限循环任务（控制任务/里程计任务）由 host_vtask_limit 抛 HostStopTask
// 中断，测试侧 catch 后检查已执行拍数内产生的效果。
#include <cstdint>
#include <cstdio>
#include <cstdarg>
#include <cstring>
#include <cmath>
#include <string>
#include <vector>

struct HostStopTask {};   // 从 FreeRTOS 无限循环里 unwind 出来（仅测试用）

inline uint64_t host_us = 0;          // 伪时钟（微秒）
inline int      host_vtask_calls = 0; // vTaskDelay 调用计数
inline int      host_vtask_limit = -1;// >=0：第 limit+1 次调用抛出 HostStopTask
inline void   (*host_on_tick)() = nullptr;  // 每次 vTaskDelay 前的钩子（采样/推进模型）

inline void host_advance_us(uint64_t us) { host_us += us; }
inline void host_reset_clock() { host_us = 0; host_vtask_calls = 0; }

inline unsigned long micros() { return (unsigned long)host_us; }
inline unsigned long millis() { return (unsigned long)(host_us / 1000u); }
inline void delay(unsigned long ms) { host_advance_us((uint64_t)ms * 1000u); }

// FreeRTOS 最小替身 -----------------------------------------------------
#define pdMS_TO_TICKS(x) ((uint32_t)(x))
#define pdPASS 1
typedef int BaseType_t;
typedef uint32_t TickType_t;
typedef int portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(m) ((void)(m))
#define portEXIT_CRITICAL(m) ((void)(m))
#define taskENTER_CRITICAL(m) ((void)(m))
#define taskEXIT_CRITICAL(m) ((void)(m))

inline void vTaskDelay(uint32_t ticks) {
    ++host_vtask_calls;
    if (host_vtask_limit >= 0 && host_vtask_calls > host_vtask_limit) throw HostStopTask{};
    if (host_on_tick) host_on_tick();
    host_advance_us((uint64_t)ticks * 1000u);
}
inline void vTaskDelayUntil(uint32_t *prev, uint32_t inc) { (void)prev; vTaskDelay(inc); }
inline uint32_t xTaskGetTickCount() { return (uint32_t)(host_us / 1000u); }
inline BaseType_t xTaskCreatePinnedToCore(void (*fn)(void *), const char *, uint32_t, void *,
                                          unsigned, void *, int) {
    (void)fn;
    return pdPASS;   // 主机测试不真起任务：测试直接调用任务函数并用 host_vtask_limit 截断
}
// 无绑定版本（Map.cpp 的 20ms 位姿任务用）：主机测试同样只记不跑。
inline BaseType_t xTaskCreate(void (*fn)(void *), const char *, uint32_t, void *,
                              unsigned, void *) {
    (void)fn;
    return pdPASS;
}

// 串口替身：printf 进日志、write 进 tx 缓冲（协议帧测试用）------------------
struct HostSerial {
    std::string log;
    std::vector<uint8_t> tx;
    void begin(unsigned long) {}
    int available() { return 0; }
    int read() { return -1; }
    size_t write(const uint8_t *d, size_t n) { tx.insert(tx.end(), d, d + n); return n; }
    size_t write(uint8_t b) { tx.push_back(b); return 1; }
    void printf(const char *fmt, ...) {
        char b[512];
        va_list ap; va_start(ap, fmt);
        vsnprintf(b, sizeof b, fmt, ap);
        va_end(ap);
        log += b;
    }
    void println(const char *s = "") { log += s; log += '\n'; }
    void flush() {}
};
inline HostSerial Serial;
