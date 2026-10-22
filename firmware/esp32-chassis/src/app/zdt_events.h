#ifndef ZDT_EVENTS_H
#define ZDT_EVENTS_H

#include "zdt_motor.h"  // zdt_event_t

#ifdef __cplusplus
extern "C" {
#endif

// ── ZDT 电机事件处理（诊断日志 + 里程计转发）──────────────────
// 注册给 zdt 层（zdt_set_event_callback）。先转 StepMotor 位置缓存（0x36）
// 再把关键事件打到串口。ACK/REACHED 等高频事件不打印（打印风暴，
// 需要事件级日志时开 ZDT_EVENT_VERBOSE 宏重编）；只保留错误与状态诊断。
void app_zdt_event(const zdt_event_t *event);

#ifdef __cplusplus
}
#endif

#endif // ZDT_EVENTS_H