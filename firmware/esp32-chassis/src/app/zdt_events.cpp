#include "zdt_events.h"

#include <Arduino.h>

#include "mecanum.h"  // mecanum_handle_zdt_event（0x36 → 里程计积分）
#include "manip/arm.h"  // arm_handle_zdt_event（地址 5/6：REACHED/位置/状态）

void app_zdt_event(const zdt_event_t *event) {
    if (event == NULL) return;
    mecanum_handle_zdt_event(event);  // 里程计：0x36 位置应答积分
    arm_handle_zdt_event(event);      // 臂机构：到位/位置跟踪/故障标志
    switch (event->type) {
    case ZDT_EVENT_ACK:
#ifdef ZDT_EVENT_VERBOSE
        Serial.printf("[Z] A%u ACK func=0x%02X\n", event->addr, event->function);
#endif
        break;
    case ZDT_EVENT_PARAMETER_ERROR:
        Serial.printf("[Z] A%u PARAM_ERR func=0x%02X\n", event->addr, event->function);
        break;
    case ZDT_EVENT_FORMAT_ERROR:
        Serial.printf("[Z] A%u FORMAT_ERR func=0x%02X\n", event->addr, event->function);
        break;
    case ZDT_EVENT_REACHED:
#ifdef ZDT_EVENT_VERBOSE
        Serial.printf("[Z] A%u REACHED func=0x%02X\n", event->addr, event->function);
#endif
        break;
    case ZDT_EVENT_PROTOCOL_ERROR:
        Serial.printf("[Z] A%u PROTOCOL_ERR=%d func=0x%02X\n",
                      event->addr, (int)event->value.protocol_error, event->function);
        break;
    case ZDT_EVENT_U32:
        if (event->function == 0x16) {   // 心跳保护时间回读（0=关闭）
            Serial.printf("[Z] A%u HEARTBEAT=%lu ms\n",
                          (unsigned)event->addr, (unsigned long)event->value.u32);
        }
        break;
    case ZDT_EVENT_MOTOR_STATUS:
        Serial.printf("[Z] A%u STATUS=0x%02X 使能=%d 到位=%d 堵转=%d 堵转保护=%d 过流/过温=%d\n",
                      event->addr, event->value.flags,
                      event->value.flags & 0x01 ? 1 : 0,
                      event->value.flags & 0x02 ? 1 : 0,
                      event->value.flags & 0x04 ? 1 : 0,
                      event->value.flags & 0x08 ? 1 : 0,
                      event->value.flags & 0x80 ? 1 : 0);
        break;
    case ZDT_EVENT_CONFIGURATION: {
        // 诊断：打印方向有效电平，定位"3号电机方向反"根因
        const zdt_emm_configuration_t *cfg = &event->value.configuration;
        Serial.printf("[Z] A%u CFG dir_active=%u addr=%u micro=%u can_baud=%u\n",
                      event->addr, cfg->dir_active_level, cfg->address,
                      cfg->microsteps_raw, cfg->can_baud_index);
        break;
    }
    default:
        // 静默：0x36 位置应答等高频正常事件（每 100ms×4）打印会成风暴。
        // 需要事件级日志时开 ZDT_EVENT_VERBOSE 宏重编。
#ifdef ZDT_EVENT_VERBOSE
        Serial.printf("[Z] A%u EVENT=%d func=0x%02X\n",
                      event->addr, (int)event->type, event->function);
#endif
        break;
    }
}
