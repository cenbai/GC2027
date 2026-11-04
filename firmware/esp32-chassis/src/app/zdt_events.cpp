#include "zdt_events.h"

#include <Arduino.h>
#include "link/usb_tx.h"

#include "app/chassis_events.h" // 0x45 四轮 PID 上报（统一读取接口）
#include "chassis/StepMotor.h"  // 0x36 位置应答 → 四轮绝对位置缓存
#include "manip/arm/arm.h"      // arm_handle_zdt_event（臂域事件入口）

// ── ZDT 事件路由（注册给 zdt_set_event_callback）──────────────────────────
// 职责：把电机事件分发给需要它的模块，其余保持串口诊断。
// 0x36 位置应答 → StepMotor 位置缓存（里程计任务轮询取用）；臂域事件 → arm；
// ACK/REACHED 等高频正常事件不打印（打印风暴），只保留错误与状态诊断。
// 本函数不做任何安全判定/状态机，也不参与运动决策。
// ── 错误行限流（同一 (地址,功能码) 每秒最多一行）─────────────────────────
// 根因：速度帧 0xF6 由四轮刷新任务按 10ms 周期下发，某一路电机一旦回 PARAM_ERR，
// 就以 100 行/s 的速率刷屏（速度帧 10ms 周期 ⇒ 同一条错误就是 100 行/s 量级）。
// USB CDC 只有 115200，这 ~3KB/s 常年占着上行；更致命的是 20000 行诊断缓冲 200s 就被冲干，
// [P]/[RAW]/[VS] 全被挤掉，现场等于没有日志。限流只压打印频率：
// 第一次出现立刻打印，之后同一 (地址,功能码) 每秒最多一行，不改变"发生过"这个事实。
#define ZDT_ERR_LOG_PERIOD_MS 1000u
#define ZDT_ERR_LOG_SLOTS     6
static bool zdt_err_log_due(uint8_t addr, uint8_t func) {
    static uint8_t  slot_addr[ZDT_ERR_LOG_SLOTS];
    static uint8_t  slot_func[ZDT_ERR_LOG_SLOTS];
    static uint32_t slot_ms[ZDT_ERR_LOG_SLOTS];
    static uint8_t  slot_n;
    static uint8_t  rr;
    const uint32_t now = millis();
    for (uint8_t i = 0; i < slot_n; ++i) {
        if (slot_addr[i] == addr && slot_func[i] == func) {
            if ((uint32_t)(now - slot_ms[i]) < ZDT_ERR_LOG_PERIOD_MS) return false;
            slot_ms[i] = now;
            return true;
        }
    }
    uint8_t i;
    if (slot_n < ZDT_ERR_LOG_SLOTS) {
        i = slot_n++;
    } else {
        i = rr;
        rr = (uint8_t)((rr + 1u) % ZDT_ERR_LOG_SLOTS);
    }
    slot_addr[i] = addr; slot_func[i] = func; slot_ms[i] = now;
    return true;
}

void app_zdt_event(const zdt_event_t *event) {
    if (event == NULL) return;
    StepMotor_OnZdtEvent(event);   // 内部只认 0x36 + 四轮地址，其余忽略
    arm_handle_zdt_event(event);   // 臂机构：事件路由（位置跟踪/故障锁存）
    switch (event->type) {
    case ZDT_EVENT_ACK:
#ifdef ZDT_EVENT_VERBOSE
        LOG.printf("[Z] A%u ACK func=0x%02X\n", event->addr, event->function);
#endif
        break;
    case ZDT_EVENT_PARAMETER_ERROR:
        if (zdt_err_log_due(event->addr, event->function))
            LOG.printf("[Z] A%u PARAM_ERR func=0x%02X\n", event->addr, event->function);
        break;
    case ZDT_EVENT_FORMAT_ERROR:
        if (zdt_err_log_due(event->addr, event->function))
            LOG.printf("[Z] A%u FORMAT_ERR func=0x%02X\n", event->addr, event->function);
        break;
    case ZDT_EVENT_REACHED:
#ifdef ZDT_EVENT_VERBOSE
        LOG.printf("[Z] A%u REACHED func=0x%02X\n", event->addr, event->function);
#endif
        break;
    case ZDT_EVENT_PROTOCOL_ERROR:
        if (zdt_err_log_due(event->addr, event->function))
            LOG.printf("[Z] A%u PROTOCOL_ERR=%d func=0x%02X\n",
                          event->addr, (int)event->value.protocol_error, event->function);
        break;
    case ZDT_EVENT_U32:
        if (event->function == 0x16) {   // 心跳保护时间回读（0=关闭）
            LOG.printf("[Z] A%u HEARTBEAT=%lu ms\n",
                          (unsigned)event->addr, (unsigned long)event->value.u32);
        }
        break;
    case ZDT_EVENT_PID: {
        // 0x21 读回：把四轮当前 PID 打到日志（ASCII，便于桥/脚本读取）。
        LOG.printf("[Z] PID addr=%u kp=%lu ki=%lu kd=%lu\n",
                   (unsigned)event->addr,
                   (unsigned long)event->value.pid.kp,
                   (unsigned long)event->value.pid.ki,
                   (unsigned long)event->value.pid.kd);
        // 统一读取接口：同一份值再走 0x45 上报两帧，桥聚合成 /status.motor_pid。
        app_send_motor_pid_report(event->addr, event->value.pid.kp,
                                  event->value.pid.ki, event->value.pid.kd);
        break;
    }
    case ZDT_EVENT_MOTOR_STATUS: {
        // 状态位只在变化时打印：本事件是周期轮询应答，恒定值刷屏会挤掉真正要看的信息。
        static uint8_t s_last[32];
        static bool s_seen[32] = {false};
        const uint8_t a = event->addr;
        const uint8_t f = event->value.flags;
        if (a < 32) {
            if (s_seen[a] && s_last[a] == f) break;
            s_seen[a] = true;
            s_last[a] = f;
        }
        LOG.printf("[Z] A%u STATUS=0x%02X 使能=%d 到位=%d 堵转=%d 堵转保护=%d 过流/过温=%d\n",
                      event->addr, f,
                      f & 0x01 ? 1 : 0,
                      f & 0x02 ? 1 : 0,
                      f & 0x04 ? 1 : 0,
                      f & 0x08 ? 1 : 0,
                      f & 0x80 ? 1 : 0);
        break;
    }
    case ZDT_EVENT_CONFIGURATION: {
        // 诊断：打印方向有效电平（定位轮方向/地址配置问题的最快入口）
        const zdt_emm_configuration_t *cfg = &event->value.configuration;
        LOG.printf("[Z] A%u CFG dir_active=%u addr=%u micro=%u can_baud=%u\n",
                      event->addr, cfg->dir_active_level, cfg->address,
                      cfg->microsteps_raw, cfg->can_baud_index);
        break;
    }
    default:
        // 静默：0x36 位置应答等高频正常事件打印会成风暴。
        // 需要事件级日志时开 ZDT_EVENT_VERBOSE 宏重编。
#ifdef ZDT_EVENT_VERBOSE
        LOG.printf("[Z] A%u EVENT=%d func=0x%02X\n",
                      event->addr, (int)event->type, event->function);
#endif
        break;
    }
}
