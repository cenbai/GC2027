#include "can.h"

#include "driver/twai.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "chassis/Chassis_Config.h"   // CAN_TX_DOWN_STREAK / CAN_TX_PROBE_MS

#include <Arduino.h>
#include <string.h>

static bool g_can_ok = false;
static bool g_rx_task_started = false;
static bool g_recovered_since_tx = false; // 恢复完成才解除发送快失败
static can_rx_cb_t g_rx_cb = NULL;
static uint32_t g_tx_no_ack_cnt = 0;  // 诊断：TX_FAILED(无 ACK) 累计次数
static uint32_t g_last_errpass_log_ms = 0;  // ERR_PASS 日志限流（详见告警任务注释）
static uint32_t g_last_busoff_log_ms = 0;   // BUS_OFF 日志限流
static uint32_t g_last_txfail_log_ms = 0;   // TX 失败日志限流（≤1Hz，见 can_send）
static uint32_t g_txfail_suppressed = 0;    // 限流期间被压掉的条数（下一条打印时带出）
static bool     g_txfail_logged = false;    // 故障段内是否已打过（第一条立即打）

static twai_timing_config_t timing_for_baud(int baud_kbps) {
    twai_timing_config_t t = {0};

    // APB 时钟为 80 MHz，波特率 = 80 MHz / (brp * (1 + tseg_1 + tseg_2))。
    switch (baud_kbps) {
    case 1000: t.brp = 4;   t.tseg_1 = 15; t.tseg_2 = 4; t.sjw = 3; break;
    case 800:  t.brp = 5;   t.tseg_1 = 15; t.tseg_2 = 4; t.sjw = 3; break;
    case 500:  t.brp = 8;   t.tseg_1 = 15; t.tseg_2 = 4; t.sjw = 3; break;  // 80% 采样，与电机匹配（79% 实测全灭）
    case 250:  t.brp = 16;  t.tseg_1 = 15; t.tseg_2 = 4; t.sjw = 3; break;
    case 125:  t.brp = 32;  t.tseg_1 = 15; t.tseg_2 = 4; t.sjw = 3; break;
    case 100:  t.brp = 40;  t.tseg_1 = 15; t.tseg_2 = 4; t.sjw = 3; break;
    case 83:   t.brp = 48;  t.tseg_1 = 15; t.tseg_2 = 4; t.sjw = 3; break;
    case 50:   t.brp = 80;  t.tseg_1 = 15; t.tseg_2 = 4; t.sjw = 3; break;
    case 20:   t.brp = 160; t.tseg_1 = 16; t.tseg_2 = 8; t.sjw = 3; break;
    default: break;
    }

    t.triple_sampling = false;
    return t;
}

// 诊断：TWAI 告警任务，区分 BUS_OFF 成因（无 ACK vs 位错误）。
// 打印纪律（2026-10-28，日志降噪）：[C!] 只报**状态变化**——进入/退出 ERR_PASSIVE、
// 进入 BUS_OFF 各一行；持续期内最多每 5s 一行（带错误计数，用来看趋势）。
// 为什么必须改：告警是电平式反复触发，总线掉线时实测每 25ms 一行，30s 内
// 1188/1200 行都是 [C!]，把生活日志与帧流全冲掉了（关掉诊断又不允许——它是
// 判断"无 ACK 还是位错误"的唯一依据）。TX_FAILED 每帧失败都触发，只计数不打印。
static const uint32_t CAN_ALERT_LOG_MS = 5000;   // 持续期内的最低重复间隔

static void can_alert_task(void *pv) {
    (void)pv;
    uint32_t alerts = 0;
    bool errpass = false;   // 当前是否处于错误被动（只在变化时打印）
    while (true) {
        if (twai_read_alerts(&alerts, portMAX_DELAY) != ESP_OK) {
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }
        if (alerts & TWAI_ALERT_TX_FAILED) {
            g_tx_no_ack_cnt++;
        }
        if (alerts & TWAI_ALERT_ERR_ACTIVE) {
            // 回到 error active = 退出错误被动：这一行标记"故障段结束"，
            // 后面再出现 [C!] 就是新的一段，不会把两次故障看成一次。
            if (errpass) {
                errpass = false;
                Serial.printf("[C!] 退出 ERR_PASSIVE（回到 error active）no_ack=%lu\n",
                              (unsigned long)g_tx_no_ack_cnt);
            }
        }
        if (alerts & TWAI_ALERT_ERR_PASS) {
            const uint32_t now = millis();
            const bool entering = !errpass;
            if (entering || (now - g_last_errpass_log_ms) >= CAN_ALERT_LOG_MS) {
                errpass = true;
                g_last_errpass_log_ms = now;
                twai_status_info_t info;
                const char *what = entering ? "进入 ERR_PASSIVE" : "ERR_PASSIVE 持续";
                if (twai_get_status_info(&info) == ESP_OK) {
                    Serial.printf("[C!] %s tx_err=%u rx_err=%u no_ack=%lu\n", what,
                                  (unsigned)info.tx_error_counter,
                                  (unsigned)info.rx_error_counter,
                                  (unsigned long)g_tx_no_ack_cnt);
                } else {
                    Serial.printf("[C!] %s no_ack=%lu\n", what,
                                  (unsigned long)g_tx_no_ack_cnt);
                }
            }
        }
        if (alerts & TWAI_ALERT_BUS_OFF) {
            const uint32_t now = millis();
            if (now - g_last_busoff_log_ms < 1000u) continue;
            g_last_busoff_log_ms = now;
            twai_status_info_t info;
            if (twai_get_status_info(&info) == ESP_OK) {
                Serial.printf("[C!] BUS_OFF tx=%u rx=%u no_ack=%lu\n",
                       (unsigned)info.tx_error_counter, (unsigned)info.rx_error_counter,
                       (unsigned long)g_tx_no_ack_cnt);
            } else {
                Serial.printf("[C!] BUS_OFF no_ack=%lu\n", (unsigned long)g_tx_no_ack_cnt);
            }
        }
    }
}

bool can_init(int tx_pin, int rx_pin, int baud_kbps) {
    if (g_can_ok) return true;

    twai_timing_config_t tcfg = timing_for_baud(baud_kbps);
    if (tcfg.brp == 0) return false;

    twai_general_config_t gcfg = TWAI_GENERAL_CONFIG_DEFAULT(
        (gpio_num_t)tx_pin, (gpio_num_t)rx_pin, TWAI_MODE_NORMAL);
    gcfg.rx_queue_len = 32;
    gcfg.tx_queue_len = 32;

    twai_filter_config_t fcfg = TWAI_FILTER_CONFIG_ACCEPT_ALL();
    if (twai_driver_install(&gcfg, &tcfg, &fcfg) != ESP_OK) return false;
    if (twai_start() != ESP_OK) {
        twai_driver_uninstall();
        return false;
    }
    // ERR_ACTIVE 用来识别"退出错误被动"（[C!] 只在状态变化时打印）。
    twai_reconfigure_alerts(TWAI_ALERT_TX_FAILED | TWAI_ALERT_ERR_PASS |
                            TWAI_ALERT_ERR_ACTIVE | TWAI_ALERT_BUS_OFF, NULL);
    xTaskCreatePinnedToCore(can_alert_task, "can_alert", 4096, NULL, 10, NULL, 1);

    g_can_ok = true;
    return true;
}

bool can_send(uint32_t can_id, const uint8_t *data, uint8_t len, bool extended) {
    const uint32_t max_id = extended ? 0x1FFFFFFFU : 0x7FFU;
    if (!g_can_ok || data == NULL || len == 0 || len > 8 || can_id > max_id) return false;

    // 总线无电/挂起时，每个 TX 都要吃满 50ms 超时——电机使能+心跳+臂轮询一轮
    // 下来主循环被拖到 ~2Hz（2026-09-30 无电实测），IMU 零偏窗口 2s 采不满 100
    // 样本永远完不成。对策：连续失败 CAN_TX_DOWN_STREAK 次进 bus-down 快速失败
    // （直接返回 false 不碰 TWAI），每 CAN_TX_PROBE_MS 放行一个探针帧真发，成功即恢复。
    // 总线活着时行为不变：任一成功清零计数，永远不会进快速失败。
    static uint8_t  s_tx_fail_streak = 0;
    static bool     s_bus_down = false;
    static uint32_t s_probe_ms = 0;

    if(g_recovered_since_tx) {
        g_recovered_since_tx=false;s_bus_down=false;s_tx_fail_streak=0;
    }
    if(s_bus_down && millis()-s_probe_ms<CAN_TX_PROBE_MS)return false;
    s_probe_ms = millis();

    twai_message_t msg = {0};
    msg.identifier = can_id;
    msg.extd = extended ? 1 : 0;
    msg.data_length_code = len;
    memcpy(msg.data, data, len);

    const esp_err_t err = twai_transmit(&msg, pdMS_TO_TICKS(50));
    if (err == ESP_OK) {
        s_tx_fail_streak = 0;
        s_bus_down = false;
        g_txfail_logged = false;   // 新的故障段：下一条失败立即打印
    } else {
        if (++s_tx_fail_streak >= CAN_TX_DOWN_STREAK) s_bus_down = true;
        // 诊断：打印 TWAI 状态与错误计数，定位风暴发送失败（BUS-OFF/队列满）。
        // 限流 ≤1Hz（总线掉线时每个 TX 都失败，200Hz 的刷新任务会打满串口）：
        // 故障段内第一条立即打，之后每秒最多一条并带出被压掉的条数。
        const uint32_t now_ms = millis();
        const bool log_now = !g_txfail_logged ||
                             (uint32_t)(now_ms - g_last_txfail_log_ms) >= 1000u;
        if (!log_now) {
            g_txfail_suppressed++;
        } else {
            g_txfail_logged = true;
            g_last_txfail_log_ms = now_ms;
            const uint32_t suppressed = g_txfail_suppressed;
            g_txfail_suppressed = 0;
            twai_status_info_t info;
            if (twai_get_status_info(&info) == ESP_OK) {
                Serial.printf("[C!] TX fail id=0x%lX err=%d st=%d tx_err=%u rx_err=%u%s"
                              "（前序压制 %lu 条）\n",
                       (unsigned long)can_id, (int)err, (int)info.state,
                       (unsigned)info.tx_error_counter, (unsigned)info.rx_error_counter,
                       s_bus_down ? " (bus-down fastpath)" : "",
                       (unsigned long)suppressed);
            } else {
                Serial.printf("[C!] TX fail id=0x%lX err=%d (no status)（前序压制 %lu 条）\n",
                       (unsigned long)can_id, (int)err, (unsigned long)suppressed);
            }
        }
    }
    return err == ESP_OK;
}

void can_set_rx_callback(can_rx_cb_t cb) {
    g_rx_cb = cb;
}

static void can_rx_task(void *pv) {
    (void)pv;
    twai_message_t msg;

    while (true) {
        if (!g_can_ok) {
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        if (twai_receive(&msg, pdMS_TO_TICKS(500)) != ESP_OK) continue;
        if (msg.data_length_code > 8) continue;

        if (g_rx_cb != NULL) {
            g_rx_cb(msg.identifier, msg.data, msg.data_length_code, msg.extd != 0);
        }
    }
}

void can_start_rx_task(void) {
    if (!g_can_ok || g_rx_task_started) return;
    if (xTaskCreatePinnedToCore(can_rx_task, "can_rx", 4096, NULL, 10, NULL, 1)
        == pdPASS) {
        g_rx_task_started = true;
    }
}

bool can_check_and_recover(void) {
    if (!g_can_ok) return false;

    twai_status_info_t info;
    if (twai_get_status_info(&info) != ESP_OK) return false;
    if(info.state==TWAI_STATE_RUNNING)return true;
    // 非阻塞恢复，RECOVERING不等于可用；下一拍STOPPED再start。
    if(info.state==TWAI_STATE_BUS_OFF) {
        twai_initiate_recovery();
        return false;
    }
    if(info.state==TWAI_STATE_STOPPED) {
        if(twai_start()!=ESP_OK)return false;
        g_recovered_since_tx=true;return true;
    }
    return false;
}