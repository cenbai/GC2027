#include "can.h"

#include "driver/twai.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <string.h>

static bool g_can_ok = false;
static bool g_rx_task_started = false;
static can_rx_cb_t g_rx_cb = NULL;

static twai_timing_config_t timing_for_baud(int baud_kbps) {
    twai_timing_config_t t = {0};

    // APB 时钟为 80 MHz，波特率 = 80 MHz / (brp * (1 + tseg_1 + tseg_2))。
    switch (baud_kbps) {
    case 1000: t.brp = 4;   t.tseg_1 = 15; t.tseg_2 = 4; t.sjw = 3; break;
    case 800:  t.brp = 5;   t.tseg_1 = 15; t.tseg_2 = 4; t.sjw = 3; break;
    case 500:  t.brp = 8;   t.tseg_1 = 15; t.tseg_2 = 4; t.sjw = 3; break;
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

    g_can_ok = true;
    return true;
}

bool can_send(uint32_t can_id, const uint8_t *data, uint8_t len, bool extended) {
    const uint32_t max_id = extended ? 0x1FFFFFFFU : 0x7FFU;
    if (!g_can_ok || data == NULL || len == 0 || len > 8 || can_id > max_id) return false;

    twai_message_t msg = {0};
    msg.identifier = can_id;
    msg.extd = extended ? 1 : 0;
    msg.data_length_code = len;
    memcpy(msg.data, data, len);

    return twai_transmit(&msg, pdMS_TO_TICKS(50)) == ESP_OK;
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
