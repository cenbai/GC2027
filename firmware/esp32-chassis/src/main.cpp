#include <Arduino.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include "can.h"
#include "zdt_motor.h"
#include "mecanum.h"
#include "xbox_controller.h"
#include "display_task.h"
#include "imu.h"

// ── 引脚 ───────────────────────────────────────────────────
#define UART_RX_PIN  18
#define UART_TX_PIN  17
#define CAN_TX_PIN   15
#define CAN_RX_PIN   16

// ── 统计（用于屏幕状态页）─────────────────────────────────
static volatile uint32_t uart_frame_cnt = 0, can_rx_cnt = 0;

// ── UART 帧解析状态机 ─────────────────────────────────────
// 协议格式：0xAA <len 1B> <payload len B>，payload[0]=0xFE 为命令帧。
enum { ST_HDR, ST_LEN, ST_DAT } st = ST_HDR;
static const uint8_t UART_MAX_PAYLOAD = 32;
static uint8_t flen = 0, fdata[UART_MAX_PAYLOAD];
static int fidx = 0;
static uint32_t last_byte_ms = 0;
static const uint32_t UART_FRAME_TIMEOUT_MS = 50;
static SemaphoreHandle_t uart_tx_mutex = NULL;
static uint32_t last_dspy_ms = 0;

// ── UART 收发 ─────────────────────────────────────────────
static void uart_tx(const uint8_t *d, uint8_t len) {
    if (d == NULL || len == 0 || len > UART_MAX_PAYLOAD) return;
    if (uart_tx_mutex != NULL &&
        xSemaphoreTake(uart_tx_mutex, pdMS_TO_TICKS(100)) != pdTRUE) return;

    Serial1.write(0xAA);
    Serial1.write(len);
    Serial1.write(d, len);
    Serial1.flush();

    if (uart_tx_mutex != NULL) xSemaphoreGive(uart_tx_mutex);
}
static void uart_ack(uint8_t status) {
    uint8_t buf[2] = {0x01, status};
    uart_tx(buf, 2);
}

static int32_t read_i32(const uint8_t *p) {
    const uint32_t value = ((uint32_t)p[0] << 24) |
                           ((uint32_t)p[1] << 16) |
                           ((uint32_t)p[2] << 8) |
                           (uint32_t)p[3];
    return (int32_t)value;
}
static uint16_t read_u16(const uint8_t *p) { return ((uint16_t)p[0] << 8) | p[1]; }

// ── CAN 接收回调 ──────────────────────────────────────────
static void on_can_rx(uint32_t can_id, const uint8_t *data, uint8_t len, bool ext) {
    can_rx_cnt++;
    zdt_handle_can_rx(can_id, data, len, ext);
    uart_tx(data, len);
    Serial.printf("[C←] ID=0x%03lX %dB:", can_id, len);
    for (int i=0; i<len; i++) Serial.printf(" %02X", data[i]);
    Serial.println();
}

// ── UART 命令分发 ─────────────────────────────────────────
static void handle_uart_cmd(const uint8_t *d, uint8_t len) {
    if (len < 2 || d[0] != 0xFE) {
        uart_ack(0);
        return;
    }
    uart_frame_cnt++;

    uint8_t sub = d[1];
    switch (sub) {
    case 0x01: // MOVE [x_4B][y_4B][speed_2B]
        if (len == 12) {
            const int32_t x = read_i32(&d[2]);
            const int32_t y = read_i32(&d[6]);
            const uint16_t speed = read_u16(&d[10]);
            uart_ack(mecanum_move(x, y, speed) ? 1 : 0);
        } else uart_ack(0);
        break;

    case 0x02: // STOP
        uart_ack(len == 2 && mecanum_stop() ? 1 : 0);
        break;

    case 0x03: // ENABLE [1]
        if (len == 3 && d[2] == 1) uart_ack(mecanum_enable() ? 1 : 0);
        else uart_ack(0);
        break;

    case 0x04: // TURN [omega_deg_4B]
        if (len == 6) {
            const int32_t omega = read_i32(&d[2]);
            uart_ack(mecanum_turn(omega) ? 1 : 0);
        } else uart_ack(0);
        break;

    case 0x10: { // RAW_TO_ADDR [addr][data...]
        const uint8_t can_len = len >= 3 ? len - 3 : 0;
        if (can_len >= 1 && can_len <= 8 && d[2] != 0) {
            const bool ok = can_send(((uint32_t)d[2]) << 8,
                                     &d[3], can_len, true);
            uart_ack(ok ? 1 : 0);
        } else uart_ack(0);
        break;
    }

    default:
        uart_ack(0);
    }
}

// ── Setup ──────────────────────────────────────────────────
void setup() {
    Serial.begin(115200); delay(1500);
    Serial.println("\n=== ESP32 Chassis Controller ===");

    Serial1.begin(115200, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);
    uart_tx_mutex = xSemaphoreCreateMutex();
    last_byte_ms = millis();
    Serial.println(uart_tx_mutex != NULL ? "[U] UART1 OK" : "[U] UART mutex FAIL");

    zdt_set_event_callback(NULL);  // 暂不处理 ZDT 事件

    // CAN 初始化
    if (can_init(CAN_TX_PIN, CAN_RX_PIN, 500)) {
        Serial.println("[C] CAN OK @500K");
        can_set_rx_callback(on_can_rx);
        can_start_rx_task();
    } else {
        Serial.println("[C] CAN init FAIL");
    }

    if (xbox_controller_init()) {
        Serial.println("[X] Xbox controller ready");
    } else {
        Serial.println("[X] Xbox controller init FAIL");
    }

    display_init();
    display_show_task_code("123456789012");  // 开机示例任务码，验证显示
    Serial.println("[D] Display task started");

    imu_init();

    Serial.println("Ready.");
}

// ── Loop ───────────────────────────────────────────────────
void loop() {
    // 开机 2.5s 后切到状态页（每秒刷新）
    static bool boot_done = false;
    if (!boot_done && millis() > 2500) {
        boot_done = true;
    }
    if (boot_done && millis() - last_dspy_ms >= 1000) {
        last_dspy_ms = millis();
        char l1[12], l2[12];
        snprintf(l1, sizeof l1, "U%lu C%lu", (unsigned long)uart_frame_cnt,
                 (unsigned long)can_rx_cnt);
        snprintf(l2, sizeof l2, "RUN %lus", (unsigned long)(millis() / 1000));
        display_show_status(l1, l2);
    }

    if (st != ST_HDR && millis() - last_byte_ms > UART_FRAME_TIMEOUT_MS) {
        st = ST_HDR;
        fidx = 0;
    }

    while (Serial1.available()) {
        uint8_t b = Serial1.read();
        last_byte_ms = millis();
        switch (st) {
        case ST_HDR: if (b == 0xAA) st = ST_LEN; break;
        case ST_LEN:
            if (b >= 1 && b <= UART_MAX_PAYLOAD) { flen = b; fidx = 0; st = ST_DAT; }
            else st = ST_HDR; break;
        case ST_DAT:
            fdata[fidx++] = b;
            if (fidx >= flen) { handle_uart_cmd(fdata, flen); st = ST_HDR; }
            break;
        }
    }
    xbox_controller_update();

    imu_update();
    static uint32_t last_imu_ms = 0;
    if (millis() - last_imu_ms >= 1000) {
        last_imu_ms = millis();
        const imu_data_t *im = imu_get();
        const float rd = 180.0f / 3.14159265f;
        Serial.printf("[I] R%+.1f P%+.1f Y%+.1f A%.2f/%.2f/%.2f F%lu B%lu\n",
                      im->euler[0] * rd, im->euler[1] * rd, im->euler[2] * rd,
                      im->acc[0], im->acc[1], im->acc[2],
                      (unsigned long)im->frame_cnt, (unsigned long)im->bad_cnt);
    }

    delay(1);
}
