#include <Arduino.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include "can.h"
#include "zdt_motor.h"
#include "mecanum.h"
#include "map.h"
#include "imu.h"               // imu_calibrate_gyro（E56 官方校准）
#include "xbox_controller.h"
#include "display_task.h"

// ── 引脚表：GC2027PCB-v260921 原理图 ─────────────────────────────
// 网络名以"对端模块的脚名"命名：TX-<对端> = 对端发、本机收。
//   TX-底盘 = GPIO15 → UART_RX_PIN      RX-底盘 = GPIO16 → UART_TX_PIN
//   TX-CAN  = GPIO17 → CAN_TX_PIN       RX-CAN  = GPIO18 → CAN_RX_PIN
// 注意：CAN 收发器的 TXD 是输入脚，故 TX-CAN 直接由本机 TX 驱动（同常见
// TJA1050/SN65HVD230 模块的 TXD 命名）。若实测仍无 ACK，先怀疑这一对反过来。
//
// ⚠ 读原理图规则：核心板符号每行有两个数字——框外(22/21/20/19…)是引脚编号，
//   **框内(GND/5Vin/14/13/12…)才是 ESP32 功能脚号**。本表一律是功能脚号。
//
// 已实现（本文件/imu.cpp 真正在用，均已实机验证）：
//   TX-底盘   GPIO15   UART_RX_PIN    底盘 MaixCAM 串口（UART1 备用链路）
//   RX-底盘   GPIO16   UART_TX_PIN
//   TX-CAN    GPIO17   CAN_TX_PIN      ZDT 电机 CAN 总线（500kbps）
//   RX-CAN    GPIO18   CAN_RX_PIN
//   SCL-IMU   GPIO5    （见 lib/imu_e56_i2c）  E56 IMU，I2C 400kHz，7 位地址 0x23
//   SDA-IMU   GPIO4
//
// 新板新增、尚未实现（仅按原理图登记，模块未插、未经实机验证）：
//   夹爪 SIG    GPIO14   舵机信号
//   物料 SIG    GPIO13   舵机信号
//   雷达 SIG    GPIO12   舵机信号
//   机械臂 SIG  GPIO11   舵机信号
//   RX-机械臂   GPIO7    臂端 MaixCAM 串口（对端发、本机收）
//   TX-机械臂   GPIO6    臂端 MaixCAM 串口（本机发、对端收）
//   TX-雷达/RX-雷达      原理图另处标注，脚位待核实
//   LCD SCL/SDA          原理图走线密集、读图不确定，待 LCD 插上实测
//
// 实机探测（2026-09-26，板上只插 IMU+CAN；内部上拉/下拉回读）：
//   GPIO4/5 = 有外部上拉（IMU 的 I2C 上拉）→ 确认 SDA/SCL
//   GPIO17/18 = 有外部上拉（CAN 收发器）  → 确认 TX/RX-CAN
//   GPIO1/2/3/6~16/21 = 悬空（对应模块未插）；GPIO38~42、45~48 = 待查
//
// 构建注意：模组是 ESP32-S3-N16R8，flash/PSRAM 配置见 platformio.ini
//   （Arduino 框架下按 4MB 构建会"上电即复位循环、串口无输出"）。
#define UART_RX_PIN  15
#define UART_TX_PIN  16
#define CAN_TX_PIN   17
#define CAN_RX_PIN   18

// ── 通信与周期参数 ─────────────────────────────────────────
#define UART_BAUD_RATE 115200
#define CAN_BAUD_KBPS 500
#define STATUS_REFRESH_MS 1000      // 屏幕状态页刷新周期
#define BOOT_STATUS_DELAY_MS 2500   // 开机后切到状态页的延时
#define MOTOR_POLL_MS 5000          // 电机健康巡检周期（重读 3A 状态）
#define CAN_RECOVER_MS 1000         // CAN 总线 BUS-OFF 快速恢复检查周期
#define BOOT_TASK_CODE "123456789012"  // 开机示例任务码，仅验证显示用

// ── 统计（用于屏幕状态页）─────────────────────────────────
static volatile uint32_t uart_frame_cnt = 0, can_rx_cnt = 0;

// ── UART/USB 帧解析状态机（Serial1 + USB CDC 共用协议）────
// 协议格式：0xAA <len 1B> <payload len B>，payload[0]=0xFE 为命令帧。
// USB CDC（Serial）供 MaixCAM 遥控链路使用，ACK 回源通道区分。
enum { ST_HDR, ST_LEN, ST_DAT };
static const uint8_t UART_MAX_PAYLOAD = 32;
static const uint32_t UART_FRAME_TIMEOUT_MS = 50;
typedef struct {
    uint8_t st; uint8_t flen; uint8_t fdata[UART_MAX_PAYLOAD];
    int fidx; uint32_t last_byte_ms;
} cmd_parser_t;
static cmd_parser_t uart1_p = {ST_HDR, 0, {0}, 0, 0};
static cmd_parser_t usb_p = {ST_HDR, 0, {0}, 0, 0};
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

// ACK 回源通道：USB 命令的 ACK 回 USB（MaixCAM 遥控），UART 命令回 UART1。
static void uart_ack(uint8_t status, bool to_usb) {
    uint8_t buf[2] = {0x01, status};
    if (to_usb) {
        Serial.write(0xAA);
        Serial.write(2);
        Serial.write(buf, 2);
    } else {
        uart_tx(buf, 2);
    }
}

// 陀螺标度回读帧：0xAA 0x0D 0xFE 0x0B [cw_i16][ccw_i16][coarse_i16]（各 ×10000）
// 为什么要有回读：web 改标度是写进 RAM 的，ESP32 一复位就回到编译期宏值。
// 只信"桥里缓存的值"会踩这个坑，所以固件每次改完 + 每次 BOOT 都主动上报真值。
static void send_gyro_scale_report(void) {
    float cw = 0.0f, ccw = 0.0f, coarse = 0.0f;
    imu_get_gyro_scale(&cw, &ccw, &coarse);
    const int16_t cw_i     = (int16_t)(cw * 10000.0f + 0.5f);
    const int16_t ccw_i    = (int16_t)(ccw * 10000.0f + 0.5f);
    const int16_t coarse_i = (int16_t)(coarse * 10000.0f + 0.5f);
    uint8_t f[13] = {0xFE, 0x0B,
                     (uint8_t)(cw_i >> 8),     (uint8_t)cw_i,
                     (uint8_t)(ccw_i >> 8),    (uint8_t)ccw_i,
                     (uint8_t)(coarse_i >> 8), (uint8_t)coarse_i, 0, 0, 0, 0, 0};
    Serial.write(0xAA);
    Serial.write(sizeof f);
    Serial.write(f, sizeof f);
}

// ARRIVED 事件帧：0xAA 0x0D 0xFE 0x09 [reason][x_i32][y_i32][yaw_i16 0.01°]
// reason：0=平移到位 1=转向到位 2=看门狗超时。双通道：USB（MaixCAM 调试台）
// + UART1（MaixCAM 决策核备用链路，跑图不轮询；主链路 USB CDC）。
static void on_arrived(uint8_t reason, int32_t x, int32_t y, int16_t yaw_c) {
    uint8_t f[13] = {0xFE, 0x09, reason,
                     (uint8_t)(x >> 24), (uint8_t)(x >> 16),
                     (uint8_t)(x >> 8), (uint8_t)x,
                     (uint8_t)(y >> 24), (uint8_t)(y >> 16),
                     (uint8_t)(y >> 8), (uint8_t)y,
                     (uint8_t)(yaw_c >> 8), (uint8_t)yaw_c};
    Serial.write(0xAA);
    Serial.write(sizeof f);
    Serial.write(f, sizeof f);
    uart_tx(f, sizeof f);
}

static void handle_uart_cmd(const uint8_t *d, uint8_t len, bool from_usb);

static void parser_timeout(cmd_parser_t *p) {
    if (p->st != ST_HDR && millis() - p->last_byte_ms > UART_FRAME_TIMEOUT_MS) {
        p->st = ST_HDR;
        p->fidx = 0;
    }
}

static void feed_parser(cmd_parser_t *p, uint8_t b, bool from_usb) {
    p->last_byte_ms = millis();
    switch (p->st) {
    case ST_HDR: if (b == 0xAA) p->st = ST_LEN; break;
    case ST_LEN:
        if (b >= 1 && b <= UART_MAX_PAYLOAD) { p->flen = b; p->fidx = 0; p->st = ST_DAT; }
        else p->st = ST_HDR; break;
    case ST_DAT:
        p->fdata[p->fidx++] = b;
        if (p->fidx >= p->flen) {
            handle_uart_cmd(p->fdata, p->flen, from_usb);
            p->st = ST_HDR;
        }
        break;
    }
}

static int32_t read_i32(const uint8_t *p) {
    const uint32_t value = ((uint32_t)p[0] << 24) |
                           ((uint32_t)p[1] << 16) |
                           ((uint32_t)p[2] << 8) |
                           (uint32_t)p[3];
    return (int32_t)value;
}
static uint16_t read_u16(const uint8_t *p) { return ((uint16_t)p[0] << 8) | p[1]; }
static int16_t read_i16(const uint8_t *p) { return (int16_t)read_u16(p); }

// ── CAN 接收回调 ──────────────────────────────────────────
// 注：不逐帧打印 [C←]——高频打印会灌满 USB-Serial/JTAG 缓冲：
// 1) MaixCAM 侧桥一停就打印风暴拖垮系统（实测反复崩溃）
// 2) 无人读取时 printf 阻塞卡死 ESP32 主循环（实测）
// 排障需要帧级日志时，临时打开 CAN_RX_VERBOSE 宏重编。
static void on_can_rx(uint32_t can_id, const uint8_t *data, uint8_t len, bool ext) {
    can_rx_cnt++;
    zdt_handle_can_rx(can_id, data, len, ext);
#if UART_CAN_FWD
    // 默认关闭：UART1 无接收者时 flush 阻塞 can_rx_task，0x36 应答丢失
    // → odom 永不积分 → 位置环开环冲出（实测 200mm 目标冲出 2m+）。
    uart_tx(data, len);
#endif
#ifdef CAN_RX_VERBOSE
    // 诊断模式只打 0x36 位置应答（轮 1-4：ID 0x100/0x200/0x300/0x400，
    // data[0]=0x36 功能码），其余帧静默——避免打印风暴阻塞。
    if (len >= 6 && data[0] == 0x36 &&
        (can_id == 0x100 || can_id == 0x200 || can_id == 0x300 || can_id == 0x400)) {
        Serial.printf("[C←] ID=0x%03lX 36 %02X %02X %02X %02X %02X\n",
                      can_id, data[1], data[2], data[3], data[4], data[5]);
    }
#endif
}

// ── UART 命令分发 ─────────────────────────────────────────
static void handle_uart_cmd(const uint8_t *d, uint8_t len, bool from_usb) {
    if (len < 2 || d[0] != 0xFE) {
        uart_ack(0, from_usb);
        return;
    }
    uart_frame_cnt++;

    uint8_t sub = d[1];
    switch (sub) {
    case 0x01: // MOVE [x_4B][y_4B][speed_2B] —— 车体系相对平移
        // 统一走 NAV 速度闭环（map_move_to 场地系目标）：车体系 (x,y) 用
        // 当前场地系航向 h 旋转成场地系增量 → 目标 = 当前位置 + 增量。
        // 旧位置模式执行链（mecanum_move → ZDT 位置命令）已废弃。
        if (len == 12) {
            const int32_t x = read_i32(&d[2]);
            const int32_t y = read_i32(&d[6]);
            const uint16_t speed = read_u16(&d[10]);
            if (x == 0 && y == 0) {
                map_nav_report(0);  // 零位移：立即确认到位
                uart_ack(1, from_usb);
                break;
            }
            int32_t mx, my;
            int16_t hc;
            map_get(&mx, &my, &hc);
            const float h = (float)hc / 100.0f * (float)M_PI / 180.0f;
            // 车体系→场地系：车头=(cos h, sin h)，车体左=(sin h, -cos h)
            const float tx = (float)mx + (float)x * cosf(h) + (float)y * sinf(h);
            const float ty = (float)my + (float)x * sinf(h) - (float)y * cosf(h);
            const bool ok = map_move_to((int32_t)lroundf(tx), (int32_t)lroundf(ty), speed);
            uart_ack(ok ? 1 : 0, from_usb);
        } else uart_ack(0, from_usb);
        break;

    case 0x02: // STOP
        map_nav_disarm();  // 主动中断：不再期待 ARRIVED
        uart_ack(len == 2 && mecanum_stop() ? 1 : 0, from_usb);
        break;

    case 0x03: // ENABLE [1]
        if (len == 3 && d[2] == 1) uart_ack(mecanum_enable() ? 1 : 0, from_usb);
        else uart_ack(0, from_usb);
        break;

    case 0x04: // TURN [omega_deg_4B] —— 车体系相对转角
        // 统一走 NAV 速度闭环（map_turn_to 场地系绝对航向）：
        // 目标航向 = 当前显示航向 + omega（相对转角语义保留）。
        if (len == 6) {
            const int32_t omega = read_i32(&d[2]);
            if (omega == 0) {
                map_nav_report(1);  // 零角：立即确认到位
                uart_ack(1, from_usb);
                break;
            }
            int32_t mx, my;
            int16_t hc;
            map_get(&mx, &my, &hc);
            const int32_t target_c = (int32_t)hc + omega * 100;
            const bool ok = map_turn_to(target_c);
            uart_ack(ok ? 1 : 0, from_usb);
        } else uart_ack(0, from_usb);
        break;

    case 0x06: // CALIBRATE [map_x_4B][map_y_4B]（可选 [heading_c_4B 0.01°]）——标定位置，不触发移动
        if (len == 10) {
            const int32_t cx = read_i32(&d[2]);
            const int32_t cy = read_i32(&d[6]);
            map_calibrate(cx, cy);
            uart_ack(1, from_usb);
        } else if (len == 14) {  // 带航向：web /calibrate 传 heading_deg 时
            const int32_t cx = read_i32(&d[2]);
            const int32_t cy = read_i32(&d[6]);
            const int32_t hc = read_i32(&d[10]);
            map_calibrate_heading(cx, cy, hc);
            uart_ack(1, from_usb);
        } else uart_ack(0, from_usb);
        break;

    case 0x07: // MOVE_TO [tx_4B][ty_4B][speed_2B] —— 移动到地图目标点
        if (len == 12) {
            const int32_t tx = read_i32(&d[2]);
            const int32_t ty = read_i32(&d[6]);
            const uint16_t speed = read_u16(&d[10]);
            const bool ok = map_move_to(tx, ty, speed);
            if (ok) {
                int32_t mx, my;
                int16_t yaw_c;
                map_get(&mx, &my, &yaw_c);
                if (tx == mx && ty == my) map_nav_report(0);  // 已在目标点：立即确认到位
                // 非零位移：NAV 状态机到位后由 map_nav_tick 自动上报
            }
            uart_ack(ok ? 1 : 0, from_usb);
        } else uart_ack(0, from_usb);
        break;

    case 0x08: // TURN_TO [target_deg_c_4B] —— 场地系绝对航向（0.01°），四点量化
        if (len == 6) {
            const int32_t target_c = read_i32(&d[2]);
            uart_ack(map_turn_to(target_c) ? 1 : 0, from_usb);
        } else uart_ack(0, from_usb);
        break;

    case 0x12: { // SET_GYRO_SCALE [cw_i16][ccw_i16][coarse_i16]（×10000）—— 运行时微调标度
        if (len != 8) { uart_ack(0, from_usb); break; }
        imu_set_gyro_scale((float)read_i16(&d[2]) / 10000.0f,
                           (float)read_i16(&d[4]) / 10000.0f,
                           (float)read_i16(&d[6]) / 10000.0f);
        float cw = 0.0f, ccw = 0.0f, coarse = 0.0f;
        imu_get_gyro_scale(&cw, &ccw, &coarse);
        Serial.printf("[I] GYRO SCALE cw=%.5f ccw=%.5f coarse=%.5f（运行时，复位回宏值）\n",
                      cw, ccw, coarse);
        send_gyro_scale_report();
        uart_ack(1, from_usb);
        break;
    }

    case 0x11: // IMU_GYRO_CALIB —— E56 官方陀螺仪校准（车必须完全静止）
        uart_ack(imu_calibrate_gyro() ? 1 : 0, from_usb);
        break;

    case 0x10: { // RAW_TO_ADDR [addr][data...]
        const uint8_t can_len = len >= 3 ? len - 3 : 0;
        if (can_len >= 1 && can_len <= 8 && d[2] != 0) {
            const bool ok = can_send(((uint32_t)d[2]) << 8,
                                     &d[3], can_len, true);
            uart_ack(ok ? 1 : 0, from_usb);
        } else uart_ack(0, from_usb);
        break;
    }

    default:
        uart_ack(0, from_usb);
    }
}

// ── ZDT 事件回调（诊断用）────────────────────────────────────
// 此前固件丢弃全部电机事件（zdt_set_event_callback(NULL)），导致
// 电机 ACK、堵转保护、使能状态全部不可见。这里把关键事件打到串口。
// 注：ACK/REACHED 等高频事件不打印（打印风暴，见 on_can_rx 注释）；
// 只保留错误与状态诊断。需要事件级日志时开 ZDT_EVENT_VERBOSE 宏重编。
static void on_zdt_event(const zdt_event_t *event) {
    if (event == NULL) return;
    mecanum_handle_zdt_event(event);  // 里程计：0x36 位置应答积分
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

// ── Setup ──────────────────────────────────────────────────
void setup() {
    Serial.begin(UART_BAUD_RATE); delay(1500);
    Serial.println("\n=== ESP32 Chassis Controller ===");

    Serial1.begin(UART_BAUD_RATE, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);
    uart_tx_mutex = xSemaphoreCreateMutex();
    uart1_p.last_byte_ms = usb_p.last_byte_ms = millis();
    Serial.println(uart_tx_mutex != NULL ? "[U] UART1 OK" : "[U] UART mutex FAIL");

    zdt_set_event_callback(on_zdt_event);  // ACK/故障/状态打串口
    map_set_arrived_cb(on_arrived);        // 跑图到位上报（USB + UART1）

    // CAN 初始化
    if (can_init(CAN_TX_PIN, CAN_RX_PIN, CAN_BAUD_KBPS)) {
        Serial.println("[C] CAN OK @500K");
        can_set_rx_callback(on_can_rx);
        can_start_rx_task();
    } else {
        Serial.println("[C] CAN init FAIL");
    }

    // 开机初始化：使能四台电机 + 逐台读 3A 状态自检（结果经 [Z] 回调打印）。
    // 此前固件只在收到上位机 ENABLE 命令时使能，上电后电机可能一直松轴。
    Serial.println(mecanum_init() ? "[M] Motors ENABLE ok"
                   : "[M] Motors ENABLE FAIL");

#if XBOX_ENABLE
    if (xbox_controller_init()) {
        Serial.println("[X] Xbox controller ready");
    } else {
        Serial.println("[X] Xbox controller init FAIL");
    }
#else
    Serial.println("[X] Xbox disabled (XBOX_ENABLE=0)");
#endif

    display_init();
    display_show_task_code(BOOT_TASK_CODE);  // 开机示例任务码，验证显示
    Serial.println("[D] Display task started");

    // IMU 由 mecanum 私有管理（mecanum_init 内初始化，mecanum_tick 轮询）

    Serial.println("Ready.");

    // ── BOOT 事件上报（0xAA 0x0D 0xFE 0x0A [reason][seq_i32]）────────
    // 主动通知上位机"ESP32 已启动/复位，坐标系与标定全部丢失"。此前复位
    // 静默，上位机继续按旧坐标发命令导致跑飞撞墙（实测 2026-08-16：复位后
    // calib=False 车反方向全速跑 1m+）。此后坐标系由启动默认标定重建
    // （MAP_DEFAULT_CALIB_EN=1：上电 3s 后自动标定启停区1，见 map_tick），
    // 自动标定前发来的命令仍会被"未标定拒绝"安全网挡下。
    // reason: 0=正常上电 1=软件重启 2=看门狗 3=掉电复位 4=其他
    // 帧结构与 0x05/0x09 一致（15 字节），server.py 解析后置 boot 标志。
    {
        uint8_t boot_f[15] = {0xAA, 0x0D, 0xFE, 0x0A, 0x00};
        const esp_reset_reason_t rr = esp_reset_reason();
        uint8_t reason = 4;  // 其他
        if (rr == ESP_RST_POWERON) reason = 0;
        else if (rr == ESP_RST_SW) reason = 1;
        else if (rr == ESP_RST_TASK_WDT || rr == ESP_RST_WDT) reason = 2;
        else if (rr == ESP_RST_POWERON) reason = 3;
        boot_f[4] = reason;
        static uint32_t boot_seq = 0;
        const uint32_t seq = ++boot_seq;
        boot_f[5] = (uint8_t)(seq >> 24); boot_f[6] = (uint8_t)(seq >> 16);
        boot_f[7] = (uint8_t)(seq >> 8);  boot_f[8] = (uint8_t)seq;
        memset(&boot_f[9], 0, 6);
        Serial.write(boot_f, sizeof boot_f);
        Serial.printf("[B] BOOT reason=%u seq=%lu (坐标系丢失，3s 后自动标定默认发车点)\n",
                      (unsigned)reason, (unsigned long)seq);
        uart_tx(boot_f, sizeof boot_f);
        send_gyro_scale_report();   // 复位后标度回宏值：立刻上报真值，别让页面显示旧值
    }
}

// ── Loop ───────────────────────────────────────────────────
void loop() {
    // 陀螺标度周期上报（0x0B 真值回读）：开机那一帧常常丢——烧录/复位后桥要等
    // 一二十秒才抢回串口，页面就会一直显示"未回读"而拿错值调参。周期补发兜底，
    // 帧是二进制、不进文字日志，5s 一次几乎零成本。
    static uint32_t gs_rep_ms = 0;
    if (millis() - gs_rep_ms >= 5000) {
        gs_rep_ms = millis();
        send_gyro_scale_report();
    }

    // 开机 2.5s 后切到状态页（每秒刷新）
    static bool boot_done = false;
    if (!boot_done && millis() > BOOT_STATUS_DELAY_MS) {
        boot_done = true;
    }
    if (boot_done && millis() - last_dspy_ms >= STATUS_REFRESH_MS) {
        last_dspy_ms = millis();
        char l1[12], l2[12];
        snprintf(l1, sizeof l1, "U%lu C%lu", (unsigned long)uart_frame_cnt,
                 (unsigned long)can_rx_cnt);
        snprintf(l2, sizeof l2, "RUN %lus", (unsigned long)(millis() / 1000));
        display_show_status(l1, l2);
    }

    parser_timeout(&uart1_p);
    parser_timeout(&usb_p);

    while (Serial1.available()) feed_parser(&uart1_p, Serial1.read(), false);
    while (Serial.available()) feed_parser(&usb_p, Serial.read(), true);

#if XBOX_ENABLE
    xbox_controller_update();
#endif

    // CAN 总线健康检查：BUS-OFF 时自动恢复（周期 1s，缩短瘫痪窗口）。
    // 实测 FF 广播触发过级联 BUS-OFF，恢复越快越好。
    static uint32_t last_can_recover_ms = 0;
    if (millis() - last_can_recover_ms >= CAN_RECOVER_MS) {
        last_can_recover_ms = millis();
        if (!can_check_and_recover()) {
            Serial.println("[Z] CAN bus not operational");
        }
    }

    // 周期电机健康巡检：每 5s 重读四台 3A 状态标志，经 [Z] 回调打印。
    // 让使能/堵转/过流状态在串口随时可见，便于现场诊断。
    static uint32_t last_zdt_poll_ms = 0;
    if (millis() - last_zdt_poll_ms >= MOTOR_POLL_MS) {
        last_zdt_poll_ms = millis();
        for (zdt_addr_t a = 1; a <= 8; a++) {
            if (!zdt_read_motor_status(a)) {
                Serial.printf("[Z] A%u read TX FAIL\n", a);
            }
        }
        // 心跳保护时间回读（0x16，见 [Z] A%u HEARTBEAT=%lu ms）：确认 L1 兜底
        // 一直在位（掉电/换电机/参数丢失都会表现为 0）。
        for (zdt_addr_t a = 1; a <= 4; a++) {
            zdt_read_heartbeat_timeout(a);
        }
        mecanum_log_safety_stats();
    }

    mecanum_tick();  // IMU 轮询 + 航向保持 + 里程计（IMU 归 mecanum 私有）
    map_tick();      // 地图状态帧发送（0xAA 0x0D 0xFE 0x05）

    delay(1);
}
