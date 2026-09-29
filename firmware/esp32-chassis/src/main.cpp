#include <Arduino.h>

#include "chassis_config.h"      // 全部参数宏统一入口（config/manip.h 的 ARM_* 等）
#include "can.h"
#include "zdt_motor.h"
#include "mecanum.h"
#include "map.h"
#include "imu.h"               // imu_calibrate_gyro（IWT603 官方校准，0x11）
#include "display_task.h"
#include "link/link.h"
#include "app/pins.h"
#include "app/chassis_events.h"
#include "app/zdt_events.h"
#include "devices/servo/servo.h"   // 舵机 4 路（0x21 直控；操纵子系统见 docs/操纵子系统设计.md）
#include "manip/arm.h"           // 臂机构：ZDT #5 抬臂 + #6 伸缩（位置模式）
#include "manip/tray.h"          // 物料盘槽位
#include "manip/mast.h"          // 雷达收放
#include "manip/manip.h"         // 取放序列状态机（0x20 原子动作 → 0x29 结果）
#include "exec/exec.h"           // 移动⇔操纵互锁 + 全机急停（设计 §三）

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

// 双通道 0xAA 帧解析器（USB CDC 主链路 + UART1 备用链路，见 link/）。
static link_parser_t uart1_p = LINK_PARSER_INIT;
static link_parser_t usb_p = LINK_PARSER_INIT;
static uint32_t last_dspy_ms = 0;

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
    link_tx_uart1(data, len);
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

// ── 移动⇔操纵互锁（exec 层硬规则，docs/操纵子系统设计.md §三）────
// 运动命令统一门：manip 忙 或 臂未收拢 → 拒绝（ACK=0，桥层转 403）。
// MANIP_INTERLOCK_EN=0 可整体旁路（纯底盘调试编参用，默认开启）。
static bool nav_gate(const char *what, bool from_usb) {
    if (exec_nav_allowed()) return true;
    Serial.printf("[X] 互锁拒绝 %s：操纵域忙或臂未收拢\n", what);
    link_ack(0, from_usb);
    return false;
}

// ── 命令分发（链路层完整帧回调，语义层）────────────────────
static void handle_uart_cmd(const uint8_t *d, uint8_t len, bool from_usb) {
    if (len < 2 || d[0] != 0xFE) {
        link_ack(0, from_usb);
        return;
    }
    uart_frame_cnt++;

    uint8_t sub = d[1];
    switch (sub) {
    case 0x01: // MOVE [x_4B][y_4B][speed_2B] —— 车体系相对平移
        // 统一走 NAV 速度闭环（map_move_to 场地系目标）：车体系 (x,y) 用
        // 当前场地系航向 h 旋转成场地系增量 → 目标 = 当前位置 + 增量。
        // 旧位置模式执行链（mecanum_move → ZDT 位置命令）已废弃。
        if (!nav_gate("MOVE", from_usb)) break;
        if (len == 12) {
            const int32_t x = link_read_i32(&d[2]);
            const int32_t y = link_read_i32(&d[6]);
            const uint16_t speed = link_read_u16(&d[10]);
            if (x == 0 && y == 0) {
                map_nav_report(0);  // 零位移：立即确认到位
                link_ack(1, from_usb);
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
            link_ack(ok ? 1 : 0, from_usb);
        } else link_ack(0, from_usb);
        break;

    case 0x02: // STOP —— 全机急停（设计 §三）：停轮 + 停臂电机 + 冻结 manip 序列
        link_ack(len == 2 && exec_estop() ? 1 : 0, from_usb);
        break;

    case 0x03: // ENABLE [1]
        if (len == 3 && d[2] == 1) link_ack(mecanum_enable() ? 1 : 0, from_usb);
        else link_ack(0, from_usb);
        break;

    case 0x04: // TURN [omega_deg_4B] —— 车体系相对转角
        // 统一走 NAV 速度闭环（map_turn_to 场地系绝对航向）：
        // 目标航向 = 当前显示航向 + omega（相对转角语义保留）。
        if (!nav_gate("TURN", from_usb)) break;
        if (len == 6) {
            const int32_t omega = link_read_i32(&d[2]);
            if (omega == 0) {
                map_nav_report(1);  // 零角：立即确认到位
                link_ack(1, from_usb);
                break;
            }
            int32_t mx, my;
            int16_t hc;
            map_get(&mx, &my, &hc);
            const int32_t target_c = (int32_t)hc + omega * 100;
            const bool ok = map_turn_to(target_c);
            link_ack(ok ? 1 : 0, from_usb);
        } else link_ack(0, from_usb);
        break;

    case 0x06: // CALIBRATE [map_x_4B][map_y_4B]（可选 [heading_c_4B 0.01°]）——标定位置，不触发移动
        if (len == 10) {
            const int32_t cx = link_read_i32(&d[2]);
            const int32_t cy = link_read_i32(&d[6]);
            map_calibrate(cx, cy);
            link_ack(1, from_usb);
        } else if (len == 14) {  // 带航向：web /calibrate 传 heading_deg 时
            const int32_t cx = link_read_i32(&d[2]);
            const int32_t cy = link_read_i32(&d[6]);
            const int32_t hc = link_read_i32(&d[10]);
            map_calibrate_heading(cx, cy, hc);
            link_ack(1, from_usb);
        } else link_ack(0, from_usb);
        break;

    case 0x07: // MOVE_TO [tx_4B][ty_4B][speed_2B] —— 移动到地图目标点
        if (!nav_gate("MOVE_TO", from_usb)) break;
        if (len == 12) {
            const int32_t tx = link_read_i32(&d[2]);
            const int32_t ty = link_read_i32(&d[6]);
            const uint16_t speed = link_read_u16(&d[10]);
            const bool ok = map_move_to(tx, ty, speed);
            if (ok) {
                int32_t mx, my;
                int16_t yaw_c;
                map_get(&mx, &my, &yaw_c);
                if (tx == mx && ty == my) map_nav_report(0);  // 已在目标点：立即确认到位
                // 非零位移：NAV 状态机到位后由 map_nav_tick 自动上报
            }
            link_ack(ok ? 1 : 0, from_usb);
        } else link_ack(0, from_usb);
        break;

    case 0x08: // TURN_TO [target_deg_c_4B] —— 场地系绝对航向（0.01°），四点量化
        if (!nav_gate("TURN_TO", from_usb)) break;
        if (len == 6) {
            const int32_t target_c = link_read_i32(&d[2]);
            link_ack(map_turn_to(target_c) ? 1 : 0, from_usb);
        } else link_ack(0, from_usb);
        break;

    case 0x12: { // SET_GYRO_SCALE [cw_i16][ccw_i16][coarse_i16]（×10000）—— 运行时微调标度
        if (len != 8) { link_ack(0, from_usb); break; }
        imu_set_gyro_scale((float)link_read_i16(&d[2]) / 10000.0f,
                           (float)link_read_i16(&d[4]) / 10000.0f,
                           (float)link_read_i16(&d[6]) / 10000.0f);
        float cw = 0.0f, ccw = 0.0f, coarse = 0.0f;
        imu_get_gyro_scale(&cw, &ccw, &coarse);
        Serial.printf("[I] GYRO SCALE cw=%.5f ccw=%.5f coarse=%.5f（运行时，复位回宏值）\n",
                      cw, ccw, coarse);
        app_send_gyro_scale_report();
        link_ack(1, from_usb);
        break;
    }

    case 0x11: // IMU_GYRO_CALIB —— E56 官方陀螺仪校准（车必须完全静止）
        link_ack(imu_calibrate_gyro() ? 1 : 0, from_usb);
        break;

    case 0x21: // SERVO_SET [id][angle_ddeg_i16] —— 舵机直控（0.1°，调试通道）
        // 操纵子系统 P1（docs/操纵子系统设计.md §四）：逐路点名动作，
        // 组合动作（取放序列）由 manip 模块以同一驱动编排。
        // 直控转臂（id=0）使收拢态未知 → 互锁失效标记（下次运动前须 STOW/HOME）。
        if (len == 5 && d[2] < SERVO_COUNT) {
            const float deg = (float)link_read_i16(&d[3]) / 10.0f;
            const bool ok = servo_set_deg((servo_id_t)d[2], deg);
            if (ok && d[2] == SERVO_ARM_ROTATE) manip_notify_direct_move();
            link_ack(ok ? 1 : 0, from_usb);
        } else link_ack(0, from_usb);
        break;

    case 0x20: // MANIP_ACTION [action][param] —— 原子动作（PICK/PLACE/STACK/STOW/HOME）
        // exec 互锁（§三）：nav 忙（车在动）→ 拒绝一切操纵动作。
        if (len == 4) {
            if (!exec_manip_allowed()) {
                Serial.printf("[X] 互锁拒绝 %s：nav 忙（车在动）\n",
                              manip_action_name(d[2]));
                link_ack(0, from_usb);
                break;
            }
            const bool ok = manip_start(d[2], d[3]);
            if (!ok) {
                Serial.printf("[X] %s(param=%u) 启动失败：动作/参数非法\n",
                              manip_action_name(d[2]), (unsigned)d[3]);
            }
            link_ack(ok ? 1 : 0, from_usb);
        } else link_ack(0, from_usb);
        break;

    case 0x22: // ARM_MOVE [z_i32][ext_i32][rot_ddeg_i16] —— 臂半自动直控（调试/标定）
        // 三参数直发：抬臂/伸缩走位置模式绝对脉冲，转臂走舵机（0.1°）。
        // 直控后收拢态未知（互锁失效标记，下次运动前须 STOW/HOME）。
        if (len == 12 && exec_manip_allowed()) {
            const int32_t z = link_read_i32(&d[2]);
            const int32_t ext = link_read_i32(&d[6]);
            const float rot = (float)link_read_i16(&d[10]) / 10.0f;
            bool ok = arm_move(ARM_AXIS_LIFT, z, ARM_MOVE_RPM);
            ok &= arm_move(ARM_AXIS_EXTEND, ext, ARM_MOVE_RPM);
            ok &= servo_set_deg(SERVO_ARM_ROTATE, rot);
            if (ok) manip_notify_direct_move();
            link_ack(ok ? 1 : 0, from_usb);
        } else link_ack(0, from_usb);
        break;

    case 0x23: // TRAY_SET [slot] —— 物料盘到槽位（1..3）
        if (len == 3 && exec_manip_allowed()) {
            link_ack(tray_set_slot(d[2]) ? 1 : 0, from_usb);
        } else link_ack(0, from_usb);
        break;

    case 0x24: // MAST_SET [up|down] —— 雷达收放（0=放 1=收）
        if (len == 3 && exec_manip_allowed()) {
            link_ack(mast_set(d[2] != 0) ? 1 : 0, from_usb);
        } else link_ack(0, from_usb);
        break;

    case 0x10: { // RAW_TO_ADDR [addr][data...]
        const uint8_t can_len = len >= 3 ? len - 3 : 0;
        if (can_len >= 1 && can_len <= 8 && d[2] != 0) {
            const bool ok = can_send(((uint32_t)d[2]) << 8,
                                     &d[3], can_len, true);
            link_ack(ok ? 1 : 0, from_usb);
        } else link_ack(0, from_usb);
        break;
    }

    default:
        link_ack(0, from_usb);
    }
}

// ── Setup ──────────────────────────────────────────────────
void setup() {
    Serial.begin(UART_BAUD_RATE); delay(1500);
    Serial.println("\n=== ESP32 Chassis Controller ===");

    Serial1.begin(UART_BAUD_RATE, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);
    const bool uart_ok = link_init();
    uart1_p.last_byte_ms = usb_p.last_byte_ms = millis();
    Serial.println(uart_ok ? "[U] UART1 OK" : "[U] UART mutex FAIL");

    link_set_cmd_handler(handle_uart_cmd);
    zdt_set_event_callback(app_zdt_event);  // ACK/故障/状态打串口 + 里程计转发
    map_set_arrived_cb(app_on_arrived);     // 跑图到位上报（USB + UART1）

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

    // 舵机 4 路（LEDC 50Hz）：初始化不输出脉冲、舵机松轴；
    // 首条 0x21 命令才出脉冲（直写跳变，无位置反馈不可避免）。
    Serial.println(servo_init() ? "[S] Servo x4 OK（待首令）"
                   : "[S] Servo init FAIL");

    // 臂机构（ZDT 5/6）：写入 2000ms 心跳保护 + 回读核对 + 状态自检。
    // 臂电机不在总线时心跳写入会 TX 失败——日志可见，不阻塞启动。
    Serial.println(arm_init() ? "[A] Arm(5/6) 心跳写入 OK"
                   : "[A] Arm(5/6) 心跳写入 FAIL（臂电机未上总线？）");

    // 操纵序列结果经 0x29 上报（与 0x09 ARRIVED 平行，app 层打包）。
    manip_set_result_cb(app_send_action_result);

    display_init();
    display_show_task_code(BOOT_TASK_CODE);  // 开机示例任务码，验证显示
    Serial.println("[D] Display task started");

    // IMU 由 mecanum 私有管理（mecanum_init 内初始化，mecanum_tick 轮询）

    Serial.println("Ready.");

    app_send_boot_report();  // BOOT 事件 0x0A + 陀螺标度真值回读（见 app/chassis_events）
}

// ── Loop ───────────────────────────────────────────────────
void loop() {
    // 陀螺标度周期上报（0x0B 真值回读）：开机那一帧常常丢——烧录/复位后桥要等
    // 一二十秒才抢回串口，页面就会一直显示"未回读"而拿错值调参。周期补发兜底，
    // 帧是二进制、不进文字日志，5s 一次几乎零成本。
    static uint32_t gs_rep_ms = 0;
    if (millis() - gs_rep_ms >= 5000) {
        gs_rep_ms = millis();
        app_send_gyro_scale_report();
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

    link_parser_timeout(&uart1_p);
    link_parser_timeout(&usb_p);

    while (Serial1.available()) link_feed(&uart1_p, Serial1.read(), false);
    while (Serial.available()) link_feed(&usb_p, Serial.read(), true);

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

    mecanum_tick();  // IMU 轮询 + 新鲜度检测 + 里程计（IMU 归 mecanum 私有）
    map_tick();      // 地图状态帧发送（0xAA 0x0D 0xFE 0x05）
    servo_tick();    // 舵机斜坡推进（SERVO_TICK_MS 节流）
    arm_tick();      // 臂 200ms 位置/状态回读（喂心跳 + 到位跟踪 + 离线判定）
    manip_tick();    // 取放序列状态机推进（非阻塞）

    delay(1);
}
