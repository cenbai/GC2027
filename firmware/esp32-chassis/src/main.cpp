#include <Arduino.h>

#include "chassis_config.h"      // 全部参数宏统一入口（config/manip.h 的 ARM_* 等）
#include "can.h"
#include "zdt_motor.h"
#include "mecanum.h"
#include "map.h"
#include "imu.h"               // imu_calibrate_gyro（IWT603 官方校准，0x11）
#include "display_task.h"
#include "link/link.h"
#include "link/arm_link.h"     // 臂端 MaixCAM 链路（UART0=GPIO43/44，bring-up）
#include "app/pins.h"
#include "app/chassis_events.h"
#include "app/zdt_events.h"
#include "devices/servo/servo.h"   // 舵机 4 路（0x21 直控；操纵子系统见 docs/操纵子系统设计.md）
#include "devices/x3_lidar/x3_lidar.h"  // X3 雷达：UART2=GPIO6 收流 + GPIO7 M_CTR PWM（台架验证驱动迁移）
#include "radar_obst.h"        // 雷达障碍物：场地系聚类 + 近场剔除 + 上报（0x2C/0x2D）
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
static volatile uint32_t cmd_frame_cnt = 0, can_rx_cnt = 0;

// 0xAA 帧解析器（USB CDC 单通道，见 link/：UART1 已让给 IMU）。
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

// ── 臂端 MaixCAM 链路（UART0，bring-up）──────────────────────────
// 设计全文 docs/操纵子系统设计.md；引脚 app/pins.h（GPIO43=TX / GPIO44=RX）。
// 当前阶段只验证通道：收到帧 → 打印 → 原样回声（让相机侧能自证往返）。
// 视觉偏差量的机器可读载荷与上层消费方待机械臂模块设计要求给定后再定，
// 现在不引入任何运动语义（不碰 manip/exec 的既有接缝）。
static void on_arm_cam_frame(const uint8_t *payload, uint8_t len) {
    // payload[0] = 0xFE；其余按文本打印（带长度，便于对端核对截断）
    char txt[ARM_LINK_MAX_PAYLOAD + 1];
    uint8_t n = 0;
    for (uint8_t i = 1; i < len && n < ARM_LINK_MAX_PAYLOAD; i++) {
        const uint8_t c = payload[i];
        txt[n++] = (c >= 32 && c < 127) ? (char)c : '.';
    }
    txt[n] = 0;
    Serial.printf("[AC] <- %uB \"%s\"\n", (unsigned)len, txt);

    // 回声：ASE 前缀 + 原文，供对端确认"帧完整往返"
    char echo[ARM_LINK_MAX_PAYLOAD + 1];
    snprintf(echo, sizeof echo, "ASE %s", txt);
    arm_link_send_text(echo);
}

// ── 运动命令统一门（exec 层互斥锁）：操纵序列执行中 → 拒绝运动（ACK=0）────
// 只挡"序列在执行"这一真值。"臂未收拢"判据已彻底移除（2026-10-04：
// 无实机事故背书，固件无从判断臂装没装，只会误伤无臂调试）。
static bool nav_gate(const char *what) {
    if (exec_nav_allowed()) return true;
    Serial.printf("[X] 互锁拒绝 %s：操纵序列进行中\n", what);
    link_ack(0);
    return false;
}

// ── 命令分发（链路层完整帧回调，语义层）────────────────────
static void handle_uart_cmd(const uint8_t *d, uint8_t len) {
    if (len < 2 || d[0] != 0xFE) {
        link_ack(0);
        return;
    }
    cmd_frame_cnt++;

    uint8_t sub = d[1];
    switch (sub) {
    case 0x01: // MOVE [x_4B][y_4B][speed_2B] —— 车体系相对平移
        // 统一走 NAV 速度闭环（map_move_to 场地系目标）：车体系 (x,y) 用
        // 当前场地系航向 h 旋转成场地系增量 → 目标 = 当前位置 + 增量。
        // 旧位置模式执行链（mecanum_move → ZDT 位置命令）已废弃。
        if (!nav_gate("MOVE")) break;
        if (len == 12) {
            const int32_t x = link_read_i32(&d[2]);
            const int32_t y = link_read_i32(&d[6]);
            const uint16_t speed = link_read_u16(&d[10]);
            if (x == 0 && y == 0) {
                map_nav_report(0);  // 零位移：立即确认到位
                link_ack(1);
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
            link_ack(ok ? 1 : 0);
        } else link_ack(0);
        break;

    case 0x02: // STOP —— 全机急停（设计 §三）：停轮 + 停臂电机 + 冻结 manip 序列
        link_ack(len == 2 && exec_estop() ? 1 : 0);
        break;

    case 0x03: // ENABLE [1]
        if (len == 3 && d[2] == 1) link_ack(mecanum_enable() ? 1 : 0);
        else link_ack(0);
        break;

    case 0x04: // TURN [omega_deg_4B] —— 车体系相对转角
        // 统一走 NAV 速度闭环（map_turn_to 场地系绝对航向）：
        // 目标航向 = 当前显示航向 + omega（相对转角语义保留）。
        if (!nav_gate("TURN")) break;
        if (len == 6) {
            const int32_t omega = link_read_i32(&d[2]);
            if (omega == 0) {
                map_nav_report(1);  // 零角：立即确认到位
                link_ack(1);
                break;
            }
            int32_t mx, my;
            int16_t hc;
            map_get(&mx, &my, &hc);
            const int32_t target_c = (int32_t)hc + omega * 100;
            const bool ok = map_turn_to(target_c);
            link_ack(ok ? 1 : 0);
        } else link_ack(0);
        break;

    case 0x06: // CALIBRATE [map_x_4B][map_y_4B]（可选 [heading_c_4B 0.01°]）——标定位置，不触发移动
        if (len == 10) {
            const int32_t cx = link_read_i32(&d[2]);
            const int32_t cy = link_read_i32(&d[6]);
            map_calibrate(cx, cy);
            link_ack(1);
        } else if (len == 14) {  // 带航向：web /calibrate 传 heading_deg 时
            const int32_t cx = link_read_i32(&d[2]);
            const int32_t cy = link_read_i32(&d[6]);
            const int32_t hc = link_read_i32(&d[10]);
            map_calibrate_heading(cx, cy, hc);
            link_ack(1);
        } else link_ack(0);
        break;

    case 0x07: // MOVE_TO [tx_4B][ty_4B][speed_2B] —— 移动到地图目标点
        if (!nav_gate("MOVE_TO")) break;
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
            link_ack(ok ? 1 : 0);
        } else link_ack(0);
        break;

    case 0x08: // TURN_TO [target_deg_c_4B] —— 场地系绝对航向（0.01°），四点量化
        if (!nav_gate("TURN_TO")) break;
        if (len == 6) {
            const int32_t target_c = link_read_i32(&d[2]);
            link_ack(map_turn_to(target_c) ? 1 : 0);
        } else link_ack(0);
        break;

    case 0x12: { // SET_GYRO_SCALE [cw_i16][ccw_i16][coarse_i16]（×10000）—— 运行时微调标度
        if (len != 8) { link_ack(0); break; }
        imu_set_gyro_scale((float)link_read_i16(&d[2]) / 10000.0f,
                           (float)link_read_i16(&d[4]) / 10000.0f,
                           (float)link_read_i16(&d[6]) / 10000.0f);
        float cw = 0.0f, ccw = 0.0f, coarse = 0.0f;
        imu_get_gyro_scale(&cw, &ccw, &coarse);
        Serial.printf("[I] GYRO SCALE cw=%.5f ccw=%.5f coarse=%.5f（运行时，复位回宏值）\n",
                      cw, ccw, coarse);
        app_send_gyro_scale_report();
        link_ack(1);
        break;
    }

    case 0x13: // SET_RADAR_DUTY [pct 0..100] —— 雷达 M_CTR 占空比（调试通道）
        // 转速↔角分辨率是此消彼长（采样率恒定 ~4050 点/s，见 x3_lidar/README §5），
        // 所以这个命令用来现场找"单圈轮廓点足够多"的工作点，不是"越高越好"。
        // 只存 RAM，复位回 X3_DUTY_DEFAULT。
        if (len == 3 && d[2] <= 100) {
            x3_lidar_set_duty(d[2]);
            Serial.printf("[X3] M_CTR duty=%u%%（实测曲线见 x3_lidar/README §5）\n",
                          (unsigned)d[2]);
            link_ack(1);
        } else link_ack(0);
        break;

    case 0x11: // IMU_GYRO_CALIB —— E56 官方陀螺仪校准（车必须完全静止）
        link_ack(imu_calibrate_gyro() ? 1 : 0);
        break;

    case 0x21: // SERVO_SET [id][angle_ddeg_i16] —— 舵机直控（0.1°，调试通道）
        // 操纵子系统 P1（docs/操纵子系统设计.md §四）：逐路点名动作，
        // 组合动作（取放序列）由 manip 模块以同一驱动编排。
        if (len == 5 && d[2] < SERVO_COUNT) {
            const float deg = (float)link_read_i16(&d[3]) / 10.0f;
            link_ack(servo_set_deg((servo_id_t)d[2], deg) ? 1 : 0);
        } else link_ack(0);
        break;

    case 0x20: // MANIP_ACTION [action][param] —— 原子动作（PICK/PLACE/STACK/STOW/HOME）
        // exec 互斥锁：nav 忙（车在动）→ 拒绝一切操纵动作（两状态机不并发）。
        if (len == 4) {
            if (!exec_manip_allowed()) {
                Serial.printf("[X] 互锁拒绝 %s：nav 忙（车在动）\n",
                              manip_action_name(d[2]));
                link_ack(0);
                break;
            }
            const bool ok = manip_start(d[2], d[3]);
            if (!ok) {
                Serial.printf("[X] %s(param=%u) 启动失败：动作/参数非法\n",
                              manip_action_name(d[2]), (unsigned)d[3]);
            }
            link_ack(ok ? 1 : 0);
        } else link_ack(0);
        break;

    case 0x22: // ARM_MOVE [z_i32][ext_i32][rot_ddeg_i16] —— 臂半自动直控（调试/标定）
        // 三参数直发：抬臂/伸缩走位置模式绝对脉冲，转臂走舵机（0.1°）。
        if (len == 12 && exec_manip_allowed()) {
            const int32_t z = link_read_i32(&d[2]);
            const int32_t ext = link_read_i32(&d[6]);
            const float rot = (float)link_read_i16(&d[10]) / 10.0f;
            bool ok = arm_move(ARM_AXIS_LIFT, z, ARM_MOVE_RPM);
            ok &= arm_move(ARM_AXIS_EXTEND, ext, ARM_MOVE_RPM);
            ok &= servo_set_deg(SERVO_ARM_ROTATE, rot);
            link_ack(ok ? 1 : 0);
        } else link_ack(0);
        break;

    case 0x23: // TRAY_SET [slot] —— 物料盘到槽位（1..3）
        if (len == 3 && exec_manip_allowed()) {
            link_ack(tray_set_slot(d[2]) ? 1 : 0);
        } else link_ack(0);
        break;

    case 0x24: // MAST_SET [up|down] —— 雷达收放（0=放 1=收）
        if (len == 3 && exec_manip_allowed()) {
            link_ack(mast_set(d[2] != 0) ? 1 : 0);
        } else link_ack(0);
        break;

    case 0x2A: // SERVO_US [id][us_u16] —— 脉宽直控（舵机量程标定专用）
        // 全部角度控制都建立在"脉宽↔角度"映射上，而该映射对本车四路舵机尚未验证
        // （YANTRS B0850-MGX-E 铭牌标 180/270/360/Many laps 多量程）。标定必须先能
        // 绕过映射直接给脉宽，观察实际行为再反推端点。
        // ⚠ 立即生效、无斜坡；调用方负责机械安全（见 docs/机械臂标定清单.md）。
        if (len == 5 && d[2] < SERVO_COUNT) {
            const uint16_t us = link_read_u16(&d[3]);
            link_ack(servo_set_us((servo_id_t)d[2], us) ? 1 : 0);
        } else link_ack(0);
        break;

    // ── 标定通道（docs/机械臂标定清单.md）：只读遥测 + 相对点动 ──────────
    // 为什么单开一段而不是复用 0x22：0x22 走绝对位置模式，标定第一步必须先读到
    // 电机当前坐标（否则绝对目标会让轴反向猛冲）；相对点动不依赖软件侧坐标。
    case 0x26: // ARM_JOG [axis][delta_i32][rpm_u16] —— 相对点动（axis 0=升降 1=伸缩）
        // payload = FE 26 axis delta(4) rpm(2) = 9 字节（对照 0x22 的 len==12 同算法）
        if (len == 9 && exec_manip_allowed()) {
            const uint8_t axis = d[2];
            const int32_t delta = link_read_i32(&d[3]);
            const uint16_t rpm = link_read_u16(&d[7]);
            const bool ok = (axis < ARM_AXIS_COUNT)
                            && arm_jog((arm_axis_t)axis, delta, rpm ? rpm : ARM_HOME_RPM);
            link_ack(ok ? 1 : 0);
        } else link_ack(0);
        break;

    case 0x27: // ARM_POS [axis] —— 只读遥测（pos/target/busy/fail/present）
        // 标定必须能读到真实位置；0x36 位置应答在事件层被静默（防打印风暴），
        // 故单开一条查询命令把 arm 侧跟踪值上报给上位机。
        //
        // 应答必须是【13 字节 payload】（与 0x05/0x09/0x0B 等上报同规格），
        // 因为桥的 split_reports_ex 只认 "AA 0D FE <cmd>" 的 15 字节定长帧；
        // 帧长不符会被当垃圾日志丢掉（本轮实测教训）。
        //   0xAA 0x0D 0xFE 0x28 [axis][flags][pos_i32][target_i32][rsv]
        if (len == 3 && d[2] < ARM_AXIS_COUNT) {
            const arm_axis_t ax = (arm_axis_t)d[2];
            const int32_t pos = arm_get_pos(ax);
            const int32_t tgt = arm_get_target(ax);
            uint8_t out[13];
            out[0] = 0xFE; out[1] = 0x28;
            out[2] = d[2];
            out[3] = (uint8_t)((arm_axis_present(ax) ? 1 : 0) |
                               (arm_axis_busy(ax) ? 2 : 0) |
                               (arm_axis_failed(ax) ? 4 : 0));
            out[4] = (uint8_t)(pos >> 24); out[5] = (uint8_t)(pos >> 16);
            out[6] = (uint8_t)(pos >> 8);  out[7] = (uint8_t)pos;
            out[8] = (uint8_t)(tgt >> 24); out[9] = (uint8_t)(tgt >> 16);
            out[10] = (uint8_t)(tgt >> 8); out[11] = (uint8_t)tgt;
            out[12] = 0;   // 保留
            link_tx_usb(out, sizeof out);
            link_ack(1);
        } else link_ack(0);
        break;

    // ── 软接触回零（速度模式唯一用途；语义完整收敛在 arm 内）──────────────
    // 0x2B ARM_SOFT_HOME [axis][rpm_u16][poll_ms_u16][eps_i32][win_u8][aux_ma_u16]
    //                    [max_travel_i32][timeout_ms_u32][dir_u8]
    //   payload = FE 2B axis(1) rpm(2) poll(2) eps(4) win(1) aux(2) travel(4) timeout(4) dir(1)
    //             = 23
    // main.cpp 只做"解帧 + 转发 + 组结果帧"，判据/中止/置零全在 arm_soft_home 内。
    // 判据 = 电流为主（aux_ma>0）／位置停滞回退（aux_ma=0），实测依据见 arm.h。
    // ⚠ 同步阻塞、会真顶住机械硬限位：调用方须确保现场安全、有人看管。
    // 中止：走 arm_calib_abort（只停本轴），**不要用 0x02 全机急停**。
    case 0x2B: {
        if (len == 23 && exec_manip_allowed()) {
            const uint8_t axis = d[2];
            if (axis >= ARM_AXIS_COUNT) { link_ack(0); break; }
            arm_soft_home_cfg_t cfg;
            cfg.rpm              = link_read_u16(&d[3]);
            cfg.poll_ms          = link_read_u16(&d[5]);
            cfg.stall_eps_counts = link_read_i32(&d[7]);
            cfg.stall_win        = d[11];
            cfg.aux_ma           = link_read_u16(&d[12]);
            cfg.max_travel_counts = link_read_i32(&d[14]);
            cfg.timeout_ms       = (uint32_t)link_read_i32(&d[18]);
            cfg.direction        = d[22];
            arm_soft_home_result_t res;
            const bool executed = arm_soft_home((arm_axis_t)axis, &cfg, &res);
            // 结果帧 0x2E（13 字节 payload，桥 split_reports_ex 才认得）：
            //   FE 2E [axis][hit|reason<<1][pos_i32][ma_u16][elapsed_u32]
            uint8_t out[13];
            out[0] = 0xFE; out[1] = 0x2E;
            out[2] = axis;
            out[3] = (uint8_t)((res.hit ? 1 : 0) | ((res.reason & 0x07) << 1));
            const int32_t p = res.last_pos;
            out[4] = (uint8_t)(p >> 24); out[5] = (uint8_t)(p >> 16);
            out[6] = (uint8_t)(p >> 8);  out[7] = (uint8_t)p;
            out[8] = (uint8_t)(res.last_ma >> 8); out[9] = (uint8_t)res.last_ma;
            const uint32_t e = res.elapsed_ms;
            out[10] = (uint8_t)(e >> 16); out[11] = (uint8_t)(e >> 8); out[12] = (uint8_t)e;
            link_tx_usb(out, sizeof out);
            // ACK 只表达"命令已执行/受理"：未命中（reason=7 超程等）也是执行结果，
            // 由 0x2E 的 hit/reason 表达，不按 NAK 上报（2026-10-09 修）。
            link_ack(executed ? 1 : 0);
        } else link_ack(0);
        break;
    }

    // 0x2D ARM_CALIB_ABORT [axis] —— 校准专用中止：**只停该轴**
    // 与 0x02 全机急停严格区分：不停轮、不冻结取放序列、不动互锁。
    case 0x2D:
        if (len == 3 && d[2] < ARM_AXIS_COUNT) {
            link_ack(arm_calib_abort((arm_axis_t)d[2]) ? 1 : 0);
        } else link_ack(0);
        break;

    // 0x2C ARM_TELEM [axis] —— 只读：实时转速 + 相电流（标定堵转阈值用）
    //   应答 0x2F：0xAA 0x0D 0xFE 0x2F [axis][ok][rpm_u16][ma_u16][rsv...]
    case 0x2C:
        if (len == 3 && d[2] < ARM_AXIS_COUNT) {
            const arm_axis_t ax = (arm_axis_t)d[2];
            uint16_t rpm = 0, ma = 0;
            const bool ok = arm_read_telem(ax, &rpm, &ma);
            uint8_t out[13];
            out[0] = 0xFE; out[1] = 0x2F;
            out[2] = d[2];
            out[3] = ok ? 1 : 0;
            out[4] = (uint8_t)(rpm >> 8); out[5] = (uint8_t)rpm;
            out[6] = (uint8_t)(ma >> 8);  out[7] = (uint8_t)ma;
            for (int i = 8; i < 13; i++) out[i] = 0;
            link_tx_usb(out, sizeof out);
            link_ack(1);
        } else link_ack(0);
        break;

    case 0x10: { // RAW_TO_ADDR [addr][data...]
        const uint8_t can_len = len >= 3 ? len - 3 : 0;
        if (can_len >= 1 && can_len <= 8 && d[2] != 0) {
            const bool ok = can_send(((uint32_t)d[2]) << 8,
                                     &d[3], can_len, true);
            link_ack(ok ? 1 : 0);
        } else link_ack(0);
        break;
    }

    default:
        link_ack(0);
    }
}

// ── Setup ──────────────────────────────────────────────────
void setup() {
    Serial.begin(UART_BAUD_RATE); delay(1500);
    Serial.println("\n=== ESP32 Chassis Controller ===");

    // 上位机链路 = USB CDC 单通道（PC 烧录与底盘 MaixCAM 调试桥共用原生 USB，
    // 分时插拔）。UART1（GPIO15/16）已让给 IWT603 IMU，此处不再初始化 Serial1。
    usb_p.last_byte_ms = millis();
    Serial.println("[U] USB link only (UART1 -> IMU)");

    link_set_cmd_handler(handle_uart_cmd);
    zdt_set_event_callback(app_zdt_event);  // ACK/故障/状态打串口 + 里程计转发
    map_set_arrived_cb(app_on_arrived);     // 跑图到位上报（USB）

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

    // 舵机 4 路（LEDC 50Hz）：**上电即驱动到各自确定默认位，不允许悬空**
    // （2026-10-06 用户定案：舵机无型号手册/无位置反馈，悬空位姿任意；
    //  雷达那一路会让外参失效并可能造出稳定假障碍，见 config/manip.h）。
    Serial.println(servo_init() ? "[S] Servo x4 OK（已到默认位）"
                   : "[S] Servo init FAIL");
    // 雷达收放：单独确认一次并打印（它是外参成立的前提）
    Serial.println(mast_init() ? "[S] MAST 已到确定位（雷达外参以此为前提）"
                   : "[S] !! MAST 驱动失败：雷达安装角不确定，外参不可信");

    // X3 雷达（UART2 收 GPIO6 / M_CTR PWM GPIO7）：上电即按 50% 占空比起转，
    // 解析在 core0 独立任务（prio5），主循环只取统计快照。init 内部自打 [X3] 配置行。
    if (!x3_lidar_init()) Serial.println("[X3] !! UART init FAIL");

    // 臂机构（ZDT 5/6）：写入 2000ms 心跳保护 + 回读核对 + 状态自检。
    // 臂电机不在总线时心跳写入会 TX 失败——日志可见，不阻塞启动。
    Serial.println(arm_init() ? "[A] Arm(5/6) 心跳写入 OK"
                   : "[A] Arm(5/6) 心跳写入 FAIL（臂电机未上总线？）");

    // 操纵序列结果经 0x29 上报（与 0x09 ARRIVED 平行，app 层打包）。
    manip_set_result_cb(app_send_action_result);

    // 臂端 MaixCAM 链路（UART0=GPIO43/44，115200）：与 USB 上位机链路分离的
    // 第二条 0xAA 链路，bring-up 阶段只做收发通断（见 on_arm_cam_frame）。
    arm_link_set_handler(on_arm_cam_frame);
    Serial.println(arm_link_init() ? "[AC] ArmCam UART0 OK @115200 (TX=43 RX=44)"
                   : "[AC] !! ArmCam UART0 init FAIL");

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
        snprintf(l1, sizeof l1, "U%lu C%lu", (unsigned long)cmd_frame_cnt,
                 (unsigned long)can_rx_cnt);
        snprintf(l2, sizeof l2, "RUN %lus", (unsigned long)(millis() / 1000));
        display_show_status(l1, l2);
    }

    link_parser_timeout(&usb_p);

    while (Serial.available()) link_feed(&usb_p, Serial.read());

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
    static uint8_t  zdt_poll_idx = 9;          // 9=本轮到齐
    if (millis() - last_zdt_poll_ms >= MOTOR_POLL_MS) {
        last_zdt_poll_ms = millis();
        zdt_poll_idx = 0;
    }
    // 【2026-10-05 分拍轮转】原实现一轮连发 8×0x3A + 4×0x16：CAN TX 队列（32 深）灌满后
    // twai_transmit 每条吃满 50ms 超时（CAN_TX_DOWN_STREAK=5 ⇒ 5×50=250ms），实测控制拍
    // 出现 gap=251ms 停更；ZDT 速度模式在停更期间保持上一条命令 ⇒ 767mm/s 下盲走 192mm。
    // 现在每圈只发一帧，导航拍在帧间照常运行；地址只轮 1-4（5/6 属臂、7/8 无设备，
    // 臂侧另有 200ms 回读）。
    if (zdt_poll_idx < 9) {
        if (zdt_poll_idx < 4) {
            const zdt_addr_t a = (zdt_addr_t)(1 + zdt_poll_idx);
            if (!zdt_read_motor_status(a)) {
                Serial.printf("[Z] A%u read TX FAIL\n", a);
            }
        } else if (zdt_poll_idx < 8) {
            // 心跳保护时间回读（0x16，见 [Z] A%u HEARTBEAT=%lu ms）：确认 L1 兜底
            // 一直在位（掉电/换电机/参数丢失都会表现为 0）。
            zdt_read_heartbeat_timeout((zdt_addr_t)(1 + (zdt_poll_idx - 4)));
        } else {
            mecanum_log_safety_stats();
        }
        zdt_poll_idx++;
    }

    mecanum_tick();  // IMU 轮询 + 新鲜度检测 + 里程计（IMU 归 mecanum 私有）
    map_tick();      // 地图状态帧发送（0xAA 0x0D 0xFE 0x05）
    radar_obst_tick();   // 雷达障碍物：场地系聚类 + 近场剔除 + 上报（0x2C/0x2D）
    arm_link_tick(); // 臂端相机链路：收帧解析 + 半帧超时复位（UART0）
    arm_tick();      // 臂 200ms 位置/状态回读（喂心跳 + 到位跟踪 + 离线判定）
    manip_tick();    // 取放序列状态机推进（非阻塞）
    x3_lidar_tick(); // 雷达统计快照（解析在 core0 独立任务，这里只汇总）

    // 臂端相机链路健康行（bring-up 期每 5s 一条）：相机侧会看到 ESP32 ROM 上电
    // 日志（GPIO43/44 = U0TX/RX），所以**不能用"收到乱码"判链路坏**——真判据是
    // 这里的 rx_frames 与对端回帧。idle 为距最近一帧的毫秒数。
    static uint32_t last_ac_rep_ms = 0;
    if (millis() - last_ac_rep_ms >= 5000) {
        last_ac_rep_ms = millis();
        const arm_link_stats_t *a = arm_link_stats();
        if (a->last_rx_ms == 0) {
            Serial.println("[AC] ArmCam UART0: 尚未收到任何帧（TX=43 RX=44，115200）");
        } else {
            Serial.printf("[AC] ArmCam rxB=%lu rxF=%lu drop=%lu txF=%lu last=%uB idle=%lums\n",
                          (unsigned long)a->rx_bytes, (unsigned long)a->rx_frames,
                          (unsigned long)a->rx_drops, (unsigned long)a->tx_frames,
                          (unsigned)a->last_rx_len,
                          (unsigned long)(millis() - a->last_rx_ms));
        }
    }

    // 雷达健康行（bring-up 期每 2s 一条，验证数据流）：init/pwm 常驻可见（免找
    // 已滚出的启动日志）+ 字节/包/采样/圈数/频率/校验错/距上次收字节。
    static uint32_t last_x3_rep_ms = 0;
    if (millis() - last_x3_rep_ms >= 2000) {
        last_x3_rep_ms = millis();
        const x3_stats_t *s = x3_lidar_stats();
        const uint32_t idle = x3_lidar_ms_since_data();
        if (idle == 0xFFFFFFFFul) {
            Serial.printf("[R] X3 init=%d pwm=%d/%dHz bytes=%lu pkt=%lu pts=%lu scans=%lu "
                          "sf=%.1fHz chkerr=%lu idle=never\n",
                          (int)x3_lidar_inited(), (int)x3_lidar_pwm_ok(),
                          x3_lidar_pwm_hz(),
                          (unsigned long)s->bytes, (unsigned long)s->pkt,
                          (unsigned long)s->samples, (unsigned long)s->scans,
                          s->sf_hz, (unsigned long)s->chkerr);
        } else {
            Serial.printf("[R] X3 init=%d pwm=%d/%dHz bytes=%lu pkt=%lu pts=%lu scans=%lu "
                          "sf=%.1fHz chkerr=%lu idle=%lums\n",
                          (int)x3_lidar_inited(), (int)x3_lidar_pwm_ok(),
                          x3_lidar_pwm_hz(),
                          (unsigned long)s->bytes, (unsigned long)s->pkt,
                          (unsigned long)s->samples, (unsigned long)s->scans,
                          s->sf_hz, (unsigned long)s->chkerr,
                          (unsigned long)idle);
        }
    }

#if RADAR_MAP_DIAG_EN
    // ── 雷达→场地系标定判读行（bring-up 临时，默认关）────────────
    // 取最新整圈，找"离标定靶最近"的回波点，打印其原始角/距离/换算后场地坐标
    // 与残差。判读：残差小 ⇒ 外参对；由 raw 角反解 RADAR_ZERO_CW_CDEG（见
    // temp/lidar_calib/radar_calib_check.py）。未标定时提示先做 0x06 标定。
    static uint32_t last_rd_ms = 0;
    if (millis() - last_rd_ms >= RADAR_MAP_DIAG_PERIOD_MS) {
        last_rd_ms = millis();
        static x3_scan_t s_rd_scan;      // 4800B，静态（不进主循环栈）
        // 用 peek：不动 take 游标。障碍物聚类是主消费者（每 200ms take 一圈），
        // 若这里也 take，两边会互相抢圈，2s 的判读行会被饿死（2026-10-06 实测）。
        if (x3_lidar_peek_scan(&s_rd_scan)) {
            int32_t cx, cy; int16_t yaw_c;
            int32_t ox, oy;
            map_get(&cx, &cy, &yaw_c);
            if (!map_radar_origin(&ox, &oy)) {
                Serial.println("[RD] !! 未标定：先发 0x06 CALIBRATE(x,y,heading) 再判读");
            } else {
                // near = 全点集里离靶最近（常被车体自回波占住）
                // far  = 距离 ≥ RADAR_DIAG_MIN_MM 里离靶最近（排除自回波）
                int32_t best = 0x7FFFFFFF, bfx = 0, bfy = 0; uint16_t ba = 0, bd = 0;
                int32_t fbest = 0x7FFFFFFF, fbfx = 0, fbfy = 0; uint16_t fba = 0, fbd = 0;
                char prof[73];
                for (int b = 0; b < 72; b++) prof[b] = '.';
                prof[72] = 0;
                for (uint16_t i = 0; i < s_rd_scan.n; i++) {
                    int32_t fx, fy;
                    if (!map_radar_to_field(s_rd_scan.pts[i].ang_cdeg, s_rd_scan.pts[i].dist_mm, &fx, &fy)) break;
                    const int32_t ddx = fx - RADAR_DIAG_TARGET_X_MM;
                    const int32_t ddy = fy - RADAR_DIAG_TARGET_Y_MM;
                    const int32_t d2 = ddx * ddx + ddy * ddy;
                    if (d2 < best) { best = d2; bfx = fx; bfy = fy; ba = s_rd_scan.pts[i].ang_cdeg; bd = s_rd_scan.pts[i].dist_mm; }
                    if (s_rd_scan.pts[i].dist_mm >= RADAR_DIAG_MIN_MM &&
                        s_rd_scan.pts[i].dist_mm <= RADAR_DIAG_MAX_MM && d2 < fbest) {
                        fbest = d2; fbfx = fx; fbfy = fy; fba = s_rd_scan.pts[i].ang_cdeg; fbd = s_rd_scan.pts[i].dist_mm;
                    }
                    int32_t av = s_rd_scan.pts[i].ang_cdeg % 36000; if (av < 0) av += 36000;
                    int bin = (int)(av / 500); if (bin > 71) bin = 71;
                    int v = (int)(s_rd_scan.pts[i].dist_mm / 100); if (v > 9) v = 9; if (v < 0) v = 0;
                    if (prof[bin] == '.' || v < (prof[bin] - '0')) prof[bin] = (char)('0' + v);
                }
                const int32_t miss = (best == 0x7FFFFFFF) ? -1 : (int32_t)lroundf(sqrtf((float)best));
                const int32_t fmiss = (fbest == 0x7FFFFFFF) ? -1 : (int32_t)lroundf(sqrtf((float)fbest));
                Serial.printf("[RD] car(%ld,%ld) yaw=%d.%02d radar(%ld,%ld) n=%u "
                              "near raw=%u.%02u d=%umm -> (%ld,%ld) miss=%ldmm | "
                              "far(d %d..%d) raw=%u.%02u d=%umm -> (%ld,%ld) miss=%ldmm\n",
                              (long)cx, (long)cy, yaw_c / 100, abs(yaw_c % 100), (long)ox, (long)oy,
                              (unsigned)s_rd_scan.n,
                              (unsigned)(ba / 100), (unsigned)(ba % 100), (unsigned)bd,
                              (long)bfx, (long)bfy, (long)miss,
                              (int)RADAR_DIAG_MIN_MM, (int)RADAR_DIAG_MAX_MM,
                              (unsigned)(fba / 100), (unsigned)(fba % 100), (unsigned)fbd,
                              (long)fbfx, (long)fbfy, (long)fmiss);
                Serial.printf("[RD2] prof5deg 每格=桶内最小距离/100mm('.'=无点) raw 0..355: %s\n", prof);
            }
        }
    }
#endif

    delay(1);
}
