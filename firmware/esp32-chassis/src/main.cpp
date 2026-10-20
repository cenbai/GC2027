#include <Arduino.h>

#include "chassis_config.h"      // 全部参数宏统一入口（config/manip.h 的 ARM_* 等）
#include "can.h"
#include "zdt_motor.h"
#include "mecanum.h"
#include "map.h"
#include "imu.h"               // imu_calibrate_gyro（IWT603 官方校准，0x11）
#include "display_task.h"
#include "link/link.h"
#include "link/arm_cam.h"      // 臂端相机消息层（VISION_RESULT 缓存 + 抓帧模式）
#include "link/arm_link.h"     // 臂端 MaixCAM 链路成帧层（UART0=GPIO43/44）
#include "app/pins.h"
#include "app/chassis_events.h"
#include "app/zdt_events.h"
#include "devices/servo/servo.h"   // 舵机 4 路（0x21 直控；操纵子系统见 docs/机械臂模块设计.md）
#include "devices/x3_lidar/x3_lidar.h"  // X3 雷达：UART2=GPIO6 收流 + GPIO7 M_CTR PWM（台架验证驱动迁移）
#include "radar_obst.h"        // 雷达障碍物：场地系聚类 + 近场剔除 + 上报（0x2C/0x2D）
#include "manip/arm/arm.h"      // 机械臂子系统唯一门面（scan/align/task/ctrl 全在其内）
#include "manip/mast.h"          // 雷达收放（独立子系统，不属 arm）
#include "exec/exec.h"           // 移动⇔操纵互锁 + 全机急停（设计 §三）
#include "nav/nav_path.h"        // 路径执行器：桥发点位序列，ESP 编译执行序列
#include "nav/station_align.h"     // 站点精定位：视觉环心 → 底盘微调（0x16 / 结果 0x3B）
#include "est/kf_registry.h"     // 卡尔曼滤波器注册表：0x15 调参 + 1Hz [KF] 日志

// ── 通信与周期参数 ─────────────────────────────────────────
#define UART_BAUD_RATE 115200
#define CAN_BAUD_KBPS 500
#define STATUS_REFRESH_MS 1000      // 屏幕状态页刷新周期
#define BOOT_STATUS_DELAY_MS 2500   // 开机后切到状态页的延时
#define MOTOR_POLL_MS 5000          // 电机健康巡检周期（重读 3A 状态）
#define CAN_RECOVER_MS 20           // 非阻塞BUS-OFF恢复，运动期不能同步等待1s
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

// ── 臂端 MaixCAM 链路（UART0）─────────────────────────────────────
// 成帧/CRC 在 link/arm_link.{h,cpp}，消息分派与 VISION_RESULT 缓存在
// link/arm_cam.{h,cpp}；协议 docs/机械臂模块设计.md §7。
// 本文件**不引入运动语义**：臂的视觉闭环消费方在 manip/arm（后续阶段），
// 接缝与互锁沿用 exec/ 既有规则。

// ── 运动命令统一门（exec 层互斥锁）：操纵序列执行中 → 拒绝运动（ACK=0）────
// 只挡"序列在执行"这一真值。"臂未收拢"判据已彻底移除（2026-10-04：
// 无实机事故背书，固件无从判断臂装没装，只会误伤无臂调试）。
static bool nav_gate(const char *what) {
    // L4 底盘运动总锁（台架保护，见 config/safety.h）。放在互锁之前：它是硬拦截，
    // 与"操纵序列是否在进行"无关。
    if (CHASSIS_MOVE_LOCK) {
        Serial.printf("[X!] 底盘运动已锁定，拒绝 %s（台架保护，config/safety.h）\n", what);
        link_ack(0);
        return false;
    }
    if (exec_nav_allowed()) return true;
    Serial.printf("[X] 互锁拒绝 %s：操纵序列进行中\n", what);
    link_ack(0);
    return false;
}

// ── 0x30 校准结果上报（13 字节 payload）────────────────────
//   FE 30 [flags][lift_reason][ext_reason][lift_pos_i32][ext_pos_i32]
//   flags bit0=已执行 bit1=升降命中 bit2=舵机OK bit3=伸缩命中 bit4=双轴已归零
// 抽成函数是因为有**两个**触发点：0x25 手动校准、以及 arm 模块内的上电自动校准
// （经 arm_set_calib_cb 回调到这里）。少一个，上位机就会看到臂"未标定"。
static void app_send_calib_report(bool executed, const arm_calib_result_t *res) {
    if (!res) return;
    uint8_t out[13];
    out[0] = 0xFE; out[1] = 0x30;
    out[2] = (uint8_t)((executed ? 1 : 0) |
                       (res->lift_hit ? 2 : 0) |
                       (res->rot_ok ? 4 : 0) |
                       (res->ext_hit ? 8 : 0) |
                       (res->zeroed == 0x03 ? 16 : 0));
    out[3] = res->lift_reason;
    out[4] = res->ext_reason;
    const int32_t lp = arm_axis_counts(0);
    const int32_t ep = arm_axis_counts(1);
    out[5] = (uint8_t)(lp >> 24); out[6] = (uint8_t)(lp >> 16);
    out[7] = (uint8_t)(lp >> 8);  out[8] = (uint8_t)lp;
    out[9] = (uint8_t)(ep >> 24); out[10] = (uint8_t)(ep >> 16);
    out[11] = (uint8_t)(ep >> 8); out[12] = (uint8_t)ep;
    link_tx_usb(out, sizeof out);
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
        // 站点精定位闭环（0x16）先撤：它占着臂端相机上行窗口与 KF 状态，
        // 不撤会把相机留在 PERIODIC（违背 A5），且 STOP 后状态机语义必须回 IDLE。
        station_align_abort();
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
        // 重播种后坐标系被重新锚定：站点精定位的像素残差（KF 状态）随之作废，同批清掉，
        // 否则下一次测量会带着上一段坐标系的旧新息。
        if (len == 10) {
            const int32_t cx = link_read_i32(&d[2]);
            const int32_t cy = link_read_i32(&d[6]);
            map_calibrate(cx, cy);
            station_align_on_calibrate();
            link_ack(1);
        } else if (len == 14) {  // 带航向：web /calibrate 传 heading_deg 时
            const int32_t cx = link_read_i32(&d[2]);
            const int32_t cy = link_read_i32(&d[6]);
            const int32_t hc = link_read_i32(&d[10]);
            map_calibrate_heading(cx, cy, hc);
            station_align_on_calibrate();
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

    // ── 路径执行（桥只发点位；执行序列由 ESP 编译；见 nav/nav_path.h）──
    case 0x0C: // PATH_BEGIN [ver][n][flags] —— 开始收点位（flags 保留）
        if (len == 5) {
            link_ack(nav_path_begin(d[2], d[3]) ? 1 : 0);
        } else link_ack(0);
        break;

    case 0x0D: // PATH_POINT [ver][idx][x_i16][y_i16][flags][speed_u16]
        if (len == 11) {
            const bool ok = nav_path_point(d[2], d[3],
                                           link_read_i16(&d[4]), link_read_i16(&d[6]),
                                           d[8], link_read_u16(&d[9]));
            link_ack(ok ? 1 : 0);
        } else link_ack(0);
        break;

    case 0x0E: // PATH_COMMIT [ver] —— 编译并起步（未标定/收点不全/忙 → ACK=0）
        if (len == 3) {
            if (!nav_gate("PATH_COMMIT")) break;
            if (!map_is_calibrated()) { link_ack(0); break; }
            link_ack(nav_path_commit(d[2]) ? 1 : 0);
        } else link_ack(0);
        break;

    case 0x0F: // PATH_ABORT [ver] —— 停车并清运行态（不发 ARRIVED）
        if (len == 3) { nav_path_abort(); link_ack(1); }
        else link_ack(0);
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

    case 0x14: // IMU_VIB [ms/100 u8] —— 振动分桶统计窗口（诊断，收尾打 1 行）
        // 帧 = [0xFE][0x14][ms/100] ⇒ len==3（d[1] 才是命令，见本函数开头）
        if (len == 3) { imu_vib_start((uint16_t)d[2] * 100); link_ack(1); }
        else link_ack(0);
        break;

    // 0x15 KF_PARAM [filter_id][param_id][f32 大端 4B] —— 卡尔曼滤波器运行时调参
    //   payload = FE 15 fid pid f32(4) ⇒ len（含 FE 与 cmd）= 8。
    //   为什么用大端 f32：与 link_read_i32/u16 的既有约定一致（桥侧 struct.pack('>f')），
    //   字节序只在 link 层维护一份。参数只存 RAM，复位回默认（同 0x12/0x13），不写 flash。
    //   param_id 语义归各滤波器头文件（站点像素：est/station_kf.h 的 STATION_KF_P_*）；
    //   未注册的 filter_id / 非法 param 一律 ACK=0，避免桥侧把拼错的 id 当调参成功。
    case 0x15:
        if (len == 8) {
            link_ack(kf_set_param(d[2], d[3], link_read_f32(&d[4])) ? 1 : 0);
        } else link_ack(0);
        break;

    // 0x16 STATION_ALIGN —— 站点精定位闭环：到站后按环心像素误差微调底盘（验收 1cm）
    //   op=0 启动（非阻塞；结果看 0x3B 事件）  op=1 调参 [param_id][f32 大端]
    //   op=2 中止（只撤闭环、不动车；整机急停仍走 0x02）
    //   参数 id 与结果码语义见 nav/station_align.h、默认值见 config/align.h。
    case 0x16:
        if (len == 3) {
            if (d[2] == 0) link_ack(station_align_start() ? 1 : 0);
            else if (d[2] == 2) { station_align_abort(); link_ack(1); }
            else link_ack(0);
        } else if (len == 8 && d[2] == 1) {
            link_ack(station_align_set_param(d[3], link_read_f32(&d[4])) ? 1 : 0);
        } else link_ack(0);
        break;

    case 0x11: // IMU_GYRO_CALIB —— E56 官方陀螺仪校准（车必须完全静止）
        link_ack(imu_calibrate_gyro() ? 1 : 0);
        break;

    case 0x21: // SERVO_SET [id][angle_ddeg_i16] —— 舵机直控（0.1°，调试通道）
        // 操纵子系统 P1（docs/机械臂模块设计.md §7.5）：逐路点名动作，
        // 组合动作（取放序列）由 manip 模块以同一驱动编排。
        if (len == 5 && d[2] < ARM_SERVO_COUNT && exec_manip_allowed()) {
            const float deg = (float)link_read_i16(&d[3]) / 10.0f;
            // 转臂（id 0）归属臂模块：未校准前拒绝任何角度信号（上电后该路舵机的
            // 第一个信号必须是 0x25 校准的回 0）。量程标定仍走 0x2A 脉宽直控。
            const bool ok = arm_servo_set_deg(d[2], deg);
            link_ack(ok ? 1 : 0);
        } else link_ack(0);
        break;

    case 0x20: // MANIP_ACTION [action][param] —— 原子动作（PICK/PLACE/STACK/STOW/HOME）
        // exec 互斥锁：nav 忙（车在动）→ 拒绝一切操纵动作（两状态机不并发）。
        if (len == 4) {
            if (!exec_manip_allowed()) {
                Serial.printf("[X] 互锁拒绝 %s：nav 或臂域忙\n",
                              arm_action_name(d[2]));
                link_ack(0);
                break;
            }
            const bool ok = arm_action_start(d[2], d[3]);
            if (!ok) {
                Serial.printf("[X] %s(param=%u) 启动失败：动作/参数非法\n",
                              arm_action_name(d[2]), (unsigned)d[3]);
            }
            link_ack(ok ? 1 : 0);
        } else link_ack(0);
        break;

    // （0x22 ARM_MOVE 原始"绝对点数+角度"直控已剔除：臂的运动入口收敛为 0x26 mm 动作，
    //   目标点数由臂模块内部按标定比换算，上位机不再接触计数与方向符号。）

    case 0x23: // TRAY_SET [slot] —— 物料盘到槽位（1..3）
        if (len == 3 && exec_manip_allowed()) {
            link_ack(arm_tray_select(d[2]) ? 1 : 0);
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
        // ⚠ 立即生效、无斜坡；调用方负责机械安全（见 docs/机械臂模块设计.md §9.3 C09）。
        if (len == 5 && d[2] < ARM_SERVO_COUNT) {
            const uint16_t us = link_read_u16(&d[3]);
            link_ack(servo_set_us((servo_id_t)d[2], us) ? 1 : 0);
        } else link_ack(0);
        break;

    // 0x2B ARM_LIMITS [state] —— 台架实测：软限位全旁路开关（RAM，复位恢复默认）
    //   state=1 旁路：升降/伸缩行程软限位、转臂软件上限、"转臂角不足不得深下降"
    //     时序护栏、几何安全地图（实测包络表 + 深度分档 72/170）；
    //   state=0 全部恢复（默认）。不旁路真实故障前置（未校准/维护态/离线/故障/
    //   停止未确认），也不改电机侧保护（堵转/失联/停止补发）。
    //   payload = FE 2B state = 3 字节。
    case 0x2B:
        if (len == 3) {
            link_ack(arm_set_soft_limit_bypass(d[2] != 0) ? 1 : 0);
        } else link_ack(0);
        break;

    // 0x26 ARM_MOVE_MM [dir][mm_u16] —— 臂唯一运动入口：上升/降低/伸长/收回 N mm
    //   payload = FE 26 dir(1) mm(2) = 5 字节；dir 0=上升 1=降低 2=伸长 3=收回
    //   底层（arm_move_mm）自己完成 mm→编码器计数（标定比）、相对位置模式、软限位
    //   预判（越限拒绝并打印）；上位机不接触计数/转速/方向符号。
    // ⚠ len 是【含 FE 与 cmd 在内的 payload 长度】：0x21 的 [id][i16] 也是 5，
    //   写成 4 会让每条命令在此静默 NAK（2026-10-09 实测踩过）。
    case 0x26:
        if (len == 5 && exec_manip_allowed()) {
            const uint8_t dir = d[2];
            const uint16_t mm = link_read_u16(&d[3]);
            const bool ok = arm_move_mm(dir, mm);
            link_ack(ok ? 1 : 0);
        } else link_ack(0);
        break;

    // 0x3A CHAIN_MAP [环1槽][环2槽][环3槽] —— 链式取放的环→槽映射（运行时）
    //   语义：map[i] = 环 i+1 使用的物料槽（1..3），必须是 1..3 的一个排列。
    //   为什么必须运行时下发：命题里物料按任务码的颜色/顺序摆放，环号与物料槽的
    //   对应关系由任务码决定，不是常量。
    //   payload = FE 3A m1 m2 m3 ⇒ len（含 FE 与 cmd）= 5。
    case 0x3A:
        if (len == 5) {
            const uint8_t map[3] = { d[2], d[3], d[4] };
            link_ack(arm_chain_set_map(map) ? 1 : 0);
        } else link_ack(0);
        break;

    // 0x37 ARM_RELEASE [state] —— 维护态失能/恢复（人工摆位用，2026-10-13）
    //   state=1：ZDT 广播失能（#5/#6 + 四轮一起松轴）+ 四路舵机脉宽归 0 ⇒ 人手可自由搬动；
    //   state=0：四轮重新使能 + 舵机回到失能前目标角（臂两轴仍需 0x25 校准才可信）。
    //   payload = FE 37 state(1) = 4 字节。失能期间 0x26/0x21/0x25 一律被拒（见 arm.cpp 命令锁）。
    //   ⚠ 不校验 exec_manip_allowed()：本命令是"让机构可被人搬动"的安全出口，
    //     互锁/导航忙时也必须能失效（与 0x02 STOP 同级）。
    case 0x37:
        if (len == 3) {   // payload = FE 37 state ⇒ len（含 FE 与 cmd）= 3，同 0x27
            const bool released = (d[2] != 0);
            link_ack(arm_set_released(released) ? 1 : 0);
        } else link_ack(0);
        break;

    case 0x27: // ARM_POS [axis] —— 只读回读（位移 mm×100 + 编码器计数 + 状态位）
        // 0x36 位置应答在事件层被静默（防打印风暴），故开一条查询命令回读臂侧跟踪值。
        // 应答必须是【13 字节 payload】（桥 split_reports_ex 只认 "AA 0D FE <cmd>" 的
        // 15 字节定长帧；帧长不符会被当垃圾日志丢掉）：
        //   0xAA 0x0D 0xFE 0x28 [axis][flags][pos_mm_x100_i32][pos_counts_i32][rsv]
        //   flags bit0=在线 bit1=运动中 bit2=故障 bit3=已校准
        // 轴号：0=升降 1=伸缩（编码器回读）；2=转臂舵机 —— 该路无位置反馈，
        //   回**最后命令角**：pos_mm_x100 字段承载 命令角×100（0.01°），
        //   pos_counts 恒 0，bit0=命令角有效（从未命令过则 0 且值为 0）。
        if (len == 3 && d[2] <= 2) {
            const uint8_t ax = d[2];
            int32_t pos = 0;
            int32_t mm100 = 0;
            uint8_t flags = 0;
            if (ax < ARM_AXIS_COUNT) {
                pos = arm_axis_counts(ax);
                const float mm = arm_axis_mm(ax);
                mm100 = (int32_t)(mm * 100.0f + (mm >= 0.0f ? 0.5f : -0.5f));
                flags = (uint8_t)((arm_axis_present(ax) ? 1 : 0) |
                                  (arm_axis_busy(ax) ? 2 : 0) |
                                  (arm_axis_failed(ax) ? 4 : 0) |
                                  (arm_is_calibrated() ? 8 : 0));
            } else {
                const float deg = arm_rotate_command_deg();
                const bool valid_cmd = deg >= 0.0f;
                mm100 = valid_cmd ? (int32_t)(deg * 100.0f + 0.5f) : 0;
                flags = (uint8_t)((valid_cmd ? 1 : 0) |
                                  (arm_rotate_busy() ? 2 : 0) |
                                  (arm_is_calibrated() ? 8 : 0));
            }
            uint8_t out[13];
            out[0] = 0xFE; out[1] = 0x28;
            out[2] = ax;
            out[3] = flags;
            out[4] = (uint8_t)(mm100 >> 24); out[5] = (uint8_t)(mm100 >> 16);
            out[6] = (uint8_t)(mm100 >> 8);  out[7] = (uint8_t)mm100;
            out[8] = (uint8_t)(pos >> 24); out[9] = (uint8_t)(pos >> 16);
            out[10] = (uint8_t)(pos >> 8); out[11] = (uint8_t)pos;
            out[12] = 0;   // 保留
            link_tx_usb(out, sizeof out);
            link_ack(1);
        } else link_ack(0);
        break;

    // 0x2E ARM_VISUAL_CENTER [sub] —— 视觉伺服对中（抓取前置动作；设计全文
    //   docs/机械臂视觉伺服对中设计.md）。非阻塞：启动后由 arm_tick 推进状态机，
    //   完成/失败状态通过 sub=2 的 0x31 帧回读（不主动上报，避免日志风暴）。
    //     sub=0 启动（未校准/离线/轴忙/已在跑 ⇒ ACK=0），用宏里的示教目标角
    //     sub=1 中止（停轴 + 相机回 STANDBY）
    //     sub=2 读状态 ⇒ 答 0x31
    //     sub=3 带参启动：payload 追加 psi_target_cdeg_i16（目标转臂命令角，0.01°）。
    //           连续扫描“发现→交接”用它：发现后按当前臂角把对中叫起来（见
    //           docs/机械臂连续扫描设计.md）；交接轮会锁定首个可信框，防两环同帧改选。
    //   结果帧 0x31（13 字节 payload）：
    //     FE 31 [state][reason][n_rings][iters][u_err i16][v_err i16][w_px u16][ring_no]
    case 0x2E: {
        const uint8_t sub = (len >= 3) ? d[2] : 0xFF;
        if (sub == 0 && len == 3) {
            // sub=0：用宏里的示教目标角与示教半径（行为等价于迁移前）。
            const bool ok = exec_manip_allowed() && !arm_action_busy() &&
                            arm_align_start(-1.0f, ARM_VIS_D_PRESET_COUNTS / ARM_EXTEND_COUNTS_PER_MM);
            link_ack(ok ? 1 : 0);
        } else if (sub == 3 && len == 5) {
            // 带参启动：psi_target_cdeg_i16 = 目标转臂命令角（0.01°）。连续扫描用（见
            //   docs/机械臂连续扫描设计.md：扫描只负责“发现”，发现后按当前臂角交对中精定位）。
            const int16_t cdeg = (int16_t)(((uint16_t)d[3] << 8) | (uint16_t)d[4]);
            const bool ok = exec_manip_allowed() && !arm_action_busy() &&
                            arm_align_start((float)cdeg / 100.0f, ARM_VIS_D_PRESET_COUNTS / ARM_EXTEND_COUNTS_PER_MM);
            link_ack(ok ? 1 : 0);
        } else if (sub == 4 && len == 9) {
            // 带参启动（含半径）：psi_target_cdeg_i16 + d_counts_i32。
            //   连续扫描“发现→交接分别对中”用它：扫描在某半径上看见环，对中必须
            //   在同半径就地起来，否则环可能不在视野（实机 ψ210° 示教 d 下 ACQUIRE 环=0）。
            //   d_counts <= 0 ⇒ 保持当前伸出距离。
            const int16_t cdeg = (int16_t)(((uint16_t)d[3] << 8) | (uint16_t)d[4]);
            const int32_t dcounts = (int32_t)(((uint32_t)d[5] << 24) | ((uint32_t)d[6] << 16) |
                                              ((uint32_t)d[7] << 8) | (uint32_t)d[8]);
            const bool ok = exec_manip_allowed() && !arm_action_busy() &&
                            arm_align_start((float)cdeg / 100.0f, (float)dcounts / ARM_EXTEND_COUNTS_PER_MM);
            link_ack(ok ? 1 : 0);
        } else if (sub == 1) {
            arm_align_abort();
            link_ack(1);
        } else if (sub == 2) {
            const align_status_t *v = arm_align_status();
            uint8_t out[13];
            out[0] = 0xFE; out[1] = 0x31;
            out[2] = v->state;  out[3] = v->reason;
            out[4] = v->n_rings; out[5] = v->iters;
            out[6] = (uint8_t)((uint16_t)v->u_err >> 8);
            out[7] = (uint8_t)((uint16_t)v->u_err & 0xFF);
            out[8] = (uint8_t)((uint16_t)v->v_err >> 8);
            out[9] = (uint8_t)((uint16_t)v->v_err & 0xFF);
            out[10] = (uint8_t)(v->w_px >> 8);
            out[11] = (uint8_t)(v->w_px & 0xFF);
            out[12] = v->ring_no;
            link_tx_usb(out, sizeof out);
            link_ack(1);
        } else link_ack(0);
        break;
    }

    // 0x38 ARM_SCAN [sub] / [sub=0][lo_cdeg i16][hi_cdeg i16][step_ddeg u16][dir i8][rsv]
    //   连续扫描（发现原语）：在调用方给定窗口内单向步进 + 逐帧记录剔除，
    //   只输出观测（方位角/像素/观测位姿），不做几何判据、不做 u/v 收敛。
    //   sub=0 启动  sub=1 中止  sub=2 读状态 ⇒ 0x39。
    case 0x38: {
        const uint8_t sub = (len >= 3) ? d[2] : 0xFF;
        if (sub == 0 && len == 11) {
            const int16_t lo = (int16_t)(((uint16_t)d[3] << 8) | d[4]);
            const int16_t hi = (int16_t)(((uint16_t)d[5] << 8) | d[6]);
            const uint16_t st = (uint16_t)(((uint16_t)d[7] << 8) | d[8]);
            // 新设计扫描：单向发现，只给粗略方位；扫描过程中不启动精确对齐。
            // dir 参数保留在协议里但不再使用（单向递增是去重前提，见 scan.cpp）。
            const bool ok = exec_manip_allowed() && !arm_action_busy() &&
                            arm_scan_run((float)lo / 100.0f, (float)hi / 100.0f,
                                           (float)st / 10.0f);
            link_ack(ok ? 1 : 0);
        } else if (sub == 3 && len == 16) {
            // 旧 sub=3"一趟走完（边扫边对中）"已删除：扫描只做发现，对中由上层
            // （getring / 新策略）按需逐条组织。此处如实拒绝，不再有等价实现可走。
            Serial.println("[AS] sub=3 边扫边对中已删除：请用 sub=0 扫描 + 对准接口");
            link_ack(0);
        } else if (sub == 1) {
            arm_scan_stop(); link_ack(1);
        } else if (sub == 2) {
            // 桥的上报帧是**定长 15 字节**（payload = FE cmd + 11B）⇒ 只能塞 11 个数据字节。
            // 骨架字段：state/reason/psi/steps/确认环数/待取观测数/耗时。
            // 旧策略的几何判据字段（rings_ok/rel_dev/三环角）已随策略删除；
            // 轴计数看 /arm_pos、细节看日志，不挤进这帧。
            // payload 必须恰 13 字节（FE 39 + 11 数据），与桥 REPORT_LEN=15 对齐。
            const arm_scan_status_t *v = arm_scan_status();
            uint8_t out[13];
            out[0] = 0xFE; out[1] = 0x39;
            out[2] = v->state; out[3] = v->reason;
            out[4] = (uint8_t)lroundf(v->psi_cmd);
            out[5] = v->steps; out[6] = v->rings_seen; out[7] = v->hints_pending;
            out[8] = 0; out[9] = 0; out[10] = 0; out[11] = 0;
            out[12] = (uint8_t)(v->elapsed_ms / 1000u);
            link_tx_usb(out, sizeof out);
            link_ack(1);
        } else link_ack(0);
        break;
    }

    // 0x2F ARM_CAM_CTL [sub][arg] —— 臂端相机链路控制（公理 A5 按需接入的开关）
    //   sub=0：抓帧模式 arg=0 STANDBY / 1 PERIODIC / 2 ON_DEMAND（§7.8）
    //   统计回读走 arm_cam_tick() 的 1Hz 日志行，不另开上报命令。
    case 0x2F:
        if (len == 4 && d[2] == 0 && !arm_is_busy()) {
            // sub=0：数据开关（0=不上行 1=上行 2=按需）
            link_ack(arm_cam_set_capture_mode(d[3]) ? 1 : 0);
        } else link_ack(0);
        break;

    // ── 完整臂校准（唯一校准入口；语义全部收敛在 arm 内）──────────────────
    // 0x25 ARM_CALIBRATE（无参数）：升降软接触回零 → 转臂舵机回 0 → 伸缩软接触回零
    //   → 两轴编码器归零；完成后两轴停在各自零点（不回待机位）。
    // 标定参数（电流阈值/转速/行程硬上限/超时）全部在 config/manip.h，由 arm 内部取用；
    // 上位机只发这一条命令，不再传任何原始参数。
    // ⚠ 同步阻塞（最长 ~90s），期间 loop 不转；运行中兜底＝arm 内的行程硬上限 + 超时。
    // 结果帧 0x30（13 字节 payload）：
    //   FE 30 [flags][lift_reason][ext_reason][lift_pos_i32][ext_pos_i32]
    //   flags bit0=已执行 bit1=升降命中 bit2=舵机OK bit3=伸缩命中 bit4=双轴已归零
    case 0x25: {
        if (len == 2 && exec_manip_allowed()) {
            arm_calib_result_t res;
            const bool executed = arm_calibrate(&res);
            app_send_calib_report(executed, &res);
            link_ack(executed ? 1 : 0);
        } else link_ack(0);
        break;
    }
    // （0x2B 原始软接触参数 / 0x2C 实时遥测 / 0x2D 校准中止 三条标定期通道已剔除：
    //   软接触判据、遥测读取与置零全部下沉进 arm_calibrate()，对外只剩 0x25。）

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
#if CHASSIS_MOVE_LOCK
    Serial.println("[M!] ★ 底盘运动总锁 = 开：0x01/0x04/0x07/0x08 一律拒绝（台架保护）");
    Serial.println("[M!]    上车跑图前把 config/safety.h 的 CHASSIS_MOVE_LOCK 改为 0");
#else
    Serial.println("[M] 底盘运动总锁 = 关（正常跑图模式）");
#endif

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
    Serial.println(arm_init() ? "[A] arm init OK"
                   : "[A] arm init FAIL（臂电机未上总线？）");

    // 取放序列结果经 0x29 上报（与 0x09 ARRIVED 平行，app 层打包）。
    arm_set_action_result_cb(app_send_action_result);
    // 完整校准结果经 0x30 上报：0x25 手动与上电自动校准共用同一个上报点。
    arm_set_calib_cb(app_send_calib_report);

    // 臂端 MaixCAM 链路（UART0=GPIO43/44，115200）：与 USB 上位机链路分离的
    // 第二条 0xAA 链路。arm_link=成帧+CRC，arm_cam=消息层（VISION_RESULT 缓存）。
    const bool ac_ok = arm_link_init();
    arm_cam_init();
    Serial.println(ac_ok ? "[AC] ArmCam UART0 OK @115200 (TX=43 RX=44)"
                         : "[AC] !! ArmCam UART0 init FAIL");

    display_init();
    display_show_task_code(BOOT_TASK_CODE);  // 开机示例任务码，验证显示
    Serial.println("[D] Display task started");

    // IMU 由 mecanum 私有管理（mecanum_init 内初始化，mecanum_tick 轮询）

    // 固件身份：烧录后先核对这一行，再谈任何实机结论（技术债 §12.13 的教训）。
    Serial.println("[M] FW build 2026-10-20 path=0x0C-0x0F traj arm=modules(ctrl/scan/align/task) nav=station_align(0x16/0x3B)");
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

    // CAN总线健康检查：20ms非阻塞推进BUS-OFF恢复，不停更控制。
    // 实测 FF 广播触发过级联 BUS-OFF，恢复越快越好。
    static uint32_t last_can_recover_ms = 0;
    if (millis() - last_can_recover_ms >= CAN_RECOVER_MS) {
        last_can_recover_ms = millis();
        if (!can_check_and_recover()) {
            static uint32_t last_can_down_log_ms=0;
            if(millis()-last_can_down_log_ms>=1000) {
                last_can_down_log_ms=millis();
                Serial.println("[Z] CAN bus not operational（恢复中）");
            }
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
    arm_cam_tick();  // 臂端相机链路：收帧/CRC/消息分派 + 1Hz 统计（内部含 arm_link_tick）
    arm_tick();      // 机械臂子系统：器件反馈、控制闭环、定位与取放任务
    kf_tick();       // 卡尔曼滤波器：1Hz predict + [KF] 日志（量测由各数据源喂入）
    station_align_tick();  // 站点精定位（0x16）：视觉环心 → 解 J → 微调底盘 → 进带即收手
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