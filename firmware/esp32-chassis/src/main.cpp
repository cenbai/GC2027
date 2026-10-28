#include <Arduino.h>
#include <math.h>
#include <string.h>

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "can.h"
#include "zdt_motor.h"

#include "chassis/Chassis.h"
#include "chassis/Chassis_Config.h"
#include "chassis/Chassis_Route.h"     // 0x1A 站间规划（站点表/Route）
#include "chassis/Chassis_RouteTask.h" // 0x1A 站间规划（core0 规划任务；雷达唯一入口）
#include "chassis/Chassis_Fallback.h"  // 0x1B 保底跑图：Avoid 通道 → TURN_TO/MOVE_TO
#include "chassis/Imu.h"
#include "chassis/Map.h"
#include "chassis/Mecanum.h"
#include "chassis/StepMotor.h"
#include "est/Station_Heading.h"   // 站点三环线航向测量（0x17）
#include "est/Station_Error.h"     // 站点点集刚体拟合（0x18 转向误差量测）
#include "config/manip.h"          // ARM_RING_PITCH_MM（三环环心距，唯一来源）

#include "link/link.h"
#include "link/arm_cam.h"
#include "link/arm_link.h"

#include "app/pins.h"
#include "app/chassis_events.h"
#include "app/zdt_events.h"
#include "devices/servo/servo.h"
#include "devices/x3_lidar/x3_lidar.h"
#include "manip/arm/arm.h"
#include "manip/arm/arm_cmd.h"
#include "manip/mast.h"
#include "radar_obst.h"

// ══ 组合根：初始化 + 命令队列/分发 + 阻塞动作调用 ══════════════════════════
// 不含任何控制逻辑：控制拍在 chassis/、驱动刷新在 StepMotor/、位姿积分在 Map。
//
// 任务模型（docs/底盘固件架构与编码规范.md §四）：
//   · loop()＝命令任务（Arduino 主任务，优先级 1）：出队 → ACK → 执行一条命令。
//     一次一条、串行执行本身就是互斥，不需要任何锁。单条动作可阻塞数秒
//     （平移/转向/站点精定位/整条腿连续路径），期间控制拍照常运行。
//   · USB RX 任务（4）：只读 Serial → 成帧 → 压入 16 深环形队列；
//     0x02 STOP / 0x16 op=2 额外置 STOP 标志——这是打断阻塞动作的唯一出口
//     （用户显式命令，不是安全网）。只有本任务读 Serial 输入。
//   · 状态帧任务（2）：100ms 0x05、5s 0x0B 真值、20ms CAN 总线恢复。
//   · 2ms 控制 / 10ms 四轮刷新 / 20ms 里程计在各自模块的内部任务里，
//     命令任务阻塞数秒期间照常运行。
//
// 命令分发（handle_command 的 switch(d[1])）：0x01/0x04 车体系相对动作、0x02 STOP、
// 0x03 ENABLE、0x06 重播种、0x07/0x08 场地系点到点/转向、0x0C PATH_LEG 连续路径
// 一条腿（先 ACK 后执行；被 0x02 STOP 中止不发 ARRIVED）、0x11/0x12/0x13/0x16
// 设备与标定；其余 0x20+ 机械臂/舵机命令交给 arm_cmd_handle（其内部回 ACK）。
// 航向链路（唯一规则，见 Chassis.h/Imu.h/Map.h）：IMU yaw 只在开机归零；Map 航向基准
// 只在开机与 0x06 带航向（整机 odom 重置）写；航向目标由命令给出（0x04/0x08/0x0C 计划/
// 0x06 带航向传命令值）；动作、停车、0x11/0x12 都不重取实测、不重锚。
// 0x0C 载荷（payload，不含 CRC）：[n u8][speed_u16][(x_i16, y_i16)]×n，点位为场地系
// mm，payload 长 5+4n，1≤n≤CHASSIS_PATH_MAX_WP；speed=0 取 PATH_SPEED_DEFAULT_MM_S。
// 命令/上报字节布局权威：firmware/maixcam-chassis/app/protocol.py。
// 帧完整性（见 link/link.h）：0xAA [len] [payload] [crc8]，len = payload + 1（含 CRC），
// CRC 覆盖 len 字节 + payload；上报帧 payload 定长 13B ⇒ 线上 16B；
// ACK = 0xAA 0x03 0x01 [status] [crc8]（5B）。CRC 不过的帧整帧丢弃，不交给命令分发。

#define USB_BAUD_RATE  115200   // USB CDC 唯一上位机链路（PC 烧录与桥分时插拔）
#define CAN_BAUD_KBPS  500      // ZDT 电机总线

#define CMD_QUEUE_DEPTH 16      // 命令帧环形队列（满丢最旧）

// ── 命令队列（单生产者=USB RX 任务，单消费者=命令任务；临界区只保护指针/拷贝）──
typedef struct {
    uint8_t len;
    uint8_t data[LINK_MAX_PAYLOAD];
} cmd_item_t;

static cmd_item_t s_queue[CMD_QUEUE_DEPTH];
static volatile uint8_t s_q_head = 0;    // 写入位置
static volatile uint8_t s_q_tail = 0;    // 读出位置
static volatile uint8_t s_q_count = 0;
static volatile uint32_t s_q_drops = 0;
static portMUX_TYPE s_q_mux = portMUX_INITIALIZER_UNLOCKED;

// 站点三环航向测量状态（0x17）：参考线角 = 标定常量，开机装入；RAM，复位回常量。
static station_heading_t s_station_heading;

// 转向误差标定状态（0x18）：参考点集 + 同一时刻的 IMU/轮速/地图航向快照。
// 为什么要快照：0x18 比的是"相对参考点的刚体变换"，IMU/轮速通道只有相对增量有意义；
// 0x06/0x17 会重置轮速航向累加器（Mecanum_ResetOdom），所以参考点必须在最后一次重锚之后建。
static station_err_ref_t s_station_err_ref;
static float s_err_ref_yaw_imu;
static float s_err_ref_yaw_enc;
static float s_err_ref_heading;

// 读 arm action=8 交付的三条已验证环位姿（臂系平面坐标 mm）。返回条数（0..3）。
// 0x17/0x18 共用：几何换算只在 arm 门面内，本文件不复制半径公式。
static uint8_t read_ring_points(float *px, float *py) {
    uint8_t n = 0;
    for (uint8_t i = 0; i < 3; ++i) {
        float x = 0.0f, y = 0.0f;
        if (arm_locate_ring_get(i, &x, &y, NULL)) {
            px[n] = x;
            py[n] = y;
            ++n;
        }
    }
    return n;
}

static void cmd_push(const uint8_t *payload, uint8_t len) {
    if (payload == NULL || len == 0 || len > LINK_MAX_PAYLOAD) return;
    taskENTER_CRITICAL(&s_q_mux);
    if (s_q_count == CMD_QUEUE_DEPTH) {
        // 满：丢最旧。桥是请求-响应模型，正常不会堆积；堆积时执行新命令更符合
        // "命令表达的是当前意图"。真发生时留一行日志（限频），避免静默藏问题。
        s_q_tail = (uint8_t)((s_q_tail + 1) % CMD_QUEUE_DEPTH);
        s_q_count--;
        s_q_drops++;
        const bool log_now = (s_q_drops % 16u) == 1u;   // 每 16 次打一行（1ms 内可频繁发生）
        taskEXIT_CRITICAL(&s_q_mux);
        if (log_now) Serial.printf("[L] cmd queue full：丢最旧（累计 %lu）\n",
                                   (unsigned long)s_q_drops);
        taskENTER_CRITICAL(&s_q_mux);
    }
    cmd_item_t *it = &s_queue[s_q_head];
    it->len = len;
    memcpy(it->data, payload, len);
    s_q_head = (uint8_t)((s_q_head + 1) % CMD_QUEUE_DEPTH);
    s_q_count++;
    taskEXIT_CRITICAL(&s_q_mux);
}

static bool cmd_pop(cmd_item_t *out) {
    bool ok = false;
    taskENTER_CRITICAL(&s_q_mux);
    if (s_q_count > 0) {
        *out = s_queue[s_q_tail];
        s_q_tail = (uint8_t)((s_q_tail + 1) % CMD_QUEUE_DEPTH);
        s_q_count--;
        ok = true;
    }
    taskEXIT_CRITICAL(&s_q_mux);
    return ok;
}

// ── 位置/航向 → ARRIVED 帧（场地系 mm / 0.01°）──────────────────────
static void send_arrived(uint8_t reason) {
    float x_mm = 0.0f, y_mm = 0.0f, h_deg = 0.0f;
    Map_Pose(&x_mm, &y_mm, &h_deg);
    app_on_arrived(reason, (int32_t)lroundf(x_mm), (int32_t)lroundf(y_mm),
                   (int16_t)lroundf(h_deg * 100.0f));
}

// ── 命令分发（命令任务上下文；阻塞动作在这里就地执行）──────────────────
static void handle_command(const cmd_item_t *cmd) {
    const uint8_t *d = cmd->data;
    const uint8_t len = cmd->len;

    if (len < 2 || d[0] != 0xFE) {
        link_ack(0);
        return;
    }

    switch (d[1]) {
    case 0x01: { // MOVE [x_i32][y_i32][speed_u16] —— 车体系相对平移
        if (len != 12) { link_ack(0); break; }
        const int32_t dx_mm = link_read_i32(&d[2]);
        const int32_t dy_mm = link_read_i32(&d[6]);
        const uint16_t speed = link_read_u16(&d[10]);
        // ACK 先于阻塞动作：桥的 CMD_TIMEOUT_S=1.5s 等不到长动作结束。
        link_ack(1);
        Map_ClearStationTarget();   // 离开站点后"最近 0x1A 站号"不再成立（0x16 站点重锚触发用）
        if (Chassis_MoveBody(dx_mm, dy_mm, speed)) send_arrived(0);
        break;
    }

    case 0x02: // STOP —— 停轮 + 停臂 + 冻结序列（RX 任务已按 2ms 时效置过 STOP 标志）
        if (len != 2) { link_ack(0); break; }
        link_ack(1);
        Chassis_Stop();                 // 停四轮
        arm_action_abort_freeze();      // 冻结取放序列（不发 0x29）
        arm_locate_abort();             // 中止定位协调及其扫描/对中
        arm_scan_stop();
        arm_align_abort();
        arm_stop();                     // 停臂两轴
        Chassis_ClearStopRequest();     // 标志清掉：后续命令正常执行
        break;

    case 0x03: // ENABLE [1]
        if (len == 3 && d[2] == 1) {
            StepMotor_Enable(true);
            link_ack(1);
            // 使能 = 进入运行态且车静止（操作者手势）。开机零偏窗的现场与运行态可差 1 LSB
            // （0.061dps=3.66°/min，见 2026-10-23 实测）；这里在运行态重采一次软件零偏（长窗）。
            // 不写模块寄存器：唯一的零偏权威是软件侧（模块寄存器只在显式 0x11 流程里读改写）。
            Imu_BiasRestart();
        } else link_ack(0);
        break;

    case 0x04: { // TURN [delta_deg_i32] —— 相对转角（整度）：在航向目标上累加，不取实测
        if (len != 6) { link_ack(0); break; }
        const int32_t delta_deg = link_read_i32(&d[2]);
        link_ack(1);
        Map_ClearStationTarget();   // 原地/相对动作后不再是 0x1A 到站态
        if (Chassis_TurnBy((float)delta_deg)) send_arrived(1);
        break;
    }

    case 0x06: // CALIBRATE [x_i32][y_i32]（可选 [heading_c_i32 0.01°]）
        // 两参数：只锚位置 + 里程计基准，不动航向基准、不动航向目标（停止不是重锚事件）。
        // 三参数：整机 odom 重置——唯一允许重定义"当前车头方向"的事件；航向目标用命令值
        // 显式建立（不是取实测），后续动作都从这个基准出发。
        if (len == 10) {
            Map_Calibrate((float)link_read_i32(&d[2]), (float)link_read_i32(&d[6]));
            Chassis_Stop();             // 校准不驱动：零速 + 停航向环（航向目标保留）
            radar_obst_accum_clear();   // 场地系基准变了：多圈累积栅格作废
            Imu_BiasRestart();          // 0x06 车静止：重采软件零偏长窗（唯一权威；不写模块寄存器）
            link_ack(1);
        } else if (len == 14) {
            const float heading_deg = (float)link_read_i32(&d[10]) / 100.0f;
            Map_CalibrateHeading((float)link_read_i32(&d[2]), (float)link_read_i32(&d[6]),
                                 heading_deg);
            Chassis_SetHeading(heading_deg);  // odom 重置事件：目标=命令值（不取实测）
            Chassis_Stop();                   // 校准不驱动：零速 + 停航向环（目标保留）
            radar_obst_accum_clear();
            Imu_BiasRestart();                // 0x06 车静止：重采软件零偏长窗（见 Imu.h）
            link_ack(1);
        } else link_ack(0);
        break;

    case 0x07: { // MOVE_TO [x_i32][y_i32][speed_u16] —— 场地系点到点
        if (len != 12) { link_ack(0); break; }
        const int32_t tx_mm = link_read_i32(&d[2]);
        const int32_t ty_mm = link_read_i32(&d[6]);
        const uint16_t speed = link_read_u16(&d[10]);
        link_ack(1);
        Map_ClearStationTarget();   // 自由移动后不再是 0x1A 到站态
        if (Chassis_MoveTo(tx_mm, ty_mm, speed)) send_arrived(0);
        break;
    }

    case 0x08: { // TURN_TO [heading_c_i32 0.01°] —— 场地系绝对航向
        if (len != 6) { link_ack(0); break; }
        const int32_t target_c = link_read_i32(&d[2]);
        link_ack(1);
        Map_ClearStationTarget();   // 转向后不再是 0x1A 到站态
        if (Chassis_TurnTo((float)target_c / 100.0f)) send_arrived(1);
        break;
    }

    case 0x0C: { // PATH_LEG 连续路径（一条腿）：[n][speed_u16][(x_i16, y_i16)]×n
        // 点位为场地系 mm（起点 = 当前 Map 位姿，由 Chassis_RunPath 取）。
        // payload 长 5+4n 且 1≤n≤CHASSIS_PATH_MAX_WP；speed=0 用默认腿速（Chassis_Path 契约）。
// 注：本文件的 len 变量一律是**payload 长度**（帧内 len 字段 = payload + CRC，见 link/link.h）。
        // ACK 先于阻塞动作：桥 CMD_TIMEOUT=1.5s，而一条腿可达数秒。
        // 正常走完 → ARRIVED(reason 0)；被 0x02 STOP 中止 → 不发 ARRIVED（桥按 STOP 收尾）；
        // 无法执行（几何退化/IMU 停更）→ ARRIVED(reason 2)，桥按故障如实中止本序列。
        if (len < 5) { link_ack(0); break; }   // 至少 [n][speed]
        const uint8_t n = d[2];
        if (n < 1 || n > CHASSIS_PATH_MAX_WP || (int)len != 5 + 4 * (int)n) {
            link_ack(0);
            break;
        }
        const uint16_t speed = link_read_u16(&d[3]);
        chassis_wp_t wps[CHASSIS_PATH_MAX_WP];
        const uint8_t *p = &d[5];
        for (uint8_t i = 0; i < n; i++) {
            wps[i].x_mm = (float)link_read_i16(p); p += 2;
            wps[i].y_mm = (float)link_read_i16(p); p += 2;
        }
        link_ack(1);
        Map_ClearStationTarget();   // 0x0C 调试腿移动后不再是 0x1A 到站态
        // 0=走完→ARRIVED(0)；1=STOP→不回（桥按 STOP epoch 收尾）；
        // 2=无法执行（几何退化/IMU 停更）→ARRIVED(2)，桥按本腿失败如实中止。
        const int path_ret = Chassis_RunPath(wps, n, speed);
        if (path_ret == 0) send_arrived(0);
        else if (path_ret == 2) send_arrived(2);
        break;
    }

    case 0x1B: { // FALLBACK_GOTO_STATION [station_id u8][speed_u16] —— 保底：Avoid 通道 → 逐段动作
        // 与 0x1A 完全独立：不经过 Route 模板折线，不生成 C2/窗口/tail；
        // 只执行 TURN_TO(到站航向) + MOVE_TO(沿 Avoid 通道骨架，保持航向)。
        if (len != 5) { link_ack(0); break; }
        const uint8_t sid = d[2];
        const uint16_t spd = link_read_u16(&d[3]);
        link_ack(1);

        route_station_t st;
        if (!Chassis_Route_Station(sid, &st)) { send_arrived(2); break; }
        Map_ClearStationTarget();

        float sx = 0.0f, sy = 0.0f, sh = 0.0f;
        Map_Pose(&sx, &sy, &sh);
        avoid_obst_t obs[16];
        uint8_t n_obs = 0;
        const uint8_t n_radar = radar_obst_count();
        for (uint8_t i = 0; i < n_radar && n_obs < 16; ++i) {
            int32_t fx = 0, fy = 0;
            if (!radar_obst_get(i, &fx, &fy, NULL, NULL, NULL, NULL)) continue;
            obs[n_obs].x_mm = (float)fx;
            obs[n_obs].y_mm = (float)fy;
            ++n_obs;
        }

        avoid_channel_t ch;
        memset(&ch, 0, sizeof(ch));
        const uint32_t t0 = micros();
        if (!Chassis_Avoid_BuildChannel(sx, sy, st.x_mm, st.y_mm, obs, n_obs, &ch)) {
            Serial.printf("[F!] FALLBACK sid=%u 通道无解 reason=%u\n",
                          (unsigned)sid, (unsigned)ch.reason);
            send_arrived(2);
            break;
        }
        chassis_fb_plan_t fb;
        memset(&fb, 0, sizeof(fb));
        if (!Chassis_Fallback_Plan(sx, sy, sh, st.x_mm, st.y_mm, st.heading_deg,
                                   &ch, obs, n_obs, spd, &fb) || !fb.feasible) {
            Serial.printf("[F!] FALLBACK sid=%u 不可行 reason=%u\n",
                          (unsigned)sid, (unsigned)fb.reason);
            send_arrived(2);
            break;
        }
        const float plan_ms = (float)(micros() - t0) * 0.001f;
        Serial.printf("[F] FALLBACK sid=%u acts=%u plan_ms=%.2f start=(%.0f,%.0f,%.1f) "
                      "goal=(%.0f,%.0f,%.1f)\n",
                      (unsigned)sid, (unsigned)fb.n_action, (double)plan_ms,
                      (double)sx, (double)sy, (double)sh,
                      (double)st.x_mm, (double)st.y_mm, (double)st.heading_deg);

        const int rc = Chassis_Fallback_Run(&fb);
        if (rc == 0) {
            Map_NoteStationTarget(sid);
            send_arrived(0);
        } else if (rc == 2) {
            send_arrived(2);
        }
        break;
    }

    case 0x1A: { // GOTO_STATION [station_id u8][speed_u16] —— 只给站点 ID，路径由固件三层生成
        // 为什么只有站点 ID：设计约定"任务序列里不出现场地坐标"（A2.1）。core0 规划流水线
        // = Avoid（雷达点 → 5×5 节点序列，只回答"走哪条路"）→ Route（节点序列 → 折线腿
        // wp/end_h/speed）→ Path（C2/时间参数化/速度·航向窗口/tail/真实扫掠最终优化与复核）；
        // core1 命令任务只执行 Path 产出的腿（规范 §四：core0 后台规划、core1 实时运动域）。
        // len==5：ACK 先于阻塞动作（桥 CMD_TIMEOUT_S=1.5s 等不到整段移动）。
        if (len != 5) { link_ack(0); break; }
        const uint8_t sid = d[2];
        const uint16_t spd = link_read_u16(&d[3]);
        link_ack(1);

        // 站号只在正常到站后写、由 0x16 消费；本段若失败/中止，不能让旧站号残留。
        // 位姿重锚点唯一：0x16 成功时的站点绝对重锚（见 0x16 分支）；入口不再写 Map。
        Map_ClearStationTarget();

        // 规划输入：当前位姿（Map 唯一权威）+ 雷达点障碍（场地系，最多 16 条）。
        // 位姿只作规划输入，不进入控制环（动作仍按"方向+距离+航向"执行）。
        float sx = 0.0f, sy = 0.0f, sh = 0.0f;
        Map_Pose(&sx, &sy, &sh);
        avoid_obst_t obs[16];
        uint8_t n_obs = 0;
        const uint8_t n_radar = radar_obst_count();
        for (uint8_t i = 0; i < n_radar && n_obs < 16; ++i) {
            int32_t fx = 0, fy = 0;
            if (!radar_obst_get(i, &fx, &fy, NULL, NULL, NULL, NULL)) continue;
            obs[n_obs].x_mm = (float)fx;
            obs[n_obs].y_mm = (float)fy;
            ++n_obs;
        }
        // 只读诊断：把本拍实际送进规划的雷达障碍坐标打出来（不改行为，不 flush）。
        Serial.printf("[R] obs n=%u", (unsigned)n_obs);
        for (uint8_t i = 0; i < n_obs; ++i) {
            Serial.printf(" (%.0f,%.0f)", (double)obs[i].x_mm, (double)obs[i].y_mm);
        }
        Serial.printf("\n");

        // 规划在 core0 路由任务（Chassis_RouteTask，优先级 2）里算，执行在 core1 命令任务
        // （本函数）里跑；两任务互不抢占（规范 §四：core1 = 实时运动域，core0 = 后台规划域），
        // 所以这里**只读**测规划墙钟（micros 包围一次投递+取结果），不改任何行为/判据。
        chassis_path_plan_t plan;
        const uint32_t plan_t0_us = micros();
        const bool plan_ok = Chassis_RouteTask_Plan(sid, sx, sy, sh, obs, n_obs, spd, &plan);
        const float plan_ms = (float)(micros() - plan_t0_us) * 0.001f;
        if (!plan_ok || !plan.feasible) {
            // 规划不可行 = 如实上报（错误上报，不是安全门/兜底）：桥按失败中止本序列。
            // reason：1=入参 2=无航向窗口 3=扫掠越界 4=几何/圆角/G1 5=跟踪约束 6=可通行通道无解。
            Serial.printf("[R!] GOTO_STATION sid=%u 不可行 reason=%u plan_ms=%.2f"
                          "（起点 %.0f,%.0f,%.0f 障碍=%u）\n",
                          (unsigned)sid, (unsigned)plan.reason, (double)plan_ms,
                          (double)sx, (double)sy, (double)sh, (unsigned)n_obs);
            send_arrived(2);
            break;
        }
        // 只读诊断（不改行为）：plan_ms = 0x1A 规划墙钟（core0 任务 + 握手）；
        // margin = Path 扫掠判据最小余量（静态块 25mm/雷达点 75mm 已计入）；
        // min_static = 四个静态块物理最小间距（合规判据 ≥CHASSIS_PATH_STATIC_CLEAR_MM=25mm）。
        Serial.printf("[R] GOTO_STATION sid=%u legs=%u est=%.2fs len=%.0fmm margin=%.1fmm "
                      "min_static=%.1fmm plan_ms=%.2f\n",
                      (unsigned)sid, (unsigned)plan.n_leg, (double)plan.est_s,
                      (double)plan.total_len_mm, (double)plan.min_margin_mm,
                      (double)plan.min_static_margin_mm, (double)plan_ms);

        bool aborted = false;
        if (plan.n_leg == 0) {
            // 已在站内（Route 判据：距站点 ≤ROUTE_STATION_OK_MM）：没有腿可执行；只有航向残差时
            // 用既有绝对转向补到站航向（到站航向是契约，不是重新规划/兜底）。
            route_station_t st;
            if (Chassis_Route_Station(sid, &st) &&
                fabsf(Chassis_Path_Wrap180(sh - st.heading_deg)) > 0.5f) {
                if (!Chassis_TurnTo(st.heading_deg)) aborted = true;
            }
        }
        // 逐腿执行 Path 产出的腿：w0/w1/tail/速度/末航向全部来自 Path 最终优化结果，
        // 执行端用同一编译入口复现（同一份输入 ⇒ 同一条 C2 轨迹）。
        // 被 0x02 STOP 中止 → 不发 ARRIVED（桥按 STOP epoch 收尾）；rc=2 → ARRIVED(2)。
        for (uint8_t L = 0; L < plan.n_leg && !aborted; ++L) {
            const chassis_path_leg_t *leg = &plan.leg[L];
            if (leg->pure_turn) {
                // 纯转向腿（站端原地转）：Route 的**显式标志**（不是按点位距离猜）⇒ 直接调
                // Chassis_TurnTo(end_h)（实机验证过的阻塞转向动作）；不编译位移腿、不走 RunPathTo，
                // 位姿不动（|Δp| = 0）。turn=1 打进 [R] 行便于实机核对走的是哪条分支。
                float tx = 0.0f, ty = 0.0f, th = 0.0f;
                Map_Pose(&tx, &ty, &th);
                Serial.printf("[R] leg%u turn=1 end_h=%.1f est=%.2fs start=(%.0f,%.0f,%.1f)\n",
                              (unsigned)(L + 1), (double)leg->end_h_deg, (double)leg->est_s,
                              (double)tx, (double)ty, (double)th);
                const bool turn_ok = Chassis_TurnTo(leg->end_h_deg);
                float ex = 0.0f, ey = 0.0f, eh = 0.0f;
                Map_Pose(&ex, &ey, &eh);
                Serial.printf("[R] leg%u turn rc=%d end=(%.0f,%.0f,%.1f)\n",
                              (unsigned)(L + 1), turn_ok ? 0 : 2,
                              (double)ex, (double)ey, (double)eh);
                if (!turn_ok) aborted = true;   // STOP 中止 / IMU 停更：都不发 ARRIVED
                continue;
            }
            if (leg->n_wp < 2) { aborted = true; break; }   // 契约：位移腿不产 1 点腿
            {   // 只读诊断：腿参数 + 起点位姿（不改行为）
                float lx = 0.0f, ly = 0.0f, lh = 0.0f;
                Map_Pose(&lx, &ly, &lh);
                // G8 只读诊断：旋转窗口 45° 包络最小余量（mm）/窗口弧长/mm/ω 峰值（°/s）。
                Serial.printf("[R] leg%u n_wp=%u end_h=%.1f tail=%.0f w0=%.3f w1=%.3f spd=%u "
                              "win_s=%.2fmm win_len=%.0fmm wz=%.1f start=(%.0f,%.0f,%.1f)\n",
                              (unsigned)(L + 1), (unsigned)leg->n_wp,
                              (double)leg->end_h_deg, (double)leg->tail_mm,
                              (double)leg->w0, (double)leg->w1, (unsigned)leg->speed_mm_s,
                              (double)leg->win_s_min_mm, (double)leg->win_len_mm,
                              (double)leg->rot_w_pk_dps,
                              (double)lx, (double)ly, (double)lh);
            }
            const int rc = Chassis_RunPathTo(leg->wp, leg->n_wp, leg->speed_mm_s,
                                             leg->h_end_deg, leg->tail_mm, leg->w0, leg->w1);
            {   // 只读诊断：腿结束位姿 + 返回码（不改行为）
                float ex = 0.0f, ey = 0.0f, eh = 0.0f;
                Map_Pose(&ex, &ey, &eh);
                Serial.printf("[R] leg%u rc=%d end=(%.0f,%.0f,%.1f)\n",
                              (unsigned)(L + 1), rc, (double)ex, (double)ey, (double)eh);
            }
            if (rc != 0) aborted = true;   // 1=STOP 中止 / 2=无法执行：都不发 ARRIVED
        }
        if (aborted) break;
        // 正常到站：记录目标站号（隐式量测触发，无协议改动；0x16 成功后用它查标称位姿）。
        Map_NoteStationTarget(sid);
        send_arrived(0);
        break;
    }

    case 0x11: // IMU_GYRO_CALIB —— IWT603 官方陀螺校准（车必须完全静止）
        // 只改传感器零偏模型，不覆写航向基准/目标（它们只属于开机与 0x06 带航向事件）。
        // 校准后若要让航向与场地重新对齐，必须走 0x06 带航向的整机 odom 重置。
        link_ack(Imu_CalibrateGyro() ? 1 : 0);
        break;

    case 0x12: // SET_GYRO_SCALE [scale_i16 ×10000] —— 单值新格式（旧三参数废弃）
        if (len == 4) {
            const float scale = (float)link_read_i16(&d[2]) / 10000.0f;
            // 标度只改传感器积分模型，不覆写航向基准/目标；重新对齐仍走 0x06 带航向重置。
            Imu_SetScale(scale);
            Serial.printf("[I] GYRO SCALE = %.4f（RAM，复位回宏值）\n", (double)scale);
            app_send_gyro_scale_report();   // 立刻回读真值
            link_ack(1);
        } else link_ack(0);
        break;

    case 0x13: // SET_RADAR_DUTY [pct 0..100] —— 雷达 M_CTR 占空比（RAM）
        if (len == 3 && d[2] <= 100) {
            x3_lidar_set_duty(d[2]);
            Serial.printf("[X3] M_CTR duty=%u%%\n", (unsigned)d[2]);
            link_ack(1);
        } else link_ack(0);
        break;

    case 0x16: { // STATION_ALIGN [op] —— 站点视觉精定位闭环（结果 0x3B）
        const uint8_t op = (len >= 3) ? d[2] : 0xFF;
        if (op == 0 && len == 3) {
            link_ack(1);   // ACK 先于阻塞精定位；结果看 0x3B
            chassis_align_result_t res;
            Chassis_AlignRing(&res);
            // 站点绝对重锚（Lead/用户 2026-10-26 裁决）：0x16 成功 = 已视觉对准该站参考位姿，
            // 直接把 Map 位姿/odom 重播种到站点标称（等价旧 0x06 位置重锚语义，KF 同步 Reset）。
            // 为什么不用"KF 量测写回 Map"：每站残差会被带回、逐轮累计（实测 194~240mm/站）。
            // 航向基准不写（唯一写点仍是 Map_Init 与 0x06 带航向）；KF 只在站间做预测。
            const int meas_sid = Map_StationTarget();
            if (res.code == 0 && meas_sid >= 0) {
                route_station_t meas_st;
                if (Chassis_Route_Station((uint8_t)meas_sid, &meas_st)) {
                    Map_Calibrate(meas_st.x_mm, meas_st.y_mm);
                    Serial.printf("[M] 0x16 站点重锚 sid=%d z=(%.1f,%.1f)\n",
                                  meas_sid, (double)meas_st.x_mm, (double)meas_st.y_mm);
                } else {
                    Serial.printf("[M!] 0x16 站号 %d 无效（站点表查不到），不重锚\n", meas_sid);
                }
            } else if (res.code != 0) {
                // 精定位失败不重锚；同时清站号，避免后续误用该站目标（成功路径由 Map_Calibrate 清）。
                Map_ClearStationTarget();
                Serial.printf("[M!] 0x16 未成功 code=%u，不重锚（站号已清）\n", (unsigned)res.code);
            }
            app_send_align_report(res.code, res.iters,
                                          (int16_t)lroundf(res.du_px * 100.0f),
                                          (int16_t)lroundf(res.dv_px * 100.0f),
                                          (int16_t)lroundf(res.df0_mm * 10.0f),
                                          (int16_t)lroundf(res.dr0_mm * 10.0f));
        } else if (op == 1 && len == 8) {          // 调参 [param][f32 大端]
            link_ack(Chassis_AlignSetParam(d[3], link_read_f32(&d[4])) ? 1 : 0);
        } else if (op == 2 && len == 3) {          // 中止：STOP 标志已由 RX 任务置起
            link_ack(1);
            Chassis_ClearStopRequest();            // 中止请求已消费：清标志，后续命令正常执行
        } else link_ack(0);
        break;
    }

    case 0x17: { // STATION_HEADING [target_heading_cdeg_i16] —— 站点三环线航向量测
        // 前置：arm action=8（三环批量定位）已完成，三环已验证位姿在 getring 环表里。
        // 流程：读三环臂系坐标 → 线角/质量校验 → 航向误差 e → KF heading 量测 → 复用 0x3E 上报。
        // 纯量测：不动车、不写航向基准（基准唯一写点是 0x06 带航向）；物理纠偏由桥发 0x08 TURN_TO。
        // 只做一次（不迭代）；环不足/量测不合格/线退化就如实回 ARRIVED(2)，不量测。
        // len==4：[target]；len==6：[target][ref_psi_cdeg] = 顺便把参考线角标定为该值（RAM）。
        // 为什么需要能写：参考线角是"臂系安装常数 + 站点朝向"的一次性基准，只能在车按站点
        // 摆正时测一次；写进 RAM 后每次重锚都做绝对订正（宏里是初值，复位回宏值）。
        if (len != 4 && len != 6) { link_ack(0); break; }
        const float target_deg = (float)link_read_i16(&d[2]) / 100.0f;
        if (len == 6) {
            Station_Heading_SetRef(&s_station_heading,
                                   (float)link_read_i16(&d[4]) / 100.0f);
            Serial.printf("[ST] 参考线角标定 = %.2f°（RAM）\n",
                          (double)s_station_heading.ref_psi_deg);
        }
        link_ack(1);
        float px[3], py[3];
        const uint8_t n = read_ring_points(px, py);
        if (n < 3) {
            Serial.printf("[ST!] 三环定位不足：%u/3（不量测）\n", (unsigned)n);
            send_arrived(2);
            break;
        }
        float psi = 0.0f, p32 = 0.0f, p21 = 0.0f, coll = 0.0f;
        if (!Station_Heading_Line(px, py, &psi, &p32, &p21, &coll)) {
            Serial.println("[ST!] 三环线退化（不量测）");
            send_arrived(2);
            break;
        }
        if (fabsf(p32 - ARM_RING_PITCH_MM) > STATION_HEADING_PITCH_TOL_MM ||
            fabsf(p21 - ARM_RING_PITCH_MM) > STATION_HEADING_PITCH_TOL_MM ||
            coll > STATION_HEADING_COLLINEAR_TOL_MM) {
            Serial.printf("[ST!] 三环量测不合格 p32=%.1f p21=%.1f coll=%.1f（不量测）\n",
                          (double)p32, (double)p21, (double)coll);
            send_arrived(2);
            break;
        }
        const float e_deg = Station_Heading_Error(&s_station_heading, psi);
        const float h_true = Chassis_Wrap180(target_deg + e_deg);
        Map_NoteStationHeading(h_true);          // 0x17 的唯一职责：KF 航向量测
        // 量测结果上报（复用 0x3E：dpsi:=e、dx/dy:=环心距、rmse:=共线残差；flags bit1 = 0x17 来源）。
        // **不写航向基准、不动车**：基准唯一写点是 0x06 带航向（整机 odom 重置），物理纠偏
        // 由桥在声明之后发 0x08 TURN_TO —— 见 docs/KF航向量测口径决策.md 方案 A。
        app_send_turnmeas_report((int16_t)lroundf(e_deg * 100.0f),
                                 (int16_t)lroundf(p32 * 10.0f),
                                 (int16_t)lroundf(p21 * 10.0f),
                                 (int16_t)lroundf(coll * 10.0f),
                                 0x03);   // bit0=量测有效 bit1=来源 0x17
        Serial.printf("[ST] psi=%.2f ref=%.2f e=%.2f h_true=%.2f target=%.2f（纯量测）\n",
                      (double)psi, (double)s_station_heading.ref_psi_deg,
                      (double)e_deg, (double)h_true, (double)target_deg);
        send_arrived(0);   // 量测完成（reason=0）：不动车、不改基准
        break;
    }

    case 0x18: { // STATION_TURNMEAS [op] —— 转向误差标定：建参考 / 量测
        // 前置：arm action=8（三环批量定位）已完成，三环已验证位姿在固件里。
        //   op=0：把当前三环点集连同 IMU/轮速/地图航向一起记为参考（一次实验一次）；
        //   op=1：量测相对参考的刚体变换 → 0x3E + [TE] 日志 + 航向 NEES。
        // **只量测不动车、不改位姿**；实验期不得发 0x06（重播种会重置 KF 与轮速航向基准）。
        if (len != 3) { link_ack(0); break; }
        const uint8_t op = d[2];
        float px[3], py[3];
        const uint8_t n = read_ring_points(px, py);
        if (n < 3) {
            Serial.printf("[TE!] 三环不足 %u/3（op=%u）\n", (unsigned)n, (unsigned)op);
            link_ack(0);
            break;
        }
        if (op == 0) {
            const bool ok = Station_Error_Capture(&s_station_err_ref, px, py);
            s_err_ref_yaw_imu = Imu_YawRad();
            s_err_ref_yaw_enc = Mecanum_EncYawRad();
            s_err_ref_heading = Map_HeadingDeg();
            Serial.printf("[TE] 参考点集 %s：环=(%.1f,%.1f)(%.1f,%.1f)(%.1f,%.1f) "
                          "yaw_imu=%.2f° yaw_enc=%.2f° h=%.2f°\n",
                          ok ? "建立" : "失败",
                          (double)px[0], (double)py[0], (double)px[1], (double)py[1],
                          (double)px[2], (double)py[2],
                          (double)(s_err_ref_yaw_imu * 57.29578f),
                          (double)(s_err_ref_yaw_enc * 57.29578f),
                          (double)s_err_ref_heading);
            link_ack(ok ? 1 : 0);
            break;
        }
        if (op == 1) {
            float dpsi = 0.0f, dx = 0.0f, dy = 0.0f, rmse = 0.0f;
            const bool ok = Station_Error_Delta(&s_station_err_ref, px, py,
                                                &dpsi, &dx, &dy, &rmse);
            const float dpsi_imu = (Imu_YawRad() - s_err_ref_yaw_imu) * 57.29578f;
            const float dpsi_enc = (Mecanum_EncYawRad() - s_err_ref_yaw_enc) * 57.29578f;
            // 真值航向（场地视觉角）= 参考 Map 航向 − 实测逆时针转角
            const float h_true = Chassis_Wrap180(s_err_ref_heading - dpsi);
            const float nees_h = Map_KF_HeadingNeES(h_true);
            float kx = 0.0f, ky = 0.0f, kh = 0.0f;
            Map_Pose(&kx, &ky, &kh);
            float kf_h = 0.0f, kf_b = 0.0f;
            Map_KF_HeadingEstimate(&kf_h, &kf_b);
            app_send_turnmeas_report((int16_t)lroundf(dpsi * 100.0f),
                                     (int16_t)lroundf(dx * 10.0f),
                                     (int16_t)lroundf(dy * 10.0f),
                                     (int16_t)lroundf(rmse * 10.0f),
                                     ok ? 0x01u : 0x00u);
            Serial.printf("[TE] dpsi_arm=%.2f dpsi_imu=%.2f dpsi_enc=%.2f "
                          "dx=%.1f dy=%.1f rmse=%.1f | map=(%.1f,%.1f,%.2f) "
                          "kf_h=%.2f kf_b=%.4f h_true=%.2f nees_h=%.2f\n",
                          (double)dpsi, (double)dpsi_imu, (double)dpsi_enc,
                          (double)dx, (double)dy, (double)rmse,
                          (double)kx, (double)ky, (double)kh,
                          (double)kf_h, (double)kf_b,
                          (double)h_true, (double)nees_h);
            link_ack(ok ? 1 : 0);
            break;
        }
        link_ack(0);
        break;
    }

    default:
        // 机械臂/舵机命令（0x20/0x21/0x23/0x24/0x25/0x26/0x27/0x2A/0x2B/
        // 0x2E/0x2F/0x37/0x38/0x3A）：arm_cmd 内部回 ACK；其余未知命令回 0。
        if (!arm_cmd_handle(d, len)) link_ack(0);
        break;
    }
}

// ── USB RX 任务：收字节 → 成帧 → 队列（唯一读 Serial 输入的任务）──────
static void usb_rx_task(void *) {
    static link_parser_t usb_p = LINK_PARSER_INIT;
    usb_p.last_byte_ms = millis();
    for (;;) {
        while (Serial.available()) link_feed(&usb_p, (uint8_t)Serial.read());
        link_parser_timeout(&usb_p);   // 半帧超时复位（解析器单写者=本任务）
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

// 完整命令帧回调（USB RX 任务上下文）：只做两件事——打断标志、入队。
static void on_usb_frame(const uint8_t *payload, uint8_t len) {
    if (len >= 2 && payload[0] == 0xFE) {
        if (payload[1] == 0x02 && len == 2) {
            Chassis_RequestStop();      // 0x02 STOP：≤2ms 内打断正在执行的阻塞动作
            arm_request_stop();         // 臂侧阻塞动作同时效退出（臂等待循环每拍查）
        } else if (payload[1] == 0x16 && len == 3 && payload[2] == 2) {
            Chassis_RequestStop();      // 0x16 op=2：中止精定位
        }
    }
    cmd_push(payload, len);
}

// ── 状态帧任务：0x05 / 0x0B / CAN 总线恢复 ─────────────────────────────
// 放在独立任务里而不是 loop：命令任务执行阻塞动作时它们也要照常发。
static void status_task(void *) {
    uint32_t tick = 0;
    uint32_t last_gyro_ms = 0;
    uint32_t last_link_ms = 0;
    uint32_t last_crc_err = 0;
    // 20ms 一拍 → STATUS_PERIOD_MS 一帧（除零保护：周期配置 <20ms 时按 20ms 发）。
    const uint32_t status_ticks = (STATUS_PERIOD_MS / 20) > 0 ? (STATUS_PERIOD_MS / 20) : 1;
    for (;;) {
        // TWAI BUS-OFF 不会自己恢复：非阻塞推进恢复状态机（20ms 与旧 loop 同节拍）。
        if (!can_check_and_recover()) {
            static uint32_t last_log_ms = 0;
            if (millis() - last_log_ms >= 1000) {
                last_log_ms = millis();
                Serial.println("[Z] CAN bus not operational（恢复中）");
            }
        }
        if (++tick >= status_ticks) {
            tick = 0;
            app_send_status();          // 0x05 状态帧
        }
        if (millis() - last_gyro_ms >= 5000) {
            last_gyro_ms = millis();
            app_send_gyro_scale_report();   // 0x0B：开机帧常丢，5s 补发真值
        }
        // USB 帧完整性：CRC 失败只计数丢帧，5s 内出现过才打一行（降频日志）——
        // 频繁刷屏会挤掉真正要看的事件行，而"链路在丢帧"这件事必须留痕。
        if (millis() - last_link_ms >= 5000) {
            last_link_ms = millis();
            const uint32_t errs = link_stats()->crc_err + link_stats()->bad_len;
            if (errs != last_crc_err) {
                Serial.printf("[L] USB 帧校验失败 %lu 帧（CRC %lu / 非法 len %lu，累计 %lu）：整帧丢弃，未当命令执行\n",
                              (unsigned long)(errs - last_crc_err),
                              (unsigned long)link_stats()->crc_err,
                              (unsigned long)link_stats()->bad_len,
                              (unsigned long)errs);
                last_crc_err = errs;
            }
        }
        app_send_attitude_report();   // 0x3D 姿态原始观测：与状态帧同拍（姿态通道要有时间序列）
        arm_cam_tick();   // 臂端相机链路统计（内部 1Hz 限流）：放本任务，命令任务阻塞时也跑
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

// ── 雷达任务：不占命令任务（阻塞动作期间障碍物照常更新）────────────────
static void radar_task(void *) {
    for (;;) {
        radar_obst_tick();   // 内部按 RADAR_OBST_PERIOD_MS 节流、按雷达整圈 seq 去重
        x3_lidar_tick();
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

// ── CAN：底层收帧 → ZDT 事件 → 四轮位置缓存 / 臂轴状态 ────────────────
static void on_can_rx(uint32_t can_id, const uint8_t *data, uint8_t len, bool ext) {
    zdt_handle_can_rx(can_id, data, len, ext);
}

// ── setup：初始化顺序即依赖顺序 ───────────────────────────────────────
void setup() {
    Serial.begin(USB_BAUD_RATE);
    delay(1500);   // USB CDC 枚举/桥重连窗口（与旧固件一致）
    Serial.println("\n=== ESP32 Chassis Controller ===");

    // 1) CAN + 事件路由（四轮与臂共用总线；必须在 StepMotor/arm 之前）
    //    app_zdt_event = 0x36 位置应答 → StepMotor/臂域 + 串口诊断（app/zdt_events）。
    zdt_set_event_callback(app_zdt_event);
    if (can_init(CAN_TX_PIN, CAN_RX_PIN, CAN_BAUD_KBPS)) {
        can_set_rx_callback(on_can_rx);
        can_start_rx_task();
        Serial.println("[C] CAN OK @500K");
    } else {
        Serial.println("[C] CAN init FAIL");
    }

    // 2) 驱动层：四轮执行器/里程计 → IMU 航向。
    // 顺序即"零偏窗的现场"：Mecanum_Init 内部 StepMotor_Enable(true)（四轮使能 = 电气状态变化），
    // 必须先于 Imu_Init 的开机零偏窗，否则窗横跨使能时刻，均值是两状态的混合（实测开机零偏
    // 在 −0.0042~−0.0625 dps 之间散，正好 1 LSB=3.66°/min ⇒ 漂移在 0.05~3.5°/min 抽签）。
    StepMotor_Init();
    Serial.println(Mecanum_Init() ? "[M] Mecanum OK" : "[M] Mecanum init FAIL");
    Serial.println(Imu_Init() ? "[I] IMU OK" : "[I] IMU init FAIL");

    // 3) 定位层：播种启停区1/朝西 + 启动 20ms 位姿积分任务
    Map_Init();
    Station_Heading_Init(&s_station_heading);   // 三环航向参考角：装 STATION_HEADING_REF_PSI_DEG 常量
    Station_Error_Init(&s_station_err_ref);     // 转向误差参考点集（0x18 op=0 建立）

    // 4) 运动层：启动 2ms 控制任务（依赖 Mecanum/StepMotor/Imu/Map）
    Chassis_Init();

    // 4b) 站间规划任务（core0）：0x1A 要用。必须在命令链路前起好——
    //     Chassis_RouteTask_Plan 只投递/取结果，任务没起来就如实返回失败（不在 core1 偷算）。
    Serial.println(Chassis_RouteTask_Start() ? "[R] Route task OK (core0)"
                                             : "[R] Route task init FAIL");

    // 5) 上位机链路：完整帧回调（USB RX 任务启动后才会进来）
    link_set_cmd_handler(on_usb_frame);

    // 6) 雷达（UART2 收流 + M_CTR PWM）
    if (!x3_lidar_init()) Serial.println("[X3] !! UART init FAIL");

    // 7) 操纵域：舵机 4 路 → 雷达收放 → 臂（arm_cmd 注册 0x29/0x30 回调）
    Serial.println(servo_init() ? "[S] Servo x4 OK" : "[S] Servo init FAIL");
    Serial.println(mast_init() ? "[S] MAST OK" : "[S] MAST init FAIL");
    Serial.println(arm_cmd_init() ? "[A] arm init OK" : "[A] arm init FAIL");

    // 8) 臂端相机链路（UART0 = GPIO43/44）
    const bool arm_cam_ok = arm_link_init();
    arm_cam_init();
    Serial.println(arm_cam_ok ? "[AC] ArmCam UART0 OK" : "[AC] ArmCam init FAIL");

    // 9) 两个独立任务：USB 收帧、状态帧（命令任务 = loop 本身）
    xTaskCreate(usb_rx_task, "usb_rx", 4096, NULL, 4, NULL);
    xTaskCreate(status_task, "status", 3072, NULL, 2, NULL);
    xTaskCreate(radar_task, "radar", 4096, NULL, 2, NULL);

    // 固件身份行：烧录后先核对这一行，再谈任何实机结论。
    Serial.println("[M] FW build 2026-10-23 chassis_plus rewrite=linear-actions "
                   "map=field-pose cmdq=16 path=0x0C kf=on stn=0x17 turnmeas=0x18 imu=bias2");
    Serial.println("Ready.");

    app_send_boot_report();   // 0x0A + 0x0B 真值回读
}

// ── loop() = 命令任务：出队 → 执行；空闲时推进旧 loop 的周期项 ─────────
void loop() {
    cmd_item_t cmd;
    if (cmd_pop(&cmd)) {
        handle_command(&cmd);   // 可能阻塞数秒；STOP 由 USB RX 任务打断
        return;
    }

    // 空闲周期项只剩"上电启动动作"（一次性自动校准）。臂的控制拍在 ctrl 的独立
    // 任务里跑，臂的定位/取放编排在命令任务的阻塞动作里推进——loop 不再有周期控制。
    arm_boot_service();
    delay(1);
}