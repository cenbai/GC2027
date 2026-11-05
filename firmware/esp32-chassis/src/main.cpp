#include <Arduino.h>
#include <math.h>
#include <string.h>

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "can.h"
#include "zdt_motor.h"

#include "chassis/Chassis.h"
#include "chassis/Chassis_Config.h"
#include "chassis/Chassis_Stations.h"  // 站点表（站号 → 标称位姿 + has_ring）
#include "chassis/Chassis_Fallback.h"  // 0x1B 保底跑图：Avoid 通道 → TURN_TO/MOVE_TO
#include "chassis/Imu.h"
#include "chassis/Map.h"
#include "chassis/Mecanum.h"
#include "chassis/StepMotor.h"
#include "chassis/Chassis_Correct.h"  // 站点事务：0x16/0x17 量测核 + 0x1B 到站锚定
#include "est/Station_Error.h"     // 站点点集刚体拟合（0x18 转向误差量测）
#include "config/manip.h"          // ARM_RING_PITCH_MM（三环环心距，唯一来源）

#include "link/link.h"
#include "link/arm_cam.h"
#include "link/arm_link.h"

#include "app/breadcrumb.h"   // 复位面包屑（RTC 保留）
#include "app/cmd.h"          // 命令域：唯一命令入口 + 排队 + 流水账
#include "app/pins.h"
#include "app/chassis_events.h"
#include "app/zdt_events.h"
#include "devices/servo/servo.h"
#include "devices/tjc_hmi/tjc_hmi.h"
#include "devices/x3_lidar/x3_lidar.h"
#include "manip/arm/arm.h"
#include "manip/arm/arm_cmd.h"
#include "manip/arm/task/task.h"   // 0x20 action 码与结果码（0x29 唯一口径）
#include "manip/mast.h"
#include "radar_obst.h"
#include "chassis/Chassis_Avoid_Radar.h"  // 雷达唯一消费点（Avoid 适配层）

// ── 站间直行选路的两个入参换算（口径见 Chassis_Avoid.h / Chassis_Stations.h）──
// 航向 → 车头轴：|cos| >= |sin| ⇒ 轴 x（0/180），否则轴 y（90/270）。
static uint8_t axis_of_heading(float deg) {
    const float r = deg * 0.017453292519943295f;
    return (fabsf(cosf(r)) >= fabsf(sinf(r))) ? AVOID_AXIS_X : AVOID_AXIS_Y;
}

// 站点表 no_spin 的站 → 其所在 3×3 节点禁止换轴（原料/暂存：站上不得原地转）。
static uint16_t station_no_turn_mask(void) {
    uint16_t mask = 0;
    for (uint8_t i = 0; i < (uint8_t)ROUTE_ST_COUNT; ++i) {
        route_station_t s;
        if (!Chassis_Station_Get(i, &s) || !s.no_spin) continue;
        uint8_t node = 0;
        if (Chassis_Avoid_NearestNode(s.x_mm, s.y_mm, &node)) mask |= (uint16_t)(1u << node);
    }
    return mask;
}

// ══ 组合根：初始化 + 命令队列/分发 + 阻塞动作调用 ══════════════════════════
// 不含任何控制逻辑：控制拍在 chassis/、驱动刷新在 StepMotor/、位姿积分在 Map。
//
// 任务模型（docs/底盘固件架构与编码规范.md §四）：
//   · loop()＝命令任务（Arduino 主任务，优先级 1）：出队 → ACK → 执行一条命令。
//     一次一条、串行执行本身就是互斥，不需要任何锁。单条动作可阻塞数秒
//     （平移/转向/站点精定位/整段站点事务），期间控制拍照常运行。
//   · USB RX 任务（4）：只读 Serial → 成帧 → 压入 16 深环形队列；
//     0x02 STOP / 0x16 op=2 额外置 STOP 标志——这是打断阻塞动作的唯一出口
//     （用户显式命令，不是安全网）。只有本任务读 Serial 输入。
//   · 状态帧任务（2）：100ms 0x05、5s 0x0B 真值、20ms CAN 总线恢复。
//   · 2ms 控制 / 10ms 四轮刷新 / 20ms 里程计在各自模块的内部任务里，
//     命令任务阻塞数秒期间照常运行。
//
// 命令分发（handle_command 的 switch(d[1])）：0x01/0x04 车体系相对动作、0x02 STOP、
// 0x03 ENABLE、0x06 重播种、0x07/0x08 场地系点到点/转向、0x11/0x12/0x13/0x16
// 设备与标定、0x1B FALLBACK_GOTO_STATION 保底到站（先 ACK 后执行；被 0x02 STOP
// 中止不发 ARRIVED）；其余 0x20+ 机械臂/舵机命令交给 arm_cmd_handle（其内部回 ACK）。
// 航向链路（唯一规则，见 Chassis.h/Imu.h/Map.h）：IMU yaw 只在开机归零；Map 航向基准
// 只在开机、0x06 带航向（整机 odom 重置）、站点事务（按量测真值）三处写；航向目标由命令
// 给出（0x04/0x08/0x06 带航向传命令值）；动作、停车、0x11/0x12 都不重取实测、不重锚。
// 命令/上报字节布局权威：firmware/maixcam-chassis/app/protocol.py。
// 帧完整性（见 link/link.h）：0xAA [len] [payload] [crc8]，len = payload + 1（含 CRC），
// CRC 覆盖 len 字节 + payload；上报帧 payload 定长 13B ⇒ 线上 16B；
// ACK = 0xAA 0x03 0x01 [status] [crc8]（5B）。CRC 不过的帧整帧丢弃，不交给命令分发。

#define USB_BAUD_RATE  115200   // USB CDC 唯一上位机链路（PC 烧录与桥分时插拔）
#define CAN_BAUD_KBPS  500      // ZDT 电机总线



// 转向误差标定状态（0x18）：参考点集 + 同一时刻的 IMU/轮速/地图航向快照。
// 为什么要快照：0x18 比的是"相对参考点的刚体变换"，IMU/轮速通道只有相对增量有意义；
// 0x06/0x17 会重置轮速航向累加器（Mecanum_ResetOdom），所以参考点必须在最后一次重锚之后建。
static station_err_ref_t s_station_err_ref;
static float s_err_ref_yaw_imu;
static float s_err_ref_yaw_enc;
static float s_err_ref_heading;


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

    // 内部一次性动作（不入 USB 协议表）：上电臂自动校准。
    // 走同一条串行通道 ⇒ 与桥命令不会并发碰臂，且在 [Q] 流水账里可见。
    if (cmd->src == CMD_SRC_INTERNAL && d[1] == CMD_INTERNAL_ARM_BOOT) {
        arm_boot_service();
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
        Map_ClearStationTarget();   // 离开站点后"最近到站站号"不再成立（0x16 站点重锚触发用）
        Chassis_Correct_CancelDepart();   // 车动过 ⇒ 待离站纠正作废（环表只属那次停靠）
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
        Map_ClearStationTarget();   // 原地/相对动作后不再是 0x1B 到站态
        Chassis_Correct_CancelDepart();   // 车动过 ⇒ 待离站纠正作废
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
            Chassis_Avoid_RadarClear(); // 同上：Avoid 只增不减点集也是旧基准下的数值，必须作废
            Imu_BiasRestart();          // 0x06 车静止：重采软件零偏长窗（唯一权威；不写模块寄存器）
            // 校准 = 坐标系整体换了：上一停靠的"待离站纠正"与站号 latch 全部作废。
            // 漏这一步会让下一次 0x1B 入口先按旧环表/旧站号改写刚建立的坐标系，
            // 把"车在启停区2"算成"车在站4"，整段移动被规划成零位移（2026-11-04 实机）。
            Chassis_Correct_CancelDepart();
            Map_ClearStationTarget();
            link_ack(1);
        } else if (len == 14) {
            const float heading_deg = (float)link_read_i32(&d[10]) / 100.0f;
            Map_CalibrateHeading((float)link_read_i32(&d[2]), (float)link_read_i32(&d[6]),
                                 heading_deg);
            Chassis_SetHeading(heading_deg);  // odom 重置事件：目标=命令值（不取实测）
            Chassis_Stop();                   // 校准不驱动：零速 + 停航向环（目标保留）
            radar_obst_accum_clear();   // 场地系基准变了：多圈累积栅格作废
            Chassis_Avoid_RadarClear(); // 同上：Avoid 只增不减点集也是旧基准下的数值，必须作废
            Imu_BiasRestart();                // 0x06 车静止：重采软件零偏长窗（见 Imu.h）
            // 同两参数分支：校准后旧的待离站纠正/站号 latch 一律作废。
            Chassis_Correct_CancelDepart();
            Map_ClearStationTarget();
            link_ack(1);
        } else link_ack(0);
        break;

    case 0x07: { // MOVE_TO [x_i32][y_i32][speed_u16] —— 场地系点到点
        if (len != 12) { link_ack(0); break; }
        const int32_t tx_mm = link_read_i32(&d[2]);
        const int32_t ty_mm = link_read_i32(&d[6]);
        const uint16_t speed = link_read_u16(&d[10]);
        link_ack(1);
        Map_ClearStationTarget();   // 自由移动后不再是 0x1B 到站态
        Chassis_Correct_CancelDepart();   // 车动过 ⇒ 待离站纠正作废
        if (Chassis_MoveTo(tx_mm, ty_mm, speed)) send_arrived(0);
        break;
    }

    case 0x08: { // TURN_TO [heading_c_i32 0.01°] —— 场地系绝对航向
        if (len != 6) { link_ack(0); break; }
        const int32_t target_c = link_read_i32(&d[2]);
        link_ack(1);
        Map_ClearStationTarget();   // 转向后不再是 0x1B 到站态
        Chassis_Correct_CancelDepart();   // 车动过 ⇒ 待离站纠正作废
        if (Chassis_TurnTo((float)target_c / 100.0f)) send_arrived(1);
        break;
    }

    case 0x1B: { // FALLBACK_GOTO_STATION [station_id u8][speed_u16] —— 保底：固定走廊路网 → 节点转向 + 轴向直行/倒车
        // 本层不做几何、不选路：走哪条路只由 Avoid 的节点序列决定（雷达点的唯一消费者也是 Avoid），
        // 这里只把站点表里的到站位姿/航向翻成「节点转向 + 沿车头轴正/倒直行」，几何见 Chassis_Fallback.h。
        if (len != 5) { link_ack(0); break; }
        const uint8_t sid = d[2];
        const uint16_t spd = link_read_u16(&d[3]);
        link_ack(1);
        // 离站纠正：上一站（有真值的站）的航向在本站动作结束后才纠（环位姿有效期边界）。
        // 桥只发站号；纠正在站位上完成后再规划本段，不把本站航向偏差带进下一段。
        if (!Chassis_Correct_StationDepart()) { send_arrived(2); break; }

        route_station_t st;
        if (!Chassis_Station_Get(sid, &st)) { send_arrived(2); break; }
        Map_ClearStationTarget();

        float sx = 0.0f, sy = 0.0f, sh = 0.0f;
        Map_Pose(&sx, &sy, &sh);
        // 站内到位位移 + 位置重锚（用户 2026-11-06 裁决）：起点不在节点上（启停区出入口 283mm 斜行、
        // 原料区工作位 100mm 横移）⇒ 先按固定位移走到首节点，再把位置/odom 硬重锚到该节点
        // （等价 0x06 两参数：只锚位置、重置 odom，航向基准不动），把这段位移攒下的里程计偏差一次抵掉。
        // 不需要标定值：物理偏差可接受（实测 5mm 级），偏大的是里程计，重锚直接丢弃它。
        {
            uint8_t n0 = 0;
            if (Chassis_Avoid_NearestNode(sx, sy, &n0)) {
                float ex = 0.0f, ey = 0.0f;
                Chassis_Avoid_NodeXY(n0, &ex, &ey);
                if (hypotf(ex - sx, ey - sy) > CHASSIS_FB_NODE_SNAP_MM) {
                    Serial.printf("[F] sid=%u 站内到位位移 → (%.0f,%.0f)（保持航向 %.1f）\n",
                                  (unsigned)sid, (double)ex, (double)ey, (double)sh);
                    if (!Chassis_MoveTo((int32_t)lroundf(ex), (int32_t)lroundf(ey), spd)) {
                        Serial.printf("[F!] FALLBACK sid=%u 站内到位位移被中止\n", (unsigned)sid);
                        send_arrived(2);
                        break;
                    }
                    Map_Calibrate(ex, ey);   // 出站后重锚：只锚位置 + 重置 odom（航向基准不动）
                    Map_Pose(&sx, &sy, &sh);
                    Serial.printf("[F] sid=%u 出站重锚 → (%.1f,%.1f) 航向 %.1f\n",
                                  (unsigned)sid, (double)sx, (double)sy, (double)sh);
                }
            }
        }
        chassis_fb_plan_t fb;
        memset(&fb, 0, sizeof(fb));
        // 走哪条路由 Avoid 决定（雷达点也只有 Avoid 消费）：先拍一次点快照，再要一条节点序列。
        // 本层不选路、不碰雷达点、不做几何。
        Chassis_Avoid_RadarCapture();
        uint8_t n_start = 0, n_goal = 0;
        avoid_route_t seq;
        memset(&seq, 0, sizeof(seq));
        bool planned = false;
        avoid_route_req_t req;
        memset(&req, 0, sizeof(req));
        if (Chassis_Avoid_NearestNode(sx, sy, &n_start) &&
            Chassis_Avoid_NearestNode(st.x_mm, st.y_mm, &n_goal)) {
            // 站间"全量直行"：车头必须沿行进轴（正/倒都算直行）⇒ 选路带起点车头轴、到站航向轴；
            // 原料/暂存站（站点表 no_spin）所在节点禁止换轴（站上不得原地转）。
            // 停靠位不在节点上的站（启停区出入口要先走一段站内支路）允许在末节点转向：
            // 最后一段不必沿站定航向轴进入，展开端在末节点转到站定航向后才走支路。
            float gnx = 0.0f, gny = 0.0f;
            const bool goal_on_node = Chassis_Avoid_NodeXY(n_goal, &gnx, &gny) &&
                                      hypotf(st.x_mm - gnx, st.y_mm - gny) <= CHASSIS_FB_NODE_SNAP_MM;
            req.start_node   = n_start;
            req.start_axis   = axis_of_heading(sh);
            req.goal_node    = n_goal;
            req.goal_axis    = axis_of_heading(st.heading_deg);
            req.goal_axis_free = goal_on_node ? 0u : 1u;
            req.no_turn_mask = station_no_turn_mask();
            planned = Chassis_Avoid_PlanRouteRadar(&req, &seq);
            if (!planned) {
                // 复议一次：并集（含历史点）判不可行时，用当前雷达画面重算。
                // 静态场地里当前画面才是真值；并集里的点可能来自别的视角或已不在视野内，
                // 若只因它们把走廊判死就中止，整趟任务会白跑（2026-11-03 实机：回程被判
                // reason=4，而当时雷达发布表是空的）。发布表为空则不复议（K6：不能用空表当
                // "无障碍"）。
                const uint8_t reason_mem = seq.reason;
                if (Chassis_Avoid_RadarRebuildFromBatch()) {
                    Serial.printf("[F] FALLBACK sid=%u 并集判不可行 reason=%u ⇒ 按当前雷达画面复议"
                                  "（并集点已作废，batch=%u）\n",
                                  (unsigned)sid, (unsigned)reason_mem,
                                  (unsigned)Chassis_Avoid_RadarBatchCount());
                    memset(&seq, 0, sizeof(seq));
                    planned = Chassis_Avoid_PlanRouteRadar(&req, &seq);
                } else {
                    seq.reason = reason_mem;
                }
            }
        }
        if (!planned) {
            Serial.printf("[F!] FALLBACK sid=%u 节点序列不可行 reason=%u start_n=%u goal_n=%u"
                          " obs=%u batch=%u（起点 %.1f,%.1f,%.1f）\n",
                          (unsigned)sid, (unsigned)seq.reason, (unsigned)n_start, (unsigned)n_goal,
                          (unsigned)Chassis_Avoid_RadarCount(),
                          (unsigned)Chassis_Avoid_RadarBatchCount(),
                          (double)sx, (double)sy, (double)sh);
            send_arrived(2);   // 两条以上走廊被封 = 真的不可行，如实上报
            break;
        }
        if (!Chassis_Fallback_Plan(sx, sy, sh, st.x_mm, st.y_mm, st.heading_deg, spd, &seq, &fb)) {
            Serial.printf("[F!] FALLBACK sid=%u 动作表展开失败 start=(%.1f,%.1f,%.1f)\n",
                          (unsigned)sid, (double)sx, (double)sy, (double)sh);
            send_arrived(2);
            break;
        }
        // obs = 进入 Avoid 的规划集点数（只增不减并集）；batch = 本次雷达发布表原始点数。
        // 两者不同说明去重/并集在起作用；obs=0 说明规划时"没有障碍信息"（验收必须能一眼看出）。
        // ax= 起点车头轴/到站航向轴（0=x, 1=y）；turns= 本段计划里的节点转向次数。
        uint8_t turns = 0;
        for (uint8_t i = 0; i < fb.n_action; ++i) {
            if (fb.action[i].type == CHASSIS_FB_TURN) ++turns;
        }
        Serial.printf("[F] FALLBACK sid=%u acts=%u turns=%u nodes=%u obs=%u batch=%u"
                      " start=(%.1f,%.1f,%.1f) ax=%u goal=(%.1f,%.1f,%.1f) ax=%u seq=",
                      (unsigned)sid, (unsigned)fb.n_action, (unsigned)turns, (unsigned)seq.n,
                      (unsigned)Chassis_Avoid_RadarCount(), (unsigned)Chassis_Avoid_RadarBatchCount(),
                      (double)sx, (double)sy, (double)sh, (unsigned)req.start_axis,
                      (double)st.x_mm, (double)st.y_mm, (double)st.heading_deg,
                      (unsigned)req.goal_axis);
        if (req.goal_axis_free) Serial.printf("[F] sid=%u 停靠位不在节点上：末节点允许转向\n", (unsigned)sid);
        for (uint8_t i = 0; i < seq.n; ++i) Serial.printf("%u%s", (unsigned)seq.node[i],
                                                          (i + 1u < seq.n) ? "->" : "\n");
        // 动作表回显：T=原地转向(绝对航向) / M=轴向直行(正或倒由车头与目标的方向决定)。
        Serial.printf("[F] plan sid=%u:", (unsigned)sid);
        for (uint8_t i = 0; i < fb.n_action; ++i) {
            const chassis_fb_action_t *a = &fb.action[i];
            if (a->type == CHASSIS_FB_TURN) {
                Serial.printf(" T%.0f", (double)a->heading_deg);
            } else {
                Serial.printf(" M(%ld,%ld)", (long)lroundf(a->x_mm), (long)lroundf(a->y_mm));
            }
        }
        Serial.println();

        const int rc = Chassis_Fallback_Run(&fb);
        if (rc == 0) {
            // 到站 = 走到 + 一次到站纠偏（有真值才纠位置/航向）；纠完才 ARRIVED。
            chassis_align_result_t arr_align;
            if (Chassis_Correct_StationArrive(sid, &arr_align)) {
                // 到站段内部那次 0x16 的结果按 0x3B 上报（否则桥只能看见"到站了"，
            // 看不到这一程走偏多少被纠回来；与 0x16 命令路径同一帧格式）。
                if (arr_align.code != 0xFF) {
                    app_send_align_report(arr_align.code, arr_align.iters,
                                          (int16_t)lroundf(arr_align.du_px * 100.0f),
                                          (int16_t)lroundf(arr_align.dv_px * 100.0f),
                                          (int16_t)lroundf(arr_align.df0_mm * 10.0f),
                                          (int16_t)lroundf(arr_align.dr0_mm * 10.0f));
                }
                // 站内工作位（原料区）：到站位姿**不变**，到站事务做完后再走一段站内到位位移（不受站间直行口径约束）。
                // 与"启停区出入"同一实现口径 —— 离站不额外发动作，Fallback 的起点吸附支路
                // 会从工作位自动走回首节点（本站点就在节点上）。工作位只允许与站点同 x 或同 y。
                if (st.has_work) {
                    const int32_t wx = (int32_t)lroundf(st.work_x_mm);
                    const int32_t wy = (int32_t)lroundf(st.work_y_mm);
                    Serial.printf("[F] sid=%u 站内工作位 → (%ld,%ld)\n",
                                  (unsigned)sid, (long)wx, (long)wy);
                    if (!Chassis_MoveTo(wx, wy, spd)) {
                        Serial.printf("[F!] FALLBACK sid=%u 站内工作位移动被中止\n", (unsigned)sid);
                        send_arrived(2);
                        break;
                    }
                    // 车已不在"到站位姿"：清掉 0x16 的站点 latch，避免之后按站点标称重播种。
                    Map_ClearStationTarget();
                }
                send_arrived(0);
            } else {
                Serial.printf("[F!] FALLBACK sid=%u 到站纠偏失败（未纠回正确位姿）\n",
                              (unsigned)sid);
                send_arrived(2);
            }
        } else if (rc == 2) {
            send_arrived(2);
        } else {
            // rc==1：STOP 或传感器停更中止了这一段。必须回事件：桥的 _wait_arrival
            // 不设超时（站点级移动只等 ARRIVED/执行上下文失效），不发就会永久等待。
            Serial.printf("[F!] FALLBACK sid=%u 执行中止（STOP/传感器无数据）\n", (unsigned)sid);
            send_arrived(2);
        }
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

    case 0x42: // CHASSIS_MOTOR_PID [op][...] —— ZDT 驱动内部速度环 PID
        if (len == 3 && d[2] == 1) {
            link_ack(1);
            for (uint8_t a = 1; a <= 4; ++a) zdt_read_pid((zdt_addr_t)a);
            Serial.println("[Z] PID 读回已请求（四轮，0x21）");
        } else if (len == 15 && d[2] == 0) {
            // op=0 四轮统一写并**落盘**（驱动器自存：save=true，断电保持）：
            // [kp u32][ki u32][kd u32]（大端）
            const uint32_t kp = ((uint32_t)d[3] << 24) | ((uint32_t)d[4] << 16) | ((uint32_t)d[5] << 8) | d[6];
            const uint32_t ki = ((uint32_t)d[7] << 24) | ((uint32_t)d[8] << 16) | ((uint32_t)d[9] << 8) | d[10];
            const uint32_t kd = ((uint32_t)d[11] << 24) | ((uint32_t)d[12] << 16) | ((uint32_t)d[13] << 8) | d[14];
            const zdt_emm_pid_t pid = {kp, ki, kd};
            link_ack(1);
            for (uint8_t a = 1; a <= 4; ++a) zdt_write_pid((zdt_addr_t)a, &pid, true);
            Serial.printf("[Z] PID write-all+save kp=%lu ki=%lu kd=%lu (readback follows)\n",
                          (unsigned long)kp, (unsigned long)ki, (unsigned long)kd);
            delay(80);
            for (uint8_t a = 1; a <= 4; ++a) zdt_read_pid((zdt_addr_t)a);
        } else if (len == 16 && d[2] == 2) {
            // op=2 写单轮：[addr][kp u32][ki u32][kd u32]（大端，原样下发）
            const uint8_t a = d[3];
            const uint32_t kp = ((uint32_t)d[4] << 24) | ((uint32_t)d[5] << 16) | ((uint32_t)d[6] << 8) | d[7];
            const uint32_t ki = ((uint32_t)d[8] << 24) | ((uint32_t)d[9] << 16) | ((uint32_t)d[10] << 8) | d[11];
            const uint32_t kd = ((uint32_t)d[12] << 24) | ((uint32_t)d[13] << 16) | ((uint32_t)d[14] << 8) | d[15];
            if (a >= 1 && a <= 4) {
                link_ack(1);
                const zdt_emm_pid_t pid = {kp, ki, kd};
                zdt_write_pid((zdt_addr_t)a, &pid, false);   // save=false：先只改 RAM，验证编码后再决定落盘
                Serial.printf("[Z] PID write addr=%u kp=%lu ki=%lu kd=%lu (readback follows)\n",
                              (unsigned)a, (unsigned long)kp, (unsigned long)ki, (unsigned long)kd);
                delay(60);
                zdt_read_pid((zdt_addr_t)a);
            } else link_ack(0);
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
            // 0x16 会动车（像素伺服）⇒ 本次停靠的环表不再对应当前车体，待离站纠正作废。
            Chassis_Correct_CancelDepart();
            chassis_align_result_t res;
            // 体与到站事务共用同一份实现（Chassis_Correct_AlignStation）：像素伺服 + 成功后
            // 按站点标称重播种位置/odom；航向基准不在这里写（到站事务由量测真值写）。
            Chassis_Correct_AlignStation(&res);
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
        // 纯量测：不动车、不写航向基准（本命令只喂 KF）；物理纠偏由 0x08 TURN_TO 或
        // 固件站点事务（到站后按量测真值纠航向）完成。
        // 只做一次（不迭代）；环不足/量测不合格/线退化就如实回 ARRIVED(2)，不量测。
        // len==4：[target]；len==6：[target][ref_psi_cdeg] = 顺便把参考线角标定为该值（RAM）。
        // 为什么需要能写：参考线角是"臂系安装常数 + 站点朝向"的一次性基准，只能在车按站点
        // 摆正时测一次；写进 RAM 后每次重锚都做绝对订正（宏里是初值，复位回宏值）。
        if (len != 4 && len != 6) { link_ack(0); break; }
        const float target_deg = (float)link_read_i16(&d[2]) / 100.0f;
        if (len == 6) {
            const float ref_psi = (float)link_read_i16(&d[4]) / 100.0f;
            Chassis_Correct_SetHeadingRef(ref_psi);
            Serial.printf("[ST] 参考线角标定 = %.2f°（RAM）\n", (double)ref_psi);
        }
        link_ack(1);
        float psi = 0.0f, pitch = 0.0f;
        float e_deg = 0.0f, h_true = 0.0f;
        // 量测体与离站纠正共用同一份实现（环2/环3 两点定线 + 环心距校验）。
        if (!Chassis_Correct_MeasureHeading(target_deg, &e_deg, &h_true, &psi, &pitch)) {
            send_arrived(2);
            break;
        }
        Map_NoteStationHeading(h_true);          // 0x17 的唯一职责：KF 航向量测
        // 量测结果上报（复用 0x3E：dpsi:=e、dx:=环心距、dy/rmse:=0；flags bit1 = 0x17 来源）。
        // **不写航向基准、不动车**：本命令只喂 KF 量测，物理纠偏由 0x08 TURN_TO 或固件
        // 站点事务完成 —— 见 docs/KF航向量测口径决策.md 方案 A。
        app_send_turnmeas_report((int16_t)lroundf(e_deg * 100.0f),
                                 (int16_t)lroundf(pitch * 10.0f),
                                 0,
                                 0,
                                 0x03);   // bit0=量测有效 bit1=来源 0x17
        // 量测核已打印 psi/ref/e/h_true/target；这里只补"纯量测"的语义。
        Serial.printf("[ST] 纯量测完成 e=%.2f（不写基准、不动车）\n", (double)e_deg);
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
        const uint8_t n = Chassis_Correct_RingPoints(px, py);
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

    case 0x41: { // DISPLAY_STATE [flags][area][state_a][state_b][任务码 ascii...]
        // 任务码显示装置：桥每步边界推一屏状态，固件只渲染、不做任何判断
        // （谁在第几步、哪批做完由桥决定 —— 任务链唯一来源是桥的 planner/routine）。
        // flags bit0 = 本次带任务码；area = route_station_id_t 站号，其它值不改区域。
        if (len < 6) { link_ack(0); break; }
        link_ack(1);
        const uint8_t flags = d[2];
        const uint8_t area = d[3];
        const uint8_t st_a = d[4];
        const uint8_t st_b = d[5];
        char code[20];
        code[0] = 0;
        if ((flags & 0x01u) != 0 && len > 6) {
            uint8_t n = static_cast<uint8_t>(len - 6);
            if (n > sizeof code - 1) n = static_cast<uint8_t>(sizeof code - 1);
            memcpy(code, &d[6], n);
            code[n] = 0;
        }
        tjc_hmi_apply(code[0] != 0 ? code : nullptr, st_a, st_b, area);
        break;
    }

    default:
        // 0x20 action=8（三环位姿建立）走**唯一入口**：位置纠正与三环是同一个函数
        // （Chassis_Correct_RingsEntry）。arm 侧没有独立入口，也不接任何示教位姿参数。
        if (d[1] == 0x20 && len == 4 && d[2] == (uint8_t)TASK_ACTION_LOCATE_RINGS) {
            link_ack(1);   // ACK 先于阻塞动作
            chassis_align_result_t align_res;
            const bool ok = Chassis_Correct_RingsEntry(&align_res);
            // 位置纠正的结果照 0x3B 上报：入口内部调用与 0x16 命令同一条上报通路，
            // 桥侧 /status.station_align 与 /align_history 因此对 action=8 也可见。
            app_send_align_report(align_res.code, align_res.iters,
                                  (int16_t)lroundf(align_res.du_px * 100.0f),
                                  (int16_t)lroundf(align_res.dv_px * 100.0f),
                                  (int16_t)lroundf(align_res.df0_mm * 10.0f),
                                  (int16_t)lroundf(align_res.dr0_mm * 10.0f));
            if (!arm_stop_requested())
                arm_cmd_send_action_result((uint8_t)TASK_ACTION_LOCATE_RINGS,
                                           ok ? (uint8_t)TASK_RES_OK : (uint8_t)TASK_RES_ARM_ERR);
            break;
        }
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
    Cmd_Push(payload, len);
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
            // 抓取/放置**正确性**计数：变化时刷新串口屏（命题要求显示在显示装置上）。
            // 计数来源 = 臂任务域的稳定检出判据（arm_grasp_counts 是唯一门面）。
            static uint16_t hmi_counts_gen = 0;
            if (arm_grasp_counts_changed(&hmi_counts_gen)) {
                uint16_t g_ok = 0, g_all = 0, p_ok = 0, p_all = 0;
                arm_grasp_counts(&g_ok, &g_all, &p_ok, &p_all);
                tjc_hmi_set_counts(g_ok, g_all, p_ok, p_all);
            }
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
        // 0x44 晃动统计：1Hz 足够（窗口 ~1.9s），调 PID 时看这条。
        static uint32_t shake_ms = 0;
        if (millis() - shake_ms >= 1000u) { shake_ms = millis(); app_send_shake_report(); }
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
    delay(1500);
    Bc_InitAtBoot();   // 第一件事：把上次复位前的面包屑打出来（取证）
    Serial.println("\n=== ESP32 Chassis Controller ===");

    // 1) CAN + 事件路由（四轮与臂共用总线；必须在 StepMotor/arm 之前）
    //    app_zdt_event = 0x36 位置应答 → StepMotor/臂域 + 串口诊断（app/zdt_events）。
    zdt_set_event_callback(app_zdt_event);
    Serial.printf("[B1 CAN] @%lums\n", (unsigned long)millis());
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
    Serial.printf("[B2 StepMotor] @%lums\n", (unsigned long)millis());
    StepMotor_Init();
    Serial.println(Mecanum_Init() ? "[M] Mecanum OK" : "[M] Mecanum init FAIL");
    Serial.println(Imu_Init() ? "[I] IMU OK" : "[I] IMU init FAIL");

    // 3) 定位层：播种启停区1/朝西 + 启动 20ms 位姿积分任务
    Serial.printf("[B3 Map] @%lums\n", (unsigned long)millis());
    Map_Init();
    Chassis_Correct_Init();   // 到站纠偏模块：装入三环航向参考线角常量
    Station_Error_Init(&s_station_err_ref);     // 转向误差参考点集（0x18 op=0 建立）

    // 4) 运动层：启动 2ms 控制任务（依赖 Mecanum/StepMotor/Imu/Map）
    Serial.printf("[B4 Chassis(2ms)] @%lums\n", (unsigned long)millis());
    Chassis_Init();

    // 5) 上位机链路：完整帧回调（USB RX 任务启动后才会进来）
    link_set_cmd_handler(on_usb_frame);

    // 6) 雷达（UART2 收流 + M_CTR PWM）
    Serial.printf("[B6 x3_lidar] @%lums\n", (unsigned long)millis());
    if (!x3_lidar_init()) Serial.println("[X3] !! UART init FAIL");

    // 7) 操纵域：舵机 4 路 → 雷达收放 → 臂（arm_cmd 注册 0x29/0x30 回调）
    Serial.printf("[B7 servo/mast/arm] @%lums\n", (unsigned long)millis());
    Serial.println(servo_init() ? "[S] Servo x4 OK" : "[S] Servo init FAIL");
    Serial.println(mast_init() ? "[S] MAST OK" : "[S] MAST init FAIL");
    Serial.println(arm_cmd_init() ? "[A] arm init OK" : "[A] arm init FAIL");

    // 8) 臂端相机链路（UART0 = GPIO43/44）
    Serial.printf("[B8 arm_cam] @%lums\n", (unsigned long)millis());
    const bool arm_cam_ok = arm_link_init();
    arm_cam_init();
    Serial.println(arm_cam_ok ? "[AC] ArmCam UART0 OK" : "[AC] ArmCam init FAIL");

    // 8.5) 任务码显示装置（TJC 串口屏，GPIO18 位操作 TX；三个硬件 UART 已满）
    if (!tjc_hmi_init()) Serial.println("[HMI] !! init FAIL");

    // 9) 两个独立任务：USB 收帧、状态帧（命令任务 = loop 本身）
    Serial.printf("[B9 任务已建] @%lums\n", (unsigned long)millis());
    xTaskCreate(usb_rx_task, "usb_rx", 4096, NULL, 4, NULL);
    xTaskCreate(status_task, "status", 3072, NULL, 2, NULL);
    xTaskCreate(radar_task, "radar", 4096, NULL, 2, NULL);

    // 固件身份行：烧录后先核对这一行，再谈任何实机结论。
    // 命令域：注入执行回调（= 本文件的分发），并把上电臂自动校准排成一条内部排队项。
    Cmd_Init(handle_command);
    Cmd_PushInternal(CMD_INTERNAL_ARM_BOOT, ARM_CAL_AUTO_DELAY_MS);
    Serial.printf("[B10] Cmd 域就绪 @%lums\n", (unsigned long)millis());

    Serial.println("[M] FW build 2026-11-01 chassis_plus rewrite=linear-actions "
                   "map=field-pose cmdq=16 goto=0x1B kf=on stn=0x17 turnmeas=0x18 imu=bias2");
    Serial.println("Ready.");

    app_send_boot_report();   // 0x0A + 0x0B 真值回读
}

// ── loop() = 命令任务：出队 → 执行；空闲时推进旧 loop 的周期项 ─────────
void loop() {
    // 唯一命令消费者：出队 → 执行（可能阻塞数秒；STOP 由 USB RX 任务打断）。
    // 上电臂自动校准是**排队项**（setup 里 Cmd_PushInternal），不再藏在空闲分支里——
    // 任何一次性长动作都必须以排队项出现，否则就是隐藏阻塞源（2026-10-29 事故教训）。
    if (Cmd_Poll()) return;
    delay(1);
}