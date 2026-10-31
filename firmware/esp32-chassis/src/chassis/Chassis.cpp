// ══ 底盘运动原语 + 2ms 控制任务 ═══════════════════════════════════════════
// 职责：世界系速度 →（实测航向旋到车体）→ 麦轮逆解，航向 PID 的 ω_ccw 叠加进四轮；
//       阻塞动作（MoveOnce/MoveTo/MoveBody/TurnTo/TurnBy/AlignRing）在命令任务里
//       按"正弦起步 + 距离域刹车包线 + 轮里程位置判据"推进，期间控制任务照常运行。
// 坐标系/单位：场地系 x 右 y 下（航向 0=东 90=南 180=西 270=北）；车体系 +X 车头前、
//       +Y 车体左；速度 mm/s、距离 mm、角度 deg、ω_ccw 逆时针为正（d(heading)/dt = −ω）。
// 依赖：Map（实测航向/位姿）、Mecanum（逆解+停车）、arm_cam（精定位视觉帧）。
// 禁止：本文件不做串口/CAN 发送（控制任务禁止 Serial）；不设状态机/命令队列/
//       运行时安全兜底/迭代配额——动作的正确性由剖面公式与接口契约保证。
#include "Chassis.h"

#include <Arduino.h>
#include <math.h>

#include "Chassis_Config.h"
#include "Chassis_PID.h"
#include "Imu.h"
#include "Map.h"
#include "Mecanum.h"
#include "StepMotor.h"
#include "link/arm_cam.h"

// 实机轨迹遥测：默认关闭（比赛固件不打印）；调试构建用 -DCHASSIS_TRAJ_LOG=1 打开。
// 每 100ms 一条 [P] 行，只读 Map 位姿 + 里程进度；不参与控制、不 flush、不阻塞动作。
#ifndef CHASSIS_TRAJ_LOG
#define CHASSIS_TRAJ_LOG 0
#endif

// 圆周率与角度换算：只在坐标旋转/正弦剖面处用。
static const float CH_PI       = 3.14159265358979323846f;
static const float CH_DEG2RAD  = CH_PI / 180.0f;

// ── 控制量：命令任务单写、控制任务每拍读 ─────────────────────────────
// 路径设置点写序固定为"先航向/速率、后速度"：控制任务若恰好读在写序中间，只会得到
// "旧速度 + 新航向"（多转一拍 ω，2ms≈0.36°），不会出现"新速度 + 旧航向"的方向错配。
static volatile float s_vx_field_mm_s    = 0.0f;   // 世界系速度 x（mm/s）
static volatile float s_vy_field_mm_s    = 0.0f;   // 世界系速度 y（mm/s）
static volatile float s_heading_hold_deg = 0.0f;   // 航向目标（只由命令/开机/odom 重置写）
static volatile float s_heading_rate_dps = 0.0f;   // 参考航向速率前馈（deg/s，视觉角增大为正）
static volatile bool  s_stop_req         = false;  // 用户 STOP 请求（USB RX 任务置位）
static volatile bool  s_moving           = false;  // 控制任务每拍更新：是否在下发运动
// 动作驱动：动作设置点（SetSpeed/SetHeading/SetPathSetpoint）置位，Chassis_Stop 清零。
// 参考队把航向环写在动作 while 循环里（动作结束即不再调用 PID、电机清零）；本固件的
// 控制拍是常驻任务，用这个"动作边界"标志等价表达同一结构：空闲时四轮零速、不跑 PID。
// 只由动作开始/结束翻转，不按时间判空（不设时间窗/新鲜度/阈值）。
static volatile bool  s_drive             = false;
static chassis_pid_t  s_yaw_pid;


// ── 站点精定位运行时参数（RAM；默认来自 Chassis_Config.h，复位回默认）──
// J：车体系 px/mm，Δe_px = J·(Δf,Δr)ᵀ；f=车头前、r=车体右。
static float s_j[4]           = {ALIGN_J0, ALIGN_J1, ALIGN_J2, ALIGN_J3};
static float s_align_tol_mm   = ALIGN_TOL_MM;
static float s_align_speed_mm_s = ALIGN_SPEED_MM_S;

// ══ 2ms 控制任务 ══════════════════════════════════════════════════════
// 与控制命令任务是两个 FreeRTOS 任务：阻塞动作（走完一段位移/等视觉帧）期间
// 这一拍照常运行，这是"动作=一个阻塞函数"结构成立的前提。
static void chassis_ctrl_task(void *arg) {
    (void)arg;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(CTRL_PERIOD_MS));

        // STOP：本拍不跑航向环、不下发速度（0x02 的 ≤2ms 停车在控制拍上生效）。
        if (s_stop_req) {
            s_moving = false;
            Mecanum_Stop();
            continue;
        }
        // 动作外：四轮零速、不跑航向环（参考队 PID 写在动作 while 内，动作一结束即停）。
        // 动作驱动由动作设置点置位、Chassis_Stop 清零——动作边界状态，不是时间窗判据。
        if (!s_drive) {
            s_moving = false;
            Mecanum_Stop();
            continue;
        }

        const float heading = Map_HeadingDeg();
        // 航向误差 = 目标 − 实测。ω_ccw 逆时针为正而 d(heading)/dt = −ω，
        // 故 ω = −PID(err)：航向偏小（err>0）→ ω<0 = 顺时针 = 视觉角增大 → 收回目标。
        const float err = Chassis_Wrap180(s_heading_hold_deg - heading);
        // 航向速率前馈：参考航向以 rate 增大（视觉角增大）要求 ω_ccw = −rate；
        // 与 PID 同号相加再取负，腿内转向（弧长窗口梯形 ω）时前馈承担主要角速度、PID 只修残差，
        // 纯时间计划因此不会在转向段落后于参考航向。
        const float omega_ccw_dps = -(Chassis_PID_Update(&s_yaw_pid, err) + s_heading_rate_dps);

        // 世界系速度旋到车体：车头=(cos h,sin h)、车体左=(sin h,−cos h)。
        const float h = heading * CH_DEG2RAD;
        const float c = cosf(h), s = sinf(h);
        const float vx_f = s_vx_field_mm_s * c + s_vy_field_mm_s * s;
        const float vy_l = s_vx_field_mm_s * s - s_vy_field_mm_s * c;

        s_moving = (vx_f != 0.0f) || (vy_l != 0.0f) ||
                   (fabsf(err) > YAW_DEADBAND_DEG);
        Mecanum_Drive(vx_f, vy_l, omega_ccw_dps);
    }
}

bool Chassis_Init(void) {
    Chassis_PID_Init(&s_yaw_pid, YAW_KP, YAW_KI, YAW_KD, YAW_DEADBAND_DEG, YAW_MAX_DPS);
    s_vx_field_mm_s = 0.0f;
    s_vy_field_mm_s = 0.0f;
    s_heading_hold_deg = Chassis_Wrap180(Map_HeadingDeg());  // 开机唯一建立点（=播种航向）
    s_heading_rate_dps = 0.0f;
    s_drive = false;                          // 空闲：等第一条动作设置点
    s_stop_req = false;
    s_moving = false;
    const BaseType_t ok = xTaskCreatePinnedToCore(chassis_ctrl_task, "chassis",
                                                  4096, NULL, 6, NULL, 1);
    return ok == pdPASS;
}

// ── 控制量接口 ────────────────────────────────────────────────────
// 动作设置点：只给世界系速度；航向目标保持当前值（不重取实测）。
void Chassis_SetSpeed(float vx_field_mm_s, float vy_field_mm_s) {
    s_vx_field_mm_s = vx_field_mm_s;
    s_vy_field_mm_s = vy_field_mm_s;
    s_heading_rate_dps = 0.0f;              // 非路径动作：无航向速率前馈
    s_drive = true;
}

// 路径专用设置点：世界系速度 + 参考航向 + 参考航向速率前馈（deg/s）。
// 写序固定为"先航向/速率、后速度"：控制任务若恰好读在写序中间，只会拿到
// "旧速度 + 新航向/新速率"（一拍 2ms 的小过渡），不会是"新速度 + 旧航向"的方向错配。
void Chassis_SetPathSetpoint(float vx_field_mm_s, float vy_field_mm_s,
                             float heading_deg, float heading_rate_dps) {
    s_heading_hold_deg = Chassis_Wrap180(heading_deg);
    s_heading_rate_dps = heading_rate_dps;
    s_vx_field_mm_s = vx_field_mm_s;
    s_vy_field_mm_s = vy_field_mm_s;
    s_drive = true;
}

// 动作设置点：写绝对航向目标（命令值，不取实测），只保航向、速度 0。
void Chassis_SetHeading(float heading_hold_deg) {
    s_heading_hold_deg = Chassis_Wrap180(heading_hold_deg);
    s_heading_rate_dps = 0.0f;
    s_vx_field_mm_s = 0.0f;
    s_vy_field_mm_s = 0.0f;
    s_drive = true;
}

// 动作结束边界（参考队动作末尾 InverseMotionControl(0,0,0)）：零速 + 停航向环。
// 不覆写航向目标——目标只由开机播种、动作命令与 0x06 带航向（整机 odom 重置）给出；
// 停止不是重锚事件，用"停车时锁到实测"会把估计误差固化进下一动作。
// 这里额外发一次 0xFE 急刹（软件说停就停）；之后刷新任务用速度 0 保持帧托住轮子
// （0xFE 本身不保持，静止时会被轻易推动——精确摆放小车需要速度 0 闭环保持）。
void Chassis_Stop(void) {
    s_vx_field_mm_s = 0.0f;
    s_vy_field_mm_s = 0.0f;
    s_heading_rate_dps = 0.0f;
    s_drive = false;
    Chassis_PID_Reset(&s_yaw_pid);   // 清 Kd 差分历史：下一动作首拍不吃上一动作残差
    StepMotor_BrakeNow();            // 软件说停就停；之后刷新任务以速度 0 帧保持轮子
}

bool  Chassis_IsMoving(void) { return s_moving; }

// ── STOP 请求 ─────────────────────────────────────────────────────
void Chassis_RequestStop(void)     { s_stop_req = true; }
void Chassis_ClearStopRequest(void) { s_stop_req = false; }

// ══ 阻塞动作的公共节拍 ═══════════════════════════════════════════════
// 一拍：先查用户 STOP，再等 2ms（控制任务在这 2ms 里照常跑）。
// 返回 true = 本拍收到 STOP，动作必须 Chassis_Stop() 后返回 1。
static bool action_tick(void) {
    if (s_stop_req) return true;
    vTaskDelay(pdMS_TO_TICKS(CTRL_PERIOD_MS));
    return s_stop_req;
}

// ══ 阻塞动作 ══════════════════════════════════════════════════════════
// 阻塞：按世界系方向 (vx,vy) 平移 dist_mm，期间保持"当前航向目标"。
// 不重新取实测航向：目标只由命令/标定给出，动作内用估计值重定义它会把估计误差
// 固化进下一动作（参考队 Need_Value 只累加命令增量，从不取实测）。
//
// 速度律（**距离域闭环**）：v = min(正弦起步前馈, 刹车包线 √(2·a·剩余距离))
//   · 起步段按时间查正弦剖面（参考队 MoveOnce：速度连续、起步不打滑）；
//   · 减速段由**剩余距离**反解：车在目标点速度自然降到 0，不存在"墙钟到点、车还在
//     滑行"——那是过冲的根。a 取 MOTOR_ACC_MM_S2（驱动器加减速档的线加速度）：
//     包线绝不比驱动器更陡，否则"刚好停在目标"的加速度轮子交付不出来。
//     反例（改前口径，受限 plant 实测）：500mm/s 下正弦峰值得 π/2·V/T_ramp =
//     3925mm/s²（驱动器 1870 的 2.1 倍），250mm 命令实走 271mm，直行/蟹行同幅 +21mm。
//   · 起步/收尾都保底 MOVE_CREEP_MIN_MM_S：正弦起步在 t≈0 时速度≈0、√包线在剩距≈0
//     时速度≈0，低于静摩擦就永远动不了/永远收不了口。
// 完成判据 = 里程位置到目标（|剩余距离| ≤ MOVE_END_TOL_MM），不是剖面时长到点：
// 欠交付多走一会、超交付立刻停，终点精度与墙钟解耦（与 Chassis_RunPathTo 同口径）。
// 不追加"末尾爬行补足"：刹车包线本身就是收口律，不需要事后补一段。
// 返回 true=到位；false=被用户 STOP / 里程增量停更（编码器/CAN 无数据）中止（电机已停）。
bool Chassis_MoveOnce(float vx_field_mm_s, float vy_field_mm_s, float dist_mm) {
    const float v_max = hypotf(vx_field_mm_s, vy_field_mm_s);
    if (dist_mm <= 0.0f || v_max <= 0.0f) return true;   // 没有方向/距离可走
    const float ux = vx_field_mm_s / v_max;              // 世界系单位方向，整段不变
    const float uy = vy_field_mm_s / v_max;
    const float T_ramp = (float)MOVE_RAMP_MS * 0.001f;   // 起步正弦段时长

    // 轮速杠杆：驱动器限幅加在**轮**上，而麦轮四轮速 = |v_车体系前|+|v_车体系左|，
    // 所以车身可用加速度 = 驱动器加速度 / 杠杆（纯直行/纯蟹行 1.0，45° 斜行 √2）。
    // 刹车包线必须按杠杆折减：否则斜行段的"刚好停在目标"实际要求 1.414 倍的轮加速度，
    // 交付不出来就冲过目标（实机出站口 45° 斜行 283mm 命令实走 ~332mm，车停进静态余量带；
    // 主机逐轮限幅 plant 同形复现 12.3mm）。
    // 航向在一段平移内由航向环保持，故杠杆按段首航向算一次即可。
    const float h0 = Map_HeadingDeg() * CH_DEG2RAD;
    float lever = fabsf(ux * cosf(h0) + uy * sinf(h0)) + fabsf(ux * sinf(h0) - uy * cosf(h0));
    if (lever < 1.0f) lever = 1.0f;
    const float a_brake = MOVE_BRAKE_MARGIN * MOTOR_ACC_MM_S2 / lever;

    const uint32_t t0_us = micros();
    uint32_t odom_cursor = Mecanum_DeltaSeq();   // 只消费本动作开始后的增量
    uint32_t odom_last_ms = millis();            // 最近一次收到里程增量的时刻
    float traveled_mm = 0.0f;

    for (;;) {
        if (action_tick()) { Chassis_Stop(); return false; }

        // 多消费者环：Map/Path 各持自己的 cursor，这里只读本动作新增的轮里程。
        float dxf = 0.0f, dyl = 0.0f;
        if (Mecanum_ReadDelta(&odom_cursor, &dxf, &dyl)) {
            odom_last_ms = millis();
            const float h = Map_HeadingDeg() * CH_DEG2RAD;
            const float c = cosf(h), sn = sinf(h);
            // 车体系 (f 前, l 左) → 场地系：车头=(c,s)、车体左=(s,−c)
            const float dxw = dxf * c + dyl * sn;
            const float dyw = dxf * sn - dyl * c;
            traveled_mm += dxw * ux + dyw * uy;
        }
        // 里程增量停更 = 编码器/CAN 无数据（真实故障）：位置判据永不成立，继续下发速度会跑飞。
        if ((uint32_t)(millis() - odom_last_ms) > (uint32_t)ODOM_STALE_ABORT_MS) {
            Chassis_Stop();
            Serial.printf("[C!] MoveOnce 中止：里程增量停更 > %dms（编码器/CAN 无数据）\n",
                          (int)ODOM_STALE_ABORT_MS);
            return false;
        }

        const float remain_mm = dist_mm - traveled_mm;
        if (remain_mm <= MOVE_END_TOL_MM) break;    // 到位（含已被推过目标：超前只停，不反走）

        const float t_s = (float)(uint32_t)(micros() - t0_us) * 1.0e-6f;
        float v = (t_s < T_ramp) ? (v_max * (0.5f - 0.5f * cosf(CH_PI * t_s / T_ramp))) : v_max;
        const float v_brk = sqrtf(2.0f * a_brake * remain_mm);
        if (v > v_brk) v = v_brk;
        if (v < MOVE_CREEP_MIN_MM_S) v = MOVE_CREEP_MIN_MM_S;
        Chassis_SetSpeed(ux * v, uy * v);
    }

    // 收尾：先零平移、再以 MOVE_SETTLE_MS 保当前航向目标让车头收稳
    // （参考 GuiWei：归位段只保航向、不再平移），最后停表。
    Chassis_SetSpeed(0.0f, 0.0f);
    const uint32_t t_settle_us = micros();
    while ((uint32_t)(micros() - t_settle_us) < (uint32_t)MOVE_SETTLE_MS * 1000u) {
        if (action_tick()) { Chassis_Stop(); return false; }
    }
    Chassis_Stop();
    return true;
}

// 阻塞：场地系点到点移动，方向由 Map_Pose 当前位姿算得，期间保持当前航向目标。
// dist<1mm 视为已在目标点，直接返回 0。
bool Chassis_MoveTo(int32_t x_mm, int32_t y_mm, uint16_t speed_mm_s) {
    float x = 0.0f, y = 0.0f, h = 0.0f;
    Map_Pose(&x, &y, &h);
    const float ex = (float)x_mm - x;
    const float ey = (float)y_mm - y;
    const float dist = hypotf(ex, ey);
    if (dist < 1.0f) return true;
    const float sp = (speed_mm_s > 0) ? (float)speed_mm_s : (float)MOVE_DEFAULT_MM_S;
    return Chassis_MoveOnce(ex / dist * sp, ey / dist * sp, dist);
}

// 阻塞：车体系相对平移（dx=车头前、dy=车体左），期间保持当前航向目标。
bool Chassis_MoveBody(int32_t dx_mm, int32_t dy_mm, uint16_t speed_mm_s) {
    const float dx = (float)dx_mm, dy = (float)dy_mm;
    const float dist = hypotf(dx, dy);
    if (dist < 1.0f) return true;
    const float h = Map_HeadingDeg() * CH_DEG2RAD;
    const float c = cosf(h), s = sinf(h);
    // 车体系 → 场地系：车头=(c,s)、车体左=(s,−c)。
    const float fx = dx * c + dy * s;
    const float fy = dx * s - dy * c;
    const float sp = (speed_mm_s > 0) ? (float)speed_mm_s : (float)MOVE_DEFAULT_MM_S;
    return Chassis_MoveOnce(fx / dist * sp, fy / dist * sp, dist);
}

// 阻塞：转到场地系绝对航向。到位判据 = 误差连续 YAW_SETTLE_TICKS 拍进 YAW_DEADBAND_DEG。
// 唯一的中止条件是 IMU 样本停止更新（传感器故障，航向环不可能收敛）；只要还有数据就不放弃。
bool Chassis_TurnTo(float heading_deg) {
    const float target = Chassis_Wrap180(heading_deg);
    Chassis_SetHeading(target);            // 绝对目标只写一次；航向环由控制任务每拍执行
    int settle = 0;
    for (;;) {
        if ((uint32_t)(millis() - Imu_LastSampleMs()) > (uint32_t)IMU_STALE_ABORT_MS) {
            Serial.printf("[CH] TurnTo 中止：IMU 样本停更 >%ums（传感器故障）target=%.1f\n",
                          (unsigned)IMU_STALE_ABORT_MS, (double)target);
            Chassis_Stop();
            return false;
        }
        const float heading = Map_HeadingDeg();
        const float err = Chassis_Wrap180(target - heading);
        settle = (fabsf(err) <= YAW_DEADBAND_DEG) ? (settle + 1) : 0;
        if (settle >= YAW_SETTLE_TICKS) { Chassis_Stop(); return true; }
        if (action_tick()) { Chassis_Stop(); return false; }
    }
}

// 阻塞：相对转 delta_deg（正=航向角增大 = 物理顺时针/右转）。
// 目标在"当前航向目标"上累加（参考 Need_Value += Delta_Angle），不从实测重算。
bool Chassis_TurnBy(float delta_deg) {
    return Chassis_TurnTo(Chassis_Wrap180(s_heading_hold_deg + delta_deg));
}

// ══ 连续路径执行（0x0C PATH_LEG）：一条腿（腿内轨迹闭环）══════════════════
// 阻塞：点位序列（场地系 mm，不含起点）→ Chassis_Path 编译成 C2 连续路径 + 时间速度剖面。
// 执行闭环（用户 2026-10-26 裁决"轨迹必须闭环"）：位置反馈用**本腿里程**（腿起点为原点、
// 车体系位移经实测航向旋到场地轴向；不读 Map 绝对位姿），把里程位置投影到编译路径得到
// 弧长 s 与横向误差，速度方向 = "前视点 − 里程位置"（纯追踪），速度大小取计划时间剖面前馈；
// 计划时长走完后按距终点距离爬行收口。完成判据 = 里程位置到达计划终点（位置判据），
// 不再是"墙钟到点即停"——计划欠交付时车会继续走完这条腿。
// 腿内不停车；计划退化/几何不可执行时不动作，返回 2。
// 终点：先零速停平移，再保**到站航向** MOVE_SETTLE_MS（让车头收稳），最后停表（目标保留）。
// 返回 0=走完；1=被用户 STOP 中止；2=无法执行（几何退化 / IMU 样本停更）。
// 控制任务全程照常运行；任何返回路径都保证电机已停。
int Chassis_RunPath(const chassis_wp_t *wps, uint8_t n, uint16_t speed_mm_s) {
    // 0x0C 帧不带 end_h/tail/w0/w1（§十二）⇒ 到站航向 = 末段方向，旋转窗口占整腿弧长。
    // 腿末留 5% 弧长恒航向（w1=0.95）：减小 ARRIVED 前航向收敛残差；墙钟代价≈0
    // （旋转仍在窗口内完成，v_scale=1；依据 docs/底盘固件架构与编码规范.md §十二、RUN_HEADING_FIX.md）。
    return Chassis_RunPathTo(wps, n, speed_mm_s, NAN, 0.0f, 0.0f, 1.0f - PATH_RUN_TAIL_FRAC);
}

int Chassis_RunPathTo(const chassis_wp_t *wps, uint8_t n, uint16_t speed_mm_s,
                      float end_h_deg, float tail_mm, float w0, float w1) {
    if (wps == NULL || n == 0) return 2;

    float sx_mm = 0.0f, sy_mm = 0.0f, sh_deg = 0.0f;
    Map_Pose(&sx_mm, &sy_mm, &sh_deg);   // 腿起点 = 当前场地系位姿（仅作计划输入）

    chassis_path_t plan;                 // 命令任务栈上，一次性计划；不落全局状态
    // 到站航向与转向窗口由规划器给：执行端必须用同一套编译入口复现，
    // 否则"规划时在宽区转"的执行时会变成"按末段方向转"，到站航向直接丢掉。
    const bool built = Chassis_Path_BuildToW(&plan, wps, n, (float)speed_mm_s,
                                              sx_mm, sy_mm, sh_deg, end_h_deg,
                                              tail_mm, w0, w1);
    if (!built) {
        return 2;                        // 退化输入/无法成弧：如实报"无法执行"，不当成功
    }
    const float total_s = Chassis_Path_Duration(&plan);

    // ── 只读诊断遥测（0x1A 实机执行偏差定位用；不改任何行为/判据）──────────
    // 每 100ms 记录一次：t(ms)、Map 位姿、计划航向、计划场地速度；腿末一次性打印。
    // 为什么放内存环形再打印：串口在运动中途打印会影响 2ms 拍，故运动期间只记录。
    #define CHASSIS_RUNPATH_DIAG_N 96
    static uint16_t diag_t_ms[CHASSIS_RUNPATH_DIAG_N];
    static float diag_x_mm[CHASSIS_RUNPATH_DIAG_N];
    static float diag_y_mm[CHASSIS_RUNPATH_DIAG_N];
    static float diag_h_deg[CHASSIS_RUNPATH_DIAG_N];
    static float diag_hcmd_deg[CHASSIS_RUNPATH_DIAG_N];
    static float diag_vx_mm_s[CHASSIS_RUNPATH_DIAG_N];
    static float diag_vy_mm_s[CHASSIS_RUNPATH_DIAG_N];
    static float diag_s_mm[CHASSIS_RUNPATH_DIAG_N];     // 里程投影弧长 s_track
    static float diag_et_mm[CHASSIS_RUNPATH_DIAG_N];    // 横向误差 e_t
    static float diag_de_mm[CHASSIS_RUNPATH_DIAG_N];    // 里程位置距计划终点
    // 速度域闭环只读量：vp=计划速度、vm=里程实测推进速率、sd=计划弧长 s_des(t)
    static float diag_vp_mm_s[CHASSIS_RUNPATH_DIAG_N];
    static float diag_vm_mm_s[CHASSIS_RUNPATH_DIAG_N];
    static float diag_sd_mm[CHASSIS_RUNPATH_DIAG_N];
    uint8_t diag_n = 0;
    uint16_t diag_next_ms = 0;
#if CHASSIS_TRAJ_LOG
    uint32_t traj_next_ms = 0;
#endif

    // 腿终点（相对起点、腿坐标）：编译契约保证起点/末点精确 ⇒ 直接取协议末点差。
    const float end_rel_x = wps[n - 1].x_mm - sx_mm;
    const float end_rel_y = wps[n - 1].y_mm - sy_mm;

    // ── 腿内轨迹闭环（位置反馈 = 本腿里程；不读 Map 绝对位姿）──────────
    const uint32_t t0_us = micros();
    uint32_t odom_cursor = Mecanum_DeltaSeq();
    uint32_t odom_last_ms = millis();      // 最近一次收到里程增量组的时刻（故障检测口径同 IMU）
    float px = 0.0f, py = 0.0f;            // 里程位置（腿坐标：起点原点、场地轴向）
    float path_x = 0.0f, path_y = 0.0f;    // 投影到弧长 s 的路径参考点（腿坐标）
    float s_track = 0.0f;                  // 已走弧长（里程投影，单调）
    float et_mm = 0.0f;                    // 横向误差（诊断；同时隐含在纯追踪方向里）
    float de_mm = hypotf(end_rel_x, end_rel_y);  // 里程位置距计划终点
    float t_loop_s = 0.0f;                 // 腿内闭环实际耗时（诊断：验收按收口律复算预算用）
    float de0_mm = de_mm;                  // 收口开始时的里程残余（收口律输入）
    uint8_t exit_branch = 0;               // 退出分支：0=距终点判据 1=弧长到腿末（诊断）
    chassis_path_out_t out;

    // ── 里程域量：实测推进速率（航向前馈要用）+ 计划侧只读量（诊断）──────────
    // v_meas：里程推进速率的滑动窗估计，按**里程增量组**入队（20ms 一组），窗口取最近
    // PATH_TRACK_DSDT_WIN_N 组的 (Δs, Δt)：单组差值 ≈20ms×v 的量化噪声大，100ms 窗把噪声
    // 压到 1/5。它只进航向速率前馈（hr = dθ/ds × ds/dt），不参与速度指令。
    float win_s_mm[PATH_TRACK_DSDT_WIN_N + 1u] = {0.0f};   // 每组增量结束后的 s_track
    uint32_t win_us[PATH_TRACK_DSDT_WIN_N + 1u] = {0u};    // 对应的墙钟（µs）
    uint8_t win_cnt = 0, win_next = 0;
    float v_meas_mm_s = 0.0f;              // 实测里程推进速率（沿程弧长口径）
    float v_plan_mm_s = 0.0f;              // 计划速度大小（诊断）
    float s_des_mm = 0.0f;                 // 计划弧长 s_des(t)（诊断）
    float s_err_max_mm = 0.0f;             // max|s_des − s_track|（诊断）
    for (;;) {
        if (action_tick()) { Chassis_Stop(); return 1; }       // 2ms 一拍，兼查 STOP
        // IMU 停更 = 传感器故障：航向冻结后继续下发速度方向不可信（真实故障才中止）。
        if ((uint32_t)(millis() - Imu_LastSampleMs()) > (uint32_t)IMU_STALE_ABORT_MS) {
            Chassis_Stop();
            return 2;
        }
        const float t_s = (float)(uint32_t)(micros() - t0_us) * 1.0e-6f;

        // 1) 新增里程 → 腿坐标位置（与 Map 同一套航向旋转换算；只用航向，不读场地位置）
        float dxf = 0.0f, dyl = 0.0f;
        const bool has_delta = Mecanum_ReadDelta(&odom_cursor, &dxf, &dyl);
        float fx = 0.0f, fy = 0.0f;
        if (has_delta) {
            odom_last_ms = millis();
            const float h = Map_HeadingDeg() * CH_DEG2RAD;
            const float c = cosf(h), sn = sinf(h);
            fx = dxf * c + dyl * sn;
            fy = dxf * sn - dyl * c;
            px += fx;
            py += fy;
        }
        // 里程传感器停更 = 真实故障（与 IMU_STALE_ABORT_MS 同口径）：CAN/轮询无应答时
        // 完成判据永远不成立，继续按原方向走会跑飞；如实中止并上报 ARRIVED(2)。
        // 这不是"进度/配额"判据——只有传感器确实无数据才触发。
        if ((uint32_t)(millis() - odom_last_ms) > (uint32_t)ODOM_STALE_ABORT_MS) {
            Chassis_Stop();
            Serial.printf("[D] 里程增量停更 > %dms：中止本腿（传感器故障）\n", (int)ODOM_STALE_ABORT_MS);
            return 2;
        }

        // 2) 投影到路径：沿切向推进弧长 s；路径点按中点切向推进；法向差 = 横向误差
        float tan_deg = 0.0f, kappa = 0.0f;
        Chassis_Path_GeomAtS(&plan, s_track, &tan_deg, &kappa);
        const float tr = tan_deg * CH_DEG2RAD;
        const float tx = cosf(tr), ty = sinf(tr);
        const float nx = -ty, ny = tx;
        float ds = has_delta ? (fx * tx + fy * ty) : 0.0f;
        if (ds < 0.0f) ds = 0.0f;               // 弧长单调（不倒推）
        if (ds > 0.0f) {
            float s_new = s_track + ds;
            if (s_new > plan.len_mm) s_new = plan.len_mm;
            float th_mid = 0.0f, k_mid = 0.0f;
            Chassis_Path_GeomAtS(&plan, 0.5f * (s_track + s_new), &th_mid, &k_mid);
            const float tmr = th_mid * CH_DEG2RAD;
            path_x += (s_new - s_track) * cosf(tmr);
            path_y += (s_new - s_track) * sinf(tmr);
            s_track = s_new;
        }
        et_mm = (px - path_x) * nx + (py - path_y) * ny;
        de_mm = hypotf(end_rel_x - px, end_rel_y - py);

        // 3) 前视点：路径点沿切线前移 la；末段直接用真实终点。
        // la 随曲率缩短（la ≈ 0.35/|κ|，下限 PATH_TRACK_LA_MIN_MM）：半径越小前视越短，
        // 否则纯追踪在弯道会显著切内角（实测 60mm 前视在 R≈99mm 弯 ~11mm 切角）。
        float la = PATH_TRACK_LOOKAHEAD_MM;
        if (kappa > 1.0e-6f || kappa < -1.0e-6f) {
            const float la_k = PATH_TRACK_CURV_LA_FRAC / fabsf(kappa);
            if (la_k < la) la = la_k;
        }
        if (la < PATH_TRACK_LA_MIN_MM) la = PATH_TRACK_LA_MIN_MM;
        float tgt_x = end_rel_x, tgt_y = end_rel_y;
        if (plan.len_mm - s_track > la) {
            float th1 = 0.0f, k1 = 0.0f;
            Chassis_Path_GeomAtS(&plan, s_track + la, &th1, &k1);
            const float thm = 0.5f * (tan_deg + th1) * CH_DEG2RAD;
            tgt_x = path_x + la * cosf(thm);
            tgt_y = path_y + la * sinf(thm);
        }
        float dirx = tgt_x - px, diry = tgt_y - py;
        const float dl = hypotf(dirx, diry);
        if (dl > 1.0e-3f) { dirx /= dl; diry /= dl; }
        else { dirx = tx; diry = ty; }

        // 4) 计划侧只读量（诊断/核对用，不参与指令）：v_plan = 计划速度大小、s_des = 计划
        // 弧长 s(t)。打进 [D] 行，实机用来核对"计划速度 / 实测速率 / 计划弧长进度"三者。
        // 速度指令本身只取**里程域计划前馈**（见 4b），不另做速度域闭环：实机轮速交付
        // ≈100%（Σ|Δp|/∫v_cmd = 1.005~1.037），在"不超本腿 v_max"的约束下没有可补偿余量；
        // 横向误差与超时的主因是航向跟踪（第 5 步）与腿末收口，不是轮子慢。
        Chassis_Path_SVAtT(&plan, t_s, &v_plan_mm_s, &s_des_mm);

        // 4a) 实测里程推进速率（沿程弧长口径，按里程增量组入队）：**航向速率前馈要用它**
        // （第 5 步 hr = dθ/ds × ds/dt），所以这里保留估计器，但它不参与速度指令。
        // 用 s_track 而不是 |Δp|：s_track 已按弧长单调、且是位置/航向共用的同一进度量；
        // 只在收到新增量组时入队，窗口跨度因此等于 WIN_N 组增量（实机 20ms×5=100ms）。
        if (has_delta) {
            const uint32_t now_us = (uint32_t)micros();
            win_s_mm[win_next] = s_track;
            win_us[win_next] = now_us;
            win_next = (uint8_t)((win_next + 1u) % (PATH_TRACK_DSDT_WIN_N + 1u));
            if (win_cnt < (uint8_t)(PATH_TRACK_DSDT_WIN_N + 1u)) ++win_cnt;
            if (win_cnt >= 2u) {
                const uint8_t oldest = (uint8_t)((win_next + (PATH_TRACK_DSDT_WIN_N + 1u) - win_cnt) %
                                                 (PATH_TRACK_DSDT_WIN_N + 1u));
                const uint32_t dt_us = now_us - win_us[oldest];
                if (dt_us > 0u) {
                    v_meas_mm_s = (s_track - win_s_mm[oldest]) * 1.0e6f / (float)dt_us;
                }
            }
        }

        // 4b) 速度指令 = **里程域**计划前馈（按 s 映射回计划时间查表，不用墙钟）。
        // 位置、航向、速度三者共用同一弧长进度 s，避免"计划按时间推进、车按里程走"错拍。
        const float t_ref = Chassis_Path_TAtS(&plan, s_track);
        Chassis_Path_At(&plan, t_ref, &out);
        float v_cmd = hypotf(out.vx_field_mm_s, out.vy_field_mm_s);
        // 起步保底：s≈0 处计划速度为 0，若不保底 s 永不增长；只在起步 PATH_TRACK_LAUNCH_MM
        // 内生效，避免整条腿被抬速造成"先冲过头再回退"（会浪费里程与时间）。
        if (s_track < PATH_TRACK_LAUNCH_MM && v_cmd < PATH_TRACK_MIN_MOVE_MM_S)
            v_cmd = PATH_TRACK_MIN_MOVE_MM_S;
        if (t_s >= total_s) {
            float v_creep = PATH_TRACK_CREEP_GAIN * de_mm;
            if (v_creep > PATH_TRACK_CREEP_MM_S) v_creep = PATH_TRACK_CREEP_MM_S;
            if (v_creep < PATH_TRACK_CREEP_MIN_MM_S) v_creep = PATH_TRACK_CREEP_MIN_MM_S;
            v_cmd = v_creep;
        } else if (de_mm < PATH_TRACK_CREEP_MM_S / PATH_TRACK_CREEP_GAIN) {
            float v_creep = PATH_TRACK_CREEP_GAIN * de_mm;
            if (v_creep > PATH_TRACK_CREEP_MM_S) v_creep = PATH_TRACK_CREEP_MM_S;
            if (v_cmd < v_creep) v_cmd = v_creep;
        }
        if (v_cmd < 0.0f) v_cmd = 0.0f;

        // 5) 下发：方向 = 闭环前视方向；航向目标与前馈**故意用两个不同评估点**。
        //   · 目标航向 = 计划在**当前**弧长 s_track 处的航向（out.heading_deg，经 TAtS 查表）。
        //     它锚在里程进度上回答"车现在应该朝哪"，不超前。
        //   · 前馈速率 = 计划在 **s_lead = s_track + v_ref·τ** 处的 dθ/ds × v_ref。
        //     τ = PATH_TRACK_YAW_TAU_LEAD_S：只给前馈补执行器相位（2ms 控制拍 + 轮速度环
        //     的一阶滞后），让前馈与执行同时到达。
        // 为什么不像"直觉"那样把目标也一起超前：A/B 实测过，目标也加 lead 会让航向环一路
        // 追一个永远在前面的点，|h − 计划在当前弧长的航向| 峰反而从 3.9° 恶化到 12.8°
        // （不加 lead 是 6.8°）。所以这里的不对称是**实测选出来的**，不是漏改。
        //
        // 前馈量取**解析**计划角速率（不用"s 与 s+20mm 弦差分"）：弦差分在旋转窗两端各有
        // 一次跨窗平均，前馈在窗首偏大约 1.9×、窗尾偏小约 4×；实机因此呈"晚起—中快—早收"
        // （5° 穿越点晚 +6~+30mm、85° 穿越点早 −22~−57mm，CLOSED_LOOP_TRAJ_DIFF.md §2.3）。
        // 解析式在窗的精确弧长边界上给出该点真实值，两端都不截断
        // （用例 test_heading_ff_window_edges 固化这两个比值）。
        // 具体形式是 ω_plan（时间域角速率，经 TAtS 映射到 lead 弧长），而不是
        // "dθ/ds × 实测速率"的乘积——已用同 plant 双公式 A/B 裁决：
        //   g=1.0（= 实机轮速交付 ≈100% 的真实工况）：B(ω_plan) 2.76° vs A(dθ/ds·v_meas) 3.88°
        //     —— B 优 29%，故采纳 B。g=1.0 时物理上 ω_actual = ω_plan，B 取的就是这个量；
        //     A 之所以略差，是因为它的 v_meas 是 100ms 窗口的**滞后估计**，与真值总有偏差。
        //   g=0.78（欠交付，仅鲁棒性参考）：A 2.53° 反而优于 B 5.13° —— 因为此时
        //     ω_actual = dθ/ds·(0.78·v_plan)，用 v_meas 的 A 恰好跟住，而 B 高估 1/0.78 倍。
        //     交付比例越低于 1，两者差异越大；实机是 g≈1，故选 B。
        // 注意：lead 只前移评估点，**不加 τ·ω̇ 二次项**（那是重复计入同一相位）。
        const float v_ref = (v_meas_mm_s > 0.0f) ? v_meas_mm_s : v_cmd;
        const float s_lead = s_track + v_ref * PATH_TRACK_YAW_TAU_LEAD_S;
        // 目标航向已由上面 Chassis_Path_At(TAtS(s_track)) 给出，这里只取前馈，不回填目标。
        chassis_path_out_t o_lead;
        Chassis_Path_At(&plan, Chassis_Path_TAtS(&plan, s_lead), &o_lead);
        const float hr_dps = PATH_TRACK_YAW_FF_GAIN * o_lead.heading_rate_dps;
        Chassis_SetPathSetpoint(v_cmd * dirx, v_cmd * diry, out.heading_deg, hr_dps);

#if CHASSIS_TRAJ_LOG
        // 实机原始轨迹遥测：10Hz，一行包含 Map 位姿/计划-实测进度；不 flush。
        if ((uint32_t)(t_s * 1000.0f) >= traj_next_ms) {
            float mx = 0.0f, my = 0.0f, mh = 0.0f;
            Map_Pose(&mx, &my, &mh);
            Serial.printf("[P] t=%lu x=%.1f y=%.1f h=%.2f hc=%.2f s=%.0f et=%.1f de=%.1f vp=%.0f vm=%.0f\n",
                          (unsigned long)traj_next_ms, (double)mx, (double)my, (double)mh,
                          (double)out.heading_deg, (double)s_track, (double)et_mm,
                          (double)de_mm, (double)v_plan_mm_s, (double)v_meas_mm_s);
            traj_next_ms += 100u;
        }
#endif

        // 只读诊断采样（约 100ms 一点；<=96 点，覆盖最长腿）
        if (diag_n < CHASSIS_RUNPATH_DIAG_N && (uint16_t)(t_s * 1000.0f) >= diag_next_ms) {
            float mx = 0.0f, my = 0.0f, mh = 0.0f;
            Map_Pose(&mx, &my, &mh);
            diag_t_ms[diag_n] = diag_next_ms;
            diag_x_mm[diag_n] = mx;
            diag_y_mm[diag_n] = my;
            diag_h_deg[diag_n] = mh;
            diag_hcmd_deg[diag_n] = out.heading_deg;
            diag_vx_mm_s[diag_n] = v_cmd * dirx;
            diag_vy_mm_s[diag_n] = v_cmd * diry;
            diag_s_mm[diag_n] = s_track;
            diag_et_mm[diag_n] = et_mm;
            diag_de_mm[diag_n] = de_mm;
            diag_vp_mm_s[diag_n] = v_plan_mm_s;
            diag_vm_mm_s[diag_n] = v_meas_mm_s;
            diag_sd_mm[diag_n] = s_des_mm;
            const float serr = fabsf(s_des_mm - s_track);
            if (serr > s_err_max_mm) s_err_max_mm = serr;
            ++diag_n;
            diag_next_ms = (uint16_t)(diag_next_ms + 100u);
        }

        // 6) 完成判据：里程位置到达计划终点（位置判据）。
        // 只在计划时长走完后生效：防止里程过报时在巡航段提前急停；此时若弧长已到腿末
        // 但位置仍差（航向/标度残差），继续按爬行律收口，不因"弧长到点"提前结束。
        t_loop_s = t_s;
        de0_mm = de_mm;
        if (t_s >= total_s && de_mm <= PATH_TRACK_END_TOL_MM) {
            exit_branch = 0u;
            break;
        }
    }

    Chassis_Stop();                          // 腿末：先停平移
    Chassis_Path_At(&plan, total_s, &out);   // 末相位终点航向 = 计划终点航向
    Chassis_SetHeading(out.heading_deg);     // 再保末段航向收稳
    const uint32_t t_settle_us = micros();
    while ((uint32_t)(micros() - t_settle_us) < (uint32_t)MOVE_SETTLE_MS * 1000u) {
        if (action_tick()) { Chassis_Stop(); return 1; }
        if ((uint32_t)(millis() - Imu_LastSampleMs()) > (uint32_t)IMU_STALE_ABORT_MS) {
            Chassis_Stop();
            return 2;
        }
    }
    Chassis_Stop();
#ifdef CHASSIS_HOST_TEST
    // 只读主机诊断（仅 host 回归编译；固件不编译、不写串口、不 flush）。
    // 以前这段 96 行打印 + Serial.flush() 在实机腿末固定阻塞数秒，是"每站到站后等待"的根因之一。
    {
        float mx = 0.0f, my = 0.0f, mh = 0.0f;
        Map_Pose(&mx, &my, &mh);
        Serial.printf("[D] runpath end: total=%.2fs t_loop=%.2fs de0=%.1fmm brk=%u n=%u start=(%.0f,%.0f,%.1f) end=(%.0f,%.0f,%.1f) "
                      "end_h=%.1f tail=%.0f w0=%.3f w1=%.3f n_wp=%u spd=%u smax=%.0f\n",
                      (double)total_s, (double)t_loop_s, (double)de0_mm, (unsigned)exit_branch, (unsigned)diag_n,
                      (double)sx_mm, (double)sy_mm, (double)sh_deg,
                      (double)mx, (double)my, (double)mh,
                      (double)end_h_deg, (double)tail_mm, (double)w0, (double)w1,
                      (unsigned)n, (unsigned)speed_mm_s, (double)s_err_max_mm);
        for (uint8_t i = 0; i < diag_n; ++i) {
            Serial.printf("[D] t=%u x=%.0f y=%.0f h=%.1f hc=%.1f vx=%.0f vy=%.0f s=%.0f et=%.1f de=%.1f "
                          "vp=%.0f vm=%.0f sd=%.0f\n",
                          (unsigned)diag_t_ms[i], (double)diag_x_mm[i], (double)diag_y_mm[i],
                          (double)diag_h_deg[i], (double)diag_hcmd_deg[i],
                          (double)diag_vx_mm_s[i], (double)diag_vy_mm_s[i],
                          (double)diag_s_mm[i], (double)diag_et_mm[i], (double)diag_de_mm[i],
                          (double)diag_vp_mm_s[i], (double)diag_vm_mm_s[i], (double)diag_sd_mm[i]);
        }
    }
#endif
    return 0;
}

// ══ 站点视觉精定位（0x16）════════════════════════════════════════════
// 参考队 Chassis_SeHuanOrientate 的形态："测一段 → 解一步 → 走一步 → 再测"。
// 精度来自就地像素伺服，不建全局坐标、不重播种地图。
// 返回 false 的口径只有两个：视觉没有可用环的持续时长 > ALIGN_FRAME_TIMEOUT_MS
//（= 无新测量，真实数据故障）或被 STOP 中止。不设"整段累计时长"门：只要每轮都有
// 新测量就继续修正——不收敛不是放弃的理由（使用规范：由操作员 0x02 终止）。

// 测量一段：取 ALIGN_FRAME_MIN 个新帧里"面积最大的环"的环心，返回 u/v 均值（px）。
// 为什么要均值：单帧框心随曝光/边缘抖动有 ±1~2px 噪声，经 J 反解直接变成 ±1mm
// 量级的位移指令；均 N 帧把随机噪声压到 1/√N（30 帧 ≈ 亚毫米），修正量才稳定到
// "一步走完再测"能收敛的程度。
// 帧内只取面积最大项：同帧还有误检小框与环内物料球（IS_BALL 已排除），真环在
// 观测位姿下面积大一个数量级。
static bool align_measure_px(float *u_mean_px, float *v_mean_px) {
    uint32_t last_valid_ms = millis();
    uint32_t seen_frames = arm_cam_stats()->vision;
    float sum_u = 0.0f, sum_v = 0.0f;
    int n = 0;
    while (n < ALIGN_FRAME_MIN) {
        if (action_tick()) return false;
        const uint32_t frames = arm_cam_stats()->vision;
        if (frames != seen_frames) {                 // 帧计数变化 = 有新帧
            arm_cam_item_t items[ARM_CAM_MAX_ITEMS];
            uint8_t n_items = 0;
            uint32_t age_ms = 0;
            if (arm_cam_latest(items, &n_items, &age_ms)) {
                int best = -1;
                uint32_t best_area = 0;
                for (int i = 0; i < (int)n_items; ++i) {
                    if (!(items[i].flags & ARM_CAM_IF_VALID)) continue;
                    if (items[i].flags & ARM_CAM_IF_IS_BALL) continue;
                    const uint32_t area = (uint32_t)items[i].w_px * (uint32_t)items[i].h_px;
                    if (area >= best_area) { best_area = area; best = i; }
                }
                if (best >= 0) {
                    sum_u += items[best].cu_px;
                    sum_v += items[best].cv_px;
                    ++n;
                    last_valid_ms = millis();
                }
            }
            // 只认最新帧：回读帧计数，把这一拍里又到达的帧一起吃掉（避免同一帧算两次）。
            seen_frames = arm_cam_stats()->vision;
        }
        // 唯一的超时：窗口内没有新的可用环 = 视觉没有数据，如实中止。
        if ((uint32_t)(millis() - last_valid_ms) > (uint32_t)ALIGN_FRAME_TIMEOUT_MS) return false;
    }
    *u_mean_px = sum_u / (float)n;
    *v_mean_px = sum_v / (float)n;
    return true;
}

// ── 0x16 步长自适应：用"上一步命令 vs 随之变化的像素"在线估增益比（真值/模型）──
// 为什么必须有：ALIGN_J 是标定量，机构/相机一变它就不准；实测偏到 2.2 倍时闭环每步都过冲
// 1.2 倍残差、在容差边缘来回摆（9 轮/12.4s，异常样本 19~46s）。步长按 1/g 缩放后，第一步
// 就把过冲压掉，之后按估计走满。
static float s_align_gain = 1.0f;       // 估计的 真实/模型 增益比（RAM，开机复位）
static bool  s_align_gain_known = false;

// 纯函数（供主机回归直接验证）：model_px = 模型预测的像素变化量，actual_px = 实测变化量。
// 比例落在 [MIN,MAX] 之外视为跳帧/误检，不采信（保留上次估计）。
static float align_gain_update(float prev, float model_px, float actual_px) {
    if (!(model_px > 1e-3f) || !(actual_px > 1e-3f) || !isfinite(actual_px)) return prev;
    const float ratio = actual_px / model_px;
    if (ratio < ALIGN_GAIN_MIN || ratio > ALIGN_GAIN_MAX) return prev;
    float g = prev + (ratio - prev) * ALIGN_GAIN_EMA;
    if (g < ALIGN_GAIN_MIN) g = ALIGN_GAIN_MIN;
    if (g > ALIGN_GAIN_MAX) g = ALIGN_GAIN_MAX;
    return g;
}

// 纯函数：本步该走多远（mm）。model_mag 是 J 反解出的模型修正量；未估出增益时先走半步。
static float align_step_mm(float model_mag_mm, float gain, bool known) {
    const float g = (gain > ALIGN_GAIN_MIN) ? gain : ALIGN_GAIN_MIN;
    const float need = model_mag_mm / g;
    return known ? need : need * ALIGN_GAIN_FIRST_DAMP;
}

// 阻塞：站点视觉精定位。参考队 Chassis_SeHuanOrientate 形态：测一段 → 解一步 → 走一步 → 再测，
// 进带即收手。唯一中止 = 视觉无新测量（ALIGN_FRAME_TIMEOUT_MS）或被 0x02 STOP；
// 没有整段累计时长门/迭代上限/无进展判据：code 只有 0=进带、1=未完成（无测量/被 STOP）。
// 不收敛时一直修正到操作员决定停止——"看不到/改不动/太久"都不是固件放弃的理由。
bool Chassis_AlignRing(chassis_align_result_t *out) {
    float du_px = 0.0f, dv_px = 0.0f;      // 收尾残余像素误差
    float df0_mm = 0.0f, dr0_mm = 0.0f;    // 首次修正量 = 这一程走偏量（车体系）
    bool  first = true;
    // 上一轮的"命令 + 测量"：用来估真实/模型增益比（见 align_gain_update）
    float prev_du = 0.0f, prev_dv = 0.0f, prev_df = 0.0f, prev_dr = 0.0f;
    bool  have_prev = false;
    uint8_t iters = 0;                     // 已执行的修正移动次数
    uint8_t code = 1;                      // 1 = 未完成（默认）

    arm_cam_set_capture_mode(ARM_CAP_PERIODIC);   // 只在精定位窗口内让相机周期上行

    for (;;) {
        float u_px = 0.0f, v_px = 0.0f;
        if (!align_measure_px(&u_px, &v_px)) { code = 1; break; }

        // 像素残差：环心相对参考像素（参考像素 = 车/臂正位时环心的位置）。
        du_px = u_px - ALIGN_REF_U_PX;
        dv_px = v_px - ALIGN_REF_V_PX;

        // J 反解：J 是"车体走 1mm 在像素上产生的位移"（px/mm，2×2，见 Chassis_Config.h），
        // 即 Δe_px = J·(Δf,Δr)ᵀ（f=车头前、r=车体右）。要消掉残差 e=(du,dv)，
        // 就需要 (df,dr) 满足 J·(df,dr) = −e ⇒ (df,dr) = J⁻¹·(−e)：
        //   J = [[j0,j1],[j2,j3]]，J⁻¹ = 1/det·[[j3,−j1],[−j2,j0]]，det = j0·j3 − j1·j2。
        const float det = s_j[0] * s_j[3] - s_j[1] * s_j[2];
        if (!(fabsf(det) > 1e-6f)) { code = 1; break; }   // J 被改成奇异值：无法反解
        const float a = -du_px, b = -dv_px;
        const float df_mm = ( s_j[3] * a - s_j[1] * b) / det;
        const float dr_mm = (-s_j[2] * a + s_j[0] * b) / det;
        const float mag_mm = sqrtf(df_mm * df_mm + dr_mm * dr_mm);

        if (first) {                         // 首步：记下这程的总走偏量
            df0_mm = df_mm;
            dr0_mm = dr_mm;
            first = false;
        }
        if (!isfinite(mag_mm)) { code = 1; break; }
        // 用上一轮"命令 → 像素变化"更新增益估计（真值/模型）。模型预测的像素变化量按 J 算，
        // 实测变化量按残差差值的模算；两者比例就是增益比。
        if (have_prev) {
            const float model_u = s_j[0] * prev_df + s_j[1] * prev_dr;
            const float model_v = s_j[2] * prev_df + s_j[3] * prev_dr;
            const float model_px = sqrtf(model_u * model_u + model_v * model_v);
            const float act_u = du_px - prev_du;
            const float act_v = dv_px - prev_dv;
            const float act_px = sqrtf(act_u * act_u + act_v * act_v);
            s_align_gain = align_gain_update(s_align_gain, model_px, act_px);
            if (model_px > 1e-3f && act_px > 1e-3f &&
                act_px / model_px >= ALIGN_GAIN_MIN && act_px / model_px <= ALIGN_GAIN_MAX) {
                s_align_gain_known = true;
            }
        }
        // 本步该走多远：模型反解量 / 增益估计；未估出增益时先走半步。
        const float need_mm = align_step_mm(mag_mm, s_align_gain, s_align_gain_known);
        // 逐轮埋点（只读遥测）：每轮一行，给出残差像素、反解修正量与本轮用时。
        // 用途：0x16 的时长变异（1.0s ~ 46s）无法从"步边界"反推到底是走偏大还是来回蹭，
        // 这一行能直接看出"每轮走多少、走几轮"。
        Serial.printf("[C] align it=%u u=%.1f v=%.1f df=%.1f dr=%.1f mag=%.1f need=%.1f g=%.2f%s tol=%.1f t=%lums\n",
                      (unsigned)iters, (double)du_px, (double)dv_px,
                      (double)df_mm, (double)dr_mm, (double)mag_mm, (double)need_mm,
                      (double)s_align_gain, s_align_gain_known ? "" : "(初值)",
                      (double)s_align_tol_mm, (unsigned long)millis());
        if (need_mm <= s_align_tol_mm) { code = 0; break; }   // 进精度带（按真值口径判）

        // 车体系 (f 前, r 右) → 场地系方向：车头=(cos h,sin h)、车体右=(−sin h,cos h)。
        const float h = Map_HeadingDeg() * CH_DEG2RAD;
        const float c = cosf(h), s = sinf(h);
        const float fx = df_mm * c - dr_mm * s;
        const float fy = df_mm * s + dr_mm * c;

        // 记下本轮"实际下发的命令 + 测量"，下一轮据此更新增益估计。
        // 必须按 need/mag 缩放后再记：增益比是"实测像素变化 / 本条命令的模型预测变化"，
        // 拿未缩放的 (df,dr) 去算会把阻尼系数也算进增益里，估计值偏小。
        const float cmd_scale = need_mm / mag_mm;
        prev_du = du_px; prev_dv = dv_px;
        prev_df = df_mm * cmd_scale; prev_dr = dr_mm * cmd_scale;
        have_prev = true;
        // 命令距离 = 需要量 − 停表提前量（见 ALIGN_STOP_LEAD_MM）：本层每次移动都会多滑
        // 约 ALIGN_STOP_LEAD_MM，减掉它交付量才与残差对得上，否则每步过头、残差反号成极限环。
        // 下限 1mm：仍有残差时给一个最小步，让滞后那一段也有位移（不设 0＝不发空步）。
        float cmd_mm = need_mm - ALIGN_STOP_LEAD_MM;
        if (cmd_mm < 1.0f) cmd_mm = 1.0f;
        // 单位方向 × ALIGN_SPEED_MM_S，走 cmd_mm 再回到测量。
        if (!Chassis_MoveOnce(fx / mag_mm * s_align_speed_mm_s,
                              fy / mag_mm * s_align_speed_mm_s, cmd_mm)) {
            code = 1;                        // 被 STOP 中止
            break;
        }
        ++iters;
    }

    arm_cam_set_capture_mode(ARM_CAP_STANDBY);   // 动作窗口结束，相机回待机
    if (out != NULL) {
        out->code    = code;
        out->iters   = iters;
        out->du_px   = du_px;
        out->dv_px   = dv_px;
        out->df0_mm  = df0_mm;
        out->dr0_mm  = dr0_mm;
    }
    return code == 0;
}

// 0x16 参数运行时修改：id 0..3=J 四元，4=tol(mm)，5=speed(mm/s)。
// 只拒绝非有限值（NaN/Inf），不做范围限制——限幅属于验证，不属于运行时。
bool Chassis_AlignSetParam(uint8_t id, float value) {
    if (!isfinite(value)) return false;
    switch (id) {
    case 0: case 1: case 2: case 3: s_j[id] = value; return true;
    case 4: s_align_tol_mm = value; return true;
    case 5: s_align_speed_mm_s = value; return true;
    default: return false;               // id 只有 0..5（头文件契约）
    }
}
