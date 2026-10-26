// ══ 底盘运动原语 + 2ms 控制任务 ═══════════════════════════════════════════
// 职责：世界系速度 →（实测航向旋到车体）→ 麦轮逆解，航向 PID 的 ω_ccw 叠加进四轮；
//       阻塞动作（MoveOnce/MoveTo/MoveBody/TurnTo/TurnBy/AlignRing）在命令任务里
//       按墙钟剖面推进，期间控制任务照常运行。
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

// 正弦速度剖面的瞬时速度（mm/s）：0→v_max 平滑加速 → 匀速 → v_max→0 平滑减速。
// t_s：动作开始后的秒数；ramp_s：单段加/减速时长；total_s：整段时长。
static float sine_speed_at(float t_s, float v_max, float ramp_s, float total_s) {
    if (t_s < ramp_s) {
        return v_max * (0.5f - 0.5f * cosf(CH_PI * t_s / ramp_s));
    }
    if (t_s < total_s - ramp_s) return v_max;
    return v_max * (0.5f - 0.5f * cosf(CH_PI * (total_s - t_s) / ramp_s));
}

// ══ 阻塞动作 ══════════════════════════════════════════════════════════
// 阻塞：按世界系方向 (vx,vy) 平移 dist_mm，期间保持"当前航向目标"。
// 不重新取实测航向：目标只由命令/标定给出，动作内用估计值重定义它会把估计误差
// 固化进下一动作（参考队 Need_Value 只累加命令增量，从不取实测）。
// 0=正常走完；1=被用户 STOP 中止（此时电机已停）。dist<=0 直接返回 0。
bool Chassis_MoveOnce(float vx_field_mm_s, float vy_field_mm_s, float dist_mm) {
    const float v = hypotf(vx_field_mm_s, vy_field_mm_s);
    if (dist_mm <= 0.0f || v <= 0.0f) return true;   // 没有方向/距离可走
    const float ux = vx_field_mm_s / v;              // 世界系单位方向，整段不变
    const float uy = vy_field_mm_s / v;

    // ── 时间剖面（世界系方向恒定，只按距离算时间）──────────────────
    // 正弦加/减速段 v(t) = V·(0.5 − 0.5·cos(πt/T_r))，单段位移
    //     ∫₀^{T_r} v dt = V·T_r/2，
    // 所以"加速段 + 减速段"合计走 V·T_r。
    //  · 长距（dist > V·T_r）：T_r = MOVE_RAMP_MS/1000，中间补匀速段
    //    T_c = (dist − V·T_r)/V，总时长 = 2T_r + T_c。
    //  · 短距（dist ≤ V·T_r，放不下两个标称 ramp）：退化为三角剖面——峰值仍取 V，
    //    把 ramp 缩短到 T_r′ = dist/V，于是两段合计位移 V·T_r′ = dist，
    //    总时长 = 2T_r′ = 2·dist/V（无匀速段）。
    const float T_ramp_nom = (float)MOVE_RAMP_MS * 0.001f;
    const float d_ramp = v * T_ramp_nom;
    float T_ramp, T_total;
    if (dist_mm <= d_ramp) {
        T_ramp  = dist_mm / v;
        T_total = 2.0f * T_ramp;
    } else {
        T_ramp  = T_ramp_nom;
        T_total = 2.0f * T_ramp + (dist_mm - d_ramp) / v;
    }

    // 墙钟驱动（micros 而不是数拍数：vTaskDelay 有毫秒级抖动，数拍会让速度剖面
    // 与实际时间脱钩，走出的距离就漂）。
    const uint32_t t0_us = micros();
    for (;;) {
        if (action_tick()) { Chassis_Stop(); return false; }
        const float t_s = (float)(uint32_t)(micros() - t0_us) * 1.0e-6f;
        if (t_s >= T_total) break;
        const float sp = sine_speed_at(t_s, v, T_ramp, T_total);
        Chassis_SetSpeed(ux * sp, uy * sp);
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

// ══ 连续路径执行（0x0C PATH_LEG）：一条腿 ═════════════════════════════
// 阻塞：点位序列（场地系 mm，不含起点）→ Chassis_Path 编译成时间参数化计划
// （C2 连续路径：折线 + 内点 κ 连续圆角；航向与平移解耦的梯形 ω）→ 按 micros 墙钟逐拍查表下发：
//   每拍 Chassis_Path_At(t) → Chassis_SetPathSetpoint(世界系速度, 参考航向, 航向速率前馈)。
// 腿内不停车、无到位判定；计划退化/几何不可执行（点位重合、折返尖点、圆角放不下等）时不动作，返回 2。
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
    uint8_t diag_n = 0;
    uint16_t diag_next_ms = 0;

    // 墙钟推进（与 MoveOnce 同理：micros 而不是数拍，vTaskDelay 抖动不影响时间剖面）。
    const uint32_t t0_us = micros();
    chassis_path_out_t out;
    for (;;) {
        if (action_tick()) { Chassis_Stop(); return 1; }       // 2ms 一拍，兼查 STOP
        // IMU 停更 = 传感器故障：Map 航向冻结后继续按前馈走会方向错乱，
        // 与 TurnTo 同一判据（真实故障才中止，不是"等太久/没进展"）。
        if ((uint32_t)(millis() - Imu_LastSampleMs()) > (uint32_t)IMU_STALE_ABORT_MS) {
            Chassis_Stop();
            return 2;
        }
        const float t_s = (float)(uint32_t)(micros() - t0_us) * 1.0e-6f;
        if (t_s >= total_s) break;
        Chassis_Path_At(&plan, t_s, &out);
        Chassis_SetPathSetpoint(out.vx_field_mm_s, out.vy_field_mm_s,
                                out.heading_deg, out.heading_rate_dps);
        // 只读诊断采样（约 100ms 一点；<=96 点，覆盖最长腿）
        if (diag_n < CHASSIS_RUNPATH_DIAG_N && (uint16_t)(t_s * 1000.0f) >= diag_next_ms) {
            float mx = 0.0f, my = 0.0f, mh = 0.0f;
            Map_Pose(&mx, &my, &mh);
            diag_t_ms[diag_n] = diag_next_ms;
            diag_x_mm[diag_n] = mx;
            diag_y_mm[diag_n] = my;
            diag_h_deg[diag_n] = mh;
            diag_hcmd_deg[diag_n] = out.heading_deg;
            diag_vx_mm_s[diag_n] = out.vx_field_mm_s;
            diag_vy_mm_s[diag_n] = out.vy_field_mm_s;
            ++diag_n;
            diag_next_ms = (uint16_t)(diag_next_ms + 100u);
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
    // 只读诊断：打印本腿计划参数与轨迹（腿末/停稳后，不影响运动时序）
    {
        float mx = 0.0f, my = 0.0f, mh = 0.0f;
        Map_Pose(&mx, &my, &mh);
        Serial.printf("[D] runpath end: total=%.2fs n=%u start=(%.0f,%.0f,%.1f) end=(%.0f,%.0f,%.1f) "
                      "end_h=%.1f tail=%.0f w0=%.3f w1=%.3f n_wp=%u spd=%u\n",
                      (double)total_s, (unsigned)diag_n,
                      (double)sx_mm, (double)sy_mm, (double)sh_deg,
                      (double)mx, (double)my, (double)mh,
                      (double)end_h_deg, (double)tail_mm, (double)w0, (double)w1,
                      (unsigned)n, (unsigned)speed_mm_s);
        for (uint8_t i = 0; i < diag_n; ++i) {
            Serial.printf("[D] t=%u x=%.0f y=%.0f h=%.1f hc=%.1f vx=%.0f vy=%.0f\n",
                          (unsigned)diag_t_ms[i], (double)diag_x_mm[i], (double)diag_y_mm[i],
                          (double)diag_h_deg[i], (double)diag_hcmd_deg[i],
                          (double)diag_vx_mm_s[i], (double)diag_vy_mm_s[i]);
        }
        Serial.flush();
    }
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

// 阻塞：站点视觉精定位。参考队 Chassis_SeHuanOrientate 形态：测一段 → 解一步 → 走一步 → 再测，
// 进带即收手。唯一中止 = 视觉无新测量（ALIGN_FRAME_TIMEOUT_MS）或被 0x02 STOP；
// 没有整段累计时长门/迭代上限/无进展判据：code 只有 0=进带、1=未完成（无测量/被 STOP）。
// 不收敛时一直修正到操作员决定停止——"看不到/改不动/太久"都不是固件放弃的理由。
bool Chassis_AlignRing(chassis_align_result_t *out) {
    float du_px = 0.0f, dv_px = 0.0f;      // 收尾残余像素误差
    float df0_mm = 0.0f, dr0_mm = 0.0f;    // 首次修正量 = 这一程走偏量（车体系）
    bool  first = true;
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
        if (mag_mm <= s_align_tol_mm) { code = 0; break; }   // 进精度带

        // 车体系 (f 前, r 右) → 场地系方向：车头=(cos h,sin h)、车体右=(−sin h,cos h)。
        const float h = Map_HeadingDeg() * CH_DEG2RAD;
        const float c = cosf(h), s = sinf(h);
        const float fx = df_mm * c - dr_mm * s;
        const float fy = df_mm * s + dr_mm * c;

        // 单位方向 × ALIGN_SPEED_MM_S，走这一步 mag_mm 再回到测量。
        if (!Chassis_MoveOnce(fx / mag_mm * s_align_speed_mm_s,
                              fy / mag_mm * s_align_speed_mm_s, mag_mm)) {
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
