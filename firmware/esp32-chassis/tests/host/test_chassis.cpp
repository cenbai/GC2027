// 主机回归 2/4：Chassis 阻塞动作（真实 src/chassis/Chassis.cpp）+ 2ms 控制拍符号
// 编译方式：直接 #include 真实 .cpp（白盒：同 TU 可见文件级 static 控制量，用来采样
// 时间剖面/观察控制拍输出），依赖 Map/Mecanum/arm_cam 的替身与伪 FreeRTOS（stubs/）。
// 覆盖：
//   1) MoveOnce 长距梯形剖面：速度积分 = 设定距离；巡航段存在；总时长 = 剖面+归位
//   2) MoveOnce 短距三角剖面：峰值仍取 V、无巡航平台、总时长 = 2*dist/V + 归位
//   3) STOP 请求：动作立刻返回 false（电机已停，不推进时钟）
//   4) TurnTo：航向收敛判据（连续 YAW_SETTLE_TICKS 拍进死区）与 IMU 传感器停更中止
//   5) 2ms 控制拍：世界速度按实测航向旋到车体；航向环 ω 符号使视觉角收敛
//   6) MoveTo / MoveBody：世界系方向换算（heading=90° 时车头前 = 世界 +y）
//   7) AlignRing：J 反解 = -J^-1·e；出口只有 进带(0) / 未完成(1)
//  10) 航向链路：动作不重取实测、停止不覆写目标、相对转累加目标、空闲不跑航向环
#include <cstdio>
#include <cmath>
#include <vector>
#include <algorithm>
#include <cstring>

#include "../../src/chassis/Chassis.cpp"

// ══ 依赖替身 ════════════════════════════════════════════════════════════
static float g_map_x = 0.0f, g_map_y = 0.0f, g_map_h_deg = 0.0f;

float Map_HeadingDeg(void) { return g_map_h_deg; }
void Map_Pose(float *x_mm, float *y_mm, float *heading_deg) {
    if (x_mm) *x_mm = g_map_x;
    if (y_mm) *y_mm = g_map_y;
    if (heading_deg) *heading_deg = g_map_h_deg;
}

struct DriveCall { float vx_f, vy_l, omega; };
static std::vector<DriveCall> g_drive;
static int g_mecanum_stops = 0;
void Mecanum_Drive(float vx_f_mm_s, float vy_l_mm_s, float omega_ccw_dps) {
    g_drive.push_back({vx_f_mm_s, vy_l_mm_s, omega_ccw_dps});
}
void Mecanum_Stop(void) { ++g_mecanum_stops; }

// ── 里程替身：MoveOnce / AlignRing 的完成判据读"轮里程位置"，
// 所以动作期间必须每拍产一组里程增量（理想 plant：实际速度 = 指令）。
static std::vector<float> g_odom_dx, g_odom_dy;

uint32_t Mecanum_DeltaSeq(void) { return (uint32_t)g_odom_dx.size(); }

bool Mecanum_ReadDelta(uint32_t *cursor, float *dx_f_mm, float *dy_l_mm) {
    if (!cursor) return false;
    const uint32_t head = (uint32_t)g_odom_dx.size();
    uint32_t c = *cursor;
    if (c > head) c = head;
    float ax = 0.0f, ay = 0.0f;
    bool any = false;
    for (uint32_t i = c; i < head; ++i) {
        ax += g_odom_dx[i];
        ay += g_odom_dy[i];
        any = true;
    }
    *cursor = head;
    if (dx_f_mm) *dx_f_mm = ax;
    if (dy_l_mm) *dy_l_mm = ay;
    return any;
}
void StepMotor_BrakeNow(void) {}   // 执行器层替身（主机测试不跑 CAN）

// 臂端相机替身：vision 计数由 host_on_tick 钩子推进，模拟 2ms 一拍到达新帧。
static arm_cam_stats_t g_camstats;
static arm_cam_item_t g_items[2];
static uint8_t g_items_n = 0;
static bool g_vision_enabled = true;
static std::vector<uint8_t> g_cap_modes;

extern "C" {
const arm_cam_stats_t *arm_cam_stats(void) { return &g_camstats; }
bool arm_cam_latest(arm_cam_item_t *out, uint8_t *n_items, uint32_t *age_ms) {
    if (g_camstats.vision == 0 || g_items_n == 0) return false;
    if (out && n_items) { std::memcpy(out, g_items, g_items_n * sizeof(arm_cam_item_t)); *n_items = g_items_n; }
    if (age_ms) *age_ms = 1;
    return true;
}
bool arm_cam_set_capture_mode(uint8_t mode) { g_cap_modes.push_back(mode); return true; }
}

// Imu 替身：默认跟随主机时钟（样本一直在更新）；g_imu_stale=true 时模拟传感器停更。
static bool g_imu_stale = false;
uint32_t Imu_LastSampleMs(void) {
    return g_imu_stale ? 0u : (uint32_t)(host_us / 1000u);
}

// ══ 测试工具 ════════════════════════════════════════════════════════════
static int g_fail = 0;
#define CHECK(cond) do { if (!(cond)) { \
    std::fprintf(stderr, "FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); ++g_fail; } } while (0)
#define CHECK_NEAR(a, b, tol) do { const double _a = (a), _b = (b), _t = (tol); \
    if (!(std::fabs(_a - _b) <= _t)) { std::fprintf(stderr, \
        "FAIL %s:%d  |%s - %s| = |%.6f - %.6f| > %g\n", \
        __FILE__, __LINE__, #a, #b, _a, _b, _t); ++g_fail; } } while (0)

// 采样钩子：记录每 2ms 拍"当前生效"的控制量（vTaskDelay 返回前调用）
static std::vector<float> g_samp_vx, g_samp_vy, g_samp_w;
static void sample_hook(void) {
    g_samp_vx.push_back((float)s_vx_field_mm_s);
    g_samp_vy.push_back((float)s_vy_field_mm_s);
    g_samp_w.push_back(0.0f);
    // MoveOnce 末端按轮里程补足：把本拍世界系速度积分成车体系增量喂给里程替身
    // （理想 plant：实际速度=指令）。没有它，动作会一直等里程而挂死。
    const float h = Map_HeadingDeg() * 0.017453292519943295f;
    const float c = std::cos(h), sn = std::sin(h);
    g_odom_dx.push_back((float)(((double)s_vx_field_mm_s * c + (double)s_vy_field_mm_s * sn) * 0.002));
    g_odom_dy.push_back((float)(((double)s_vx_field_mm_s * sn - (double)s_vy_field_mm_s * c) * 0.002));
}
static void align_frame_hook(void) {
    if (g_vision_enabled) ++g_camstats.vision;
    // 同时采样控制量：精定位里唯一一次修正移动的指令方向由它观察
    g_samp_vx.push_back((float)s_vx_field_mm_s);
    g_samp_vy.push_back((float)s_vy_field_mm_s);
    // 里程增量（理想 plant：实际=指令）：MoveOnce 的完成判据是**里程位置**，
    // 没有里程增量会按"编码器/CAN 无数据"如实中止（旧口径是墙钟到点，故以前不需要）。
    const float h = Map_HeadingDeg() * 0.017453292519943295f;
    const float c = std::cos(h), sn = std::sin(h);
    g_odom_dx.push_back((float)(((double)s_vx_field_mm_s * c + (double)s_vy_field_mm_s * sn) * 0.002));
    g_odom_dy.push_back((float)(((double)s_vx_field_mm_s * sn - (double)s_vy_field_mm_s * c) * 0.002));
}
static float g_turn_step = 0.0f, g_turn_target = 0.0f;
static void turn_converge_hook(void) {
    if (g_turn_step > 0.0f) {
        if (g_map_h_deg < g_turn_target) g_map_h_deg = std::fmin(g_turn_target, g_map_h_deg + g_turn_step);
        else g_map_h_deg = std::fmax(g_turn_target, g_map_h_deg - g_turn_step);
    }
}

static void reset_all(void) {
    host_reset_clock();
    host_vtask_limit = -1;
    host_on_tick = nullptr;
    g_map_x = g_map_y = 0.0f;
    g_map_h_deg = 0.0f;
    g_drive.clear();
    g_mecanum_stops = 0;
    g_samp_vx.clear(); g_samp_vy.clear(); g_samp_w.clear();
    g_odom_dx.clear(); g_odom_dy.clear();
    g_camstats = arm_cam_stats_t{};
    g_items_n = 0;
    g_vision_enabled = true;
    g_cap_modes.clear();
    g_turn_step = 0.0f; g_turn_target = 0.0f;
    g_imu_stale = false;
}

// 直接调用 FreeRTOS 任务函数，跑 ticks 拍后抛出退出（不修改源码，利用桩的逃生口）
static bool run_task(void (*fn)(void *), int ticks) {
    host_vtask_calls = 0;
    host_vtask_limit = ticks;
    try {
        fn(nullptr);
    } catch (const HostStopTask &) {
        return true;
    }
    return false;
}

static double integrate_translation(const std::vector<float> &vx, const std::vector<float> &vy) {
    double s = 0.0;
    for (size_t i = 0; i < vx.size(); ++i) s += std::hypot((double)vx[i], (double)vy[i]) * 0.002;
    return s;
}

// ══ 1) 长距梯形剖面 ═════════════════════════════════════════════════════
static void test_move_profile_long(void) {
    reset_all();
    host_on_tick = sample_hook;
    const float V = 300.0f, dist = 200.0f;
    const bool ok = Chassis_MoveOnce(V, 0.0f, dist);
    host_on_tick = nullptr;
    CHECK(ok);
    CHECK(g_samp_vx.size() > 400);
    // MoveOnce 现在是位置闭环（v = v_ff + KP·Δs），巡航段速度会在 V 附近小幅修正，
    // 不再严格等于 V；按 ±2% 带计数，仍然验证"存在匀速平台"。
    const int cruise = (int)std::count_if(g_samp_vx.begin(), g_samp_vx.end(),
        [V](float v) { return v >= V * 0.98f && v <= V * 1.02f; });
    CHECK(cruise > 100);   // 长距必须有匀速平台
    // 完成判据 = 里程位置到目标（MOVE_END_TOL_MM），指令积分距离因此比设定距离少一个容差；
    // 墙钟不再是判据——时长只做量级核对（正弦起步 + 刹车包线 + 归位 100ms）。
    const double moved = integrate_translation(g_samp_vx, g_samp_vy);
    CHECK_NEAR(moved, dist - (double)MOVE_END_TOL_MM, 1.0);
    const double elapsed_ms = (double)host_us / 1000.0;
    CHECK(elapsed_ms > 800.0 && elapsed_ms < 1100.0);
    std::printf("  long: moved=%.2fmm (set %.0f) cruise_samples=%d elapsed=%.1fms\n",
                moved, (double)dist, cruise, (double)host_us / 1000.0);
}

// ══ 2) 短距三角剖面 ═════════════════════════════════════════════════════
static void test_move_profile_short(void) {
    reset_all();
    host_on_tick = sample_hook;
    const float V = 300.0f, dist = 40.0f;   // 40 < V*T_ramp=60 ⇒ 放不下两个标称 ramp
    const bool ok = Chassis_MoveOnce(V, 0.0f, dist);
    host_on_tick = nullptr;
    CHECK(ok);
    // 短距不放匀速平台。两条契约：
    //  ① 指令**永不超过** V；
    //  ② 落在 V 上的采样不超过 25%（峰值由刹车包线决定 ⇒ 正常到不了 V）。
    int run = 0, plateau = 0, at_v = 0;
    for (float s : g_samp_vx) {
        if (s > V + 1.0e-3f) CHECK(false);
        if (s == V) { ++at_v; ++run; if (run > plateau) plateau = run; } else { run = 0; }
    }
    CHECK(plateau <= (int)(g_samp_vx.size() / 4));
    const double moved = integrate_translation(g_samp_vx, g_samp_vy);
    CHECK_NEAR(moved, dist - (double)MOVE_END_TOL_MM, 1.0);   // 同样按里程位置收口
    // 峰值不再取 V：短距的峰值由**刹车包线** √(2·裕量·a·剩距) 决定（取 V 会要求
    // π/2·V²/dist 的加速度，40mm 档是 3534mm/s²，驱动器交付不出来 ⇒ 收不了口）。
    const float peak = *std::max_element(g_samp_vx.begin(), g_samp_vx.end());
    CHECK(peak <= V);
    CHECK(peak > 150.0f);
    const double elapsed_ms = (double)host_us / 1000.0;
    CHECK(elapsed_ms > 300.0 && elapsed_ms < 560.0);
    std::printf("  short: moved=%.2fmm (set %.0f) peak=%.1f elapsed=%.1fms\n",
                moved, (double)dist, (double)peak, (double)host_us / 1000.0);
}

// ══ 3) STOP 立刻中止 ════════════════════════════════════════════════════
static void test_move_stop(void) {
    reset_all();
    host_on_tick = sample_hook;
    Chassis_RequestStop();
    const bool ok = Chassis_MoveOnce(300.0f, 0.0f, 500.0f);
    host_on_tick = nullptr;
    Chassis_ClearStopRequest();
    CHECK(!ok);
    CHECK(host_us <= 2000u);                       // 第一拍就返回，不推进动作
    CHECK(s_vx_field_mm_s == 0.0f);                // 速度目标已清零（下一控制拍下发 0）
    CHECK(s_vy_field_mm_s == 0.0f);
}

// ══ 4) TurnTo 收敛 / IMU 传感器停更中止 ═══════════════════════════════════
static void test_turn_to_converge(void) {
    reset_all();
    g_map_h_deg = 0.0f;
    g_turn_target = 90.0f; g_turn_step = 10.0f;
    host_on_tick = turn_converge_hook;
    const bool ok = Chassis_TurnTo(90.0f);
    host_on_tick = nullptr;
    CHECK(ok);
    CHECK_NEAR(g_map_h_deg, 90.0f, 1e-3);
    // 收敛后还需连续 YAW_SETTLE_TICKS 拍在死区内才收手：10 拍 × 2ms
    CHECK_NEAR((double)host_us / 1000.0, 20.0, 2.0);
    std::printf("  turn: heading=%.1f° elapsed=%.1fms\n", (double)g_map_h_deg, (double)host_us / 1000.0);
}

static void test_turn_to_imu_stale(void) {
    reset_all();
    g_map_h_deg = 0.0f;   // 航向永不变化（但真正的判据是"IMU 样本是否更新"）
    g_imu_stale = true;
    const bool ok = Chassis_TurnTo(45.0f);
    CHECK(!ok);
    // 有数据就不放弃：唯一中止 = 样本停更 > IMU_STALE_ABORT_MS
    CHECK_NEAR((double)host_us / 1000.0, (double)IMU_STALE_ABORT_MS, 4.0);
    CHECK(Serial.log.find("IMU 样本停更") != std::string::npos);
}

// ══ 5) 2ms 控制拍：世界→车体旋转 + 航向环符号 ════════════════════════════
static void test_ctrl_task_signs(void) {
    reset_all();
    g_map_h_deg = 0.0f;
    Chassis_Init();   // PID 初始化；xTaskCreatePinnedToCore 在桩里只记不跑

    // 航向 0°（朝东）：世界 +x 速度应原样进车头前
    g_drive.clear();
    Chassis_SetSpeed(100.0f, 0.0f);
    CHECK(run_task(chassis_ctrl_task, 1));
    CHECK(g_drive.size() == 1);
    CHECK_NEAR(g_drive.back().vx_f, 100.0f, 1e-3);
    CHECK_NEAR(g_drive.back().vy_l, 0.0f, 1e-3);

    // 航向 90°（朝南）：世界 +x（东）→ 车体左，vy_l=+100，vx_f≈0
    g_map_h_deg = 90.0f;
    g_drive.clear();
    Chassis_SetSpeed(100.0f, 0.0f);
    CHECK(run_task(chassis_ctrl_task, 1));
    CHECK(g_drive.size() == 1);
    CHECK_NEAR(g_drive.back().vx_f, 0.0f, 1e-3);
    CHECK_NEAR(g_drive.back().vy_l, 100.0f, 1e-3);

    // 航向环符号：heading=0、目标=+10° ⇒ err>0 ⇒ ω<0（逆时针为正，ω<0 让视觉角增大）
    g_map_h_deg = 0.0f;
    g_drive.clear();
    Chassis_SetHeading(10.0f);
    CHECK(run_task(chassis_ctrl_task, 1));
    CHECK(g_drive.size() == 1);
    CHECK(g_drive.back().omega < -1.0f);
    const float first_omega = g_drive.back().omega;
    // 第二拍：误差不变，Kd 项归零，仅 Kp ⇒ ω = -Kp*10 = -40°/s
    g_drive.clear();
    CHECK(run_task(chassis_ctrl_task, 1));
    CHECK(g_drive.size() == 1);
    CHECK_NEAR(g_drive.back().omega, -YAW_KP * 10.0f, 1e-3);
    std::printf("  ctrl: omega_first=%.1f°/s omega_steady=%.1f°/s\n",
                (double)first_omega, (double)g_drive.back().omega);

    // 死区内不纠偏：err=0.2° < YAW_DEADBAND_DEG ⇒ ω=0
    g_map_h_deg = 0.0f;
    g_drive.clear();
    Chassis_SetHeading(0.2f);
    CHECK(run_task(chassis_ctrl_task, 1));
    CHECK(g_drive.size() == 1);
    CHECK(g_drive.back().omega == 0.0f);

    // STOP 标志：控制拍只发停车，不发速度
    g_drive.clear();
    Chassis_SetSpeed(100.0f, 0.0f);
    Chassis_RequestStop();
    CHECK(run_task(chassis_ctrl_task, 1));
    CHECK(g_mecanum_stops >= 1);
    Chassis_ClearStopRequest();
}

// ══ 6) MoveBody / MoveTo 世界系方向换算 ══════════════════════════════════
static void test_body_world_direction(void) {
    reset_all();
    g_map_h_deg = 90.0f;   // 车头朝南
    host_on_tick = sample_hook;
    CHECK(Chassis_MoveBody(100, 0, 100));   // 车头前 100mm = 世界 +y（南）
    host_on_tick = nullptr;
    double sum_vx = 0.0, sum_vy = 0.0;
    for (size_t i = 0; i < g_samp_vx.size(); ++i) { sum_vx += g_samp_vx[i] * 0.002; sum_vy += g_samp_vy[i] * 0.002; }
    CHECK_NEAR(sum_vx, 0.0, 0.5);
    CHECK_NEAR(sum_vy, 100.0 - (double)MOVE_END_TOL_MM, 1.0);

    reset_all();
    g_map_x = 0.0f; g_map_y = 0.0f; g_map_h_deg = 0.0f;
    host_on_tick = sample_hook;
    CHECK(Chassis_MoveTo(0, 100, 100));     // 场地 +y（南）
    host_on_tick = nullptr;
    double s_vx = 0.0, s_vy = 0.0;
    for (size_t i = 0; i < g_samp_vx.size(); ++i) { s_vx += g_samp_vx[i] * 0.002; s_vy += g_samp_vy[i] * 0.002; }
    CHECK_NEAR(s_vx, 0.0, 0.5);
    CHECK_NEAR(s_vy, 100.0 - (double)MOVE_END_TOL_MM, 1.0);
}

// ══ 6b) 平移终点精度：驱动器加减速受限的 plant（过冲回归）═══════════════════
// 为什么要有这个 plant：MoveOnce 的完成判据曾是"正弦剖面时长到点"，速度上限又恰好是 V
// （只许减速追赶）；而驱动器按 MOTOR_ACCEL=200（≈MOTOR_ACC_MM_S2）跟随，500mm/s 下正弦
// 减速段要求 π/2·V/T_ramp = 3925mm/s²（能力的 2.1 倍）——轮子跟不上，剖面结束时车还在
// 滑行，位置环已退出、无从修正。实测（本 plant）：250mm 命令实走 271mm，直行/蟹行同幅
// +20.7mm，与实机保底到站 9~30mm 的过冲同量级。改后（距离域刹车包线 + 位置判据）：
// 同一 plant 同一命令误差 +1.0mm。
// plant 只建模三件已定事实：① 轮速按 MOTOR_ACC_MM_S2 跟随；② 里程 20ms 成组；
// ③ Map 位姿由另一个 20ms 任务消费增量环 ⇒ 观测比物理滞后一组。
static float g_pa_mm_s2 = MOTOR_ACC_MM_S2;      // 驱动器实际加/减速度（可调低模拟弱驱动器）
static float g_pw[4] = {0.0f, 0.0f, 0.0f, 0.0f}; // 四轮实际速度（每轮独立限幅）
static float g_pvx_f = 0.0f, g_pvy_l = 0.0f;    // 车体实际速度
static float g_ppx = 0.0f, g_ppy = 0.0f;        // 物理位置（世界系）
static std::vector<float> g_ph_x, g_ph_y;       // 已上报位置历史（Map 观测滞后用）
static float g_pacc_x = 0.0f, g_pacc_y = 0.0f;
static int   g_pacc_n = 0;
static float g_pv_peak = 0.0f;

static void move_plant_hook(void) {
    const float dt = 0.002f;
    const float h = g_map_h_deg * 0.017453292519943295f;
    const float c = std::cos(h), sn = std::sin(h);
    const float cf = (float)s_vx_field_mm_s * c + (float)s_vy_field_mm_s * sn;
    const float cl = (float)s_vx_field_mm_s * sn - (float)s_vy_field_mm_s * c;
    // 车体指令 → 四轮速度（与 Mecanum 同一份逆解；含命令侧增益预补偿），**每轮独立限幅**。
    // 为什么必须逐轮限：斜行时四个轮速是 |vx|+|vy| 的组合（45° = 1.414×车速），
    // 驱动器限幅加在轮上 ⇒ 车身可用加速度被杠杆 |u_f|+|u_l| 压低。按车身矢量限幅
    // 会把斜行段的刹车能力高估 √2 倍（实机出站口 45° 斜行 283mm 命令实走 ~332mm）。
    const float vxc = cf / MOVE_GAIN_F, vyc = cl / MOVE_GAIN_L;
    const float wcmd[4] = {-(vxc + vyc), (-vxc + vyc), (-vxc + vyc), -(vxc + vyc)};
    const float dw_max = g_pa_mm_s2 * dt;
    for (int i = 0; i < 4; ++i) {
        const float dw = wcmd[i] - g_pw[i];
        g_pw[i] += (dw > dw_max) ? dw_max : ((dw < -dw_max) ? -dw_max : dw);
    }
    // 正运动学（与 Mecanum 里程计同一套极性）→ 轮速隐含车体速度 → 乘增益 = 车体实际速度
    const float vx_imp = -(g_pw[0] + g_pw[1] + g_pw[2] + g_pw[3]) / 4.0f;
    const float vy_imp = (-g_pw[0] + g_pw[1] + g_pw[2] - g_pw[3]) / 4.0f;
    g_pvx_f = vx_imp * MOVE_GAIN_F;
    g_pvy_l = vy_imp * MOVE_GAIN_L;
    g_pv_peak = std::fmax(g_pv_peak, std::sqrt(g_pvx_f * g_pvx_f + g_pvy_l * g_pvy_l));
    const float dxw = g_pvx_f * c + g_pvy_l * sn;
    const float dyw = g_pvx_f * sn - g_pvy_l * c;
    g_ppx += dxw * dt;
    g_ppy += dyw * dt;
    g_pacc_x += g_pvx_f * dt;
    g_pacc_y += g_pvy_l * dt;
    if (++g_pacc_n >= 10) {                     // ODOM_PERIOD_MS = 20ms 一组
        g_odom_dx.push_back(g_pacc_x);
        g_odom_dy.push_back(g_pacc_y);
        g_pacc_x = g_pacc_y = 0.0f;
        g_pacc_n = 0;
        g_ph_x.push_back(g_ppx);
        g_ph_y.push_back(g_ppy);
        const int n = (int)g_ph_x.size() - 1;
        const int idx = (n > 0) ? (n - 1) : 0;   // Map 滞后一组（20ms）
        g_map_x = g_ph_x[(size_t)idx];
        g_map_y = g_ph_y[(size_t)idx];
    }
}

static void move_plant_reset(float acc_mm_s2) {
    g_pa_mm_s2 = acc_mm_s2;
    g_pw[0] = g_pw[1] = g_pw[2] = g_pw[3] = 0.0f;
    g_pvx_f = g_pvy_l = 0.0f;
    g_ppx = g_ppy = 0.0f;
    g_ph_x.clear(); g_ph_y.clear();
    g_pacc_x = g_pacc_y = 0.0f; g_pacc_n = 0;
    g_pv_peak = 0.0f;
    g_map_x = g_map_y = 0.0f;
    g_map_h_deg = 0.0f;
}

// 跑一段（沿 +x 或 +y 的直行/蟹行），返回物理终点沿程误差（正=冲过目标）
static double move_plant_run(float v, float dist, float acc_mm_s2, bool crab, int n_seg) {
    reset_all();
    move_plant_reset(acc_mm_s2);
    host_on_tick = move_plant_hook;
    for (int k = 1; k <= n_seg; ++k) {
        const float d = dist * (float)k / (float)n_seg;
        if (crab) Chassis_MoveTo(0, (int32_t)std::lround(d), (uint16_t)v);
        else      Chassis_MoveTo((int32_t)std::lround(d), 0, (uint16_t)v);
    }
    host_on_tick = nullptr;
    return (crab ? g_ppy : g_ppx) - (double)dist;
}

static void test_move_endpoint_accuracy(void) {
    // ① 驱动器能力与 MOTOR_ACC_MM_S2 一致（真实工况）：终点误差必须在毫米级
    for (bool crab : {false, true}) {
        const double e1 = move_plant_run(500, 250, MOTOR_ACC_MM_S2, crab, 1);
        const double e3 = move_plant_run(500, 750, MOTOR_ACC_MM_S2, crab, 3);
        const double e9 = move_plant_run(500, 900, MOTOR_ACC_MM_S2, crab, 1);
        const double e10 = move_plant_run(1000, 1700, MOTOR_ACC_MM_S2, crab, 1);
        std::printf("  endpoint %s: 1x250=%+.1fmm 3x250=%+.1fmm 1x900=%+.1fmm 1x1700@1000=%+.1fmm\n",
                    crab ? "蟹行" : "直行", e1, e3, e9, e10);
        CHECK_NEAR(e1, 0.0, 3.0);
        CHECK_NEAR(e3, 0.0, 3.0);
        CHECK_NEAR(e9, 0.0, 3.0);
        CHECK_NEAR(e10, 0.0, 3.0);
    }
    // ①b 斜行（45°）：轮速是 |vx|+|vy| 组合，车身加速度上限被杠杆压到 a/√2。
    // 实机出站口那条 MOVE 就是 45° 斜行：283mm 命令实走 ~332mm，车停在静态余量带里。
    {
        reset_all();
        move_plant_reset(MOTOR_ACC_MM_S2);
        host_on_tick = move_plant_hook;
        Chassis_MoveTo(200, 200, 500);          // 45° 斜行 283mm（与实机同距）
        host_on_tick = nullptr;
        const double e = std::hypot((double)g_ppx - 200.0, (double)g_ppy - 200.0);
        std::printf("  endpoint 斜行45° 283mm: 终点=(%.1f,%.1f) 偏差=%.1fmm\n",
                    (double)g_ppx, (double)g_ppy, e);
        CHECK(e <= 4.0);
    }

    // ② 弱驱动器（实际加速度只有配置值的一半）：仍应停在目标附近而不是冲过去。
    //    这是 MOTOR_ACC_MM_S2 必须与 MOTOR_ACCEL 同批维护的原因（口径单一来源）。
    const double weak = move_plant_run(500, 900, MOTOR_ACC_MM_S2 * 0.5f, false, 1);
    std::printf("  endpoint 弱驱动器(a=%.0f): %+.1fmm（超差=配置口径与实机不符，先校 MOTOR_ACCEL）\n",
                (double)(MOTOR_ACC_MM_S2 * 0.5f), weak);
    CHECK(weak < 80.0);
}

// ══ 7) AlignRing：J 反解与出口 ══════════════════════════════════════════
static void align_setup_ring(float cu, float cv) {
    g_items_n = 1;
    std::memset(g_items, 0, sizeof g_items);
    g_items[0].flags = ARM_CAM_IF_VALID;
    g_items[0].w_px = 40;
    g_items[0].h_px = 40;
    g_items[0].cu_px = cu;
    g_items[0].cv_px = cv;
}

static void test_align_j_inverse(void) {
    reset_all();
    g_map_h_deg = 0.0f;
    const float j0 = 2.0f, j1 = 0.5f, j2 = 0.2f, j3 = 1.5f;
    CHECK(Chassis_AlignSetParam(0, j0));
    CHECK(Chassis_AlignSetParam(1, j1));
    CHECK(Chassis_AlignSetParam(2, j2));
    CHECK(Chassis_AlignSetParam(3, j3));
    CHECK(Chassis_AlignSetParam(4, 1.0f));   // tol 1mm，保证第一步确实要动
    CHECK(Chassis_AlignSetParam(5, 80.0f));
    // 残差要足够大：0x16 的步长会先扣掉 ALIGN_STOP_LEAD_MM，太小的话本步不发（也测不到方向）。
    const float du = 30.0f, dv = -12.0f;
    align_setup_ring(ALIGN_REF_U_PX + du, ALIGN_REF_V_PX + dv);
    host_on_tick = align_frame_hook;
    chassis_align_result_t res;
    std::memset(&res, 0, sizeof res);
    // 视觉每轮都有新环、但残差恒定（模拟 J 不准/改不动）：旧实现 15s 会中止；
    // 现行口径只有"无新测量/STOP"才中止 ⇒ 一直修正。用逃生口在 24s 处停住断言。
    host_vtask_calls = 0;
    host_vtask_limit = 12000;                 // 12000 × 2ms = 24s
    bool escaped = false;
    try { (void)Chassis_AlignRing(&res); }
    catch (const HostStopTask &) { escaped = true; }
    host_on_tick = nullptr;

    // 独立按 J^-1·(-e) 反解（测试侧自己算，不抄实现）
    const float det = j0 * j3 - j1 * j2;
    const float exp_df = (j3 * (-du) - j1 * (-dv)) / det;
    const float exp_dr = (-j2 * (-du) + j0 * (-dv)) / det;
    const float exp_mag = std::sqrt(exp_df * exp_df + exp_dr * exp_dr);
    CHECK(escaped);                            // 有数据就继续修正，不因累计时长返回
    CHECK(host_us / 1000u >= 20000u);          // 越过旧 15s 门仍在继续（门已删除）
    // 结果结构只在正常返回时填写；本用例用逃生口中断，故 J 反解正确性由下面的
    // 首步指令方向（独立按 J^-1·(-e) 计算）核对，这比读 res 更接近"车实际怎么走"。
    // 第一次修正走的方向 = (df,dr)/mag（heading=0 ⇒ 世界系与车体系同向）。
    // MoveOnce 位置闭环会在 80mm/s 上叠加 KP·Δs 的追赶量，幅值不再恒等于 80；
    // 这里核对**方向**（归一化），幅值只要求 >0 且不超过剖面上限 1.5×80。
    float wvx = 0.0f, wvy = 0.0f, wmag = -1.0f;
    for (size_t i = 0; i < g_samp_vx.size(); ++i) {
        const float m = std::hypot(g_samp_vx[i], g_samp_vy[i]);
        if (m > wmag) { wmag = m; wvx = g_samp_vx[i]; wvy = g_samp_vy[i]; }
    }
    CHECK(wmag > 1.0f);
    CHECK(wmag <= 80.0f * 1.5f + 0.5f);
    CHECK_NEAR(wvx / wmag, exp_df / exp_mag, 1e-3);
    CHECK_NEAR(wvy / wmag, exp_dr / exp_mag, 1e-3);
    std::printf("  align J^-1: expect df=%.3f dr=%.3f mm, world v=(%.1f,%.1f)\n",
                (double)exp_df, (double)exp_dr, (double)wvx, (double)wvy);
}

static void test_align_converged(void) {
    reset_all();
    Chassis_AlignSetParam(4, 8.0f);   // 恢复默认 tol
    align_setup_ring(ALIGN_REF_U_PX + 2.0f, ALIGN_REF_V_PX - 1.0f);   // 反解量 < tol
    host_on_tick = align_frame_hook;
    chassis_align_result_t res;
    std::memset(&res, 0, sizeof res);
    const bool ok = Chassis_AlignRing(&res);
    host_on_tick = nullptr;
    CHECK(ok);
    CHECK(res.code == 0);
    CHECK(res.iters == 0);
    CHECK(g_drive.size() == 0);   // 进带则不走冗余一步
    CHECK(g_cap_modes.size() == 2 && g_cap_modes[0] == ARM_CAP_PERIODIC &&
          g_cap_modes[1] == ARM_CAP_STANDBY);   // 正常返回才把相机切回待机
}

static void test_align_no_vision(void) {
    reset_all();
    g_vision_enabled = false;
    align_setup_ring(ALIGN_REF_U_PX, ALIGN_REF_V_PX);
    host_on_tick = align_frame_hook;
    chassis_align_result_t res;
    std::memset(&res, 0, sizeof res);
    const bool ok = Chassis_AlignRing(&res);
    host_on_tick = nullptr;
    CHECK(!ok);
    CHECK(res.code == 1);
    CHECK_NEAR((double)host_us / 1000.0, (double)ALIGN_FRAME_TIMEOUT_MS, 4.0);
}


// ══ 7b) AlignRing 步长自适应：真值增益 2.2× 时的收敛轮数 ═════════════════
// 实机 2026-11-01（逐轮遥测）：像素响应是 ALIGN_J 模型的 2.1~2.3 倍，而旧实现每步走满
// "模型反解量" ⇒ 每步过冲约 1.2 倍残差、在容差边缘来回摆（一次 50mm 初偏要 9 轮/12.4s；
// 异常样本 19~46s）。这里把两条步长律搬到同一个合成 plant 上复算，比较收敛轮数。
static void test_align_gain_adaptive(void) {
    const float g_true = 2.2f;   // 真值/模型
    const float tol    = 8.0f;
    const float e0     = 50.0f;  // 初偏（模型反解口径 mm）

    // ① 旧行为：每步走满模型量。线性模型下 |e| 每轮 ×|1-g_true| = ×1.2 ⇒ 不收敛。
    int it_fixed = 0; float e = e0;
    while (it_fixed < 60) {
        if (e <= tol) break;
        const float need = e;                 // 走满模型反解量
        e = e - need * g_true;
        if (e < 0) e = -e;
        ++it_fixed;
    }

    // ② 自适应：首步半步（增益未知），之后按估计的 g 缩放。
    float g = 1.0f; bool known = false; int it_ad = 0; e = e0;
    while (it_ad < 60) {
        const float need = align_step_mm(e, g, known);
        if (need <= tol) break;
        // model_px = 本条命令的模型预测像素变化 = need（J 已经把它折算成 mm 口径）；
        // actual_px = 实测像素变化 = need · g_true
        g = align_gain_update(g, need, need * g_true);
        known = true;
        e = e - need * g_true;
        if (e < 0) e = -e;
        ++it_ad;
    }
    std::printf("  align gain: fixed %d iters / adaptive %d iters (g_true=%.1f, e0=%.0fmm)\n",
                it_fixed, it_ad, (double)g_true, (double)e0);
    CHECK(it_fixed >= 20);                 // 旧律在这个增益下就是不收敛（实测表现为来回摆）
    CHECK(it_ad <= 4);                     // 自适应律 4 轮内进带
    CHECK(g > 1.5f && g < 2.8f);           // 估计朝真值收敛（EMA 0.5 ⇒ 首轮只走一半）
    // 纯函数边界：比例落带外（跳帧/误检）不采信，保留上次估计
    CHECK_NEAR(align_gain_update(1.0f, 10.0f, 0.1f), 1.0f, 1e-6);
    CHECK_NEAR(align_gain_update(1.0f, 10.0f, 100.0f), 1.0f, 1e-6);
    CHECK_NEAR(align_gain_update(1.0f, 0.0f, 10.0f), 1.0f, 1e-6);
}

// ══ 10) 航向链路：动作不重取实测 / 停止不覆写目标 / 空闲不跑航向环 ═══════
static void test_heading_lifecycle(void) {
    reset_all();
    g_map_h_deg = 10.0f;
    Chassis_Init();                                 // 开机建立点：目标=播种航向
    CHECK_NEAR(s_heading_hold_deg, 10.0f, 1e-3);

    // 动作设置点写目标；动作内/动作结束都不把目标改成实测值
    Chassis_SetHeading(30.0f);
    CHECK_NEAR(s_heading_hold_deg, 30.0f, 1e-3);
    Chassis_Stop();
    g_map_h_deg = 17.0f;                            // 估计值漂到 17°：不是重锚事件
    g_map_x = g_map_y = 0.0f;
    host_on_tick = sample_hook;
    CHECK(Chassis_MoveOnce(100.0f, 0.0f, 50.0f));
    host_on_tick = nullptr;
    CHECK_NEAR(s_heading_hold_deg, 30.0f, 1e-3);    // 全程设置点 + 收尾都没有重锁实测

    // 动作结束：驱动关闭；空闲控制拍零速、不跑 PID
    CHECK(!s_drive);
    g_drive.clear();
    g_mecanum_stops = 0;
    CHECK(run_task(chassis_ctrl_task, 3));
    host_vtask_limit = -1;                          // 撤销逃生口：后续阻塞动作正常推进
    host_vtask_calls = 0;
    CHECK(g_drive.empty());
    CHECK(g_mecanum_stops == 3);
    CHECK_NEAR(s_heading_hold_deg, 30.0f, 1e-3);

    // 相对转：在目标上累加（30+15=45），不是"实测(17)+15"
    g_turn_target = 45.0f; g_turn_step = 100.0f;
    host_on_tick = turn_converge_hook;
    CHECK(Chassis_TurnBy(15.0f));
    host_on_tick = nullptr;
    CHECK_NEAR(s_heading_hold_deg, 45.0f, 1e-3);
    CHECK_NEAR(g_map_h_deg, 45.0f, 1e-3);
    std::printf("  lifecycle: target=%.1f° idle_drive=%zu\n",
                (double)s_heading_hold_deg, g_drive.size());
}

int main(void) {
    std::printf("== test_chassis ==\n");
    test_move_profile_long();
    test_move_profile_short();
    test_move_stop();
    test_turn_to_converge();
    test_turn_to_imu_stale();
    test_ctrl_task_signs();
    test_body_world_direction();
    test_move_endpoint_accuracy();
    test_align_j_inverse();
    test_align_converged();
    test_align_gain_adaptive();
    test_align_no_vision();
    test_heading_lifecycle();
    if (g_fail == 0) { std::printf("PASS test_chassis\n"); return 0; }
    std::printf("FAIL test_chassis: %d assertion(s)\n", g_fail);
    return 1;
}
