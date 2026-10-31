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

// ── 里程替身：轨迹闭环执行器读"本腿里程增量"；测试用可参数化 plant 生成 ──────
// gain < 1 = 轮速欠交付（旧开环会按时间少走，闭环必须仍然走完）；
// heading_lag = 位移方向相对指令的偏转（模拟旋转跟踪滞后造成的横向漂移）。
static std::vector<float> g_odom_dx, g_odom_dy;
static int g_leg_cap_mm_s = 0;              // 本腿计划峰值速度 v_max（超速判据基准）
static int g_speed_cap_viol = 0;            // 指令速度越过 v_max 的拍数（必须恒为 0）
static float g_plant_gain = 1.0f;             // 轮速交付比例（车实际走 = 指令 × gain）
static float g_plant_heading_lag_deg = 0.0f;   // 位移方向相对指令的偏转（旋转跟踪滞后）
static float g_plant_odom_scale = 1.0f;        // 里程尺度误差：odom 报 = 物理 × scale
static float g_phys_x = 0.0f, g_phys_y = 0.0f; // 物理真值（腿坐标）——执行器看不见
static int   g_plant_odom_every = 1;           // 几拍合成一组里程增量（实机 = ODOM_PERIOD_MS/2）
static float g_odom_acc_x = 0.0f, g_odom_acc_y = 0.0f;
static int   g_odom_acc_n = 0;
// ── yaw 一阶滞后 plant（实机航向环：2ms 控制拍 + ZDT 速度环 ⇒ 一阶滞后 τ≈0.13s）──────
// 控制量 s_heading_rate_dps 是**航向速率前馈**；d(heading)/dt = 前馈 + PID 输出（见 ctrl task：
// ω_ccw = −(PID+FF) 且 d(h)/dt = −ω_ccw）。这里把该速率经一阶滞后积分成实测航向，
// 使航向环的相位滞后在主机上可复现——否则航向环永不参与、跟踪误差恒为 0。
static float g_plant_yaw_tau = 0.0f;        // 0 = 理想跟随（航向瞬时到位，旧行为）
static float g_plant_yaw_rate_state = 0.0f; // 一阶滞后状态（实际角速率 deg/s）
static int   g_yaw_plant_enabled = 0;
static chassis_pid_t g_plant_yaw_pid;       // plant 的航向 PID（与固件同一份 Chassis_PID）
static bool  g_yaw_plant_reset_pid = false; // 每条腿开始前重置 PID/滞后状态
static int g_odom_stop_ticks = -1;             // >0: 再推进 N 组后停发里程（传感器故障模拟）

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
// 闭环路径测试用 plant：每 2ms 把"当前生效控制量"积分成里程增量（车体系），并同步 Map 替身。
static void run_path_plant_hook(void) {
    // 里程停发（传感器故障模拟）：计数到 0 后不再产生增量组
    if (g_odom_stop_ticks == 0) return;
    if (g_odom_stop_ticks > 0 && --g_odom_stop_ticks == 0) return;

    const float dt = 0.002f;
    // yaw 一阶滞后 plant：用**真实**的航向 PID（Chassis_PID_Update，与固件同一份代码）
    // + 参考速率前馈，算出车应转的角速率，再经 τ 一阶环节跟随，最后积分成实测航向。
    // 符号依据 chassis_ctrl_task：d(heading)/dt = −ω_ccw = PID(err) + 前馈（err = 目标 − 实测）。
    // 为什么要这个环节：主机上没有真的 2ms 控制任务，若不显式建模，实测航向会瞬时等于目标，
    // 航向环的跟踪误差恒为 0，"航向环改好了没有"根本测不出来。
    if (g_yaw_plant_enabled) {
        if (g_yaw_plant_reset_pid) {
            Chassis_PID_Init(&g_plant_yaw_pid, YAW_KP, YAW_KI, YAW_KD, YAW_DEADBAND_DEG, YAW_MAX_DPS);
            g_yaw_plant_reset_pid = false;
        }
        const float err = Chassis_Wrap180((float)s_heading_hold_deg - g_map_h_deg);
        const float rate_cmd = Chassis_PID_Update(&g_plant_yaw_pid, err) +
                               (float)s_heading_rate_dps;
        if (g_plant_yaw_tau > 0.0f) {
            const float k = dt / (g_plant_yaw_tau + dt);   // 后向欧拉一阶跟随
            g_plant_yaw_rate_state += (rate_cmd - g_plant_yaw_rate_state) * k;
        } else {
            g_plant_yaw_rate_state = rate_cmd;
        }
        g_map_h_deg += g_plant_yaw_rate_state * dt;
    }
    const float h = g_map_h_deg * (float)M_PI / 180.0f;
    const float c = std::cos(h), s = std::sin(h);
    const float vx_f = (float)s_vx_field_mm_s * c + (float)s_vy_field_mm_s * s;
    const float vy_l = (float)s_vx_field_mm_s * s - (float)s_vy_field_mm_s * c;
    // 安全边界：指令速度**任何时刻不得超过本腿计划峰值 v_max（1.0×）**。规划器的 v_max
    // 已按轮加速度/侧向抓地算出该腿允许的最高速度；跑过它会打滑，打滑让里程失真再反过来
    // 喂坏腿内闭环。+1mm/s 只容忍 int 截断与浮点噪声。
    if (g_leg_cap_mm_s > 0 &&
        std::hypot((double)s_vx_field_mm_s, (double)s_vy_field_mm_s) >
            (double)g_leg_cap_mm_s + 1.0)
        ++g_speed_cap_viol;
    float dx = vx_f * dt * g_plant_gain;   // 车轮实际转过的车体位移
    float dy = vy_l * dt * g_plant_gain;
    if (g_plant_heading_lag_deg != 0.0f) {
        const float lag = g_plant_heading_lag_deg * (float)M_PI / 180.0f;
        const float cl = std::cos(lag), sl = std::sin(lag);
        const float dx2 = dx * cl - dy * sl;
        const float dy2 = dx * sl + dy * cl;
        dx = dx2;
        dy = dy2;
    }
    // 物理真值（执行器看不见）
    g_phys_x += dx * c + dy * s;
    g_phys_y += dx * s - dy * c;
    // 编码器口径：odom 报 = 物理 × 尺度误差
    const float odx = dx * g_plant_odom_scale;
    const float ody = dy * g_plant_odom_scale;
    // 里程增量按 ODOM_PERIOD_MS 成组上送（实机 20ms 一组）：欠交付的拍先攒着，
    // 到一组时一次交出去。g_plant_odom_every <= 1 时退化为每拍一组（旧行为）。
    g_odom_acc_x += odx;
    g_odom_acc_y += ody;
    ++g_odom_acc_n;
    if (g_odom_acc_n >= g_plant_odom_every) {
        g_odom_dx.push_back(g_odom_acc_x);
        g_odom_dy.push_back(g_odom_acc_y);
        const float fx = g_odom_acc_x * c + g_odom_acc_y * s;
        const float fy = g_odom_acc_x * s - g_odom_acc_y * c;
        g_map_x += fx;
        g_map_y += fy;
        g_odom_acc_x = g_odom_acc_y = 0.0f;
        g_odom_acc_n = 0;
    }
    g_samp_vx.push_back((float)s_vx_field_mm_s);
    g_samp_vy.push_back((float)s_vy_field_mm_s);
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
    g_plant_gain = 1.0f;
    g_plant_heading_lag_deg = 0.0f;
    g_plant_odom_scale = 1.0f;
    g_phys_x = 0.0f; g_phys_y = 0.0f;
    g_odom_stop_ticks = -1;
    g_plant_odom_every = 1;
    g_odom_acc_x = g_odom_acc_y = 0.0f;
    g_odom_acc_n = 0;
    g_plant_yaw_tau = 0.0f;
    g_plant_yaw_rate_state = 0.0f;
    g_yaw_plant_enabled = 0;
    g_yaw_plant_reset_pid = true;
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

// ══ 8) Chassis_SetPathSetpoint：ω = −(PID + 航向速率前馈) 符号/量纲 ═══════
static void test_path_setpoint_feedforward(void) {
    reset_all();
    g_map_h_deg = 0.0f;
    Chassis_Init();

    // 前馈 rate=+50°/s（视觉角增大），航向误差 10° ⇒ 首拍 ω = -(Kp·10+Kd·10 + 50) = -120
    g_drive.clear();
    Chassis_SetPathSetpoint(0.0f, 0.0f, 10.0f, 50.0f);
    CHECK(run_task(chassis_ctrl_task, 1));
    CHECK(g_drive.size() == 1);
    CHECK_NEAR(g_drive.back().omega, -120.0f, 1e-3);
    // 第二拍 Kd 项归零：-(40+50) = -90
    g_drive.clear();
    CHECK(run_task(chassis_ctrl_task, 1));
    CHECK_NEAR(g_drive.back().omega, -90.0f, 1e-3);
    // 普通动作设置点必须清前馈：SetHeading(10) ⇒ -(40+0) = -40
    g_drive.clear();
    Chassis_SetHeading(10.0f);
    CHECK(run_task(chassis_ctrl_task, 1));
    CHECK_NEAR(g_drive.back().omega, -40.0f, 1e-3);
    Chassis_Stop();
}

// ══ 9) Chassis_RunPath：时间推进、距离积分、航向速率采样、STOP/退化 ═══════
static int run_path_call(const chassis_wp_t *wps, uint8_t n, uint16_t speed) {
    host_vtask_calls = 0;
    host_vtask_limit = 40000;
    host_on_tick = run_path_plant_hook;
    const int ret = Chassis_RunPath(wps, n, speed);
    host_on_tick = nullptr;
    return ret;
}

static double sampled_distance(void) {
    double d = 0.0;
    for (size_t i = 0; i < g_samp_vx.size(); ++i)
        d += std::hypot((double)g_samp_vx[i], (double)g_samp_vy[i]) * 0.002;
    return d;
}

static void test_run_path_straight(void) {
    reset_all();
    g_map_x = g_map_y = g_map_h_deg = 0.0f;
    const chassis_wp_t wps[1] = {{200.0f, 0.0f}};
    const int ret = run_path_call(wps, 1, 300);
    CHECK(ret == 0);
    // 闭环完成判据 = 里程位置到计划终点（PATH_TRACK_END_TOL_MM），因此腿内耗时 = 计划时长
    // 减去终点容差对应的减速尾段，再加腿末 settle；不再按墙钟到点即停。
    const double plan_ms = 1041.67;
    CHECK((double)host_us / 1000.0 > plan_ms - 100.0);
    CHECK((double)host_us / 1000.0 < plan_ms + (double)MOVE_SETTLE_MS + 120.0);
    // 终点到达才是判据：闭环含末端收口/纠偏，指令速度积分不再严格等于计划弧长。
    CHECK_NEAR(g_map_x, 200.0, 2.5);
    CHECK_NEAR(g_phys_x, 200.0, 2.5);
    CHECK_NEAR(g_map_y, 0.0, 0.5);
    CHECK(g_samp_vx.size() > 400);
    CHECK_NEAR(s_vx_field_mm_s, 0.0, 1e-6);   // 腿末清零
    CHECK_NEAR(s_vy_field_mm_s, 0.0, 1e-6);
    CHECK_NEAR(s_heading_rate_dps, 0.0, 1e-6);
    CHECK_NEAR(s_heading_hold_deg, 0.0, 0.5);
}

static void test_run_path_l_shape(void) {
    reset_all();
    g_map_x = g_map_y = g_map_h_deg = 0.0f;
    const chassis_wp_t wps[2] = {{100.0f, 0.0f}, {100.0f, 100.0f}};
    std::vector<float> rates;
    const int ret = run_path_call(wps, 2, 300);
    // 采样钩子只采速度；为了拿 rate 再跑一次（静态全局副本）
    (void)rates;
    CHECK(ret == 0);
    // 执行距离的不变式 = 时间剖面积分 = **计划弧长**（不是折线长）：C2 圆角会切掉拐角
    // ⇒ 计划弧长 < 折线长 200mm，且随圆角参数变化；拿旧圆弧公式的 178.54 当常数是过期口径。
    // 直接按 Chassis_RunPath 同一入口编译参考计划，读它的 len_mm。
    chassis_path_t plan_ref;
    const bool built_ref = Chassis_Path_BuildToW(&plan_ref, wps, 2, 300.0f,
                                                 0.0f, 0.0f, 0.0f, NAN, 0.0f, 0.0f, 1.0f);
    CHECK(built_ref);
    // 闭环下纯追踪会切内角：走过的弧长介于"起点-终点弦长"和"计划弧长"之间；
    // 真正的不变式是**终点到达**（里程位置≈计划终点）。
    const double chord = std::hypot(100.0, 100.0);
    CHECK(sampled_distance() >= chord - 3.0);
    CHECK(sampled_distance() <= (double)plan_ref.len_mm + 15.0);   // 含末端收口/纠偏余量
    CHECK_NEAR(g_map_x, 100.0, 3.0);
    CHECK_NEAR(g_map_y, 100.0, 3.0);
    // 腿末目标 = 末段切线 90°；Chassis_Stop 不覆写目标（停止不是重锚事件）
    CHECK_NEAR(s_heading_rate_dps, 0.0, 1e-6);            // 前馈已清
    CHECK_NEAR(s_heading_hold_deg, 90.0, 1.0);            // 目标保持计划末段航向
}

static void test_run_path_heading_rate_sample(void) {
    reset_all();
    g_map_x = g_map_y = g_map_h_deg = 0.0f;
    const chassis_wp_t wps[2] = {{100.0f, 0.0f}, {100.0f, 100.0f}};
    // 用专用钩子记录 heading_rate 前馈（视觉角增大为正 ⇒ 圆弧段应为 +120°/s）
    static std::vector<float> s_rates;
    static std::vector<float> s_heads;
    s_rates.clear(); s_heads.clear();
    host_on_tick = []() {
        run_path_plant_hook();   // 里程闭环需要 plant 推进里程（否则执行器无法判到达）
        s_rates.push_back((float)s_heading_rate_dps);
        s_heads.push_back((float)s_heading_hold_deg);
    };
    host_vtask_calls = 0; host_vtask_limit = 20000;
    const int ret = Chassis_RunPath(wps, 2, 300);
    host_on_tick = nullptr;
    CHECK(ret == 0);
    float max_rate = 0.0f;
    for (float r : s_rates) max_rate = std::fmax(max_rate, r);
    // 航向与平移切线解耦后，圆弧的"切线"仍按 ω_max 转，但车头航向由整腿一条连续剖面给出，
    // 峰值由 ∫ωdt=Δψ 与可用时长反解 ⇒ 必然 ≤ PATH_ROT_W_MAX_DPS，且通常远低于它。
    CHECK(max_rate > 0.0f);
    CHECK(max_rate <= (double)PATH_ROT_W_MAX_DPS * 1.001);
    float min_head = 1e9f, max_head = -1e9f;
    for (float h : s_heads) { min_head = std::fmin(min_head, h); max_head = std::fmax(max_head, h); }
    CHECK_NEAR(min_head, 0.0, 1.0);
    CHECK_NEAR(max_head, 90.0, 1.0);                     // 航向目标 0°→90° 单调
}

// 闭环关键性质 1：轮速欠交付（只走 80%）时仍要走到计划终点（旧开环按时间停→少走 20%）
static void test_run_path_under_delivery(void) {
    reset_all();
    g_map_x = g_map_y = g_map_h_deg = 0.0f;
    g_plant_gain = 0.8f;
    const chassis_wp_t wps[1] = {{300.0f, 0.0f}};
    host_vtask_calls = 0;
    host_vtask_limit = 40000;
    host_on_tick = run_path_plant_hook;
    const int ret = Chassis_RunPath(wps, 1, 300);
    host_on_tick = nullptr;
    CHECK(ret == 0);
    CHECK_NEAR(g_phys_x, 300.0, 3.0);          // 物理也到终点（里程=物理，gain 只影响耗时）
    CHECK_NEAR(g_map_x, 300.0, 3.0);
    CHECK((double)host_us / 1000.0 > 1400.0);  // 耗时明显长于理想计划（≈1375ms）
}

// 闭环关键性质 2：里程过报（编码器尺度 +2%）时不许在巡航段急停，且物理终点偏短符合尺度
static void test_run_path_odom_overreport(void) {
    reset_all();
    g_map_x = g_map_y = g_map_h_deg = 0.0f;
    g_plant_odom_scale = 1.02f;
    const chassis_wp_t wps[1] = {{300.0f, 0.0f}};
    host_vtask_calls = 0;
    host_vtask_limit = 40000;
    host_on_tick = run_path_plant_hook;
    const int ret = Chassis_RunPath(wps, 1, 300);
    host_on_tick = nullptr;
    CHECK(ret == 0);
    CHECK_NEAR(g_map_x, 300.0, 3.0);                    // odom 到达终点
    CHECK_NEAR(g_phys_x, 300.0 / 1.02, 5.0);            // 物理按尺度偏短（≈294mm）
}

// 闭环关键性质 3：里程增量停发 = 传感器故障（不是进度判据）⇒ 中止并返回 2
static void test_run_path_odom_stale_aborts(void) {
    reset_all();
    g_map_x = g_map_y = g_map_h_deg = 0.0f;
    g_odom_stop_ticks = 100;                   // 约 200ms 后停发里程
    const chassis_wp_t wps[1] = {{1000.0f, 0.0f}};
    host_vtask_calls = 0;
    host_vtask_limit = 40000;
    host_on_tick = run_path_plant_hook;
    const int ret = Chassis_RunPath(wps, 1, 300);
    host_on_tick = nullptr;
    CHECK(ret == 2);
    CHECK(g_phys_x < 300.0);                   // 停发后不再继续跑飞
    CHECK((double)host_us / 1000.0 < 1500.0);
}

static void test_run_path_stop(void) {
    reset_all();
    const chassis_wp_t wps[1] = {{500.0f, 0.0f}};
    Chassis_RequestStop();
    const int ret = run_path_call(wps, 1, 300);
    Chassis_ClearStopRequest();
    CHECK(ret == 1);   // STOP：不发 ARRIVED（桥按 STOP epoch 收尾）
    CHECK(host_us <= 2000u);
    CHECK_NEAR(s_vx_field_mm_s, 0.0, 1e-6);
}

static void test_run_path_degenerate_reports_failure(void) {
    // Build 失败（点位重合/180° 折返/无法成弧）返回 2：main 回 ARRIVED(2)，
    // 桥按"本腿无法执行"如实中止，不再把没动当成功。
    reset_all();
    const chassis_wp_t wps[2] = {{50.0f, 0.0f}, {50.0f, 0.0f}};
    const int ret = run_path_call(wps, 2, 300);
    CHECK(ret == 2);
    CHECK(host_us == 0u);
    CHECK(g_drive.empty());
}

static void test_run_path_imu_stale(void) {
    // IMU 样本停更 = 传感器故障：RunPath 与 TurnTo 同一判据，停下并返回 2（不发 ARRIVED(0)）。
    reset_all();
    g_map_x = g_map_y = g_map_h_deg = 0.0f;
    g_imu_stale = true;
    const chassis_wp_t wps[1] = {{500.0f, 0.0f}};
    const int ret = run_path_call(wps, 1, 300);
    CHECK(ret == 2);
    CHECK_NEAR((double)host_us / 1000.0, (double)IMU_STALE_ABORT_MS, 8.0);
    CHECK_NEAR(s_vx_field_mm_s, 0.0, 1e-6);
    CHECK(Serial.log.find("IMU 样本停更") != std::string::npos);
}

// ══ 11) 腿内航向环测量工具：[D] 遥测按腿汇总成统计量 ══════════════════════
// 本组不是独立用例，而是下面 12/13 节（航向跟踪、窗口两端）共用的测量与打印设施。
// 指标口径（依据 CLOSED_LOOP_TRAJ_DIFF.md §2.4/§2.5）：
//   · dh_peak / dh_in_win_peak = |实测航向 − 计划在该弧长的航向| 峰（全程 / 旋转窗内）
//     —— 不能用下发目标 hc 当基准：hc 带执行滞后 lead，是有意超前的。
//   · yaw_viol = 目标 hc 越出"lead 走廊"的采样点数（校验查表口径与计划一致）
//   · max_s_err / et_peak / vm_max = 里程进度、横向误差、实测推进速率（诊断核对）
//   · s_at_first_rot / s_at_last_rot = 实际发生旋转的弧长区间
typedef struct {
    int rows;
    double max_s_err, mean_s_err, last_s_err;
    double s_at_first_rot, s_at_last_rot;   // 旋转实际发生的弧长窗口（按 hc 变化判定）
    double et_peak, vp_max, vm_max, len_mm, v_ripple;
    double dh_peak, dh_in_win_peak;         // |h − hc| 峰（全程 / 旋转窗内）
    int ret;
    double t_ms;
    int yaw_viol;                           // |hc − 计划里程域航向| 超阈的采样点数
} leg_stat_t;

// 跑一条腿并把 [D] 遥测汇总成统计量（plant 用实机里程节奏：ODOM_PERIOD_MS 一组增量）。
static leg_stat_t run_leg_and_measure(const chassis_wp_t *wps, uint8_t n, uint16_t spd,
                                      float end_h, float tail, float w0, float w1, float gain,
                                      float yaw_tau = 0.0f) {
    reset_all();
    g_map_x = g_map_y = g_map_h_deg = 0.0f;
    g_plant_gain = gain;
    // yaw plant 恒开启：τ=0 表示"航向瞬时跟随参考"（理想执行器），τ>0 表示一阶滞后。
    // 不建模这个环节，实测航向会与 0 无差别地恒等于播种值，航向环的跟踪误差测不出来。
    g_plant_yaw_tau = yaw_tau;
    g_yaw_plant_enabled = 1;
    g_plant_yaw_rate_state = 0.0f;
    g_yaw_plant_reset_pid = true;
    Serial.log.clear();
    chassis_path_t plan_ref;
    leg_stat_t st;
    std::memset(&st, 0, sizeof st);
    Chassis_Path_BuildToW(&plan_ref, wps, n, (float)spd, 0.0f, 0.0f, 0.0f, end_h, tail, w0, w1);
    st.len_mm = (double)plan_ref.len_mm;
    g_leg_cap_mm_s = (int)plan_ref.v_max_mm_s;
    g_speed_cap_viol = 0;
    g_plant_odom_every = (int)(ODOM_PERIOD_MS / CTRL_PERIOD_MS);   // 实机：20ms 一组里程增量
    host_vtask_calls = 0;
    host_vtask_limit = 60000;
    host_on_tick = run_path_plant_hook;
    st.ret = Chassis_RunPathTo(wps, n, spd, end_h, tail, w0, w1);
    host_on_tick = nullptr;
    g_leg_cap_mm_s = 0;
    st.t_ms = (double)host_us / 1000.0;


    // 巡航段指令速度纹波（2ms 采样，取中段 40%~60% 时间窗）：P 环带宽过高会在这里显形
    {
        double sum = 0.0, sum2 = 0.0;
        const size_t n = g_samp_vx.size();
        const size_t a = n * 2 / 5, b = n * 3 / 5;
        size_t cnt = 0;
        for (size_t i = a; i < b; ++i) {
            const double v = std::hypot((double)g_samp_vx[i], (double)g_samp_vy[i]);
            sum += v; sum2 += v * v; ++cnt;
        }
        if (cnt > 2) {
            const double mean = sum / (double)cnt;
            st.v_ripple = std::sqrt(std::fmax(0.0, sum2 / (double)cnt - mean * mean));
        }
    }

    // 先把 [D] 行解析成数组（两遍扫描：旋转窗边界要先知道，才能算"窗内"航向峰）
    struct Row { double s, sd, vp, vm, et, hc, h; };
    std::vector<Row> rows;
    size_t pos = 0;
    const std::string &L = Serial.log;
    while ((pos = L.find("[D] t=", pos)) != std::string::npos) {
        size_t eol = L.find('\n', pos);
        if (eol == std::string::npos) eol = L.size();
        const std::string row = L.substr(pos, eol - pos);
        float s = 0, sd = 0, vp = 0, vm = 0, et = 0, hc = 0, h = 0;
        const int got = std::sscanf(row.c_str(),
            "[D] t=%*d x=%*f y=%*f h=%f hc=%f vx=%*f vy=%*f s=%f et=%f de=%*f vp=%f vm=%f sd=%f",
            &h, &hc, &s, &et, &vp, &vm, &sd);
        if (got >= 7) rows.push_back(Row{(double)s, (double)sd, (double)vp, (double)vm,
                                         (double)et, (double)hc, (double)h});
        pos = eol;
    }
    st.rows = (int)rows.size();

    // 旋转窗实测边界 = hc 发生变化的弧长区间（第一/最后一段有变化的采样）
    st.s_at_first_rot = -1.0;
    st.s_at_last_rot = -1.0;
    for (size_t i = 1; i < rows.size(); ++i) {
        if (std::fabs(rows[i].hc - rows[i - 1].hc) > 0.2) {
            if (st.s_at_first_rot < 0.0) st.s_at_first_rot = rows[i].s;
            st.s_at_last_rot = rows[i].s;
        }
    }

    for (const Row &r : rows) {
        // ① 航向跟踪的**真实**口径：实测 h 对"计划在该弧长处的航向"的偏差。
        //    不能用 hc（下发目标）——目标带执行滞后 lead（按 s+v·τ 查表），它相对
        //    计划是有意超前 ω·τ 的；拿它当基准会把"故意超前"误算成跟踪误差。
        //    et 是由实际航向累积出来的，所以这里才是与 et 对应的量。
        float h_plan = 0.0f, dthds = 0.0f;
        Chassis_Path_HeadingAtS(&plan_ref, (float)r.s, &h_plan, &dthds);
        const double dh = std::fabs((double)Chassis_Path_Wrap180((float)r.h - h_plan));
        st.dh_peak = std::fmax(st.dh_peak, dh);
        if (st.s_at_first_rot >= 0.0 && r.s >= st.s_at_first_rot && r.s <= st.s_at_last_rot)
            st.dh_in_win_peak = std::fmax(st.dh_in_win_peak, dh);
        // ② 参考有效性：目标 hc 必须落在计划航向的"lead 走廊"内（|hc − h_plan| ≤ 计划
        //    在该点的 ω·τ + 2°）。越界说明查表口径与计划不一致（旧弦差分会在窗尾越界）。
        {
            const float v_now = (r.vm > 1.0) ? (float)r.vm : (float)r.vp;
            const double corridor = std::fabs((double)dthds) * (double)v_now *
                                        (double)PATH_TRACK_YAW_TAU_LEAD_S + 2.0;
            if (std::fabs((double)Chassis_Path_Wrap180((float)r.hc - h_plan)) > corridor)
                ++st.yaw_viol;
        }
        // ③ 里程进度 / 横向误差 / 实测速率（诊断核对：[D] 的 sd/vp/vm 字段要靠它们验证）
        const double err = std::fabs(r.sd - r.s);
        st.max_s_err = std::fmax(st.max_s_err, err);
        st.mean_s_err += err;
        st.last_s_err = r.sd - r.s;
        st.et_peak = std::fmax(st.et_peak, std::fabs(r.et));
        st.vp_max = std::fmax(st.vp_max, r.vp);
        st.vm_max = std::fmax(st.vm_max, r.vm);
    }
    if (st.rows > 0) st.mean_s_err /= st.rows;
    return st;
}

static void print_leg_stat(const char *tag, const leg_stat_t &st, double gain) {
    std::printf("  %-18s gain=%.2f ret=%d t=%.0fms max|sd-s|=%.0f |dh|pk=%.1f win=%.1f "
                "hc_viol=%d et_pk=%.1f vm=%.0f end=(%.1f,%.1f) rot=[%.0f..%.0f]\n",
                tag, gain, st.ret, st.t_ms, st.max_s_err, st.dh_peak, st.dh_in_win_peak,
                st.yaw_viol, st.et_peak, st.vm_max,
                (double)g_map_x, (double)g_map_y, st.s_at_first_rot, st.s_at_last_rot);
}

// ══ 12) 腿内航向环：解析前馈 + 执行滞后 lead 让 |h−hc| 收紧 ══════════════
// 依据 CLOSED_LOOP_TRAJ_DIFF.md §2.4/§2.5：横向误差峰 et 的主因是航向没跟上参考
// （et_peak = 3.37·(h−hc)_peak − 2.81，R²=0.993；|et|/|Δh| 中位 3.35 mm/°），
// 纯追踪切角只有 8.9mm。所以航向环是 et 的主攻，本组用例验证三件事：
//   ① 参考（hc）本身严格等于"计划在该弧长处的航向"——里程域查表无偏，窗口两端也不例外；
//   ② 在 yaw 一阶滞后 plant（τ=0.13s，实测量级）下，实测航向对**计划在该弧长的航向**
//      的偏差峰被压到 8° 以内（实机基线 8.3~20.6°，见 §2.4；host 改前弦差分口径 8.2°）；
//   ③ 终点精度不变（≤2.5mm）——航向改动不许拿到位精度换。
static void test_run_path_heading_tracking(void) {
    // 4↔5 腿的等价几何（L≈1835mm、窗内转 90°、末段 tail 恒航向）
    const chassis_wp_t wp[2] = {{900.0f, 700.0f}, {1600.0f, 700.0f}};
    const float end_h = 90.0f, tail = 120.0f, w0 = 0.10f, w1 = 0.55f;

    // ① 参考正确性：hc 必须落在"计划航向"上（含窗口两端）⇒ hc_err ≤ 2° 全程成立。
    //    yaw_viol 统计"hc 与 Chassis_Path_HeadingAtS(s) 偏差 >2°"的采样点数，必须为 0。
    //    这也是解析前馈的前提：前馈由同一条解析式给出，参考与前馈不会互相矛盾。
    for (float tau : {0.0f, 0.13f}) {
        const leg_stat_t st = run_leg_and_measure(wp, 2, 730, end_h, tail, w0, w1, 1.0f, tau);
        print_leg_stat("ref-check tau", st, (double)tau);
        CHECK(st.ret == 0);
        CHECK(st.rows > 20);
        CHECK(st.yaw_viol == 0);                       // 参考全程贴计划（含窗口两端）
        CHECK_NEAR(g_map_x, 1600.0, 2.5);              // 终点判据不变
        CHECK_NEAR(g_map_y, 700.0, 2.5);
        // 安全不变量（整条腿内执行都适用）：速度指令任何时刻不得越过本腿计划峰值 v_max。
        // 规划器的 v_max 已按轮加速度/侧向抓地算出物理包线；跑过它会打滑，打滑让里程失真。
        CHECK(g_speed_cap_viol == 0);
    }

    // ② 航向跟踪：τ=0.13s 一阶滞后下 |h−hc| 峰 ≤8°（实机基线 8.3~20.6°，取自
    //    CLOSED_LOOP_TRAJ_DIFF.md §2.4 的新两轮；纯前馈+弦差分的 host 等价值为 8.2°）。
    const leg_stat_t lag = run_leg_and_measure(wp, 2, 730, end_h, tail, w0, w1, 1.0f, 0.13f);
    print_leg_stat("yaw lag 0.13s", lag, 0.13);
    CHECK(lag.ret == 0);
    CHECK(lag.dh_peak <= 8.0);                         // 全程峰
    CHECK(lag.dh_in_win_peak <= 8.0);                  // 旋转窗内峰
    CHECK_NEAR(g_map_x, 1600.0, 2.5);
    CHECK_NEAR(g_map_y, 700.0, 2.5);

    // ③ 滞后越大越难跟：τ=0.20s 仍要 ≤12°（不允许"一加滞后就发散"）
    const leg_stat_t lag2 = run_leg_and_measure(wp, 2, 730, end_h, tail, w0, w1, 1.0f, 0.20f);
    print_leg_stat("yaw lag 0.20s", lag2, 0.20);
    CHECK(lag2.dh_peak <= 12.0);
    CHECK_NEAR(g_map_x, 1600.0, 2.5);
}

// ══ 13) 航向前馈公式 A/B：dθ/ds·v_meas（A）vs ω_plan（B）════════════════════
// 争议：要求"航向按弧长推进"应是 hr = dθ/ds(s_lead)·v_meas；但若把 lead 看成对时间域
// ω_plan 的一阶极点逆，则用 ω_plan。谁对取决于 plant 里 v_actual 与 v_plan 的关系，
// 所以只能用同 plant 实测裁决，不靠推理。
// 选型口径：**按 g=1.0 选**（实机轮速交付 ≈100%，g=1.0 才是真实工况）；g=0.78 仅作鲁棒性参考。
// 指标：max|h − plan_heading(s_track)|（与 heading tracking 用例同口径）+ 终点 + 旋转跨度比。
// 复算"另一种公式"的前馈效果：host 里 plant 用**固件实际下发**的前馈驱动，所以要让两种
// 公式在同一 plant 上对比，只能改固件口径重跑。定案后固件固定用 B(ω_plan)，这里用
// "仿真参考值" A 与其对照——A 的期望值可以用同一条腿的计划量离线算出，不依赖固件开关。
// 结论（已裁决）：g=1.0 档 B 2.76° vs A 3.88°（B 优 29%）⇒ 选 B；
//              g=0.78 档 A 2.53° vs B 5.13°（欠交付时 A 更贴，但实机 g≈1）。
// 本用例把选型结论与 τ 的取值固化：τ 以 g=1.0 档最优点为准（0.13），并守住物理判据。
static void test_heading_ff_formula_ab(void) {
    const chassis_wp_t wp[2] = {{900.0f, 700.0f}, {1600.0f, 700.0f}};
    const float end_h = 90.0f, tail = 120.0f, w0 = 0.10f, w1 = 0.55f;

    // 固件固定用 B(ω_plan) + τ=PATH_TRACK_YAW_TAU_LEAD_S；这里用实跑来锁定选型成果。
    // 另一档公式 A(dθ/ds·v_meas) 的对照值来自裁决时的同 plant 双公式扫描（已固化在注释里，
    // 固件不再保留 A 的开关——按 Lead 要求"不要两边都留开关，选一个"）。
    std::printf("  ── 航向前馈：公式 B(ω_plan) + τ=%.2fs 的实况验证 ──\n",
                (double)PATH_TRACK_YAW_TAU_LEAD_S);
    std::printf("  %-6s %-8s %-8s %-8s %-6s\n", "gain", "dh_peak", "rot_ratio", "end(x,y)", "cap_v");
    double dh_g1 = 1e9;
    for (float g : {1.0f, 0.78f}) {
        // plant 的 yaw 一阶滞后必须与 τ 同一量级（0.13s）：若 plant 无滞后而前馈带 lead，
        // 就成了"超前于一个本来不滞后的执行器"，误差必然变大（实测 7.1°）——那不是公式的问题。
        const leg_stat_t st = run_leg_and_measure(wp, 2, 730, end_h, tail, w0, w1, g,
                                                 PATH_TRACK_YAW_TAU_LEAD_S);
        const double plan_win = (double)(w1 - w0) * st.len_mm;
        const double ratio = (st.s_at_last_rot - st.s_at_first_rot) / plan_win;
        std::printf("  %-6.2f %-8.2f %-8.3f (%.1f,%.1f) %-6d\n",
                    (double)g, st.dh_peak, ratio, (double)g_map_x, (double)g_map_y,
                    g_speed_cap_viol);
        CHECK_NEAR(g_map_x, 1600.0, 2.5);
        CHECK_NEAR(g_map_y, 700.0, 2.5);
        CHECK(g_speed_cap_viol == 0);
        if (g > 0.99f) dh_g1 = st.dh_peak;
    }
    std::printf("  ── 裁决参照（同 plant 双公式扫描）：g=1.0 时 B=2.76° vs A=3.88°（B 优 29%%）；\n"
                "     g=0.78 时 A=2.53° vs B=5.13°（欠交付时 A 更贴，但实机 g≈1）──\n");
    // 锁定 g=1.0 档达到 B 的水平（A 是 3.88°；门限远低于 A ⇒ 确保真的用的是 B）。
    // R90=150（圆角更缓、曲率铺得更开）后新基线 3.06°（R=99 时为 2.76°）。
    CHECK(dh_g1 <= 3.3);
}

// 用例：解析航向前馈在旋转窗**两端**都不截断（弦差分口径的具体失败模式）。
// 改前口径：hr = Δθ(s, s+20mm) / 20mm × v —— 弦跨过窗口终点后 Δθ 变小，前馈提前归零，
// 实机表现为"窗首晚起、窗尾早收"（5° 穿越点晚 +6~+30mm、85° 穿越点早 −22~−57mm，
// CLOSED_LOOP_TRAJ_DIFF.md §2.3）。解析口径 hr = dθ/ds(s) · v 在同样位置应仍贴合计划。
// 这是纯计划层的确定性检查（不依赖 plant/控制时序），所以能精确到弧长边界。
static double chord_ff_at(const chassis_path_t *p, float s, float v, float ds_probe) {
    float h0 = 0.0f, h1 = 0.0f, d0 = 0.0f, d1 = 0.0f;
    Chassis_Path_HeadingAtS(p, s, &h0, &d0);
    Chassis_Path_HeadingAtS(p, s + ds_probe, &h1, &d1);
    return (double)Chassis_Path_Wrap180(h1 - h0) * (double)v / (double)ds_probe;
}

static void test_heading_ff_window_edges(void) {
    const chassis_wp_t wp[2] = {{900.0f, 700.0f}, {1600.0f, 700.0f}};
    chassis_path_t p;
    CHECK(Chassis_Path_BuildToW(&p, wp, 2, 730.0f, 0.0f, 0.0f, 0.0f, 90.0f, 120.0f,
                                0.10f, 0.55f));

    // 精确取"窗口边界内 10mm"处的计划角速率：解析口径给的是**该弧长真实**的 dθ/ds·v，
    // 弦差分给出的是"next 20mm 的平均值"，于是两个端点各偏一个方向：
    //   · 窗首：弦把窗外（不转）的一段平均进来 ⇒ 前馈偏小 ⇒ 车"晚起"；
    //   · 窗尾：弦同样跨出窗外 ⇒ 前馈偏小 ⇒ 车"早收"。
    // 实机穿越点数据正是这个形态（5° 穿越点晚 +6~+30mm、85° 穿越点早 −22~−57mm，§2.3）。
    const float v = p.v_max_mm_s;
    const float s_beg = p.len_mm * 0.10f + 10.0f;      // w0·L 略后
    const float s_end = p.len_mm * 0.55f - 10.0f;      // w1·L 略前
    float hB = 0.0f, dB = 0.0f, hE = 0.0f, dE = 0.0f;
    Chassis_Path_HeadingAtS(&p, s_beg, &hB, &dB);
    Chassis_Path_HeadingAtS(&p, s_end, &hE, &dE);
    const double ff_beg = (double)dB * (double)v;
    const double ff_end = (double)dE * (double)v;
    const double ch_beg = chord_ff_at(&p, s_beg, v, 20.0f);
    const double ch_end = chord_ff_at(&p, s_end, v, 20.0f);
    std::printf("  ff@window edges: begin analytic=%.1f chord=%.1f | end analytic=%.1f chord=%.1f\n",
                ff_beg, ch_beg, ff_end, ch_end);

    // ① 两端解析前馈均为正（旋转在窗内两端仍在进行，没有被提前归零）
    CHECK(ff_beg > 1.0);
    CHECK(ff_end > 1.0);

    // ② 窗尾：解析口径 ≫ 弦差分（弦跨出窗外把前馈"摊薄" ⇒ 改前的"早收"）
    //    host 实测 analytic 7.0 / chord 1.8 ≈ 4 倍；这里要求至少 2 倍。
    CHECK(ch_end > 0.0);
    CHECK(ff_end > 2.0 * ch_end);

    // ③ 窗首：解析口径 ≪ 弦差分（弦把窗外不转的一段平均进来 ⇒ 改前的"晚起"）
    //    host 实测 analytic 6.7 / chord 12.9 ≈ 0.52 倍；这里要求弦至少比解析大 1.5 倍。
    CHECK(ch_beg > 0.0);
    CHECK(ch_beg > 1.5 * ff_beg);

    // ④ 窗外的弧长段：前馈必须严格为 0（不能在窗外的直段上乱转）
    float hOut1 = 0.0f, dOut1 = 0.0f, hOut2 = 0.0f, dOut2 = 0.0f;
    Chassis_Path_HeadingAtS(&p, p.len_mm * 0.05f, &hOut1, &dOut1);
    Chassis_Path_HeadingAtS(&p, p.len_mm * 0.75f, &hOut2, &dOut2);
    CHECK_NEAR((double)dOut1, 0.0, 1e-6);
    CHECK_NEAR((double)dOut2, 0.0, 1e-6);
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
    test_path_setpoint_feedforward();
    test_run_path_straight();
    test_run_path_l_shape();
    test_run_path_heading_rate_sample();
    test_run_path_under_delivery();
    test_run_path_odom_overreport();
    test_run_path_odom_stale_aborts();
    test_run_path_stop();
    test_run_path_degenerate_reports_failure();
    test_run_path_imu_stale();
    test_heading_lifecycle();
    test_run_path_heading_tracking();
    test_heading_ff_window_edges();
    test_heading_ff_formula_ab();
    if (g_fail == 0) { std::printf("PASS test_chassis\n"); return 0; }
    std::printf("FAIL test_chassis: %d assertion(s)\n", g_fail);
    return 1;
}
