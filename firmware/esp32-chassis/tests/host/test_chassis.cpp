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
static float g_plant_gain = 1.0f;             // 轮速交付比例（车实际走 = 指令 × gain）
static float g_plant_heading_lag_deg = 0.0f;   // 位移方向相对指令的偏转（旋转跟踪滞后）
static float g_plant_odom_scale = 1.0f;        // 里程尺度误差：odom 报 = 物理 × scale
static float g_phys_x = 0.0f, g_phys_y = 0.0f; // 物理真值（腿坐标）——执行器看不见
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
}
// 闭环路径测试用 plant：每 2ms 把"当前生效控制量"积分成里程增量（车体系），并同步 Map 替身。
static void run_path_plant_hook(void) {
    // 里程停发（传感器故障模拟）：计数到 0 后不再产生增量组
    if (g_odom_stop_ticks == 0) return;
    if (g_odom_stop_ticks > 0 && --g_odom_stop_ticks == 0) return;

    const float dt = 0.002f;
    const float h = g_map_h_deg * (float)M_PI / 180.0f;
    const float c = std::cos(h), s = std::sin(h);
    const float vx_f = (float)s_vx_field_mm_s * c + (float)s_vy_field_mm_s * s;
    const float vy_l = (float)s_vx_field_mm_s * s - (float)s_vy_field_mm_s * c;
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
    g_odom_dx.push_back(odx);
    g_odom_dy.push_back(ody);
    const float fx = odx * c + ody * s;
    const float fy = odx * s - ody * c;
    g_map_x += fx;
    g_map_y += fy;
    g_samp_vx.push_back((float)s_vx_field_mm_s);
    g_samp_vy.push_back((float)s_vy_field_mm_s);
}

static void align_frame_hook(void) {
    if (g_vision_enabled) ++g_camstats.vision;
    // 同时采样控制量：精定位里唯一一次修正移动的指令方向由它观察
    g_samp_vx.push_back((float)s_vx_field_mm_s);
    g_samp_vy.push_back((float)s_vy_field_mm_s);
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
    const int cruise = (int)std::count(g_samp_vx.begin(), g_samp_vx.end(), V);
    CHECK(cruise > 100);   // 长距必须有匀速平台
    const double moved = integrate_translation(g_samp_vx, g_samp_vy);
    CHECK_NEAR(moved, dist, dist * 0.01);                     // 积分距离 = 设定距离（1%）
    // 总时长 = 2*Tramp + Tc + MOVE_SETTLE_MS = 2*0.2 + (200-120)/300 + 0.1 s
    CHECK_NEAR((double)host_us / 1000.0, 966.67, 6.0);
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
    const int cruise = (int)std::count(g_samp_vx.begin(), g_samp_vx.end(), V);
    CHECK(cruise == 0);   // 三角剖面：没有匀速平台（峰值仍取 V，但采样点不落在 V 平台）
    const double moved = integrate_translation(g_samp_vx, g_samp_vy);
    CHECK_NEAR(moved, dist, dist * 0.01);                 // 三角剖面同样"积分距离 = dist"
    CHECK_NEAR((double)host_us / 1000.0, 2.0 * dist / V * 1000.0 + 100.0, 6.0);
    const float peak = *std::max_element(g_samp_vx.begin(), g_samp_vx.end());
    CHECK_NEAR(peak, V, V * 0.01);                        // 峰值 = V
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
    CHECK_NEAR(sum_vy, 100.0, 1.0);

    reset_all();
    g_map_x = 0.0f; g_map_y = 0.0f; g_map_h_deg = 0.0f;
    host_on_tick = sample_hook;
    CHECK(Chassis_MoveTo(0, 100, 100));     // 场地 +y（南）
    host_on_tick = nullptr;
    double s_vx = 0.0, s_vy = 0.0;
    for (size_t i = 0; i < g_samp_vx.size(); ++i) { s_vx += g_samp_vx[i] * 0.002; s_vy += g_samp_vy[i] * 0.002; }
    CHECK_NEAR(s_vx, 0.0, 0.5);
    CHECK_NEAR(s_vy, 100.0, 1.0);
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
    const float du = 10.0f, dv = -4.0f;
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
    // 第一次修正走的方向 = (df,dr)/mag（heading=0 ⇒ 世界系与车体系同向），速度=80mm/s
    float wvx = 0.0f, wvy = 0.0f, wmag = -1.0f;
    for (size_t i = 0; i < g_samp_vx.size(); ++i) {
        const float m = std::hypot(g_samp_vx[i], g_samp_vy[i]);
        if (m > wmag) { wmag = m; wvx = g_samp_vx[i]; wvy = g_samp_vy[i]; }
    }
    CHECK_NEAR(wvx, exp_df / exp_mag * 80.0f, 0.5);
    CHECK_NEAR(wvy, exp_dr / exp_mag * 80.0f, 0.5);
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
    CHECK_NEAR(sampled_distance(), 200.0, 2.5);
    // 关键：里程上真的走到了计划终点（旧开环在欠交付时停在中途）
    CHECK_NEAR(g_map_x, 200.0, 2.5);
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
    CHECK(sampled_distance() <= (double)plan_ref.len_mm + 3.0);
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
    test_align_j_inverse();
    test_align_converged();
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
    if (g_fail == 0) { std::printf("PASS test_chassis\n"); return 0; }
    std::printf("FAIL test_chassis: %d assertion(s)\n", g_fail);
    return 1;
}
