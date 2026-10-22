// 主机回归 3/4：Mecanum 逆解 + 里程计（真实 src/chassis/Mecanum.cpp）
// 编译方式：直接 #include 真实 .cpp；StepMotor 用替身记录四轮目标、脚本化喂 0x36 计数。
// 覆盖：
//   1) 逆解方向/符号表锁定（已实机定案，换实现时方向不能漂；幅度含 MOVE_GAIN 命令预补偿）
//   2) 逆解 → 编码器计数 → 里程计 往返：命令预补偿 MOVE_GAIN 后，速度×时间 = 里程计位移
//   3) 纯自转在里程计上不产生平移；超轮速上限等比限幅
#include <cstdio>
#include <cmath>
#include <cstring>
#include <vector>
#include <array>

#include "../../src/chassis/Mecanum.cpp"

// ── StepMotor 替身 ──────────────────────────────────────────────────────
static float g_targets[4];
static int g_set_calls = 0;
static std::vector<std::array<int32_t, 4>> g_count_script;
static size_t g_count_idx = 0;

void StepMotor_Enable(bool) {}
void StepMotor_SetTargets(const float rpm_signed[4]) {
    std::memcpy(g_targets, rpm_signed, sizeof g_targets);
    ++g_set_calls;
}
void StepMotor_StopNow(void) { std::memset(g_targets, 0, sizeof g_targets); }
void StepMotor_RequestPositions(void) {}
bool StepMotor_GetNewPositions(int32_t counts[4]) {
    if (g_count_idx >= g_count_script.size()) return false;
    std::memcpy(counts, g_count_script[g_count_idx].data(), sizeof(int32_t) * 4);
    ++g_count_idx;
    return true;
}

// ── 测试工具 ────────────────────────────────────────────────────────────
static int g_fail = 0;
#define CHECK(cond) do { if (!(cond)) { \
    std::fprintf(stderr, "FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); ++g_fail; } } while (0)
#define CHECK_NEAR(a, b, tol) do { const double _a = (a), _b = (b), _t = (tol); \
    if (!(std::fabs(_a - _b) <= _t)) { std::fprintf(stderr, \
        "FAIL %s:%d  |%s - %s| = |%.9f - %.9f| > %g\n", \
        __FILE__, __LINE__, #a, #b, _a, _b, _t); ++g_fail; } } while (0)

static constexpr double kMmPerCount = M_PI * WHEEL_DIAMETER_MM / ENCODER_COUNTS_PER_REV;

// 由捕获的四轮目标 RPM 还原"车体系轮线速度"（= 电机速度 / 安装极性）
static void targets_to_body_wheel_mm_s(float out[4]) {
    for (int i = 0; i < 4; ++i)
        out[i] = g_targets[i] * (float)(M_PI * WHEEL_DIAMETER_MM / 60.0) * (float)kWheelPolarity[i];
}

static bool run_odom_task(int ticks) {
    host_vtask_calls = 0;
    host_vtask_limit = ticks;
    try {
        mecanum_odom_task(nullptr);
    } catch (const HostStopTask &) {
        return true;
    }
    return false;
}

static void reset_all(void) {
    host_reset_clock();
    host_vtask_limit = -1;
    host_on_tick = nullptr;
    std::memset(g_targets, 0, sizeof g_targets);
    g_set_calls = 0;
    g_count_script.clear();
    g_count_idx = 0;
}

// ══ 1) 逆解方向/符号表 ══════════════════════════════════════════════════
static void test_inverse_sign_table(void) {
    reset_all();
    float body[4];

    // 纯前进 vx=+100：车体系四轮位移同向等大（out = -vx/MOVE_GAIN_F，命令预补偿）
    const double cf = 100.0 / MOVE_GAIN_F;
    const double cl = 100.0 / MOVE_GAIN_L;
    Mecanum_Drive(100.0f, 0.0f, 0.0f);
    targets_to_body_wheel_mm_s(body);
    for (int i = 0; i < 4; ++i) CHECK_NEAR(body[i], -cf, 1e-3);

    // 纯左移 vy_l=+100：out = {-vy, +vy, +vy, -vy}（幅度含 MOVE_GAIN_L 预补偿）
    Mecanum_Drive(0.0f, 100.0f, 0.0f);
    targets_to_body_wheel_mm_s(body);
    CHECK_NEAR(body[0], -cl, 1e-3);
    CHECK_NEAR(body[1], +cl, 1e-3);
    CHECK_NEAR(body[2], +cl, 1e-3);
    CHECK_NEAR(body[3], -cl, 1e-3);

    // 纯逆时针自转 ω=+60°/s：rot = ω(rad/s)*TURN_RADIUS，out = {-r, +r, -r, +r}
    const double rot = 60.0 / 360.0 * 2.0 * M_PI * TURN_RADIUS_MM;
    Mecanum_Drive(0.0f, 0.0f, 60.0f);
    targets_to_body_wheel_mm_s(body);
    CHECK_NEAR(body[0], -rot, 1e-3);
    CHECK_NEAR(body[1], +rot, 1e-3);
    CHECK_NEAR(body[2], -rot, 1e-3);
    CHECK_NEAR(body[3], +rot, 1e-3);
}

// ══ 2) 逆解 → 里程计往返 ════════════════════════════════════════════════
static void test_inverse_odom_roundtrip(void) {
    reset_all();
    Mecanum_Init();   // 启动里程计任务（桩里不真起，直接调用任务函数）；清基准
    Mecanum_ResetOdom();

    const float vx = 100.0f, vy = 50.0f, dt_s = ODOM_PERIOD_MS / 1000.0f;
    Mecanum_Drive(vx, vy, 0.0f);
    float body[4];
    targets_to_body_wheel_mm_s(body);

    // 车体系轮位移 → 电机编码器计数增量（计数值 = 车体位移 / mm_per_count × 极性）
    std::array<int32_t, 4> base{}, after{};
    for (int i = 0; i < 4; ++i) {
        const double motor_disp_mm = (double)body[i] * dt_s * (double)kWheelPolarity[i];
        after[i] = (int32_t)std::lround(motor_disp_mm / kMmPerCount);
    }
    g_count_script = {base, after, after, after};

    CHECK(run_odom_task(3));
    float dx = 0.0f, dy = 0.0f;
    CHECK(Mecanum_TakeDelta(&dx, &dy));
    // 命令侧除以 MOVE_GAIN（预补偿），里程计侧乘 MOVE_GAIN（标度）⇒ 往返回到命令速度。
    const double exp_dx = (double)vx * dt_s;
    const double exp_dy = (double)vy * dt_s;
    CHECK_NEAR(dx, exp_dx, 1e-2);
    CHECK_NEAR(dy, exp_dy, 1e-2);
    std::printf("  roundtrip: dx=%.4f (expect %.4f) dy=%.4f (expect %.4f) mm\n",
                (double)dx, exp_dx, (double)dy, exp_dy);

    // 纯自转：里程计不应产生平移
    reset_all();
    Mecanum_ResetOdom();
    Mecanum_Drive(0.0f, 0.0f, 60.0f);
    targets_to_body_wheel_mm_s(body);
    std::array<int32_t, 4> b2{}, a2{};
    for (int i = 0; i < 4; ++i) {
        const double motor_disp_mm = (double)body[i] * dt_s * (double)kWheelPolarity[i];
        a2[i] = (int32_t)std::lround(motor_disp_mm / kMmPerCount);
    }
    g_count_script = {b2, a2, a2, a2};
    CHECK(run_odom_task(3));
    dx = dy = 999.0f;
    CHECK(Mecanum_TakeDelta(&dx, &dy));
    CHECK_NEAR(dx, 0.0f, 1e-2);
    CHECK_NEAR(dy, 0.0f, 1e-2);
}

// ══ 3) 轮速上限等比限幅 ═════════════════════════════════════════════════
static void test_rpm_clamp(void) {
    reset_all();
    // 车体速度 20000/10000 mm/s ⇒ 轮线速度最大 30000 mm/s ⇒ > WHEEL_MAX_RPM(3000)
    Mecanum_Drive(20000.0f, 10000.0f, 0.0f);
    float max_abs = 0.0f;
    for (int i = 0; i < 4; ++i) max_abs = std::fmax(max_abs, std::fabs(g_targets[i]));
    CHECK_NEAR(max_abs, WHEEL_MAX_RPM, 0.5);           // 超上限被夹到物理上限

    // 等比缩放保留合成运动方向：body 轮速比例 = (-vx-vy):(-vx+vy)，vx/vy 各含命令预补偿
    float body[4];
    targets_to_body_wheel_mm_s(body);
    const double vx_cmd = 20000.0 / MOVE_GAIN_F, vy_cmd = 10000.0 / MOVE_GAIN_L;
    CHECK_NEAR(std::fabs(body[0]) / std::fabs(body[1]),
               (vx_cmd + vy_cmd) / (vx_cmd - vy_cmd), 1e-3);
    CHECK(body[0] < 0.0f && body[1] < 0.0f);           // 符号表不因限幅翻转
}

int main(void) {
    std::printf("== test_mecanum ==\n");
    test_inverse_sign_table();
    test_inverse_odom_roundtrip();
    test_rpm_clamp();
    if (g_fail == 0) { std::printf("PASS test_mecanum\n"); return 0; }
    std::printf("FAIL test_mecanum: %d assertion(s)\n", g_fail);
    return 1;
}