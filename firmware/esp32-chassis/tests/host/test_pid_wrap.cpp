// 主机回归 1/4：Chassis_PID（位置式 PID）+ Chassis_Wrap180（角度归一）
// 编译的是真实源文件 src/chassis/Chassis_PID.cpp；Wrap180 是 Chassis.h 里的 inline。
// 断言口径全部来自头文件契约：死区输出 0、Kd 作用在每拍误差差、输出对称限幅、
// deadband 内清微分历史、wrap 值域 (-180,180]。
#include <cstdio>
#include <cmath>
#include "Chassis_PID.h"
#include "Chassis.h"

static int g_fail = 0;
#define CHECK(cond) do { if (!(cond)) { \
    std::fprintf(stderr, "FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); ++g_fail; } } while (0)
#define CHECK_NEAR(a, b, tol) do { const double _a = (a), _b = (b), _t = (tol); \
    if (!(std::fabs(_a - _b) <= _t)) { std::fprintf(stderr, \
        "FAIL %s:%d  |%s - %s| = |%.6f - %.6f| > %g\n", \
        __FILE__, __LINE__, #a, #b, _a, _b, _t); ++g_fail; } } while (0)

static void test_pid_proportional(void) {
    chassis_pid_t p;
    Chassis_PID_Init(&p, 4.0f, 0.0f, 0.0f, 0.5f, 180.0f);
    CHECK_NEAR(Chassis_PID_Update(&p, 10.0f), 40.0f, 1e-6);   // Kp*e
    CHECK_NEAR(Chassis_PID_Update(&p, -10.0f), -40.0f, 1e-6);
    CHECK_NEAR(Chassis_PID_Update(&p, 0.4f), 0.0f, 1e-9);     // 死区内
    CHECK_NEAR(Chassis_PID_Update(&p, -0.5f), 0.0f, 1e-9);    // 边界含在死区
    CHECK_NEAR(Chassis_PID_Update(&p, 0.51f), 2.04f, 1e-6);   // 出死区立刻恢复比例的 4*
}

static void test_pid_derivative_on_error_diff(void) {
    chassis_pid_t p;
    Chassis_PID_Init(&p, 0.0f, 0.0f, 3.0f, 0.0f, 1000.0f);
    CHECK_NEAR(Chassis_PID_Update(&p, 1.0f), 3.0f, 1e-6);     // Kd*(e - 0)
    CHECK_NEAR(Chassis_PID_Update(&p, 3.0f), 6.0f, 1e-6);     // Kd*(3 - 1)
    CHECK_NEAR(Chassis_PID_Update(&p, 3.0f), 0.0f, 1e-6);     // 误差不变 → 微分 0

    // 死区必须清 ek_1：否则出带第一拍 Kd 会拿死区前旧误差多踢一脚
    chassis_pid_t q;
    Chassis_PID_Init(&q, 0.0f, 0.0f, 3.0f, 0.5f, 1000.0f);
    Chassis_PID_Update(&q, 2.0f);      // ek_1 = 2
    Chassis_PID_Update(&q, 0.2f);      // 进死区：输出 0 且清 ek_1
    CHECK_NEAR(Chassis_PID_Update(&q, 1.0f), 3.0f, 1e-6);  // 若未清 → 3*(1-0.2)=2.4
}

static void test_pid_output_limit(void) {
    chassis_pid_t p;
    Chassis_PID_Init(&p, 10.0f, 0.0f, 0.0f, 0.0f, 180.0f);
    CHECK_NEAR(Chassis_PID_Update(&p, 100.0f), 180.0f, 1e-6);
    CHECK_NEAR(Chassis_PID_Update(&p, -100.0f), -180.0f, 1e-6);
    CHECK_NEAR(Chassis_PID_Update(&p, 10.0f), 100.0f, 1e-6);  // 限幅内原样
}

static void test_pid_integral(void) {
    chassis_pid_t p;
    Chassis_PID_Init(&p, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f);
    CHECK_NEAR(Chassis_PID_Update(&p, 1.0f), 1.0f, 1e-6);
    CHECK_NEAR(Chassis_PID_Update(&p, 1.0f), 2.0f, 1e-6);     // Ki*Σe
    Chassis_PID_Reset(&p);
    CHECK_NEAR(Chassis_PID_Update(&p, 1.0f), 1.0f, 1e-6);     // Reset 清积分
}

static void test_pid_null_safe(void) {
    CHECK_NEAR(Chassis_PID_Update(nullptr, 1.0f), 0.0f, 1e-9);
    Chassis_PID_Init(nullptr, 1, 1, 1, 0, 0);
    Chassis_PID_Reset(nullptr);
}

static void test_wrap180(void) {
    CHECK_NEAR(Chassis_Wrap180(0.0f), 0.0f, 1e-6);
    CHECK_NEAR(Chassis_Wrap180(90.0f), 90.0f, 1e-6);
    CHECK_NEAR(Chassis_Wrap180(180.0f), 180.0f, 1e-6);
    CHECK_NEAR(Chassis_Wrap180(-180.0f), 180.0f, 1e-6);   // 值域 (-180,180]
    CHECK_NEAR(Chassis_Wrap180(181.0f), -179.0f, 1e-6);
    CHECK_NEAR(Chassis_Wrap180(-181.0f), 179.0f, 1e-6);
    CHECK_NEAR(Chassis_Wrap180(540.0f), 180.0f, 1e-6);
    CHECK_NEAR(Chassis_Wrap180(-540.0f), 180.0f, 1e-6);
    CHECK_NEAR(Chassis_Wrap180(359.9f), -0.1f, 1e-3);
    CHECK_NEAR(Chassis_Wrap180(-359.9f), 0.1f, 1e-3);
}

int main(void) {
    test_pid_proportional();
    test_pid_derivative_on_error_diff();
    test_pid_output_limit();
    test_pid_integral();
    test_pid_null_safe();
    test_wrap180();
    if (g_fail == 0) { std::printf("PASS test_pid_wrap\n"); return 0; }
    std::printf("FAIL test_pid_wrap: %d assertion(s)\n", g_fail);
    return 1;
}
