// 主机回归：站点点集刚体拟合（src/est/Station_Error.cpp）。
// 编真实源码，只验"三点 ⇒ 转角/平移"的方向与符号——这是 0x18 转向误差标定的真值通道，
// 符号错一次就会把"多转"记成"少转"，而且看起来还挺像样。
#include <math.h>
#include <stdio.h>

#include "est/Station_Error.h"
#include "est/Station_Heading.h"
#include "chassis/Chassis_Config.h"   // STATION_HEADING_REF_PSI_DEG（参考线角标定常量）

static int g_fail = 0;

static void expect(bool cond, const char *what) {
    if (!cond) { printf("  [FAIL] %s\n", what); ++g_fail; }
    else       { printf("  [ok]   %s\n", what); }
}

static void expect_near(float got, float want, float tol, const char *what) {
    if (!(fabsf(got - want) <= tol)) {
        printf("  [FAIL] %s: got %.3f want %.3f (tol %.3f)\n", what, (double)got, (double)want, (double)tol);
        ++g_fail;
    } else {
        printf("  [ok]   %s = %.3f\n", what, (double)got);
    }
}

// 参考点集：与实机同量级的共线三环（臂系 mm）
static const float RX[3] = {-191.0f, -194.0f, -198.0f};
static const float RY[3] = { 149.0f,    3.0f, -145.0f};

int main(void) {
    printf("== Station_Error 三点刚体拟合 ==\n");
    station_err_ref_t ref;
    Station_Error_Init(&ref);
    expect_near(Station_Error_Delta(&ref, RX, RY, NULL, NULL, NULL, NULL) ? 1.0f : 0.0f, 0.0f, 0.0f,
                "未建参考 ⇒ 拒绝");
    expect(Station_Error_Capture(&ref, RX, RY), "建参考点集");

    // ① 纯平移：点集移 u ⇒ 车体位移 −u（环固定在场地上，车动环在臂系里反向走）
    {
        float ux = -12.0f, uy = 7.0f;
        float x[3], y[3];
        for (int i = 0; i < 3; ++i) { x[i] = RX[i] + ux; y[i] = RY[i] + uy; }
        float dpsi = 99.0f, dx = 0.0f, dy = 0.0f, rmse = 99.0f;
        expect(Station_Error_Delta(&ref, x, y, &dpsi, &dx, &dy, &rmse), "平移：拟合成功");
        expect_near(dpsi, 0.0f, 0.01f, "平移：转角为 0");
        expect_near(dx, -ux, 0.01f, "平移：dx = −u_x");
        expect_near(dy, -uy, 0.01f, "平移：dy = −u_y");
        expect_near(rmse, 0.0f, 0.01f, "平移：残差 0");
    }

    // ② 纯旋转（车体逆时针 5°，与 Imu_YawRad 同号）：环在臂系里顺时针转 5°
    {
        const float th = 5.0f * (float)M_PI / 180.0f;
        const float c = cosf(th), s = sinf(th);
        float x[3], y[3];
        for (int i = 0; i < 3; ++i) { x[i] = c * RX[i] + s * RY[i]; y[i] = -s * RX[i] + c * RY[i]; }
        float dpsi = 0.0f, dx = 99.0f, dy = 99.0f, rmse = 99.0f;
        expect(Station_Error_Delta(&ref, x, y, &dpsi, &dx, &dy, &rmse), "逆时针 5°：拟合成功");
        expect_near(dpsi, 5.0f, 0.02f, "逆时针 5°：dpsi = +5");
        expect_near(dx, 0.0f, 0.05f, "逆时针 5°：dx = 0");
        expect_near(dy, 0.0f, 0.05f, "逆时针 5°：dy = 0");
    }

    // ③ 旋转 + 平移叠加：两者可分离
    {
        const float th = -3.0f * (float)M_PI / 180.0f;    // 车体顺时针 3°
        const float c = cosf(th), s = sinf(th);
        const float tx = 20.0f, ty = -8.0f;
        float x[3], y[3];
        for (int i = 0; i < 3; ++i) {
            x[i] = c * RX[i] + s * RY[i] - tx;            // 点集平移 −t ⇔ 车体位移 +t
            y[i] = -s * RX[i] + c * RY[i] - ty;
        }
        float dpsi = 0.0f, dx = 0.0f, dy = 0.0f, rmse = 99.0f;
        expect(Station_Error_Delta(&ref, x, y, &dpsi, &dx, &dy, &rmse), "旋转+平移：拟合成功");
        expect_near(dpsi, -3.0f, 0.02f, "顺时针 3°：dpsi = −3");
        expect_near(dx, tx, 0.05f, "旋转+平移：dx = 车体位移");
        expect_near(dy, ty, 0.05f, "旋转+平移：dy = 车体位移");
        expect_near(rmse, 0.0f, 0.05f, "旋转+平移：残差 0");
    }

    // ④ 退化：三点重合 ⇒ 拒绝（不拿没信息量的量测当真值）
    {
        float x[3] = {10.0f, 10.2f, 10.1f}, y[3] = {5.0f, 5.1f, 5.0f};
        station_err_ref_t bad;
        Station_Error_Init(&bad);
        expect(!Station_Error_Capture(&bad, x, y), "三点重合 ⇒ 建参考被拒");
        float dpsi = 0.0f;
        expect(!Station_Error_Delta(&ref, x, y, &dpsi, NULL, NULL, NULL), "三点重合 ⇒ 量测被拒");
    }

    // ⑤ 两点定线（环2/环3）：方向口径 = '环3→环1' 的方位 = 环2 − 环3；间距即环心距。
    {
        printf("== Station_Heading 两点定线 ==\n");
        // 环3 在原点，环2 在 +x 方向 150mm ⇒ psi = 0、pitch = 150。
        const float x[2] = { 150.0f, 0.0f };
        const float y[2] = { 0.0f, 0.0f };
        float psi = 99.0f, pitch = 0.0f;
        expect(Station_Heading_Line2(x, y, &psi, &pitch), "两点定线：成功");
        expect_near(psi, 0.0f, 1e-3f, "两点定线：psi = 0（环2 在 +x）");
        expect_near(pitch, 150.0f, 1e-3f, "两点定线：pitch = 150mm");

        // 整对点绕原点转 +30°（逆时针，场地视觉角）⇒ psi = +30。
        const float th = 30.0f * (float)M_PI / 180.0f;
        const float xr[2] = { 150.0f * cosf(th), 0.0f };
        const float yr[2] = { 150.0f * sinf(th), 0.0f };
        expect(Station_Heading_Line2(xr, yr, &psi, &pitch), "两点定线：旋转后成功");
        expect_near(psi, 30.0f, 1e-3f, "两点定线：psi = +30°");
        expect_near(pitch, 150.0f, 1e-3f, "两点定线：pitch 不随旋转变");

        // 退化：两点重合 / NaN ⇒ 拒绝（不拿没信息量的线角当真值）。
        const float x0[2] = { 10.0f, 10.0f }, y0[2] = { 5.0f, 5.0f };
        expect(!Station_Heading_Line2(x0, y0, &psi, &pitch), "两点重合 ⇒ 拒绝");
        const float xn[2] = { NAN, 0.0f }, yn[2] = { 0.0f, 0.0f };
        expect(!Station_Heading_Line2(xn, yn, &psi, &pitch), "NaN ⇒ 拒绝");

        // 线角→绝对航向误差：e = SIGN·(ref − psi)，SIGN=−1 ⇒ psi 增大(e.g. 车头顺时针转) 时 e>0。
        station_heading_t sh;
        Station_Heading_Init(&sh);
        expect_near(sh.ref_psi_deg, STATION_HEADING_REF_PSI_DEG, 1e-4f, "参考线角 = 标定常量");
        expect_near(Station_Heading_Error(&sh, sh.ref_psi_deg), 0.0f, 1e-4f, "psi = ref ⇒ e = 0");
        expect_near(Station_Heading_Error(&sh, sh.ref_psi_deg + 1.0f), 1.0f, 1e-4f,
                    "psi 比 ref 大 1° ⇒ e = +1°（车实际多转了 1°）");
        expect_near(Station_Heading_Error(&sh, sh.ref_psi_deg - 2.0f), -2.0f, 1e-4f,
                    "psi 比 ref 小 2° ⇒ e = −2°");
        // wrap：e 归一到 (-180,180]
        expect_near(Station_Heading_Error(&sh, sh.ref_psi_deg + 359.0f), -1.0f, 1e-3f,
                    "跨 ±180° 时 e 正确 wrap");
    }

    printf(g_fail ? "\n[FAIL] %d 项\n" : "\n[ok] 全部通过\n", g_fail);
    return g_fail ? 1 : 0;
}
