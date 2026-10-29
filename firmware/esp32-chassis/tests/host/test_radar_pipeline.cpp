// test_radar_pipeline.cpp — 上游全链路：X3 整圈点云 → radar_obst 聚类/发布 → Avoid 适配层 → 节点序列
//
// 为什么要这个用例：2026-10-29 实机保底跑图 8/8 完成，但场上有障碍却没绕行——事后发现
// 规划那一刻 Avoid 拿到的点集是空的。旧用例只覆盖"障碍点 → 序列"，中间那两段
// （radar_obst 的聚类/发布、Chassis_Avoid_Radar 的快照）主机上根本没有构建，
// 所以这类问题只能在实机上暴露。本用例把三段串起来编，用注入的假整圈点云驱动。
//
// 覆盖：
//   1) 注入 1 个点在 (760,1227) ⇒ 快照点数 >= 1，且 7->3 必须绕行（不再穿那条边）；
//   2) 注入空圈 ⇒ 快照 0 点，7->3 走默认序列；
//   3) 点数不足/被剔除（近底 <250mm）⇒ 发布表为空（管线过滤生效）；
//   4) 四角块回波（实机 (981,1541) 那类簇）⇒ 会让序列大幅绕行（当前行为的记录）；
//   5) 同一圈不重复发布（seq 去重）。
#include <cstdio>
#include <cmath>

#include "harness.h"

#include "chassis/Chassis_Avoid.h"
#include "chassis/Chassis_Avoid_Radar.h"
#include "chassis/Map.h"
#include "devices/x3_lidar/x3_lidar.h"
#include "link/link.h"
#include "radar_obst.h"

static int g_checks = 0;
static int g_fails = 0;
#define CHECK(cond) do { ++g_checks; if (!(cond)) { \
    std::fprintf(stderr, "FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); ++g_fails; } } while (0)

// ── 替身 1：Map（车固定在 (350,350) 朝东；雷达点 → 场地系按极坐标直接换算）──
static const float CAR_X = 350.0f;
static const float CAR_Y = 350.0f;
void Map_Pose(float *x_mm, float *y_mm, float *h_deg) {
    if (x_mm) *x_mm = CAR_X;
    if (y_mm) *y_mm = CAR_Y;
    if (h_deg) *h_deg = 0.0f;
}
bool Map_RadarOrigin(float *x_mm, float *y_mm) {
    if (x_mm) *x_mm = CAR_X;
    if (y_mm) *y_mm = CAR_Y;
    return true;
}
bool Map_RadarToField(int32_t ang_cdeg, int32_t dist_mm, int32_t *fx_mm, int32_t *fy_mm) {
    const double a = (double)ang_cdeg * 0.01 * M_PI / 180.0;
    if (fx_mm) *fx_mm = (int32_t)lround((double)CAR_X + (double)dist_mm * std::cos(a));
    if (fy_mm) *fy_mm = (int32_t)lround((double)CAR_Y + (double)dist_mm * std::sin(a));
    return true;
}

// ── 替身 2：上报链路（只吞掉，不参与判据）──
void link_tx_usb(const uint8_t *, uint8_t) {}

// ── 替身 3：X3 整圈点云（测试侧注入；take_scan 每次取走一圈并递增 seq）──
static x3_scan_t g_scan;
static bool      g_scan_ready = false;
static uint32_t  g_scan_seq = 0;

bool x3_lidar_take_scan(x3_scan_t *out) {
    if (!out || !g_scan_ready) return false;
    g_scan_ready = false;
    *out = g_scan;
    out->seq = ++g_scan_seq;
    out->t_ms = millis();
    return true;
}

// 把场地系点转成"车心极坐标"塞进待注入的一圈
static void feed_field_points(const float *fx, const float *fy, int n) {
    g_scan = x3_scan_t();
    for (int i = 0; i < n && g_scan.n < X3_SCAN_MAX_POINTS; ++i) {
        const double dx = (double)fx[i] - (double)CAR_X;
        const double dy = (double)fy[i] - (double)CAR_Y;
        const double d = std::sqrt(dx * dx + dy * dy);
        double a = std::atan2(dy, dx) * 180.0 / M_PI;
        if (a < 0.0) a += 360.0;
        g_scan.pts[g_scan.n].ang_cdeg = (uint16_t)lround(a * 100.0);
        g_scan.pts[g_scan.n].dist_mm = (uint16_t)lround(d);
        ++g_scan.n;
    }
    g_scan_ready = true;
}


// 注入一个小簇（实机雷达簇是 2~5 个点，单点会被 MIN_PTS 过滤掉）
static void feed_blob(float cx, float cy, int k) {
    float fx[8], fy[8];
    for (int i = 0; i < k && i < 8; ++i) {
        fx[i] = cx + (float)((i % 3) - 1) * 25.0f;
        fy[i] = cy + (float)((i / 3) - 1) * 25.0f;
    }
    feed_field_points(fx, fy, k);
}


// 连喂 3 圈同一份点云再推进一拍（radar_obst 需要跨圈命中 ≥ RHAOAR_OBST_MIN_HITS）
static void feed_blob_and_tick(float cx, float cy, int k) {
    for (int r = 0; r < 3; ++r) {
        feed_blob(cx, cy, k);
        host_advance_us(250000);
        radar_obst_tick();
    }
}

static void feed_empty_scan(void) { g_scan = x3_scan_t(); g_scan_ready = true; }

// 推进时钟让 radar_obst 的节流通过（PERIOD_MS=200），再跑一拍
static void tick_radar(void) {
    host_advance_us(250000);
    radar_obst_tick();
}

static void dump(const char *tag, const avoid_route_t *rt) {
    std::printf("  %-28s n=%u seq=", tag, (unsigned)rt->n);
    for (uint8_t i = 0; i < rt->n; ++i) std::printf("%u%s", rt->node[i], (i + 1u < rt->n) ? "->" : "\n");
}

int main() {
    avoid_route_t rt;

    // 基线：还没有任何点 ⇒ 默认序列
    tick_radar();
    Chassis_Avoid_RadarCapture();
    CHECK(Chassis_Avoid_RadarCount() == 0);
    CHECK(Chassis_Avoid_PlanRouteRadar(7, 3, &rt));
    dump("空管道 7->3", &rt);
    CHECK(rt.n == 3 && rt.node[0] == 7 && rt.node[1] == 4 && rt.node[2] == 3);

    // 1) 真实障碍点 (760,1227)：必须进快照，且序列必须绕行
    Chassis_Avoid_RadarClear();
    feed_blob_and_tick(760.0f, 1227.0f, 4);
    Chassis_Avoid_RadarCapture();
    std::printf("  快照点数(真实障碍) = %u\n", (unsigned)Chassis_Avoid_RadarCount());
    CHECK(Chassis_Avoid_RadarCount() >= 1);
    CHECK(Chassis_Avoid_PlanRouteRadar(7, 3, &rt));
    dump("有障碍 7->3", &rt);
    CHECK(rt.n >= 3 && rt.node[rt.n - 1] == 3);
    CHECK(!(rt.n == 3 && rt.node[1] == 4));      // 不许再穿 3-4 那条被挡的边

    // 2) 空圈 ⇒ 规划集不因空批清空（只增不减），但单独跑一次新任务时是默认序列
    Chassis_Avoid_RadarClear();
    feed_empty_scan();
    tick_radar();
    Chassis_Avoid_RadarCapture();
    CHECK(Chassis_Avoid_RadarCount() == 0);
    CHECK(Chassis_Avoid_PlanRouteRadar(7, 3, &rt));
    CHECK(rt.n == 3 && rt.node[1] == 4);

    // 3) 近底剔除：<RADAR_OBST_MIN_MM(250) 的点不得进发布表
    Chassis_Avoid_RadarClear();
    feed_blob_and_tick(CAR_X + 120.0f, CAR_Y, 4);
    Chassis_Avoid_RadarCapture();
    std::printf("  快照点数(近底120mm) = %u\n", (unsigned)Chassis_Avoid_RadarCount());
    CHECK(Chassis_Avoid_RadarCount() == 0);

    // 4) 四角块回波（实机 (981,1541) 那类）：必须被去重（静态几何已计过，不重复计）
    Chassis_Avoid_RadarClear();
    feed_blob_and_tick(981.0f, 1541.0f, 4);
    Chassis_Avoid_RadarCapture();
    std::printf("  批次点数(块回波) = %u  规划集点数 = %u\n",
                (unsigned)Chassis_Avoid_RadarBatchCount(), (unsigned)Chassis_Avoid_RadarCount());
    CHECK(Chassis_Avoid_RadarBatchCount() >= 1);          // 雷达确实报了
    CHECK(Chassis_Avoid_RadarCount() == 0);               // 但块面反射必须被去重掉
    CHECK(Chassis_Avoid_PlanRouteRadar(7, 3, &rt));
    dump("块回波 7->3", &rt);
    CHECK(rt.n == 3 && rt.node[1] == 4);                  // 去重后不得因块回波绕行


    // 5) 只增不减（planner.py K6）：喂过真实障碍后连续喂空圈，规划集不得清空
    Chassis_Avoid_RadarClear();
    feed_blob_and_tick(760.0f, 1227.0f, 4);
    Chassis_Avoid_RadarCapture();
    const uint8_t before = Chassis_Avoid_RadarCount();
    CHECK(before >= 1);
    for (int i = 0; i < 3; ++i) {
        feed_empty_scan();
        host_advance_us(250000);
        radar_obst_tick();
        Chassis_Avoid_RadarCapture();
    }
    std::printf("  空批后 规划集点数 = %u（空批前 %u）\n",
                (unsigned)Chassis_Avoid_RadarCount(), (unsigned)before);
    CHECK(Chassis_Avoid_RadarCount() == before);          // 空批次 = 没有新信息，不是"障碍消失"
    CHECK(Chassis_Avoid_PlanRouteRadar(7, 3, &rt));
    CHECK(!(rt.n == 3 && rt.node[1] == 4));               // 仍必须绕行

    std::printf("[test_radar_pipeline] checks=%d fails=%d\n", g_checks, g_fails);
    return g_fails == 0 ? 0 : 1;
}
