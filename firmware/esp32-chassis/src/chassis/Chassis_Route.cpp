// Chassis_Route.cpp — 场地级站间路径生成（T/S 双空间 + 单腿优先）
//
// 为什么是这个结构（2026-10-25 单腿化重构；doc: docs/底盘固件架构与编码规范.md §十二）：
//   · 旧结构 = 5×5 粗格点图 + 候选枚举 + 事后扫掠拒绝。它的状态空间只有 (x,y)，没有"航向/
//     转向位置"这一维；而"这里能不能转"由另一个净空集合（45° 包络 212.13mm）决定。后果：
//     只要可行解要求在格点之外完成转向，候选集合里就没有这条解。
//   · 新结构（T/S 双空间）：
//       T = 平移可行集 = 场地矩形 −(静态块 ⊕ 150) −(雷达点 ⊕ 150+75)。车体 300×300 是正方形，
//           cardinal（轴对齐）姿态下旋转 90° 与自身重合 ⇒ T 与航向无关，可只用位置表示。
//       S = 转向可行集 = 按 45° 包络 212.13mm 腐蚀后的自由集。定理：p ∈ S ⇒ 任意航向余量 ≥0。
//   · **单腿优先**：站间移动先尝试编译成 **1 条腿**（腿内不停车）：
//       点位 = 起点 → 走廊转折 → 进近直线 → 站点（≤ CHASSIS_PATH_MAX_WP）
//       转向窗口 = S 空间内**最长连续弧长区间**（保证时长装得下 Δψ），用真实
//       Chassis_Path_BuildToW 编译、再用真实 Chassis_Path_At 逐拍积分扫掠复核（负余量否决）。
//     1 条腿做不到（窗口不够/扫掠越界/点位超限）才拆多腿；腿数就是停走次数，如实返回。
//   · 多腿结构 = [定航向 A 段] + [转向腿] + [定航向 B 段]，或其中两段合并成一条转向腿
//     （转向摊在腿内行进中完成，不原地转）。转向腿永远整段落在 S 内。
//
// 几何由"障碍投影临界线"给出：障碍全轴对齐 ⇒ 自由集的边界只可能在这些临界线上 ⇒ 以临界线
// 围成的矩形 cell 建图即**保持连通性的最小充分集**（不是采样近似）。
//
// 约束（规范）：纯逻辑、无堆、无 STL；命中不了就如实返回 false 与 reason；不重试、不兜底、无状态机。
#include "Chassis_Route.h"

#include <math.h>
#include <string.h>

#include "Chassis_Config.h"   // PATH_*/MOVE_SETTLE_MS 等唯一来源

// 调试追踪（仅主机侧 -DROUTE_TRACE 打开；固件默认无输出）
#ifdef ROUTE_TRACE
#include <stdio.h>
#define RT_TRACE(...) printf(__VA_ARGS__)
#else
#define RT_TRACE(...) do {} while (0)
#endif


// ─────────────────────────────────────────────────────────────────────────
// 0) 场地常数与阈值（唯一来源 = Chassis_Route.h 的 ROUTE_*；此处只做一次转换）
// ─────────────────────────────────────────────────────────────────────────
static const double RT_FIELD = (double)ROUTE_FIELD_MM;
static const double RT_HALF  = (double)ROUTE_CAR_HALF_MM;
static const double RT_OBST  = (double)ROUTE_OBST_R_MM;
static const double RT_DEG2RAD = 0.017453292519943295;
static const double RT_RAD2DEG = 57.29577951308232;
static const double RT_EPS_MM  = 0.05;
static const double RT_SWEEP_FINE_MM = 2.0;   // 粗扫余量低于此值 ⇒ 固定 5ms 精扫（与真值同口径）
// 45° 姿态的轴对齐包络半宽 = 150*(|cos45|+|sin45|) = 212.132。转向必须整体落在这里面。
static const double RT_ROT_HALF = 212.132034355964;
// 到站航向差小于此值视为"不需要转向"（真实站间取值只能是 0/90/180，与测试口径一致）。
static const double RT_ROT_MIN_DEG = 0.5;
// 转向窗口从 S 安全区两端各内收的弧长（采样分辨率 + 数值余量；越界由扫掠复核否决）。
static const double RT_WIN_INSET_MM = 8.0;
// 单腿收尾：末段进近长度上限（该段内航向必须已 = 到站航向；扫掠复核会强制这一点）。
static const double RT_TAIL_MAX_MM = 150.0;
// G1 曲率连续门槛：路径层给 kappa_slope_max_1_mm2（|dκ/ds| 峰值），独立复核对 5mm 弧长采样的
// max|Δκ| ≈ 5·该值。门槛 5e-4，这里留 ~6% 余量（4.7e-4）作为选腿硬约束：否决这条腿，改点位/拆腿。
static const double RT_G1_DKAPPA_MAX = 4.7e-4;
// 站点声明区（起点接受模型；见 temp/design/STATION_OFFSET_PLAN.md）：
//   · 位置容差 = 车体半宽（150mm）= 停靠时车体占据区域 ⇒ 车心残差在此内即"仍在站点上"；
//   · 航向容差 1.0°（航向死区 0.5° + 台架到站航向残差 ≤0.46°）；
//   · 接受不等于放宽障碍余量：只有"计划首腿 + 采样点落在该声明区内"按已声明安全处理，
//     区外/后续腿一律严格 OBB 扫掠。真实到站位姿的残差是物理事实（台架 23~120mm），
//     不是可以用沿腿弧长宽松策略掩盖的数值问题。
static const double RT_ZONE = (double)ROUTE_ST_ZONE_MM;
static const double RT_ZONE_DEG = (double)ROUTE_ST_ZONE_DEG;
// 声明区起点状态（rt_ts_plan 每次规划开始时设置；rt_leg_sweep 只对"计划首腿"生效）
static bool   g_zone_ok = false;
static double g_zone_x0, g_zone_y0, g_zone_x1, g_zone_y1;
// 声明区起点口径（Lead 审阅后）：
//   · g_start_ax/ay = 真实起点 A（执行端 RunPathTo 的腿起点）；第一条 A→P 腿必须从它起算；
//   · g_zone_deficit = 站点标称位姿对**实体障碍**的软缺口（0~ROUTE_ST_SOFT_MM）。声明区接受
//     已经包含"标称点距实体障碍 ≤20mm 软余量"（与独立真值站点 20mm 匹配同口径），因此
//     离区/可行化腿在声明区内最多允许同样的缺口；缺口更大的采样（如起点自己偏向障碍）
//     一律严格拒绝。区外、主腿永远严格。
static double g_start_ax, g_start_ay;
static double g_zone_deficit = 0.0;
// 目标点补偿是**显式入参**（不经静态状态）：保持 Chassis_Route_Plan 的纯函数契约
// （同样入参 ⇒ 同样输出，与调用顺序无关）。见 rt_ts_plan 的为参。

typedef struct { double x0, y0, x1, y1; } rt_rect_t;

// 静态硬障碍：四个 450×450 四角方块（用户裁决：地面标线不是实体障碍；
// 原料转盘与二维码板在场地外，不参与）。
static const rt_rect_t RT_BLOCK[4] = {
    { 550.0,  550.0, 1000.0, 1000.0},
    {1400.0,  550.0, 1850.0, 1000.0},
    { 550.0, 1400.0, 1000.0, 1850.0},
    {1400.0, 1400.0, 1850.0, 1850.0},
};

// 站点表（唯一来源；桥 app/params.py 的 STATION_POS_MM 必须同值）
// 坐标为**车心到站位姿**（不是环心）：粗加工 (1200,2050)、暂存 (350,1200)——0x16 对准后车心在此，
// 站点重锚写入此值（0x16 成功后 Map 按该站点点位重播种；口径为车心到站位姿）。
// 到站航向（用户事实）：启停区1/2 朝西 180；二维码**朝南 90**（2026-10-25 用户更正，原 0 错）；
// 原料区朝西 180；粗加工朝东 0；暂存区朝南 90。
static const route_station_t RT_ST[ROUTE_ST_COUNT] = {
    {2250.0f,  150.0f, 180.0f},   // 0 启停区1
    {2250.0f, 2250.0f, 180.0f},   // 1 启停区2
    {2200.0f, 1200.0f,  90.0f},   // 2 二维码（朝南）
    {1200.0f,  180.0f, 180.0f},   // 3 原料区
    {1200.0f, 2050.0f,   0.0f},   // 4 粗加工（用户事实：区在 (1200,2050)）
    { 350.0f, 1200.0f,  90.0f},   // 5 暂存区（用户事实：区在 (350,1200)）
};

static double rt_snap(double v) { return floor(v * 1.0e6 + 0.5) / 1.0e6; }

static double rt_wrap180(double d) {
    while (d > 180.0) d -= 360.0;
    while (d <= -180.0) d += 360.0;
    return d;
}

// ─────────────────────────────────────────────────────────────────────────
// 1) 余量（唯一判据；三类障碍三套公式，混用会算错）
//    场边界 = 车在框内 ⇒ 到四墙距离 − 半宽；
//    静态块 = 车在框外 ⇒ 车体方框与矩形的有符号距离；
//    雷达点 = Chebyshev 距离 − 半宽 − ROUTE_OBST_R_MM（与桥 cso_of_point 的尖角口径同）。
// ─────────────────────────────────────────────────────────────────────────
static bool rt_ok(double margin) { return margin >= -RT_EPS_MM; }

// 包络半宽：车体 300×300 在航向 θ 下的轴对齐包络（cardinal ⇒ 150；45° ⇒ 212.13）。
static double rt_half_at(double h_deg) {
    const double a = h_deg * RT_DEG2RAD;
    return rt_snap(RT_HALF * (fabs(cos(a)) + fabs(sin(a))));
}

// 余量分解（站点声明区口径需要区分两件事，见 STATION_OFFSET_PLAN.md §四）：
//   · 场地边界线 = 2400×2400 四条边。它**不是实体障碍**（车物理上不可能在场外，贴边站点的
//     负余量只可能是"包络对规则线的数学越界"= 估计/几何定标伪影）⇒ 声明区内允许 floor 到 0；
//   · 实体障碍 = 四个静态方块 + 雷达点。碰撞是真的，**任何情况下不得豁免**（声明区内也严格）。
// 以下两个 _h 版本接收已算好的包络半宽（扫掠里每拍只算一次 cos/sin，见 rt_leg_sweep）。
static double rt_margin_bh(double x, double y, double hw) {
    double m = x - hw;
    if (RT_FIELD - x - hw < m) m = RT_FIELD - x - hw;
    if (y - hw < m) m = y - hw;
    if (RT_FIELD - y - hw < m) m = RT_FIELD - y - hw;
    return m;
}

static double rt_margin_oh(double x, double y, double hw,
                           const route_obst_t *obs, uint8_t n_obs) {
    double m = 1.0e30;
    for (uint8_t k = 0; k < 4; ++k) {
        const rt_rect_t *r = &RT_BLOCK[k];
        const double gx = (r->x0 - (x + hw) > (x - hw) - r->x1)
                        ? (r->x0 - (x + hw)) : ((x - hw) - r->x1);
        const double gy = (r->y0 - (y + hw) > (y - hw) - r->y1)
                        ? (r->y0 - (y + hw)) : ((y - hw) - r->y1);
        double d;
        if (gx > 0.0 || gy > 0.0) {
            const double ax = (gx > 0.0) ? gx : 0.0;
            const double ay = (gy > 0.0) ? gy : 0.0;
            d = sqrt(ax * ax + ay * ay);
        } else {
            d = (gx > gy) ? gx : gy;
        }
        if (d < m) m = d;
    }
    for (uint8_t k = 0; k < n_obs; ++k) {
        const double dx = fabs(x - (double)obs[k].x_mm);
        const double dy = fabs(y - (double)obs[k].y_mm);
        const double d = ((dx > dy) ? dx : dy) - hw - RT_OBST;
        if (d < m) m = d;
    }
    return rt_snap(m);
}

static double rt_margin(double x, double y, double h_deg,
                        const route_obst_t *obs, uint8_t n_obs) {
    const double hw = rt_half_at(h_deg);
    const double mb = rt_margin_bh(x, y, hw);
    const double mo = rt_margin_oh(x, y, hw, obs, n_obs);
    return rt_snap((mb < mo) ? mb : mo);
}

// 定航向直线段的扫掠余量（纯平移腿、cell 边、入位段）。5mm 采样；上限 512 点
// 是为了 2400mm 级长段仍保持 ~5mm 采样。
static double rt_seg_margin(double ax, double ay, double bx, double by, double h_deg,
                            const route_obst_t *obs, uint8_t n_obs) {
    const double dx = bx - ax, dy = by - ay;
    const double len = sqrt(dx * dx + dy * dy);
    int n = 1;
    if (len > 0.0) { n = (int)(len / 5.0) + 1; if (n > 512) n = 512; }
    double m = 1.0e30;
    for (int s = 0; s <= n; ++s) {
        const double t = (double)s / (double)n;
        const double d = rt_margin(ax + dx * t, ay + dy * t, h_deg, obs, n_obs);
        if (d < m) m = d;
    }
    return m;
}

// ── 时间估计（只进 est_s，不进任何判据）─────────────────────────────────
static float rt_translate_time(double dist_mm, double speed_mm_s) {
    if (!(speed_mm_s > 1.0)) speed_mm_s = (double)PATH_SPEED_DEFAULT_MM_S;
    if (!(dist_mm > 0.0)) return 0.0f;
    const double a = (double)PATH_ACC_MM_S2;
    const double d2 = speed_mm_s * speed_mm_s / a;
    return (float)((dist_mm <= d2) ? 2.0 * sqrt(dist_mm / a)
                                   : dist_mm / speed_mm_s + speed_mm_s / a);
}

// 转向时长 = 整腿一条梯形 ω 在给定 Δψ 下的最短时长（与 Chassis_Path 同常数）
static double rt_rot_duration(double dh_deg) {
    const double ad = fabs(rt_wrap180(dh_deg));
    if (!(ad >= (double)PATH_TURN_MIN_DEG)) return 0.0;
    const double wdot = (double)PATH_WHEEL_ACC_MM_S2 / (double)TURN_RADIUS_MM * RT_RAD2DEG;
    const double wcap = (double)PATH_ROT_W_MAX_DPS;
    const double wi = sqrt(ad * wdot);
    return (wi <= wcap) ? 2.0 * sqrt(ad / wdot) : (ad / wcap + wcap / wdot);
}

// ─────────────────────────────────────────────────────────────────────────
// 2) T/S 空间的矩形分解（临界线围成的 cell 图）
//    障碍全轴对齐 ⇒ 自由集的边界只可能落在这些临界线上 ⇒ 该集合保持连通性，
//    不是采样近似。cell 数上界 = (2+2*n_block+2*n_obs)² ≤ 43² = 1849（n_obs ≤ 16）。
// ─────────────────────────────────────────────────────────────────────────
#define RT_TS_MAXLINE 44
#define RT_TS_MAXCELL ((RT_TS_MAXLINE - 1) * (RT_TS_MAXLINE - 1))
#define RT_TS_MAXP    96
#define RT_MAXSAMP    2400

typedef struct {
    double  h;                                  // 该空间的包络半宽（T:150 / S:212.132）
    int     nx, ny, ncell;
    double  xs[RT_TS_MAXLINE], ys[RT_TS_MAXLINE];
    uint8_t cell_free[RT_TS_MAXCELL];
} rt_space_t;

typedef struct { double x[RT_TS_MAXP], y[RT_TS_MAXP]; int n; } rt_poly_t;

// 全静态（core0 规划任务只串行调用一次；禁止堆、栈上不能放 20KB 级数组）
static rt_space_t g_T, g_S;
static uint16_t   g_distS[RT_TS_MAXCELL], g_distG[RT_TS_MAXCELL];
static int16_t    g_prevS[RT_TS_MAXCELL], g_prevG[RT_TS_MAXCELL];
static uint16_t   g_distR[RT_TS_MAXCELL];
static int16_t    g_prevR[RT_TS_MAXCELL];
static uint8_t    g_wcell[RT_TS_MAXCELL];
static int16_t    g_chain[RT_TS_MAXP];

static void rt_space_build(rt_space_t *sp, double half,
                           const route_obst_t *obs, uint8_t n_obs) {
    memset(sp, 0, sizeof(*sp));
    sp->h = half;
    rt_rect_t forb[4 + 16];
    int nf = 0;
    for (int k = 0; k < 4; ++k) {
        forb[nf].x0 = RT_BLOCK[k].x0 - half; forb[nf].y0 = RT_BLOCK[k].y0 - half;
        forb[nf].x1 = RT_BLOCK[k].x1 + half; forb[nf].y1 = RT_BLOCK[k].y1 + half; ++nf;
    }
    for (uint8_t k = 0; k < n_obs && nf < 4 + 16; ++k) {
        const double e = half + RT_OBST;
        forb[nf].x0 = (double)obs[k].x_mm - e; forb[nf].y0 = (double)obs[k].y_mm - e;
        forb[nf].x1 = (double)obs[k].x_mm + e; forb[nf].y1 = (double)obs[k].y_mm + e; ++nf;
    }
    const double lo = half, hi = RT_FIELD - half;
    int nx = 0, ny = 0;
    sp->xs[nx++] = lo; sp->ys[ny++] = lo;
    for (int k = 0; k < nf; ++k) {
        double a = forb[k].x0, b = forb[k].x1;
        if (!(b < lo || a > hi) && nx + 1 < RT_TS_MAXLINE) {
            if (a < lo) a = lo;
            if (b > hi) b = hi;
            sp->xs[nx++] = a; sp->xs[nx++] = b;
        }
        a = forb[k].y0; b = forb[k].y1;
        if (!(b < lo || a > hi) && ny + 1 < RT_TS_MAXLINE) {
            if (a < lo) a = lo;
            if (b > hi) b = hi;
            sp->ys[ny++] = a; sp->ys[ny++] = b;
        }
    }
    if (nx < RT_TS_MAXLINE) sp->xs[nx++] = hi;
    if (ny < RT_TS_MAXLINE) sp->ys[ny++] = hi;
    // 插入排序（nx/ny ≤ 44，规模极小）
    for (int i = 1; i < nx; ++i) {
        const double v = sp->xs[i]; int j = i - 1;
        while (j >= 0 && sp->xs[j] > v) { sp->xs[j + 1] = sp->xs[j]; --j; }
        sp->xs[j + 1] = v;
    }
    for (int i = 1; i < ny; ++i) {
        const double v = sp->ys[i]; int j = i - 1;
        while (j >= 0 && sp->ys[j] > v) { sp->ys[j + 1] = sp->ys[j]; --j; }
        sp->ys[j + 1] = v;
    }
    int mx = 0;
    for (int i = 0; i < nx; ++i) {
        if (mx > 0 && sp->xs[i] - sp->xs[mx - 1] < 0.5) continue;
        sp->xs[mx++] = sp->xs[i];
    }
    nx = mx; mx = 0;
    for (int i = 0; i < ny; ++i) {
        if (mx > 0 && sp->ys[i] - sp->ys[mx - 1] < 0.5) continue;
        sp->ys[mx++] = sp->ys[i];
    }
    ny = mx;
    sp->nx = nx; sp->ny = ny;
    sp->ncell = (nx - 1) * (ny - 1);
    // 静态缓冲上界保护：超界直接判空（调用方按 GEOMETRY 如实上报，不静默越界）
    if (sp->ncell > RT_TS_MAXCELL) { sp->ncell = 0; sp->nx = 0; sp->ny = 0; return; }
    const int w = nx - 1;
    for (int j = 0; j + 1 < ny; ++j) {
        for (int i = 0; i + 1 < nx; ++i) {
            const double cx = 0.5 * (sp->xs[i] + sp->xs[i + 1]);
            const double cy = 0.5 * (sp->ys[j] + sp->ys[j + 1]);
            bool fre = true;
            for (int k = 0; k < nf; ++k) {
                if (cx > forb[k].x0 + 1e-9 && cx < forb[k].x1 - 1e-9 &&
                    cy > forb[k].y0 + 1e-9 && cy < forb[k].y1 - 1e-9) { fre = false; break; }
            }
            sp->cell_free[i + w * j] = (uint8_t)(fre ? 1 : 0);
        }
    }
}

static void rt_cell_rect(const rt_space_t *sp, int cell, double *x0, double *y0,
                         double *x1, double *y1) {
    const int w = sp->nx - 1;
    const int i = cell % w, j = cell / w;
    *x0 = sp->xs[i]; *x1 = sp->xs[i + 1];
    *y0 = sp->ys[j]; *y1 = sp->ys[j + 1];
}
static void rt_cell_center(const rt_space_t *sp, int cell, double *x, double *y) {
    double x0, y0, x1, y1; rt_cell_rect(sp, cell, &x0, &y0, &x1, &y1);
    *x = 0.5 * (x0 + x1); *y = 0.5 * (y0 + y1);
}

// 点所在 cell；该 cell 不自由时在 3×3 邻域里找最近自由 cell。
static int rt_cell_of(const rt_space_t *sp, double x, double y) {
    const int w = sp->nx - 1;
    int ci = -1, cj = -1;
    for (int i = 0; i + 1 < sp->nx; ++i)
        if (x >= sp->xs[i] - 1e-6 && x <= sp->xs[i + 1] + 1e-6) {
            ci = i; if (sp->xs[i + 1] > x + 1e-9) break;
        }
    for (int j = 0; j + 1 < sp->ny; ++j)
        if (y >= sp->ys[j] - 1e-6 && y <= sp->ys[j + 1] + 1e-6) {
            cj = j; if (sp->ys[j + 1] > y + 1e-9) break;
        }
    if (ci < 0 || cj < 0) return -1;
    if (sp->cell_free[ci + w * cj]) return ci + w * cj;
    for (int dj = -1; dj <= 1; ++dj) for (int di = -1; di <= 1; ++di) {
        const int ii = ci + di, jj = cj + dj;
        if (ii < 0 || jj < 0 || ii + 1 >= sp->nx || jj + 1 >= sp->ny) continue;
        if (sp->cell_free[ii + w * jj]) return ii + w * jj;
    }
    return -1;
}

// 到自由集的最近点（站点软余量用；口径 = 与独立真值同的 20mm 栅格量级）
static double rt_nearest_in(const rt_space_t *sp, double x, double y, double *ox, double *oy) {
    double best = 1.0e30, bx = x, by = y;
    for (int c = 0; c < sp->ncell; ++c) {
        if (!sp->cell_free[c]) continue;
        double x0, y0, x1, y1; rt_cell_rect(sp, c, &x0, &y0, &x1, &y1);
        const double px = fmin(fmax(x, x0), x1), py = fmin(fmax(y, y0), y1);
        const double d = hypot(px - x, py - y);
        if (d < best) { best = d; bx = px; by = py; }
    }
    *ox = bx; *oy = by;
    return best;
}

// ── cell 图 Dijkstra（4 邻接，代价 = cell 中心距；距离单位 mm，uint16 足够）──
static void rt_dijkstra(const rt_space_t *sp, int src, uint16_t *dist, int16_t *prev) {
    const int n = sp->ncell, w = sp->nx - 1;
    for (int k = 0; k < n; ++k) { dist[k] = 0xFFFFu; prev[k] = -2; }
    if (src < 0 || src >= n || !sp->cell_free[src]) return;
    static uint8_t done[RT_TS_MAXCELL];
    memset(done, 0, (size_t)n);
    dist[src] = 0; prev[src] = -1;
    for (int it = 0; it < n; ++it) {
        int u = -1; uint32_t best = 0xFFFFFFFFu;
        for (int k = 0; k < n; ++k)
            if (!done[k] && dist[k] < best) { best = dist[k]; u = k; }
        if (u < 0) break;
        done[u] = 1;
        const int ui = u % w, uj = u / w;
        double ux, uy; rt_cell_center(sp, u, &ux, &uy);
        static const int DI[4] = {1, -1, 0, 0}, DJ[4] = {0, 0, 1, -1};
        for (int d = 0; d < 4; ++d) {
            const int vi = ui + DI[d], vj = uj + DJ[d];
            if (vi < 0 || vj < 0 || vi >= w || vj + 1 >= sp->ny) continue;
            const int v = vi + w * vj;
            if (!sp->cell_free[v] || done[v]) continue;
            double vx, vy; rt_cell_center(sp, v, &vx, &vy);
            const uint32_t nd = (uint32_t)dist[u] + (uint32_t)(hypot(vx - ux, vy - uy) + 0.5);
            if (nd < dist[v]) { dist[v] = (uint16_t)nd; prev[v] = (int16_t)u; }
        }
    }
}

// ── cell 图加权 Dijkstra（"外圈优先"路径用）：wcell[cell] = 代价倍率
// 为什么需要：转向只能发生在 S 空间（外圈环道）；若只走 T 最短路，路线可能全程在
// 400 内廊里——那里无法转向，只能靠限速硬挤（实测 temp->qr 整腿降到 ~92mm/s）。
// 用"S 安全 cell 代价低"加权再求一次最短路，就得到一条**把转向摊在宽区**的路线。
static void rt_dijkstra_w(const rt_space_t *sp, int src, uint16_t *dist, int16_t *prev,
                          const uint8_t *wcell) {
    const int n = sp->ncell, w = sp->nx - 1;
    for (int k = 0; k < n; ++k) { dist[k] = 0xFFFFu; prev[k] = -2; }
    if (src < 0 || src >= n || !sp->cell_free[src]) return;
    static uint8_t done[RT_TS_MAXCELL];
    memset(done, 0, (size_t)n);
    dist[src] = 0; prev[src] = -1;
    for (int it = 0; it < n; ++it) {
        int u = -1; uint32_t best = 0xFFFFFFFFu;
        for (int k = 0; k < n; ++k)
            if (!done[k] && dist[k] < best) { best = dist[k]; u = k; }
        if (u < 0) break;
        done[u] = 1;
        const int ui = u % w, uj = u / w;
        double ux, uy; rt_cell_center(sp, u, &ux, &uy);
        static const int DI[4] = {1, -1, 0, 0}, DJ[4] = {0, 0, 1, -1};
        for (int d = 0; d < 4; ++d) {
            const int vi = ui + DI[d], vj = uj + DJ[d];
            if (vi < 0 || vj < 0 || vi >= w || vj + 1 >= sp->ny) continue;
            const int v = vi + w * vj;
            if (!sp->cell_free[v] || done[v]) continue;
            double vx, vy; rt_cell_center(sp, v, &vx, &vy);
            const double mul = wcell ? (double)wcell[v] : 1.0;
            const uint32_t nd = (uint32_t)dist[u]
                              + (uint32_t)(hypot(vx - ux, vy - uy) * mul + 0.5);
            if (nd < dist[v]) { dist[v] = (uint16_t)nd; prev[v] = (int16_t)u; }
        }
    }
}

// ── 折线工具 ───────────────────────────────────────────────────────────
static void rt_poly_add(rt_poly_t *p, double x, double y) {
    if (p->n > 0 && hypot(p->x[p->n - 1] - x, p->y[p->n - 1] - y) < 0.6) return;
    if (p->n >= RT_TS_MAXP) return;
    p->x[p->n] = x; p->y[p->n] = y; ++p->n;
}
// 折线清理：去掉末端过短的段（把点并进前一段，终点保持精确）与"前后都太近且近似共线"的内点。
// 为什么要清：路径层对折线内点做圆角/样条，<40mm 的短段会逼出很小的曲率半径（κ 尖峰）——
// 那是"点位伪影"，不是场地要求；清掉后几何不变（近似共线）且曲线更平滑。
static void rt_poly_simplify(rt_poly_t *p) {
    if (!p || p->n <= 2) return;
    while (p->n >= 3 &&
           hypot(p->x[p->n-1]-p->x[p->n-2], p->y[p->n-1]-p->y[p->n-2]) < 40.0) {
        for (int k = p->n - 2; k + 1 < p->n; ++k) { p->x[k] = p->x[k+1]; p->y[k] = p->y[k+1]; }
        --p->n;
    }
    int w = 1;
    for (int i = 1; i + 1 < p->n; ++i) {
        const double d_prev = hypot(p->x[i]-p->x[w-1], p->y[i]-p->y[w-1]);
        const double d_next = hypot(p->x[i+1]-p->x[i], p->y[i+1]-p->y[i]);
        const double ax = p->x[i+1]-p->x[w-1], ay = p->y[i+1]-p->y[w-1];
        const double al = hypot(ax, ay);
        double dev = 1.0e9;
        if (al > 1.0e-6) dev = fabs((p->x[i]-p->x[w-1])*ay - (p->y[i]-p->y[w-1])*ax)/al;
        // 共线内点必须全删（与段长无关）：路径层对拐角圆角的切线长按**相邻直线段**长度定，
        // 共线点会把长直线切碎成短段 ⇒ 圆角装不下 ⇒ 加大 λ ⇒ κ 尖峰（G1 红）。删掉后几何不变。
        if (dev < 0.5) continue;
        if ((d_prev < 25.0 || d_next < 25.0) && dev < 1.0) continue;
        p->x[w] = p->x[i]; p->y[w] = p->y[i]; ++w;
    }
    p->x[w] = p->x[p->n-1]; p->y[w] = p->y[p->n-1]; ++w;
    p->n = w;
}

static bool rt_t_seg_ok(const route_obst_t *obs, uint8_t n_obs,
                        double ax, double ay, double bx, double by);

// 折线顶点松弛：把靠近"车道中心线"（场地固定骨架 x/y = 275/1200/2125，T 空间净余 50mm）
// 的转角点吸附上去。为什么值得做：路径层对角点做内切圆角（90° 每侧切 ~150mm 切线、向内
// 切 ~30mm），若角点本来就贴在 T 边界（余量 0）就会被切穿；吸附到车道中心后余量 50mm，
// 切角后仍有余量 ⇒ 这条腿就能整段走完（单腿化），不必再拆腿停车。
static void rt_poly_relax(rt_poly_t *p, const route_obst_t *obs, uint8_t n_obs) {
    static const double LANE[3] = {275.0, 1200.0, 2125.0};
    if (!p || p->n < 3) return;
    for (int i = 1; i + 1 < p->n; ++i) {
        const double ox = p->x[i], oy = p->y[i];
        double best_m = rt_margin(ox, oy, 0.0, obs, n_obs);
        double bx = ox, by = oy;
        for (int c = 1; c < 4; ++c) {
            double nx = ox, ny = oy;
            if (c & 1) {
                double bd = 1.0e9, cand = ox;
                for (int k = 0; k < 3; ++k) {
                    const double d = fabs(ox - LANE[k]);
                    if (d < bd) { bd = d; cand = LANE[k]; }
                }
                if (bd <= 250.0) nx = cand;
            }
            if (c & 2) {
                double bd = 1.0e9, cand = oy;
                for (int k = 0; k < 3; ++k) {
                    const double d = fabs(oy - LANE[k]);
                    if (d < bd) { bd = d; cand = LANE[k]; }
                }
                if (bd <= 250.0) ny = cand;
            }
            if (nx == ox && ny == oy) continue;
            if (!rt_ok(rt_margin(nx, ny, 0.0, obs, n_obs))) continue;
            if (!rt_t_seg_ok(obs, n_obs, p->x[i-1], p->y[i-1], nx, ny)) continue;
            if (!rt_t_seg_ok(obs, n_obs, nx, ny, p->x[i+1], p->y[i+1])) continue;
            const double m = rt_margin(nx, ny, 0.0, obs, n_obs);
            if (m > best_m + 1.0) { best_m = m; bx = nx; by = ny; }
        }
        p->x[i] = bx; p->y[i] = by;
    }
}

static double rt_poly_len(const rt_poly_t *p) {
    double L = 0.0;
    for (int i = 1; i < p->n; ++i) L += hypot(p->x[i] - p->x[i - 1], p->y[i] - p->y[i - 1]);
    return L;
}
// 定航向（cardinal）直线段是否干净。T 的定义就是"存在 cardinal 姿态可平移"，
// 而 cardinal 姿态下车体轴对齐，故用 h=0 复核与用任意 90° 倍数等价。
static bool rt_t_seg_ok(const route_obst_t *obs, uint8_t n_obs,
                        double ax, double ay, double bx, double by) {
    return rt_ok(rt_seg_margin(ax, ay, bx, by, 0.0, obs, n_obs));
}
static void rt_poly_shortcut(rt_poly_t *p, const route_obst_t *obs, uint8_t n_obs) {
    if (p->n <= 2) return;
    static rt_poly_t q;
    q.n = 0;
    rt_poly_add(&q, p->x[0], p->y[0]);
    int i = 0;
    while (i < p->n - 1) {
        int best = i + 1;
        for (int j = p->n - 1; j > i + 1; --j) {
            if (rt_t_seg_ok(obs, n_obs, p->x[i], p->y[i], p->x[j], p->y[j])) { best = j; break; }
        }
        rt_poly_add(&q, p->x[best], p->y[best]);
        i = best;
    }
    *p = q;
}
// cell 链 → 折线（相邻 cell 之间走共享边中点，得到"门"序列）
static int rt_chain_from_root(int root, int x, const int16_t *prev, int cap) {
    int n = 0;
    for (int k = x; k >= 0 && n < cap; k = prev[k]) g_chain[n++] = (int16_t)k;
    if (n == 0 || g_chain[n - 1] != (int16_t)root) return 0;
    for (int i = 0; i < n / 2; ++i) {
        const int16_t t = g_chain[i]; g_chain[i] = g_chain[n - 1 - i]; g_chain[n - 1 - i] = t;
    }
    return n;
}
static void rt_chain_reverse(int n) {
    for (int a = 0, b = n - 1; a < b; ++a, --b) {
        const int16_t t = g_chain[a]; g_chain[a] = g_chain[b]; g_chain[b] = t;
    }
}
static void rt_chain_to_poly(const rt_space_t *sp, int nch,
                             double sx, double sy, double gx, double gy, rt_poly_t *p) {
    p->n = 0;
    rt_poly_add(p, sx, sy);
    const int w = sp->nx - 1;
    for (int k = 0; k + 1 < nch; ++k) {
        const int c1 = g_chain[k], c2 = g_chain[k + 1];
        const int i1 = c1 % w, j1 = c1 / w, i2 = c2 % w, j2 = c2 / w;
        if (i2 == i1 + 1)      rt_poly_add(p, sp->xs[i1 + 1], 0.5 * (sp->ys[j1] + sp->ys[j1 + 1]));
        else if (i2 == i1 - 1) rt_poly_add(p, sp->xs[i1],     0.5 * (sp->ys[j1] + sp->ys[j1 + 1]));
        else if (j2 == j1 + 1) rt_poly_add(p, 0.5 * (sp->xs[i1] + sp->xs[i1 + 1]), sp->ys[j1 + 1]);
        else if (j2 == j1 - 1) rt_poly_add(p, 0.5 * (sp->xs[i1] + sp->xs[i1 + 1]), sp->ys[j1]);
    }
    rt_poly_add(p, gx, gy);
}

// ─────────────────────────────────────────────────────────────────────────
// 3) 真实计划复核：Chassis_Path_BuildToW 编译 + Chassis_Path_At 逐拍积分扫掠
//    姿态直接取 At() 的 heading（含边走边转），位置按世界系速度积分。
//    这是几何安全的**唯一**判据（不自己造航向模型：起步/拐角转向按实际计划发生）。
// ─────────────────────────────────────────────────────────────────────────
static double rt_leg_sweep(const chassis_path_t *plan, double sx, double sy,
                           const route_obst_t *obs, uint8_t n_obs,
                           double *ex, double *ey, double *eh) {
    chassis_path_out_t o;
    const double total = (double)Chassis_Path_Duration(plan);
    // 声明区口径只对"段起点落在站点声明区内"的腿生效（离区腿、以及从离区点开始的第一条主腿）。
    // 后面的腿起点都在走廊里，绝不允许继承任何放宽（"只能在起始状态层面放宽"的实现边界）。
    const bool zone_leg = g_zone_ok &&
        sx >= g_zone_x0 - 0.5 && sx <= g_zone_x1 + 0.5 &&
        sy >= g_zone_y0 - 0.5 && sy <= g_zone_y1 + 0.5;
    // 起点腿（A→P 可行化腿）：腿起点 = 真实起点 A。只有这一条腿能继承"站点标称软缺口"，
    // 且采样点必须在声明区内；主腿（起点 = P）不继承（P 已严格可行）。
    const bool start_leg = zone_leg &&
        fabs(sx - g_start_ax) <= 0.5 && fabs(sy - g_start_ay) <= 0.5;
    double x = sx, y = sy;
    double m = 1.0e30;

    // 两段式：先按自适应粗步长扫（快）；最小余量 <RT_SWEEP_FINE_MM 时再用**固定 5ms**
    // 精扫一遍并返回精扫结果。5ms 与 test_route 真值重放/执行端逐拍照同口径——粗扫在贴边
    // 路径上会漏采 ~0.1mm 量级负余量（新站点坐标下实测 -0.098/-0.118mm）；精扫保证
    // "规划器接受 ⇔ 5ms 真值复合同样接受"。积分用前向欧拉（与真值重放一致），不用中点。
    for (int pass = 0; pass < 2; ++pass) {
        const bool fine = (pass == 1);
        if (fine && m >= (double)RT_SWEEP_FINE_MM) break;
        x = sx;
        y = sy;
        m = 1.0e30;
        double t = 0.0;
        for (int guard = 0; guard < 40000; ++guard) {
            Chassis_Path_At(plan, (float)t, &o);
            const double hw = rt_half_at((double)o.heading_deg);
            double mb = rt_margin_bh(x, y, hw);
            double mo = rt_margin_oh(x, y, hw, obs, n_obs);
            const bool in_zone = (x >= g_zone_x0 && x <= g_zone_x1 &&
                                  y >= g_zone_y0 && y <= g_zone_y1);
            if (zone_leg && mb < 0.0 && in_zone) mb = 0.0;
            if (start_leg && in_zone && mo < 0.0 && (-mo) <= g_zone_deficit) mo = 0.0;
            {
                const double d = (mb < mo) ? mb : mo;
                if (d < m) m = d;
            }
            if (!(t < total)) break;
            double dt;
            if (fine) {
                dt = 0.005;
            } else {
                dt = 0.020;
                const double v = hypot(o.vx_field_mm_s, o.vy_field_mm_s);
                if (v > 1.0) { const double q = 5.0 / v; if (q < dt) dt = q; }
                const double wr = fabs((double)o.heading_rate_dps);
                if (wr > 1.0) { const double q = 1.0 / wr; if (q < dt) dt = q; }
            }
            if (dt < 0.001) dt = 0.001;
            double t2 = t + dt;
            if (t2 > total) t2 = total;
            // 前向欧拉（位置用当前速度）：与 test_route 真值重放逐点一致
            x += (double)o.vx_field_mm_s * (t2 - t);
            y += (double)o.vy_field_mm_s * (t2 - t);
            t = t2;
        }
        Chassis_Path_At(plan, (float)total, &o);
        {
            const double hw = rt_half_at((double)o.heading_deg);
            double mb = rt_margin_bh(x, y, hw);
            double mo = rt_margin_oh(x, y, hw, obs, n_obs);
            const bool in_zone = (x >= g_zone_x0 && x <= g_zone_x1 &&
                                  y >= g_zone_y0 && y <= g_zone_y1);
            if (zone_leg && mb < 0.0 && in_zone) mb = 0.0;
            if (start_leg && in_zone && mo < 0.0 && (-mo) <= g_zone_deficit) mo = 0.0;
            const double dE = (mb < mo) ? mb : mo;
            if (dE < m) m = dE;
        }
        if (ex) *ex = x;
        if (ey) *ey = y;
        if (eh) *eh = (double)o.heading_deg;
    }
    return m;
}

// ── 一条候选腿（编译并复核通过的腿）─────────────────────────────────────
typedef struct {
    uint8_t      n_wp;
    chassis_wp_t wp[CHASSIS_PATH_MAX_WP];
    float        end_h_deg;
    float        w0, w1, tail_mm;
    double       dur_s;     // 真实 Chassis_Path_Duration
    double       margin_mm; // 真实扫掠最小余量
    double       len_mm;
    double       wheel_acc_ratio;  // 轮加速度需求/上限（path 层给；≤1 = 不触发逆解限幅）
    double       speed_mm_s;       // 实际采用的该腿速度上限（到站腿跟踪约束可能下调）
    double       rot_w_pk_dps;     // 旋转 ω 峰值（有符号；到站腿跟踪约束诊断）
    double       win_s_min;        // 旋转窗口 45° 包络最小余量 mm（G8 口径）
    double       win_len_mm;       // 旋转窗口弧长 mm（w0/w1 之间）
} rt_legsel_t;

typedef struct {
    uint8_t     n_leg;
    rt_legsel_t leg[ROUTE_MAX_LEG];
    double      est;       // 逐腿时长 + MOVE_SETTLE_MS（与执行端一致）
    double      mmin;
} rt_cand_t;

static chassis_path_t g_cp;           // 编译暂存（BuildToW 目标）
static chassis_path_t g_probe;        // 探针计划（不转向，用于取几何/速度剖面）
static rt_cand_t      g_best, g_try;

static float   g_sarc[RT_MAXSAMP];    // 探针采样点累计弧长
static float   g_smar[RT_MAXSAMP];    // 探针采样点 45° 包络余量（mm，S 空间；选窗用）
static uint8_t g_sok[RT_MAXSAMP];     // 探针采样点 45° 包络余量 ≥ 0（S 安全）
static int     g_ns;                  // 采样点数
static double  g_dts;                 // 采样间隔 s
static double  g_L;                   // 整腿弧长 mm

static void rt_cand_reset(rt_cand_t *c) {
    memset(c, 0, sizeof(*c));
    c->mmin = 1.0e30;
}
static void rt_cand_add(rt_cand_t *c, const rt_legsel_t *sel) {
    if (c->n_leg >= ROUTE_MAX_LEG) return;
    c->leg[c->n_leg++] = *sel;
    c->est += sel->dur_s + (double)MOVE_SETTLE_MS * 0.001;
    if (sel->margin_mm < c->mmin) c->mmin = sel->margin_mm;
}

// 本命令的"到站点"（站点或声明区软余量点）：腿末点落在该点上 ⇒ 该腿是到站腿，
// 需要满足航向跟踪约束（ω_pk ≤ PATH_ROT_W_TRACK_MAX_DPS）；由 rt_ts_plan 在开规划前设置。
static double g_arr_x = 1.0e30, g_arr_y = 1.0e30;

static int g_rt_why = 0;   // 调试用：腿编译失败原因码
static int g_rt_stage = 0; // 调试用：单腿尝试的失败阶段
static double g_rt_m = 0.0;

static bool rt_make_leg(rt_legsel_t *sel, const chassis_wp_t *wp, uint8_t n,
                        double sx, double sy, double sh, double end_h,
                        double tail_mm, double w0, double w1, double speed,
                        const route_obst_t *obs, uint8_t n_obs, double tol_mm) {
    if (n < 2 || n > CHASSIS_PATH_MAX_WP) { g_rt_why = 1; return false; }
    // 到站腿跟踪约束（Lead 2026-10-26 确定性策略）：窗时长优先（route 已优先选长窗），
    // 若窗内 ω 峰值仍 > PATH_ROT_W_TRACK_MAX_DPS（ω_pk·τ 的航向滞后会把平移掰弯），
    // 则按比例降低**该腿**速度重试（窗时长随之变长 ⇒ ω_pk 下降），直到满足或不可行。
    const bool arrival_leg = fabs((double)wp[n - 1].x_mm - g_arr_x) <= 0.6 &&
                             fabs((double)wp[n - 1].y_mm - g_arr_y) <= 0.6;
    double speed_eff = speed;
    // 到站腿：先用几何估计把首建速度一次压到"跟踪约束阈值"以下（path 的窗时长还含加减速
    // 段，实际比 wspan·L/v 长约 10~20% ⇒ 估计乘 1.15 以免过度降速）。这样大多数到站腿
    // 只需 1 次编译即可满足 ω_pk≤目标；后续循环只做验证与个别修正（p95 友好）。
    if (arrival_leg && isfinite(end_h)) {
        const double dh_a = fabs(rt_wrap180(end_h - sh));
        if (dh_a >= RT_ROT_MIN_DEG) {
            const double w_tr = (double)PATH_ROT_W_TRACK_MAX_DPS;
            const double D_tr = (dh_a / w_tr + w_tr / (double)PATH_W_DOT_TARGET) * 1.02;
            const double wspan = (double)w1 - (double)w0;
            if (wspan > 0.02 && D_tr > 1.0e-6) {
                double L_est = 0.0, px = sx, py = sy;
                for (uint8_t k = 0; k < n; ++k) {
                    L_est += hypot((double)wp[k].x_mm - px, (double)wp[k].y_mm - py);
                    px = wp[k].x_mm; py = wp[k].y_mm;
                }
                const double v_thr = wspan * L_est * 1.15 / D_tr * 0.97;
                if (v_thr < speed_eff) speed_eff = (v_thr > 10.0) ? v_thr : 10.0;
            }
        }
    }
    if (!Chassis_Path_BuildToW(&g_cp, wp, n, (float)speed_eff, (float)sx, (float)sy, (float)sh,
                               (float)end_h, (float)tail_mm, (float)w0, (float)w1)) {
        g_rt_why = 2;
        return false;
    }
    if (arrival_leg && g_cp.has_rot) {
        // 到站腿跟踪约束：目标窗口时长 D_tr（ω_pk≤PATH_ROT_W_TRACK_MAX_DPS 的梯形解）。
        // path 层在"窗时长 < 物理旋转下界"时会把 v_scale 压到窗口恰好装下，此时 ω_pk 恒定
        //（≈物理峰值），必须把**请求速度**降到 v_scale 不再介入的阈值以下才有效：
        //   v_thr ≈ (w1−w0)·腿长 / D_tr
        // 所以直接一步跳到 v_thr 再复核（最多 4 次，比按 wz 比例迭代快且不误判停滞）。
        const double w_tr = (double)PATH_ROT_W_TRACK_MAX_DPS;
        const double dh_abs_a = fabs(rt_wrap180(end_h - sh));
        const double D_tr = (dh_abs_a / w_tr + w_tr / (double)PATH_W_DOT_TARGET) * 1.02;
        for (int it = 0; it < 2; ++it) {
            const double wpk = fabs((double)g_cp.rot_w_pk_dps);
            if (wpk <= w_tr + 0.5) break;
            double vnew;
            if (D_tr > 1.0e-6 && g_cp.len_mm > 1.0f) {
                const double wspan = (double)w1 - (double)w0;
                vnew = (wspan > 0.02) ? (wspan * (double)g_cp.len_mm / D_tr * 0.96)
                                     : (speed_eff * (w_tr * 0.96) / wpk);
            } else {
                vnew = speed_eff * (w_tr * 0.96) / wpk;
            }
            if (vnew >= speed_eff) vnew = speed_eff * (w_tr * 0.96) / wpk;
            speed_eff = vnew;
            if (speed_eff < 10.0) { g_rt_why = 9; return false; }
            if (!Chassis_Path_BuildToW(&g_cp, wp, n, (float)speed_eff, (float)sx, (float)sy,
                                       (float)sh, (float)end_h, (float)tail_mm, (float)w0,
                                       (float)w1)) {
                g_rt_why = 2;
                return false;
            }
        }
        if (fabs((double)g_cp.rot_w_pk_dps) > w_tr + 0.5) { g_rt_why = 9; return false; }
    }
    const double dur = (double)Chassis_Path_Duration(&g_cp);
    if (!(dur > 0.0)) { g_rt_why = 3; return false; }
    // 轮加速度预算（Lead 2026-10-25 裁决；path 层已按预算选窗/降速，这里防御性否决 + 诊断透传）
    if ((double)g_cp.wheel_acc_ratio > 1.0 + 1.0e-4) { g_rt_why = 8; return false; }
    // G1（曲率连续）：路径层圆角的 |dκ/ds| 峰值换算成 5mm 采样 max|Δκ|，超门槛直接否决这条腿。
    // 为什么放在选腿里而不是只放事后验证：否则会挑出一条"几何能过、曲率过不了"的腿，事后才发现。
    if ((double)g_cp.kappa_slope_max_1_mm2 * 5.0 > RT_G1_DKAPPA_MAX) { g_rt_why = 7; return false; }
    double ex = sx, ey = sy, eh = sh;
    const double m = rt_leg_sweep(&g_cp, sx, sy, obs, n_obs, &ex, &ey, &eh);
    if (!(m >= tol_mm)) { g_rt_why = 4; g_rt_m = m; return false; }
    // 末点必须真的到达最后点位（速度积分 vs 几何一致性）
    if (hypot(ex - (double)wp[n - 1].x_mm, ey - (double)wp[n - 1].y_mm) > 3.0) {
        g_rt_why = 5;
        return false;
    }
    // 末航向必须真的等于要求值（∫ωdt = Δψ）
    if (isfinite(end_h) && fabs(rt_wrap180(eh - end_h)) > 0.3) { g_rt_why = 6; return false; }

    sel->n_wp = n;
    for (uint8_t k = 0; k < n; ++k) sel->wp[k] = wp[k];
    sel->end_h_deg = (float)end_h;
    sel->w0 = (float)w0;
    sel->w1 = (float)w1;
    sel->tail_mm = (float)tail_mm;
    sel->dur_s = dur;
    sel->margin_mm = m;
    sel->wheel_acc_ratio = (double)g_cp.wheel_acc_ratio;
    sel->speed_mm_s = speed_eff;
    sel->rot_w_pk_dps = (double)g_cp.rot_w_pk_dps;
    sel->win_s_min = 0.0;
    sel->win_len_mm = 0.0;
    double L = hypot((double)wp[0].x_mm - sx, (double)wp[0].y_mm - sy);
    for (uint8_t k = 1; k < n; ++k)
        L += hypot((double)wp[k].x_mm - (double)wp[k - 1].x_mm,
                   (double)wp[k].y_mm - (double)wp[k - 1].y_mm);
    sel->len_mm = L;
    return true;
}

// ── 探针采样：用"不转向"计划（end_h = sh）取几何/速度剖面 —— 几何与航向窗口无关
static bool rt_probe(const chassis_wp_t *wp, uint8_t n, double sx, double sy, double sh,
                     double speed, const route_obst_t *obs, uint8_t n_obs, double *out_total) {
    if (!Chassis_Path_BuildToW(&g_probe, wp, n, (float)speed, (float)sx, (float)sy,
                               (float)sh, (float)sh, 0.0f, 0.0f, 1.0f)) return false;
    const double total = (double)Chassis_Path_Duration(&g_probe);
    if (!(total > 0.0)) return false;
    int ns = (int)(total / 0.004) + 2;
    if (ns > RT_MAXSAMP) ns = RT_MAXSAMP;
    if (ns < 8) ns = 8;
    const double dt = total / (double)(ns - 1);
    double x = sx, y = sy, s = 0.0;
    for (int i = 0; i < ns; ++i) {
        chassis_path_out_t o;
        Chassis_Path_At(&g_probe, (float)((double)i * dt), &o);
        g_sarc[i] = (float)s;
        {
            const double sm = rt_margin(x, y, 45.0, obs, n_obs);
            g_smar[i] = (float)sm;
            g_sok[i] = (uint8_t)(sm >= -RT_EPS_MM);
        }
        if (i + 1 < ns) {
            chassis_path_out_t om;
            Chassis_Path_At(&g_probe, (float)(((double)i + 0.5) * dt), &om);
            s += hypot(om.vx_field_mm_s, om.vy_field_mm_s) * dt;
            x += (double)om.vx_field_mm_s * dt;
            y += (double)om.vy_field_mm_s * dt;
        }
    }
    g_ns = ns; g_dts = dt; g_L = s;
    if (out_total) *out_total = total;
    return g_L > 20.0;
}

// 窗口 [wa,wb]（弧长比例）内的最小 S 余量与窗口弧长（用探针采样点的 45° 包络余量；与 G8 同口径）。
static double rt_win_smin(double wa, double wb) {
    if (!(g_L > 1.0) || g_ns < 2) return 0.0;
    const double s0 = wa * g_L, s1 = wb * g_L;
    int i0 = 0, i1 = g_ns - 1;
    while (i0 + 1 < g_ns && (double)g_sarc[i0 + 1] < s0) ++i0;
    while (i1 > 0 && (double)g_sarc[i1 - 1] > s1) --i1;
    double smin = 1.0e30;
    for (int i = i0; i <= i1; i += 3) {     // 3 抽样：诊断量，精度足够（G8 门槛 0.5mm 量级）
        if ((double)g_sarc[i] < s0 - 1e-3 || (double)g_sarc[i] > s1 + 1e-3) continue;
        if (g_smar[i] < smin) smin = g_smar[i];
    }
    return (smin > 1.0e29) ? 0.0 : smin;
}

// ── 在探针轨迹上找"S 安全的最长连续区间"，按弧长比例与时间比例各给一组窗口 ──
// 为什么按持续时长排序：转向需在窗口内转完 Δψ，时长达标比几何更长更关键。
static int rt_find_windows(double *w0_arc, double *w1_arc) {
    // 窗口候选分两类（Lead 2026-10-26：窗口 S 余量 ≥ROUTE_WIN_S_MIN_MM 作为硬要求）：
    //   ① 高余量子区间：45° 包络余量全程 ≥ROUTE_WIN_S_MIN_MM 的连续采样段；
    //   ② 兜底：整段 S 安全区间（余量 ≥0，但可能 <2mm 的窄窗）。
    // ①优先（按时长降序），②兜底；最多返回 4 个，供 rt_try_single 两轮挑选。
    struct win_t { int i, j; double dur; float smin; int cls; };
    static win_t cand[8];
    int nc = 0;
    for (int i = 0; i < g_ns;) {
        if (!g_sok[i]) { ++i; continue; }
        int j = i;
        while (j + 1 < g_ns && g_sok[j + 1]) ++j;
        // ① 该 S 安全段内部的高余量子区间
        int h = i;
        while (h <= j) {
            while (h <= j && g_smar[h] < (float)ROUTE_WIN_S_MIN_MM) ++h;
            if (h > j) break;
            int e = h;
            while (e + 1 <= j && g_smar[e + 1] >= (float)ROUTE_WIN_S_MIN_MM) ++e;
            const double dur = (double)(e - h) * g_dts;
            if (nc < 8) { cand[nc].i = h; cand[nc].j = e; cand[nc].dur = dur;
                          cand[nc].smin = g_smar[h]; cand[nc].cls = 0; ++nc; }
            h = e + 1;
        }
        // ② 兜底：整段 S 安全区间（可能 <2mm 的窄窗）。只有①类（≥2mm 子区间）都不可行时
        //    才轮到它；标称链上由 test_route 断言必须落在①类（win_s ≥2mm），带随机障碍的场景
        //    允许②类（400 内廊装不下 45° 包络，强行 2mm 会把可达站对判成不可行，实测漏判 2 例）。
        {
            float smin = g_smar[i];
            for (int k = i + 1; k <= j; ++k) if (g_smar[k] < smin) smin = g_smar[k];
            if (nc < 8) { cand[nc].i = i; cand[nc].j = j; cand[nc].dur = (double)(j - i) * g_dts;
                          cand[nc].smin = smin; cand[nc].cls = 1; ++nc; }
        }
        i = j + 1;
    }
    // 排序：①类在前（时长降序），②类在后（时长降序）
    for (int x = 0; x < nc; ++x)
        for (int y = x + 1; y < nc; ++y) {
            const bool swap = (cand[y].cls < cand[x].cls) ||
                              (cand[y].cls == cand[x].cls && cand[y].dur > cand[x].dur);
            if (swap) { const win_t t = cand[x]; cand[x] = cand[y]; cand[y] = t; }
        }
    int nw = 0;
    for (int k = 0; k < nc && nw < 4; ++k) {
        const double s0 = (double)g_sarc[cand[k].i], s1 = (double)g_sarc[cand[k].j];
        const double len = s1 - s0;
        if (!(len > 12.0)) continue;   // 最短窗口 12mm：高余量子区间常很短（贴着 S 边界挪 2mm 就变宽），
                                       // 时长不够由 path 层整腿降速补齐（合规优先，见 G8 硬约束）
        // 高余量窗口（smin≥2mm）可缩小内缩量换长度：这段本来就离 S 边界更远，无需大内缩。
        double inset = (cand[k].cls == 0) ? (RT_WIN_INSET_MM * 0.3) : RT_WIN_INSET_MM;
        if (inset > 0.15 * len) inset = 0.15 * len;
        double a0 = (s0 + inset) / g_L;
        double a1 = (s1 - inset) / g_L;
        if (a0 < 0.0) a0 = 0.0;
        if (a1 > 1.0) a1 = 1.0;
        if (!(a1 - a0 > 0.004)) continue;
        w0_arc[nw] = a0; w1_arc[nw] = a1;
        ++nw;
    }
    return nw;
}

// 起点可行化：把"该航向严格不可行"的起点移到最近可行点（螺旋搜索：24 环 × 16 方向）。
// 语义：真实到站位姿/起点估计有残差（台架 23~120mm），**规划从可行点 P 出发**；|P-起点| 必须
// ≤ 容差（站点声明区 ZONE / 自由起点既有软余量 SOFT），否则如实拒绝（reason=2 + 诊断量）。
// 只调整**规划起点**：扫掠从 P 起严格（实体障碍任何位置都不放宽，声明区内也只 floor 边界线）；
// P 与真实起点的差 = 起态残差，作为 start_legalize_mm 上报，执行端偏差被它界定。
static double rt_legalize(double x, double y, double sh, const route_obst_t *obs, uint8_t n_obs,
                          double tol, double *ox, double *oy) {
    const double m0 = rt_margin(x, y, sh, obs, n_obs);
    if (m0 >= -RT_EPS_MM) { *ox = x; *oy = y; return 0.0; }
    // 余量对位置是 1-Lipschitz：移动 ≤tol 只能把余量改善 ≤tol。缺口已超过容差 ⇒ 直接判不可行，
    // 不做无意义螺旋搜索（"站点被障碍占住"这类用例不再拖高 host 规划耗时）。
    if (-m0 > tol) return -1.0;
    static const double RAD[24] = {0.6, 1.0, 1.5, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0,
                                   9.5, 11.0, 12.5, 14.0, 15.5, 17.0, 18.5, 20.0, 22.0, 25.0,
                                   35.0, 50.0, 70.0, 95.0};
    double bx = x, by = y, bd = 1.0e30;
    for (int ri = 0; ri < 24; ++ri) {
        const double r = RAD[ri];
        if (r > tol + 0.5) break;
        for (int k = 0; k < 16; ++k) {
            const double a = (double)k * 22.5 * RT_DEG2RAD;
            const double px = x + r * cos(a);
            const double py = y + r * sin(a);
            // 要求 P 有**正的**严格余量（≥ RT_EPS_MM），而不是"刚好 0"：
            // 余量 0 的点正好落在 T 空间 cell 边界上（如 x=2250 场地边线），rt_cell_of 对
            // 边界点无归属 ⇒ 后续仍会 reason=2（孪生死区）。+0.05mm 的余量只让 P 内移一丝，
            // 但对"越 T 0.25mm"这类小缺口是必要的。
            if (rt_margin(px, py, sh, obs, n_obs) < RT_EPS_MM) continue;
            const double dd = hypot(px - x, py - y);
            if (dd < bd) { bd = dd; bx = px; by = py; }
        }
        if (bd < 1.0e29) break;
    }
    if (!(bd <= tol)) return -1.0;
    *ox = bx; *oy = by;
    return bd;
}

// ─────────────────────────────────────────────────────────────────────────
// 4) 单腿尝试：给定折线（poly[0] = 起点）编译成 1 条腿，转向窗自动取 S 安全区间
//    注：路线层**不再自己插圆角点**——那会把长直线切碎，逼路径层放大 |dκ/ds|（G1 超标）。
//    尖角圆角统一由 Chassis_Path 做；内切是否越界由真实 At() 逐拍扫掠复核否决。
// ─────────────────────────────────────────────────────────────────────────
static uint8_t rt_poly_to_wp(const rt_poly_t *p, double sx, double sy, chassis_wp_t *wp) {
    uint8_t n = 0;
    double px = sx, py = sy;
    for (int k = 1; k < p->n; ++k) {
        if (hypot(p->x[k] - px, p->y[k] - py) < 0.6) continue;
        if (n >= CHASSIS_PATH_MAX_WP) return 0;   // 点位超限：如实判这条腿做不了（不静默截断）
        wp[n].x_mm = (float)p->x[k];
        wp[n].y_mm = (float)p->y[k];
        px = p->x[k]; py = p->y[k];
        ++n;
    }
    return n;
}

static rt_poly_t g_pTry;   // 单腿尝试前的点位清理缓冲（不改调用方折线）

// 末段太短的修正：路径层圆角要在**相邻直线段**里吃切线长 T(转角)（90°≈185mm、45°≈114mm），
// 若倒数第二个折点到终点的最后一段比 T 还短，圆角根本装不下 ⇒ BuildToW 直接 false，
// 这条腿就白拆成两段（多一次停走）。这里把"离终点过近的倒数第二点"用一条 T 安全的直线
// 合并掉：末段变长、圆角才装得下。检查新直线 T 安全（rt_t_seg_ok），几何安全性仍由
// 真实编译 + At() 扫掠复核兜底。
static void rt_poly_trim_tail(rt_poly_t *p, const route_obst_t *obs, uint8_t n_obs,
                              double min_last_mm) {
    while (p->n >= 3) {
        const double L = hypot(p->x[p->n - 1] - p->x[p->n - 2],
                               p->y[p->n - 1] - p->y[p->n - 2]);
        if (L >= min_last_mm) break;
        const int k = p->n - 2;
        if (!rt_t_seg_ok(obs, n_obs, p->x[k - 1], p->y[k - 1], p->x[k + 1], p->y[k + 1])) break;
        p->x[k] = p->x[k + 1];
        p->y[k] = p->y[k + 1];
        --p->n;
    }
}

static bool rt_try_single(const rt_poly_t *poly_in, double sx, double sy, double sh, double gh,
                          double speed, const route_obst_t *obs, uint8_t n_obs,
                          rt_legsel_t *out) {
    g_pTry = *poly_in;
    rt_poly_simplify(&g_pTry);
    rt_poly_relax(&g_pTry, obs, n_obs);
    rt_poly_trim_tail(&g_pTry, obs, n_obs, 200.0);
    const rt_poly_t *poly = &g_pTry;
    chassis_wp_t wp[CHASSIS_PATH_MAX_WP];
    uint8_t n = rt_poly_to_wp(poly, sx, sy, wp);
    if (n == 1) {   // 只有一段：插入共线中点，避免 1 点腿（main 会当 MoveTo 丢掉到站航向）
        wp[1] = wp[0];
        wp[0].x_mm = (float)(0.5 * (sx + (double)wp[1].x_mm));
        wp[0].y_mm = (float)(0.5 * (sy + (double)wp[1].y_mm));
        n = 2;
    }
    if (n < 2) { g_rt_stage = 10; return false; }
    RT_TRACE("   [try] nwp=%u poly_n=%d wps:", (unsigned)n, g_pTry.n);
    for (uint8_t i = 0; i < n; ++i) RT_TRACE(" (%.1f,%.1f)", (double)wp[i].x_mm, (double)wp[i].y_mm);
    RT_TRACE("\n");

    const double dh = fabs(rt_wrap180(gh - sh));
    if (dh < RT_ROT_MIN_DEG) {
        // 不需要转向：整条折线一条腿（末航向 = 到站航向，与起点航向差 < 窗口阈值）
        if (rt_make_leg(out, wp, n, sx, sy, sh, gh, 0.0, 0.0, 1.0, speed,
                        obs, n_obs, -RT_EPS_MM)) {
            out->win_s_min = rt_win_smin(0.0, 1.0);
            out->win_len_mm = g_L;
            return true;
        }
        g_rt_stage = 14; return false;
    }

    double total = 0.0;
    if (!rt_probe(wp, n, sx, sy, sh, speed, obs, n_obs, &total)) { g_rt_stage = 1; return false; }
    double a0[4], a1[4];
    const int nw = rt_find_windows(a0, a1);
    if (nw <= 0) { g_rt_stage = 2; return false; }

    // 末段入位：给末段留 tail（该段内航向恒为到站航向、κ=0）；窗口不得侵占 tail。
    // tail 契约只是"末段 arc 内航向恒定且 κ=0"，具体多长由几何决定：末段直线被末内点圆角
    // 切掉 T(转角) 后可能装不下名义 tail ⇒ 逐级缩短（1.0/0.6/0.3/0），仍保证末段是直的，
    // 而不是让 BuildToW 直接判这条腿做不了（那会白白多一次停走）。
    double tail0 = g_L * 0.12;
    if (tail0 > RT_TAIL_MAX_MM) tail0 = RT_TAIL_MAX_MM;
    RT_TRACE("   [try] windows=%d L=%.0f", nw, g_L);
    for (int k = 0; k < nw; ++k) RT_TRACE(" [%.3f,%.3f]", a0[k], a1[k]);
    RT_TRACE("\n");
    static const double TFRAC[4] = {1.0, 0.6, 0.3, 0.0};
    for (int ti = 0; ti < 4; ++ti) {
        const double tail = tail0 * TFRAC[ti];
        const double w_end = 1.0 - tail / g_L;
        bool tail_related = false;
        // 窗口选择（Lead 2026-10-26 确定性策略）：第一轮只试"窗时长 ≥ 转角跟踪约束下界×1.02"
        // 的窗口（不降速即满足 ω_pk≤120°/s）；第二轮再兜底所有 S 窗口（path 层按同一口径降速）。
        // 窗口裁到匀速段仍够装时优先用裁后窗口（零降速；裁后仍在原 S 安全区间内）。
        const double rot_need = (double)Chassis_Path_RotDurDeg((float)dh);
        const double acc_frac = 0.5 * speed * speed / (double)PATH_ACC_MM_S2 / g_L;
        const double dec_frac = 0.5 * speed * speed / (double)PATH_DEC_MM_S2 / g_L;
        for (int pass = 0; pass < 2; ++pass) {
            for (int k = 0; k < nw; ++k) {
                double wa = a0[k], wb = a1[k];
                if (wb > w_end) wb = w_end;
                if (wa >= wb) continue;
                const double win_raw = (wb - wa) * g_L / speed;
                if (pass == 0 && win_raw < rot_need * 1.02) continue;
                double ca = wa, cb = wb;
                if (ca < acc_frac) ca = acc_frac;
                if (cb > 1.0 - dec_frac) cb = 1.0 - dec_frac;
                const bool clip_ok = (cb > ca && (cb - ca) * g_L / speed >= rot_need * 1.02);
                // raw 窗口时长已够 ⇒ 不需要"裁到匀速段"那一份编译（省一次 BuildToW/sweep）
                if (win_raw >= rot_need * 1.02 || !clip_ok) {
                    if (rt_make_leg(out, wp, n, sx, sy, sh, gh, tail, wa, wb, speed, obs, n_obs,
                                    -RT_EPS_MM)) {
                        out->win_s_min = rt_win_smin(wa, wb);
                        out->win_len_mm = (wb - wa) * g_L;
                        return true;
                    }
                } else if (rt_make_leg(out, wp, n, sx, sy, sh, gh, tail, ca, cb, speed, obs, n_obs,
                                       -RT_EPS_MM)) {
                    out->win_s_min = rt_win_smin(ca, cb);
                    out->win_len_mm = (cb - ca) * g_L;
                    return true;
                }
                // 合同 §3.1：w0/w1 只有"该腿弧长比例"这一种解释；不得做时间比例兜底探针。
                if (rt_make_leg(out, wp, n, sx, sy, sh, gh, tail, wa, wb, speed, obs, n_obs,
                                -RT_EPS_MM)) {
                    out->win_s_min = rt_win_smin(wa, wb);
                    out->win_len_mm = (wb - wa) * g_L;
                    return true;
                }
                if (g_rt_why == 2) tail_related = true;   // BuildToW 失败：可能 tail 装不下
                RT_TRACE("   [try] tail=%.0f win[%.3f,%.3f] fail why=%d m=%.2f\n",
                         tail, wa, wb, g_rt_why, g_rt_m);
            }
        }
        if (!tail_related) break;   // 与 tail 无关的失败 ⇒ 缩短 tail 也无用
    }
    return false;
}

static rt_poly_t g_pChunk;   // 多腿分块用的临时折线
static rt_poly_t g_pElbow;   // 贴边进站临时折线

// 原折线直接编译成一条腿（不插路线层圆角点；也用作"缩短前缀换全速直线"的比较基准）
static bool rt_try_leg_plain(rt_legsel_t *sel, const rt_poly_t *base, double sx, double sy,
                             double sh, double end_h, double speed,
                             const route_obst_t *obs, uint8_t n_obs) {
    chassis_wp_t wp[CHASSIS_PATH_MAX_WP];
    uint8_t n = rt_poly_to_wp(base, sx, sy, wp);
    if (n < 2) return false;
    return rt_make_leg(sel, wp, n, sx, sy, sh, end_h, 0.0, 0.0, 1.0, speed,
                       obs, n_obs, -RT_EPS_MM);
}

// ─────────────────────────────────────────────────────────────────────────
// 6) 折线 → 定航向多腿（每腿 ≥2 点；末点必须落在折线终点）
// ─────────────────────────────────────────────────────────────────────────
static bool rt_emit_fixed(rt_cand_t *c, const rt_poly_t *p, double sx, double sy,
                          double h, double speed, const route_obst_t *obs, uint8_t n_obs) {
    double cx = sx, cy = sy;
    int idx = 1;
    while (idx < p->n) {
        if (hypot(p->x[idx] - cx, p->y[idx] - cy) < 0.6) { ++idx; continue; }
        const int remain = p->n - idx;
        int take = (remain > (int)CHASSIS_PATH_MAX_WP) ? (int)CHASSIS_PATH_MAX_WP : remain;
        if (remain > take && (remain - take) == 1 && take > 2) --take;
        // 两条路线各自被真实编译验证，按"每米耗时（含停稳）"取优：
        //   平滑 = 整段一条圆角腿（腿内不停车，但拐角限速）；
        //   直线 = 原折线能整段走通就用原折线，否则缩短到能走通的最长前缀（更多腿、但每段全速直线）。
        bool have = false;
        int best_take = 0;
        rt_legsel_t best_sel;
        double best_rate = 1.0e30;
        // ① 原折线（可能整段走通；走不通就缩短前缀，单点残余插共线中点做成 2 点腿）
        for (int tk = take; tk >= 1; --tk) {
            rt_legsel_t sel;
            bool ok = false;
            if (tk == 1) {
                chassis_wp_t wp[2];
                wp[0].x_mm = (float)(0.5 * (cx + p->x[idx]));
                wp[0].y_mm = (float)(0.5 * (cy + p->y[idx]));
                wp[1].x_mm = (float)p->x[idx];
                wp[1].y_mm = (float)p->y[idx];
                ok = rt_make_leg(&sel, wp, 2, cx, cy, h, h, 0.0, 0.0, 1.0, speed,
                                 obs, n_obs, -RT_EPS_MM);
            } else {
                g_pChunk.n = 0;
                rt_poly_add(&g_pChunk, cx, cy);
                for (int k = 0; k < tk; ++k) rt_poly_add(&g_pChunk, p->x[idx + k], p->y[idx + k]);
                if (g_pChunk.n < 2) continue;
                // 这一支是"全速直线"比较基准：只试原折线，不做圆角
                ok = rt_try_leg_plain(&sel, &g_pChunk, cx, cy, h, h, speed, obs, n_obs);
            }
            if (!ok) continue;
            const double rate = (sel.dur_s + (double)MOVE_SETTLE_MS * 0.001)
                              / ((sel.len_mm > 1.0) ? sel.len_mm : 1.0);
            best_rate = rate; best_take = tk; best_sel = sel; have = true;
            break;
        }
        // ② 整段一条腿（原折线；路径层自带圆角）——与①按每米耗时取优
        if (take >= 2 && !have) {
            g_pChunk.n = 0;
            rt_poly_add(&g_pChunk, cx, cy);
            for (int k = 0; k < take; ++k) rt_poly_add(&g_pChunk, p->x[idx + k], p->y[idx + k]);
            if (g_pChunk.n >= 3) {
                rt_legsel_t sel;
                if (rt_try_leg_plain(&sel, &g_pChunk, cx, cy, h, h, speed, obs, n_obs)) {
                    const double rate = (sel.dur_s + (double)MOVE_SETTLE_MS * 0.001)
                                      / ((sel.len_mm > 1.0) ? sel.len_mm : 1.0);
                    if (rate < best_rate) {
                        best_rate = rate; best_take = take; best_sel = sel; have = true;
                    }
                }
            }
        }
        if (have) {
            if (c->n_leg >= ROUTE_MAX_LEG) return false;
            rt_cand_add(c, &best_sel);
            cx = best_sel.wp[best_sel.n_wp - 1].x_mm;
            cy = best_sel.wp[best_sel.n_wp - 1].y_mm;
            idx += best_take;
            continue;
        }
        RT_TRACE("   [emit-fixed] fail at idx=%d remain=%d why=%d (%.0f,%.0f)\n",
                 idx, remain, g_rt_why, cx, cy);
        if (remain != 1) return false;
        // 单点残余：插入共线中点做成 2 点腿
        const double tx = p->x[idx], ty = p->y[idx];
        chassis_wp_t wp[2];
        wp[0].x_mm = (float)(0.5 * (cx + tx)); wp[0].y_mm = (float)(0.5 * (cy + ty));
        wp[1].x_mm = (float)tx; wp[1].y_mm = (float)ty;
        rt_legsel_t sel;
        if (!rt_make_leg(&sel, wp, 2, cx, cy, h, h, 0.0, 0.0, 1.0, speed,
                         obs, n_obs, -RT_EPS_MM)) return false;
        if (c->n_leg >= ROUTE_MAX_LEG) return false;
        rt_cand_add(c, &sel);
        cx = tx; cy = ty;
        ++idx;
    }
    return true;
}

// ─────────────────────────────────────────────────────────────────────────
// 6) 旋转点搜索（单腿失败时的多腿骨架）：在 S 的每个自由 cell 里取候选点 R，
//    沿 4 个轴向找最长 S 内段 R→R2，用 T 的 cell 距离排序，取前 3 名真实构造。
// ─────────────────────────────────────────────────────────────────────────
static rt_poly_t g_pMain, g_pRing, g_pA, g_pB, g_pTmp;
// 测量专线的固定折线（4↔5 外廊；见 Chassis_Config.h 的 ROUTE_MEASURE_ROAD_OUTER）。
static rt_poly_t g_pLock;
// 本次规划是否已由测量专线定案（true ⇒ 跳过全部自由选路候选）。
static bool g_measure_only = false;
// cell 链原始折线（未经直线可视性 shortcut）：沿 cell 中心/门点走，转向需求的站对靠它把
// 转向窗口留在 S 宽区（shortcut 会把走廊斜切成贴墙直线，反而丢掉 S 区）。
static rt_poly_t g_pRaw, g_pRawRing;
static double    g_Rx, g_Ry, g_R2x, g_R2y;

static bool rt_find_rot(double sx_p, double sy_p, double gx_p, double gy_p, double dh_tot,
                        double gh, double speed, const route_obst_t *obs, uint8_t n_obs,
                        int cs, int cg) {
    double best_cost = 1.0e30, bRx = 0, bRy = 0, bR2x = 0, bR2y = 0;
    g_pA.n = 0; g_pB.n = 0;
    static double cand_cost[3];
    static double cand_R[3][4];
    for (int q = 0; q < 3; ++q) { cand_cost[q] = 1.0e30; cand_R[q][0] = 0; }
    const double rd = rt_rot_duration(dh_tot);
    for (int c = 0; c < g_S.ncell; ++c) {
        if (!g_S.cell_free[c]) continue;
        double x0, y0, x1, y1; rt_cell_rect(&g_S, c, &x0, &y0, &x1, &y1);
        const double cx0 = 0.5 * (x0 + x1), cy0 = 0.5 * (y0 + y1);
        // 预筛：cell 中心不 S 安全 ⇒ 该 cell 不可能提供旋转窗口（省掉后续 3 点/4 向搜索）
        if (!(rt_margin(cx0, cy0, 45.0, obs, n_obs) >= -RT_EPS_MM)) continue;
        double pxs[3], pys[3]; int np = 0;
        pxs[np] = cx0; pys[np] = cy0; ++np;
        pxs[np] = fmin(fmax(sx_p, x0), x1); pys[np] = fmin(fmax(sy_p, y0), y1); ++np;
        pxs[np] = fmin(fmax(gx_p, x0), x1); pys[np] = fmin(fmax(gy_p, y0), y1); ++np;
        for (int k = 0; k < np; ++k) {
            const double Rx = pxs[k], Ry = pys[k];
            if (!(rt_margin(Rx, Ry, 45.0, obs, n_obs) >= -RT_EPS_MM)) continue;
            const int c1 = rt_cell_of(&g_T, Rx, Ry);
            if (c1 < 0 || g_distS[c1] == 0xFFFFu) continue;
            static const double DX[4] = {1.0, -1.0, 0.0, 0.0};
            static const double DY[4] = {0.0, 0.0, 1.0, -1.0};
            for (int d = 0; d < 4; ++d) {
                if (rt_margin(Rx + DX[d] * 10.0, Ry + DY[d] * 10.0, 45.0, obs, n_obs) <
                    -RT_EPS_MM)
                    continue;
                double lo = 0.0, hi = 800.0;
                for (int it = 0; it < 8; ++it) {      // 800/256≈3mm 分辨率；真实编译+扫掠复核兜底
                    const double mid = 0.5 * (lo + hi);
                    if (rt_margin(Rx + DX[d] * mid, Ry + DY[d] * mid, 45.0, obs, n_obs) >=
                        -RT_EPS_MM)
                        lo = mid;
                    else hi = mid;
                }
                if (lo < 20.0) continue;
                double Ls[3] = {lo, lo * 0.5, 400.0};   // 去掉 100mm 档（窗口过短必被跟踪约束否掉）
                for (int li = 0; li < 3; ++li) {
                    double L = Ls[li];
                    if (L > lo) L = lo;
                    if (L < 20.0) continue;
                    const double R2x = Rx + DX[d] * L, R2y = Ry + DY[d] * L;
                    const int c2 = rt_cell_of(&g_T, R2x, R2y);
                    if (c2 < 0 || g_distG[c2] == 0xFFFFu) continue;
                    const double trot0 = (double)rt_translate_time(L, speed);
                    const double extra = (rd > trot0) ? (rd - trot0) : 0.0;
                    const double cost = (double)g_distS[c1] + (double)g_distG[c2]
                                      + L + extra * speed;
                    if (cost < cand_cost[2]) {
                        cand_cost[2] = cost;
                        cand_R[2][0] = Rx; cand_R[2][1] = Ry;
                        cand_R[2][2] = R2x; cand_R[2][3] = R2y;
                        for (int z = 2; z > 0; --z) {
                            if (cand_cost[z] < cand_cost[z - 1]) {
                                const double tc = cand_cost[z];
                                cand_cost[z] = cand_cost[z - 1]; cand_cost[z - 1] = tc;
                                for (int q = 0; q < 4; ++q) {
                                    const double tv = cand_R[z][q];
                                    cand_R[z][q] = cand_R[z - 1][q]; cand_R[z - 1][q] = tv;
                                }
                            }
                        }
                    }
                }
            }
        }
        if (cand_cost[0] < 700.0) break;   // 早停：已找到很近的旋转点（<0.7m 等效），继续扫描收益小
    }
    if (cand_cost[0] >= 1.0e30) return false;   // 无转向空间

    // 前 3 名按"真实折线长度 + 转向等效距离"择优
    for (int cand = 0; cand < 3; ++cand) {
        if (cand_cost[cand] >= 1.0e30) break;
        const double Rx = cand_R[cand][0], Ry = cand_R[cand][1];
        const double R2x = cand_R[cand][2], R2y = cand_R[cand][3];
        const int c1 = rt_cell_of(&g_T, Rx, Ry), c2 = rt_cell_of(&g_T, R2x, R2y);
        if (c1 < 0 || c2 < 0) continue;
        int nch = rt_chain_from_root(cs, c1, g_prevS, RT_TS_MAXP);
        if (nch == 0) continue;
        static rt_poly_t pA;
        rt_chain_to_poly(&g_T, nch, sx_p, sy_p, Rx, Ry, &pA);
        rt_poly_shortcut(&pA, obs, n_obs);
        rt_poly_add(&pA, Rx, Ry);
        rt_poly_simplify(&pA);
        rt_poly_relax(&pA, obs, n_obs);
        nch = rt_chain_from_root(cg, c2, g_prevG, RT_TS_MAXP);
        if (nch == 0) continue;
        rt_chain_reverse(nch);
        static rt_poly_t pB;
        rt_chain_to_poly(&g_T, nch, R2x, R2y, gx_p, gy_p, &pB);
        rt_poly_shortcut(&pB, obs, n_obs);
        rt_poly_add(&pB, gx_p, gy_p);
        rt_poly_simplify(&pB);
        rt_poly_relax(&pB, obs, n_obs);
        const double Lrot = hypot(R2x - Rx, R2y - Ry);
        const double trot0 = (double)rt_translate_time(Lrot, speed);
        const double extra = (rd > trot0) ? (rd - trot0) : 0.0;
        const double cost2 = rt_poly_len(&pA) + rt_poly_len(&pB) + Lrot + extra * speed;
        if (cost2 < best_cost) {
            best_cost = cost2;
            bRx = Rx; bRy = Ry; bR2x = R2x; bR2y = R2y;
            g_pA = pA; g_pB = pB;
        }
    }
    if (best_cost >= 1.0e30) return false;

    // R2 吸附到站点的"进近线"：到站航向是水平（0/180）时进近线 = y 站点y，垂直（90/270）时
    // = x 站点x。这样 R2→站点 是沿到站航向的直线段，路径层不会在末段插圆角，末段也不再出现
    // 8~17mm 的小折角（实测那种收尾腿会让路径层圆角装不下、整腿被限速）。
    {
        const double hn = fmod(gh + 720.0, 360.0);
        double nR2x = bR2x, nR2y = bR2y;
        if (fabs(hn) < 0.5 || fabs(hn - 180.0) < 0.5) {
            if (fabs(gy_p - bR2y) <= 90.0) nR2y = gy_p;
        } else if (fabs(hn - 90.0) < 0.5 || fabs(hn - 270.0) < 0.5) {
            if (fabs(gx_p - bR2x) <= 90.0) nR2x = gx_p;
        }
        if (nR2x != bR2x || nR2y != bR2y) {
            bool ok = true;
            for (int k = 0; k <= 8 && ok; ++k) {
                const double u = (double)k / 8.0;
                const double px = bRx + (nR2x - bRx) * u;
                const double py = bRy + (nR2y - bRy) * u;
                if (!rt_ok(rt_margin(px, py, 45.0, obs, n_obs))) ok = false;
            }
            const int c2n = ok ? rt_cell_of(&g_T, nR2x, nR2y) : -1;
            if (ok && c2n >= 0 && g_distG[c2n] != 0xFFFFu) { bR2x = nR2x; bR2y = nR2y; }
        }
    }

    g_Rx = bRx; g_Ry = bRy; g_R2x = bR2x; g_R2y = bR2y;
    return true;
}

// ── 候选结构构造（都返回"编译+复核通过"的腿序列）────────────────────────
static bool rt_cand_single(rt_cand_t *c, const rt_poly_t *poly, double sx, double sy,
                           double sh, double gh, double speed,
                           const route_obst_t *obs, uint8_t n_obs) {
    // 只试原折线：路径层自带"内点 κ 连续圆角"，路线层再插倒角点会把长直线切碎成短段，
    // 圆角装不下 ⇒ 加大 λ ⇒ κ 尖峰（G1 红）。圆角内切越界的情况由"拆腿/挪点位"处理。
    bool have = false;
    rt_legsel_t best;
    double best_est = 1.0e30;
    for (int v = 0; v < 1; ++v) {
        const rt_poly_t *src = poly;
        rt_legsel_t sel;
        if (!rt_try_single(src, sx, sy, sh, gh, speed, obs, n_obs, &sel)) continue;
        if (v == 0 || sel.dur_s < best_est) { best_est = sel.dur_s; best = sel; have = true; }
    }
    if (!have) return false;
    rt_cand_reset(c);
    rt_cand_add(c, &best);
    return true;
}

// 折线 = pA + [mid, R2]；用于"转向腿在末段，前面并入同一条腿"
static void rt_build_rot_head(rt_poly_t *p) {
    p->n = 0;
    for (int k = 0; k < g_pA.n; ++k) rt_poly_add(p, g_pA.x[k], g_pA.y[k]);
    rt_poly_add(p, 0.5 * (g_Rx + g_R2x), 0.5 * (g_Ry + g_R2y));
    rt_poly_add(p, g_R2x, g_R2y);
}

// 折线 = [R, mid, R2] +（pB 的后续点）；用于"转向腿把后半段一起吃掉"
static void rt_build_rot_tail(rt_poly_t *p) {
    p->n = 0;
    rt_poly_add(p, g_Rx, g_Ry);
    rt_poly_add(p, 0.5 * (g_Rx + g_R2x), 0.5 * (g_Ry + g_R2y));
    rt_poly_add(p, g_R2x, g_R2y);
    for (int k = 1; k < g_pB.n; ++k) rt_poly_add(p, g_pB.x[k], g_pB.y[k]);
}

// 折线 = pA + [mid] + pB（整条移动一条腿的绕行候选）
static void rt_build_detour(rt_poly_t *p) {
    p->n = 0;
    for (int k = 0; k < g_pA.n; ++k) rt_poly_add(p, g_pA.x[k], g_pA.y[k]);
    rt_poly_add(p, 0.5 * (g_Rx + g_R2x), 0.5 * (g_Ry + g_R2y));
    for (int k = 0; k < g_pB.n; ++k) rt_poly_add(p, g_pB.x[k], g_pB.y[k]);
}

static bool rt_cand_detour(rt_cand_t *c, double sx, double sy, double sh, double gh,
                           double speed, const route_obst_t *obs, uint8_t n_obs) {
    rt_build_detour(&g_pTmp);
    return rt_cand_single(c, &g_pTmp, sx, sy, sh, gh, speed, obs, n_obs);
}

// 两条腿：转向腿（起点 → R → R2，边走边转到位）+ 定航向腿（R2 → 站点）
static bool rt_cand_rot_then_fixed(rt_cand_t *c, double sx, double sy, double sh, double gh,
                                   double speed, const route_obst_t *obs, uint8_t n_obs) {
    rt_build_rot_head(&g_pTmp);
    rt_legsel_t sel;
    // 旋转腿（宽区 R 处边走边转）：不限速（限速会压缩窗口时长，反逼整腿降速）
    if (!rt_try_single(&g_pTmp, sx, sy, sh, gh, speed, obs, n_obs, &sel)) return false;
    rt_cand_reset(c);
    rt_cand_add(c, &sel);
    return rt_emit_fixed(c, &g_pB, g_R2x, g_R2y, gh, speed, obs, n_obs);
}

// 两条腿：定航向腿（起点 → R）+ 转向腿（R → R2 → 站点，边走边转到位）
static bool rt_cand_fixed_then_rot(rt_cand_t *c, double sx, double sy, double sh, double gh,
                                   double speed, const route_obst_t *obs, uint8_t n_obs) {
    rt_cand_reset(c);
    if (g_pA.n > 1 && !rt_emit_fixed(c, &g_pA, sx, sy, sh, speed, obs, n_obs)) return false;
    rt_build_rot_tail(&g_pTmp);
    rt_legsel_t sel;
    if (!rt_try_single(&g_pTmp, g_Rx, g_Ry, sh, gh, speed, obs, n_obs, &sel)) return false;
    rt_cand_add(c, &sel);
    return true;
}

// 三条腿：[定航向 A] + [转向腿 R→R2] + [定航向 B]
static bool rt_cand_three(rt_cand_t *c, double sx, double sy, double sh, double gh,
                          double speed, const route_obst_t *obs, uint8_t n_obs) {
    rt_cand_reset(c);
    if (g_pA.n > 1 && !rt_emit_fixed(c, &g_pA, sx, sy, sh, speed, obs, n_obs)) return false;
    rt_poly_t *p = &g_pTmp;
    p->n = 0;
    rt_poly_add(p, g_Rx, g_Ry);
    rt_poly_add(p, 0.5 * (g_Rx + g_R2x), 0.5 * (g_Ry + g_R2y));
    rt_poly_add(p, g_R2x, g_R2y);
    rt_legsel_t sel;
    if (!rt_try_single(p, g_Rx, g_Ry, sh, gh, speed, obs, n_obs, &sel)) return false;
    rt_cand_add(c, &sel);
    return rt_emit_fixed(c, &g_pB, g_R2x, g_R2y, gh, speed, obs, n_obs);
}

// ── 候选重算（合并腿后维护 est/mmin）──────────────────────────────────
static void rt_cand_recalc(rt_cand_t *c) {
    c->est = 0.0;
    c->mmin = 1.0e30;
    for (uint8_t k = 0; k < c->n_leg; ++k) {
        c->est += c->leg[k].dur_s + (double)MOVE_SETTLE_MS * 0.001;
        if (c->leg[k].margin_mm < c->mmin) c->mmin = c->leg[k].margin_mm;
    }
}

// ── 腿合并后处理：相邻两腿能合并成一条（真实编译+扫掠通过）就合并 ────────────
// 为什么值得合并：每少一次停走就少一次 MOVE_SETTLE 的轮速中断，轨迹更连续（用户诉求）；
// 合并后若稍慢一点也接受（阈值 RT_MERGE_TOL_S），因为"停走次数"本身是质量指标。
// 合并会改变转向窗口的可用弧长区间 —— 所以必须重新走 rt_try_single 的窗口搜索与复核。
#define RT_MERGE_TOL_S 0.35
static void rt_merge_pass(rt_cand_t *c, double sx, double sy, double sh, double speed,
                          const route_obst_t *obs, uint8_t n_obs) {
    int i = 0;
    double cx = sx, cy = sy, h = sh;
    while (i + 1 < (int)c->n_leg) {
        g_rt_stage = 0;
        rt_legsel_t *a = &c->leg[i];
        const rt_legsel_t *b = &c->leg[i + 1];
        if ((int)a->n_wp + (int)b->n_wp <= CHASSIS_PATH_MAX_WP) {
            static rt_poly_t mp;
            mp.n = 0;
            rt_poly_add(&mp, cx, cy);
            for (uint8_t k = 0; k < a->n_wp; ++k)
                rt_poly_add(&mp, (double)a->wp[k].x_mm, (double)a->wp[k].y_mm);
            for (uint8_t k = 0; k < b->n_wp; ++k)
                rt_poly_add(&mp, (double)b->wp[k].x_mm, (double)b->wp[k].y_mm);
            rt_legsel_t sel;
            const bool mok = rt_try_single(&mp, cx, cy, h, (double)b->end_h_deg, speed,
                                           obs, n_obs, &sel);
            RT_TRACE("   [merge] i=%d nwp=%d+%d ok=%d stage=%d why=%d m=%.2f",
                     i, (int)a->n_wp, (int)b->n_wp, (int)mok, g_rt_stage, g_rt_why, g_rt_m);
            if (mok) {
                RT_TRACE(" dur=%.2f vs %.2f+%.2f", sel.dur_s, a->dur_s, b->dur_s);
            }
            RT_TRACE("\n");
            if (mok) {
                const double before = a->dur_s + b->dur_s
                                    + 2.0 * (double)MOVE_SETTLE_MS * 0.001;
                const double after = sel.dur_s + (double)MOVE_SETTLE_MS * 0.001;
                if (after <= before + RT_MERGE_TOL_S) {
                    c->leg[i] = sel;
                    for (int k = i + 1; k + 1 < (int)c->n_leg; ++k) c->leg[k] = c->leg[k + 1];
                    --c->n_leg;
                    rt_cand_recalc(c);
                    continue;   // 同一条腿继续尝试与下一条合并
                }
            }
        }
        cx = (double)a->wp[a->n_wp - 1].x_mm;
        cy = (double)a->wp[a->n_wp - 1].y_mm;
        h = (double)a->end_h_deg;
        ++i;
    }
}

static double rt_cand_score(const rt_cand_t *c) {
    // 少停一次车 = 少一次 MOVE_SETTLE 的隐性代价（轨迹连续、轮速不中断），
    // 所以腿数带一点权重；权重远小于真实时长差，不会为了"单腿"牺牲耗时。
    double sc = c->est + 0.10 * (double)c->n_leg;
    // G8 合规优先（Lead 2026-10-26）：旋转窗口 S 余量 <2mm 的腿换成更长窗口/绕行候选，
    // 即使多花一点时间；全部候选都窄时（障碍挤压）仍按 est 选，保持可行性与如实拒绝口径。
    for (uint8_t i = 0; i < c->n_leg; ++i) {
        const rt_legsel_t *l = &c->leg[i];
        if (l->rot_w_pk_dps != 0.0 && l->win_s_min < (double)ROUTE_WIN_S_MIN_MM)
            sc += 3.0;   // 每条窄窗旋转腿折 3s：足以换到合规候选，又不至于把长绕行当首选
    }
    return sc;
}

// ─────────────────────────────────────────────────────────────────────────
// 7) 主入口：T 连通 + 单腿优先 + 多腿兜底
// ─────────────────────────────────────────────────────────────────────────
static bool rt_ts_plan(uint8_t sid, double sx, double sy, double sh,
                       double speed, const route_obst_t *obs, uint8_t n_obs,
                       double goal_dx, double goal_dy, uint8_t road, route_plan_t *out) {
    // 目标点 = 站点标称 + 本次规划的有向腿补偿（显式入参，0 = 名义目标 = 原行为）。
    // 只位移"这次要去哪儿"，站点表/名义坐标/声明区/起点接受全部不动。
    const double gx = (double)RT_ST[sid].x_mm + goal_dx;
    const double gy = (double)RT_ST[sid].y_mm + goal_dy;
    const double gh = (double)RT_ST[sid].heading_deg;

    rt_space_build(&g_T, RT_HALF, obs, n_obs);
    if (g_T.ncell <= 0 || g_T.nx < 2 || g_T.ny < 2) { out->reason = 4; return false; }
    rt_space_build(&g_S, RT_ROT_HALF, obs, n_obs);

    // ── 起点接受模型（站点声明区）——真实到站位姿 = 站点标称 + 执行残差（台架 23~120mm、
    //    航向 ≤0.46°），这是物理事实，不能靠"每段前重播种 Map 到标称"把它消掉（规范 §五：
    //    唯一合法重锚是视觉量测 + 0x06 带航向；规划器只消费估计位姿、绝不写 Map）。
    //    判定顺序（详见 temp/design/STATION_OFFSET_PLAN.md §3.2）：
    //      ① 找最近站点并按标称算偏移诊断量（无论最终接受/拒绝都填）；
    //      ② 起点在 标称±ZONE / 航向±ZONE_DEG 内 **且站点标称位姿本身 T 可行** ⇒ 声明区起点：
    //         起点不在 T 空间时退到最近 T 内点（=离区第一段的终点），区内按声明安全、区外严格；
    //      ③ 不在声明区：严格口径（位姿自身 T 可行 ⇒ 自由起点正常规划；否则如实 reason=2）。
    //    "标称位姿本身 T 可行"是硬前提：障碍盖住站点 ⇒ 站点被占，如实拒绝，绝不用声明区豁免障碍。
    double sx_p = sx, sy_p = sy, gx_p = gx, gy_p = gy;
    double head_est = 0.0, tail_est = 0.0;
    bool goal_soft = false;
    g_zone_ok = false;
    g_start_ax = sx;
    g_start_ay = sy;
    g_zone_deficit = 0.0;
    out->start_zone_sid = 0xFF;
    out->start_in_zone = 0;
    out->start_dx_mm = 0.0f;
    out->start_dy_mm = 0.0f;
    out->start_dh_deg = 0.0f;
    {
        int zs = -1;
        double zd = 1.0e30, zdh = 0.0;
        for (int s = 0; s < (int)ROUTE_ST_COUNT; ++s) {
            const double ddx = sx - (double)RT_ST[s].x_mm;
            const double ddy = sy - (double)RT_ST[s].y_mm;
            const double dd = hypot(ddx, ddy);
            if (dd < zd) { zd = dd; zs = s; zdh = rt_wrap180(sh - (double)RT_ST[s].heading_deg); }
        }
        if (zs >= 0) {
            out->start_zone_sid = (uint8_t)zs;
            out->start_dx_mm = (float)(sx - (double)RT_ST[zs].x_mm);
            out->start_dy_mm = (float)(sy - (double)RT_ST[zs].y_mm);
            out->start_dh_deg = (float)zdh;
            // 站点本身必须能在既有软余量内发车（与独立真值"站点 20mm 匹配"同口径）。
            // 为什么不是"标称点必须严格可行"：到站残差是物理事实（台架 23~120mm），标称点
            // 可能被障碍 CSO 轻微覆盖（台架实测 19mm 量级）；只要标注点 20mm 内能落脚，
            // 就按站点起点处理。反之（如 25mm 以上被占）⇒ 站点被占，如实拒绝。
            double nx, ny;
            const bool nominal_ok = (zd <= RT_ZONE) && (fabs(zdh) <= RT_ZONE_DEG) &&
                rt_legalize((double)RT_ST[zs].x_mm, (double)RT_ST[zs].y_mm,
                            (double)RT_ST[zs].heading_deg, obs, n_obs,
                            (double)ROUTE_ST_SOFT_MM, &nx, &ny) >= 0.0;
            if (nominal_ok) {
                g_zone_ok = true;
                out->start_in_zone = 1;
                // 站点标称对实体障碍的软缺口（0~20mm）：声明区接受条件的一部分，
                // 只允许起点腿在区内继承（见 rt_leg_sweep 的 start_leg 口径）。
                {
                    const double mo_nom =
                        rt_margin_oh((double)RT_ST[zs].x_mm, (double)RT_ST[zs].y_mm,
                                     rt_half_at((double)RT_ST[zs].heading_deg), obs, n_obs);
                    g_zone_deficit = (mo_nom < -RT_EPS_MM) ? (-mo_nom) : 0.0;
                    if (g_zone_deficit > (double)ROUTE_ST_SOFT_MM)
                        g_zone_deficit = (double)ROUTE_ST_SOFT_MM;
                }
                g_zone_x0 = (double)RT_ST[zs].x_mm - RT_ZONE;
                g_zone_y0 = (double)RT_ST[zs].y_mm - RT_ZONE;
                g_zone_x1 = (double)RT_ST[zs].x_mm + RT_ZONE;
                g_zone_y1 = (double)RT_ST[zs].y_mm + RT_ZONE;
            }
        }
    }
    // ── 起点可行化（legalize）+ 接受/拒绝 ────────────────────────────────
    // 声明区起点：真实起点 A 在"该航向严格可行"之外（贴边包络/近障碍/执行残差）时，把**规划
    // 起点**移到最近可行点 P（位移 ≤ 站点声明区容差 ZONE）；A→P 段**显式成为计划第一条 2 点
    // 纯平移腿**（见 rt_ts_plan 末尾的 prepend），扫掠规则 = 实体障碍全区严格、场地边界只在
    // 声明区内 floor 到 0。绝不做"验证从 P 起算但执行从 A 起"的隐性偏差（Lead 审阅安全洞）。
    // 非声明区起点（自由起点）：必须**自身严格可行**，否则如实拒绝 reason=2——
    // 自由起点没有声明区背书，A→P 段无法既扫掠又放宽，不做 legalize。
    // 诊断量 start_legalize_mm / start_plan_x,y 上报（任务层/台架据此判断是否先做视觉量测）。
    {
        out->start_plan_x_mm = (float)sx;
        out->start_plan_y_mm = (float)sy;
        if (g_zone_ok) {
            double px, py;
            const double d = rt_legalize(sx, sy, sh, obs, n_obs, RT_ZONE, &px, &py);
            if (d < 0.0) { out->reason = 2; return false; }
            // 只要 legalize 找到可行点 P（含 0<d<3mm 的小位移）：规划起点一律用 P——
            // 声明区内 0~3mm 的贴边缺口不能把整条计划判死（孪生 H1 死区：A 在区内、越出 T
            // 0.25~2mm 时旧逻辑仍拿 A 去做 rt_cell_of ⇒ reason=2）。
            //   · d≥3mm：另加显式 A→P 首腿（见 rt_ts_plan 末尾 prepend），扫掠覆盖 A→P；
            //   · 0<d<3mm：不加退化腿，位移吸收到执行端起点（执行端从 A 出发，首段与
            //     P→wp0 的差 ≤3mm），扫掠从 P 起严格；est/len 仍补偿这段位移。
            if (d > 0.0) {
                sx_p = px; sy_p = py;
                out->start_legalize_mm = (float)d;
                out->start_plan_x_mm = (float)px;
                out->start_plan_y_mm = (float)py;
                if (d < 3.0) head_est = (double)rt_translate_time(d, speed);
            }
        } else if (rt_margin(sx, sy, sh, obs, n_obs) < -RT_EPS_MM) {
            out->reason = 2;
            return false;
        }
    }
    int cs = rt_cell_of(&g_T, sx_p, sy_p);
    if (cs < 0) { out->reason = 2; return false; }
    const bool goal_inside = rt_margin(gx, gy, gh, obs, n_obs) < -RT_EPS_MM;
    int cg = goal_inside ? -1 : rt_cell_of(&g_T, gx, gy);
    if (cg < 0) {
        double px, py;
        const double d = rt_nearest_in(&g_T, gx, gy, &px, &py);
        if (!(d <= (double)ROUTE_ST_SOFT_MM)) { out->reason = 3; return false; }
        gx_p = px; gy_p = py; goal_soft = true;
        // 尾巴：main 在末点做 TurnTo(到站航向) + MoveTo(目标)。这段必然穿过软余量带
        // （站点就在软余量里），所以判据用软余量而不是 -EPS，否则软余量形同虚设。
        if (rt_seg_margin(gx_p, gy_p, gx, gy, gh, obs, n_obs) < -(double)ROUTE_ST_SOFT_MM) {
            out->reason = 3;
            return false;
        }
        // ── 补偿"未被应用"检测（只针对带补偿的规划）──────────────────────
        // 软钳 rt_nearest_in 把带补偿的目标挪动过大 ⇒ 补偿实际没落到终点上，等于白学；
        // 如实标记（out->goal_offset_applied = 0），由调用方回退名义目标重规划。
        // 这里**不重试**、不兜底，只报告事实。
        if (goal_dx != 0.0 || goal_dy != 0.0) {
            const double shift = hypot(px - gx, py - gy);
            if (shift > (double)LEARN_TARGET_SHIFT_TOL_MM) {
                out->goal_offset_applied = 0;
                out->goal_offset_shift_mm = (float)shift;
            }
        }
        tail_est = (double)rt_translate_time(d, speed) + (double)MOVE_SETTLE_MS * 0.001;
        cg = rt_cell_of(&g_T, px, py);
        if (cg < 0) { out->reason = 3; return false; }
    }
    rt_dijkstra(&g_T, cs, g_distS, g_prevS);
    if (g_distS[cg] == 0xFFFFu) { out->reason = 1; return false; }
    rt_dijkstra(&g_T, cg, g_distG, g_prevG);

    // ── 主折线（T 空间最短路：cell 链 → 门点 → 直线可视性拉直）
    {
        const int nch = rt_chain_from_root(cs, cg, g_prevS, RT_TS_MAXP);
        if (nch <= 0) { out->reason = 4; return false; }
        g_arr_x = gx_p;
        g_arr_y = gy_p;
        rt_chain_to_poly(&g_T, nch, sx_p, sy_p, gx_p, gy_p, &g_pMain);
        g_pRaw = g_pMain;                 // 保留未 shortcut 的版本（见 g_pRaw 注释）
        rt_poly_add(&g_pRaw, gx_p, gy_p); // 终点必须显式落上，否则腿末点不在规划目标
        rt_poly_shortcut(&g_pMain, obs, n_obs);
        rt_poly_add(&g_pMain, gx_p, gy_p);
        rt_poly_simplify(&g_pMain);
        rt_poly_relax(&g_pMain, obs, n_obs);
        if (g_pMain.n < 2) { out->reason = 4; return false; }
    }

    // ── 外圈优先折线（转向摊在 S 宽区）：cell 代价按"中心是否 S 安全"加权后再求最短路。
    //    为什么要有这一条：转向只能在 S 空间（外圈环道）做；只走 T 最短路时路线可能全程在
    //    400 内廊里，那里装不下 Δψ 的转向窗口（只能靠大幅限速硬挤，实测 92mm/s）。
    bool have_ring = false;
    {
        for (int c = 0; c < g_T.ncell; ++c) {
            double cx0, cy0;
            rt_cell_center(&g_T, c, &cx0, &cy0);
            g_wcell[c] = (uint8_t)((g_T.cell_free[c] &&
                rt_margin(cx0, cy0, 45.0, obs, n_obs) >= -RT_EPS_MM) ? 1 : 4);
        }
        rt_dijkstra_w(&g_T, cs, g_distR, g_prevR, g_wcell);
        if (g_distR[cg] != 0xFFFFu) {
            const int nchr = rt_chain_from_root(cs, cg, g_prevR, RT_TS_MAXP);
            if (nchr > 0) {
                rt_chain_to_poly(&g_T, nchr, sx_p, sy_p, gx_p, gy_p, &g_pRing);
                g_pRawRing = g_pRing;     // 未 shortcut 版本（外圈 cell 链，S 宽区更完整）
                rt_poly_add(&g_pRawRing, gx_p, gy_p);
                rt_poly_shortcut(&g_pRing, obs, n_obs);
                rt_poly_add(&g_pRing, gx_p, gy_p);
                rt_poly_simplify(&g_pRing);
                rt_poly_relax(&g_pRing, obs, n_obs);
                have_ring = (g_pRing.n >= 3);
            }
        }
    }

    const double dh = rt_wrap180(gh - sh);
    rt_cand_reset(&g_best);
    double best_score = 1.0e30;
    uint8_t reason_if_none = 4;
    g_measure_only = false;



    RT_TRACE("[route] sid=%u from=(%.0f,%.0f,%.0f) goal=(%.0f,%.0f,%.0f) dh=%.1f main_n=%d"
             " trace:", (unsigned)sid, sx_p, sy_p, sh, gx_p, gy_p, gh, dh, g_pMain.n);
    for (int i = 0; i < g_pMain.n; ++i)
        RT_TRACE(" (%.0f,%.0f)", g_pMain.x[i], g_pMain.y[i]);
    RT_TRACE("\n");

#define RT_CONSIDER(tag) do { \
        if (g_try.n_leg > 0) { \
            const double sc = rt_cand_score(&g_try); \
            RT_TRACE("   [ok] %-18s legs=%u est=%5.2f score=%5.2f\n", (tag), \
                     (unsigned)g_try.n_leg, g_try.est, sc); \
            if (sc < best_score) { g_best = g_try; best_score = sc; } \
        } else { RT_TRACE("   [--] %-18s stage=%d why=%d\n", (tag), g_rt_stage, g_rt_why); } \
        rt_cand_reset(&g_try); \
    } while (0)

    // ── 测量专线（road = OUTER）：4↔5 只走一条固定的西侧外廊折线 ──────────────
    // 这是**独立于赛时选路的一条路**：赛时（road = AUTO，默认）根本不进这个分支，
    // 行为与原来逐字相同；只有测量时（main 用 ROUTE_MEASURE_ROAD_OUTER 选择）才走。
    //
    // 为什么要它：4↔5 的外廊与内廊（经中间十字）**长度几乎相同**（实测 1730 vs ~1700mm），
    // 代价并列 ⇒ 雷达点障碍/起点抖动会让规划器在两者间来回切换，同一对腿的滑移历程
    // 混杂、0x16 残差不可比（ILC 的前提就被破坏）。专线把这一对钉死到同一条几何上。
    //
    // 安全性：固定折线**照样过完整扫掠/可行性复核**（实体障碍 + 雷达点 + G1/G8 窗口）。
    // 外廊被真障碍堵住 ⇒ 这里返回 false（out->reason 给出原因），main 如实报 ARRIVED(2)；
    // **绝不静默改道、也绝不无视障碍硬走**。
    if (road == (uint8_t)ROUTE_ROAD_OUTER) {
        const int f_sid = out->start_zone_sid;
        const bool is_pair =
            ((f_sid == ROUTE_LOCK_FROM_SID && sid == ROUTE_LOCK_TO_SID) ||
             (f_sid == ROUTE_LOCK_TO_SID && sid == ROUTE_LOCK_FROM_SID));
        if (is_pair) {
            // 固定几何 = 外廊 L 形：起点 → (外廊中线 x, 起点 y) → (外廊中线 x, 目标 y) → 目标。
            // 两条有向腿共用同一组点的**集合**（顺序相反）⇒ 几何完全同一、方向相反。
            // 顺序由"起点 → 目标"自动决定，所以取点顺序按 y 方向排序，避免折返。
            // 拐点用**规范值**（不取实测起点），保证两条有向腿的折线点集完全一致：
            //   (外廊中线 x, 起点站 y) 与 (外廊中线 x, 目标站 y)。
            // 起点/终点本身仍用实际位姿（执行端从哪出发是事实）。
            const double vx = (double)ROUTE_LOCK_OUTER_X_MM;
            const double vy = (double)ROUTE_LOCK_OUTER_Y_MM;
            g_pLock.n = 0;
            rt_poly_add(&g_pLock, sx_p, sy_p);
            rt_poly_add(&g_pLock, vx, vy);      // 唯一拐点（固定常量）
            rt_poly_add(&g_pLock, gx_p, gy_p);
            {
                rt_poly_t tmp = g_pLock;
                g_pLock.n = 0;
                for (int i = 0; i < tmp.n; ++i) {
                    if (i > 0 &&
                        hypot(tmp.x[i] - tmp.x[i - 1], tmp.y[i] - tmp.y[i - 1]) < 1.0)
                        continue;
                    rt_poly_add(&g_pLock, tmp.x[i], tmp.y[i]);
                }
            }
            if (g_pLock.n < 2) { out->reason = 4; return false; }
            // **只锁几何、不锁策略**：把这个固定折线当成"唯一的折线来源"交给既有候选
            // 流水线（单腿 / 拆腿 / 先转后平移都照常尝试），于是：
            //   · 走廊几何恒定（不会跑到中间十字去）⇒ 滑移历程可比；
            //   · 规划器仍保留全部可行性手段（同一折线不同拆法/窗口），不会因为
            //     "只许单腿"而误报不可行（实测 5→4 单腿会撞 G1 |dκ/ds|）。
            // 扫掠/可行性复核完全照旧；全都不行 ⇒ 如实返回不可行，绝不改道。
            // **注意**：外圈/中间十字的自由选路必须整体禁用，否则障碍一出现规划器就会
            // 绕回内廊（实测 obs(275,1600) 时退回 3 腿经 (1200,1200)），专线就白设了。
            // 关掉 g_pRing/have_ring + 跳过"绕到 S 区"与"贴边进站"等自由骨架，
            // 只在这条折线上做拆腿/窗口等**形态**选择。
            g_pMain = g_pLock;
            g_pRaw = g_pLock;
            g_pRawRing = g_pLock;
            g_pRing = g_pLock;
            have_ring = false;
            g_measure_only = true;
            RT_TRACE("   [lock] 外廊专线几何 n=%d:", g_pLock.n);
            for (int i = 0; i < g_pLock.n; ++i)
                RT_TRACE(" (%.0f,%.0f)", g_pLock.x[i], g_pLock.y[i]);
            RT_TRACE("\n");
        }
    }

    // ① 单腿：整条主折线一条腿（转向窗自动落在 S 安全区；装不下就限速，时长体现在 est）
    if (!rt_cand_single(&g_try, &g_pMain, sx_p, sy_p, sh, gh, speed, obs, n_obs))
        rt_cand_reset(&g_try);
    RT_CONSIDER("single-main");

    // ①a2 原始 cell 链单腿（不 shortcut、不外圈加权）：需要转向时，shortcut 会把走廊
    //      斜切成贴墙直线（贴墙处 S 包络为负 ⇒ 整条路没有可转的窗口），而 cell 链沿
    //      cell 中心/门点走，中间那一段通常正好落在 S 宽区里 ⇒ 一条腿就能把转向做掉。
    //      用户事实（二维码朝南 90°）后 dock→qr 就是靠这条候选恢复单腿。
    if (fabs(dh) >= RT_ROT_MIN_DEG) {
        if (!rt_cand_single(&g_try, &g_pRaw, sx_p, sy_p, sh, gh, speed, obs, n_obs))
            rt_cand_reset(&g_try);
        RT_CONSIDER("single-rawcells");
        if (!rt_cand_single(&g_try, &g_pRawRing, sx_p, sy_p, sh, gh, speed, obs, n_obs))
            rt_cand_reset(&g_try);
        RT_CONSIDER("single-rawring");
    }

    // ①b 外圈优先单腿（路线把转向摊到 S 宽区，窗口够长就不用限速）
    // 测量专线：have_ring 已被置 false ⇒ 本段自然跳过（几何由专线钉死）。
    if (have_ring && fabs(dh) >= RT_ROT_MIN_DEG) {
        if (!rt_cand_single(&g_try, &g_pRing, sx_p, sy_p, sh, gh, speed, obs, n_obs))
            rt_cand_reset(&g_try);
        RT_CONSIDER("single-ring");
        RT_TRACE("   [ring] n=%d trace:", g_pRing.n);
        for (int i = 0; i < g_pRing.n; ++i) RT_TRACE(" (%.0f,%.0f)", g_pRing.x[i], g_pRing.y[i]);
        RT_TRACE("\n");
    }

    // ── 早停（性能，Lead 2026-10-26 要求 p95≤5ms）：前面的单腿族（主折线/原始 cell 链/外圈）
    //    已经给出"接近理论最短耗时"的可行解时，不再做昂贵的转向搜索与定航向拆腿。
    //    理论最短 = T 空间最短路距离/speed + 每腿停稳；容差 1.5×+0.6s 只为挡住"绕远路"解。
    bool early_ok = false;
    if (g_best.n_leg > 0 && g_distS[cg] != 0xFFFFu) {
        const double ideal = (double)g_distS[cg] / speed +
                             (double)g_best.n_leg * (double)MOVE_SETTLE_MS * 0.001;
        bool narrow = false;
        for (uint8_t i = 0; i < g_best.n_leg; ++i) {
            const rt_legsel_t *l = &g_best.leg[i];
            if (l->rot_w_pk_dps != 0.0 && l->win_s_min < (double)ROUTE_WIN_S_MIN_MM) narrow = true;
        }
        // 窄窗候选不早停：必须继续找合规（G8 ≥2mm）的绕行/多腿候选，哪怕稍慢
        if (!narrow && g_best.est <= ideal * 1.5 + 0.6) early_ok = true;
    }
    // ①c 边缘站点"贴边进站"单腿：先沿走廊到距边 >RT_ROT_HALF 的一点，再垂直接近站点。
    //    目的：贴边站点（raw y=180 等）的旋转窗口会被场地边界挤到 S 余量 <2mm；把旋转
    //    放在宽区走廊里（走廊内 45° 包络余量 ≥60mm），到站段只做已完成的航向平移。
    //    （只做上/下贴边：左/右贴边被方块夹住，横向走廊不安全，交给常规候选。）
    //    只在"当前最优候选存在 <2mm 窄窗旋转腿"时才试（常见场景不付这笔编译成本）。
    bool need_wide = false;
    for (uint8_t i = 0; i < g_best.n_leg; ++i) {
        const rt_legsel_t *l = &g_best.leg[i];
        if (l->rot_w_pk_dps != 0.0 && l->win_s_min < (double)ROUTE_WIN_S_MIN_MM) need_wide = true;
    }
    if (!g_measure_only && need_wide && fabs(dh) >= RT_ROT_MIN_DEG &&
        (gy < RT_ROT_HALF + RT_HALF + 60.0 || gy > RT_FIELD - (RT_ROT_HALF + RT_HALF + 60.0))) {
        const rt_poly_t *base = (g_pRing.n >= 2) ? &g_pRing
                              : ((g_pRaw.n >= 2) ? &g_pRaw : &g_pMain);
        if (base->n >= 2) {
            g_pElbow.n = 0;
            for (int i = 0; i + 1 < base->n; ++i) rt_poly_add(&g_pElbow, base->x[i], base->y[i]);
            // 末端斜切入站（约 45°）：最后一段直线 ≥ tail+60mm，避免"90° 直角紧贴末段"
            // 触发 G1（|dκ/ds|）否决；旋转在宽区走廊段完成，末段航向恒定 = 到站航向。
            const double ay = (gy < RT_ROT_HALF + RT_HALF + 60.0) ? (gy + RT_TAIL_MAX_MM + 5.0)
                                                                  : (gy - RT_TAIL_MAX_MM - 5.0);
            const double bx = (base->x[base->n - 2] < gx_p) ? (gx_p - 300.0) : (gx_p + 300.0);
            rt_poly_add(&g_pElbow, bx, ay);
            rt_poly_add(&g_pElbow, gx_p, gy_p);
            if (!rt_cand_single(&g_try, &g_pElbow, sx_p, sy_p, sh, gh, speed, obs, n_obs))
                rt_cand_reset(&g_try);
            RT_CONSIDER("single-elbow");
        }
    }

    // ② 需要转向：试"绕到 S 区再转"的多腿骨架（合并成 1/2/3 条腿都试，取最省时）
    // 测量专线：rt_find_rot 会自己找旋转点另造折线（= 换路），所以专线下**不找新折线**；
    // 但仍允许在这条专线折线上**拆腿**（5→4 的 90° 转角单腿会撞 G1 |dκ/ds|，
    // AUTO 靠拆腿解决；专线必须保留同样的形态手段，否则会误报不可行）。
    // 专线形态补充：单腿已成功的折线不再拆（拆腿只是备选形态，不能覆盖更好的解）。
    // 只有当目前还没有任何可行候选时才试拆腿——5→4 的 90° 转角在单腿下可能撞 G1，
    // 这时才需要"在拐点切腿"。
    if (g_measure_only && fabs(dh) >= RT_ROT_MIN_DEG && g_best.n_leg == 0) {
        if (!rt_emit_fixed(&g_try, &g_pMain, sx_p, sy_p, sh, speed, obs, n_obs) ||
            g_try.n_leg == 0)
            rt_cand_reset(&g_try);
        RT_CONSIDER("measure-fixed");
    }
    if (!g_measure_only && !early_ok && fabs(dh) >= RT_ROT_MIN_DEG) {
        if (rt_find_rot(sx_p, sy_p, gx_p, gy_p, dh, gh, speed, obs, n_obs, cs, cg)) {
            RT_TRACE("   [rot] R=(%.0f,%.0f) R2=(%.0f,%.0f) pA=%d pB=%d\n",
                     g_Rx, g_Ry, g_R2x, g_R2y, g_pA.n, g_pB.n);
            if (!rt_cand_detour(&g_try, sx_p, sy_p, sh, gh, speed, obs, n_obs))
                rt_cand_reset(&g_try);
            RT_CONSIDER("detour-single");
            if (!rt_cand_rot_then_fixed(&g_try, sx_p, sy_p, sh, gh, speed, obs, n_obs))
                rt_cand_reset(&g_try);
            RT_CONSIDER("rot-then-fixed");
            if (!rt_cand_fixed_then_rot(&g_try, sx_p, sy_p, sh, gh, speed, obs, n_obs))
                rt_cand_reset(&g_try);
            RT_CONSIDER("fixed-then-rot");
            if (!rt_cand_three(&g_try, sx_p, sy_p, sh, gh, speed, obs, n_obs))
                rt_cand_reset(&g_try);
            RT_CONSIDER("three-legs");
        } else {
            reason_if_none = 6;
            RT_TRACE("   [--] find_rot\n");
        }
    }

    // ③ 定航向拆腿（不需要转向时；作为单腿的更省时替代也参与择优）
    // 专线下仍允许（它只拆 g_pMain 即专线折线，不改几何）。
    if (!early_ok && fabs(dh) < RT_ROT_MIN_DEG) {
        if (!(rt_emit_fixed(&g_try, &g_pMain, sx_p, sy_p, sh, speed, obs, n_obs)
              && g_try.n_leg > 0))
            rt_cand_reset(&g_try);
        RT_CONSIDER("fixed-main");
    }
#undef RT_CONSIDER

    if (g_best.n_leg == 0) { out->reason = reason_if_none; return false; }

    // ── 腿合并后处理：把能合并的相邻腿并成一条（少一次停走；含少量耗时容差）
    rt_merge_pass(&g_best, sx_p, sy_p, sh, speed, obs, n_obs);

    // ── 起点可行化腿（A→P，2 点纯平移，计划第一条腿）────────────────────────
    // 为什么必须有这一条：执行端 Chassis_RunPathTo 的腿起点 = 当前 Map 位姿 A，而主折线按
    // 规划起点 P 生成；若只把 A→P 当"隐性偏差"，这段就没有任何扫掠覆盖（Lead 审阅安全洞）。
    // 显式成腿后，它的扫掠按统一规则：**实体障碍全区严格**；场地边界只在采样点位于声明区内
    // 时 floor 到 0（rt_leg_sweep 的 zone_leg 口径）。end_h = A 的航向（纯平移，不转向）。
    if (out->start_legalize_mm >= 3.0f) {   // 0<d<3mm 的小位移不加退化腿（吸收到执行端起点）
        if (g_best.n_leg >= ROUTE_MAX_LEG) { out->reason = 4; return false; }
        chassis_wp_t wp[2];
        wp[0].x_mm = (float)(0.5 * (sx + sx_p));
        wp[0].y_mm = (float)(0.5 * (sy + sy_p));
        wp[1].x_mm = (float)sx_p;
        wp[1].y_mm = (float)sy_p;
        rt_legsel_t sel;
        if (!rt_make_leg(&sel, wp, 2, sx, sy, sh, sh, 0.0, 0.0, 1.0, speed,
                         obs, n_obs, -RT_EPS_MM)) {
            out->reason = 2;      // A→P 段扫掠不过（如起点自身已侵入实体障碍）⇒ 如实拒绝
            return false;
        }
        for (int k = (int)g_best.n_leg; k > 0; --k) g_best.leg[k] = g_best.leg[k - 1];
        g_best.leg[0] = sel;
        ++g_best.n_leg;
        head_est = sel.dur_s + (double)MOVE_SETTLE_MS * 0.001;
        if (sel.margin_mm < g_best.mmin) g_best.mmin = sel.margin_mm;
    }

    // ── 终点位置自检：末点必须已到达规划目标（站点或软余量内的 P），末航向 = 到站航向
    {
        const rt_legsel_t *last = &g_best.leg[g_best.n_leg - 1];
        const chassis_wp_t *lp = &last->wp[last->n_wp - 1];
        if (hypot((double)lp->x_mm - gx_p, (double)lp->y_mm - gy_p) > 1.0) {
            RT_TRACE("   [rej] end pos (%.1f,%.1f) != (%.1f,%.1f)\n",
                     (double)lp->x_mm, (double)lp->y_mm, gx_p, gy_p);
            out->reason = 4;
            return false;
        }
        if (!goal_soft && fabs(rt_wrap180((double)last->end_h_deg - gh)) > 0.5) {
            RT_TRACE("   [rej] end_h %.1f != gh %.1f (n_leg=%u)\n",
                     (double)last->end_h_deg, gh, (unsigned)g_best.n_leg);
            out->reason = 4;
            return false;
        }
    }

    // ── 落地
    out->n_leg = g_best.n_leg;
    double len = 0.0;
    for (uint8_t k = 0; k < g_best.n_leg; ++k) {
        const rt_legsel_t *src = &g_best.leg[k];
        route_leg_t *dst = &out->leg[k];
        memset(dst, 0, sizeof(*dst));
        dst->n_wp = src->n_wp;
        for (uint8_t j = 0; j < src->n_wp; ++j) dst->wp[j] = src->wp[j];
        dst->speed_mm_s = (uint16_t)(src->speed_mm_s + 0.5);
        dst->end_h_deg = src->end_h_deg;
        dst->w0 = src->w0;
        dst->w1 = src->w1;
        dst->tail_mm = src->tail_mm;
        dst->wheel_acc_ratio = (float)src->wheel_acc_ratio;
        dst->rot_w_pk_dps = (float)src->rot_w_pk_dps;
        dst->win_s_min_mm = (float)src->win_s_min;
        dst->win_len_mm = (float)src->win_len_mm;
        len += src->len_mm;
    }
    // d≥3mm 的起点可行化位移已由首条 A→P 腿计入 len；0<d<3mm 的小位移没有独立腿，
    // 但执行端从 A 到首腿起点仍要走这段，因此在此补偿长度。
    if (out->start_legalize_mm > 0.0f && out->start_legalize_mm < 3.0f)
        len += (double)out->start_legalize_mm;
    if (goal_soft) len += hypot(gx - gx_p, gy - gy_p);
    out->est_s = (float)(g_best.est + head_est + tail_est);
    out->est_len_mm = (float)len;
    out->min_margin_mm = (g_best.mmin > 1.0e29) ? 0.0f : (float)g_best.mmin;
    out->feasible = true;
    out->reason = 0;
    return true;
}

bool Chassis_Route_Plan(uint8_t station_id, float sx_mm, float sy_mm, float sh_deg,
                        const route_obst_t *obs, uint8_t n_obs,
                        uint16_t speed_mm_s, route_plan_t *out) {
    return Chassis_Route_PlanWithOffset(station_id, sx_mm, sy_mm, sh_deg, obs, n_obs,
                                        speed_mm_s, 0.0f, 0.0f, out);
}

bool Chassis_Route_PlanWithOffset(uint8_t station_id, float sx_mm, float sy_mm, float sh_deg,
                                  const route_obst_t *obs, uint8_t n_obs,
                                  uint16_t speed_mm_s, float goal_dx_mm, float goal_dy_mm,
                                  route_plan_t *out) {
    return Chassis_Route_PlanEx(station_id, sx_mm, sy_mm, sh_deg, obs, n_obs, speed_mm_s,
                                goal_dx_mm, goal_dy_mm, (uint8_t)ROUTE_ROAD_AUTO, out);
}

// 目标点补偿与路线都是**显式入参**：Plan* 保持纯函数（同样入参 ⇒ 同样输出），
// 不依赖任何"上次设置"的静态状态，也就不会被调用顺序影响。
bool Chassis_Route_PlanEx(uint8_t station_id, float sx_mm, float sy_mm, float sh_deg,
                          const route_obst_t *obs, uint8_t n_obs, uint16_t speed_mm_s,
                          float goal_dx_mm, float goal_dy_mm, uint8_t road,
                          route_plan_t *out) {
    if (!out) return false;
    memset(out, 0, sizeof(*out));
    out->reason = 1;
    out->goal_offset_applied = 1;  // 默认"补偿已生效"；软钳挪动过大时由 rt_ts_plan 置 0
    out->start_zone_sid = 0xFF;   // 0 也是合法站点号：默认必须先置"无关联"
    if (station_id >= (uint8_t)ROUTE_ST_COUNT) { out->reason = 3; return false; }
    if (!isfinite(sx_mm) || !isfinite(sy_mm) || !isfinite(sh_deg)) { out->reason = 2; return false; }
    if (sx_mm < 0.0f || sx_mm > ROUTE_FIELD_MM || sy_mm < 0.0f || sy_mm > ROUTE_FIELD_MM) {
        out->reason = 2;
        return false;
    }
    if (!obs) n_obs = 0;
    const double speed = (speed_mm_s > 0) ? (double)speed_mm_s
                                          : (double)PATH_SPEED_DEFAULT_MM_S;
    const route_station_t *st = &RT_ST[station_id];
    // 已在站内且航向已对：没有腿（main 直接回 ARRIVED，不空跑）
    if (hypot((double)sx_mm - (double)st->x_mm, (double)sy_mm - (double)st->y_mm)
            <= (double)ROUTE_STATION_OK_MM
        && fabs((double)Chassis_Path_Wrap180((float)((double)sh_deg - (double)st->heading_deg))) <= 5.0) {
        out->feasible = true;
        out->reason = 0;
        out->min_margin_mm = (float)rt_margin((double)sx_mm, (double)sy_mm, (double)sh_deg,
                                              obs, n_obs);
        // 诊断量同样填写（"已在站内"= 偏移处于站点声明区内的正常情形，便于台架观察）
        out->start_zone_sid = station_id;
        out->start_dx_mm = sx_mm - st->x_mm;
        out->start_dy_mm = sy_mm - st->y_mm;
        out->start_dh_deg = (float)Chassis_Path_Wrap180((float)((double)sh_deg - (double)st->heading_deg));
        out->start_in_zone = (fabsf(out->start_dx_mm) <= ROUTE_ST_ZONE_MM &&
                              fabsf(out->start_dy_mm) <= ROUTE_ST_ZONE_MM &&
                              fabsf(out->start_dh_deg) <= ROUTE_ST_ZONE_DEG) ? 1 : 0;
        out->start_legalize_mm = 0.0f;
        out->start_plan_x_mm = sx_mm;
        out->start_plan_y_mm = sy_mm;
        out->goal_offset_applied = 1;   // 无腿可规划：不存在"补偿未生效"的问题
        out->goal_offset_shift_mm = 0.0f;
        return true;
    }
    const double gdx = isfinite(goal_dx_mm) ? (double)goal_dx_mm : 0.0;
    const double gdy = isfinite(goal_dy_mm) ? (double)goal_dy_mm : 0.0;
    return rt_ts_plan(station_id, (double)sx_mm, (double)sy_mm, (double)sh_deg,
                      speed, obs, n_obs, gdx, gdy, road, out);
}

bool Chassis_Route_Station(uint8_t station_id, route_station_t *out) {
    if (station_id >= (uint8_t)ROUTE_ST_COUNT || !out) return false;
    *out = RT_ST[station_id];
    return true;
}

// 站点声明区：停靠点 ± RT_ZONE 的轴对齐方形（= 车体停靠时占据的 300×300 区域）。
// 为什么是"方形±车半宽"而不是可调参数：到站残差超过半个车体就不算停在站点上（取放/扫码不成立），
// 那是任务层/视觉的事；规划器只在这个声明区内接受起始状态。依据见 STATION_OFFSET_PLAN.md §七。
bool Chassis_Route_StationZone(uint8_t station_id, route_zone_t *out) {
    if (station_id >= (uint8_t)ROUTE_ST_COUNT || !out) return false;
    out->x0_mm = (float)((double)RT_ST[station_id].x_mm - RT_ZONE);
    out->y0_mm = (float)((double)RT_ST[station_id].y_mm - RT_ZONE);
    out->x1_mm = (float)((double)RT_ST[station_id].x_mm + RT_ZONE);
    out->y1_mm = (float)((double)RT_ST[station_id].y_mm + RT_ZONE);
    return true;
}
