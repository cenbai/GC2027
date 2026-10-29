// Chassis_Route.cpp — 站间具体路径（Avoid 通道 + 站对模板为唯一路来源；本层生成腿级可执行性）
//
// 三层边界（用户 2026-10-28 定案）：
//   Avoid：可通行区域/通道（骨架+半宽）→ 只回答"哪些空间可通行"；
//   **Route（本模块）**：在唯一一条模板折线（90° 通道解 / 180° 站端 pivot）上生成**唯一一套**
//     折线腿，并把执行必需量一次算准：转向窗口 w0/w1、末段 tail、到站跟踪限速 speed_eff、
//     G1/轮加速度否决、真实扫掠预筛、相邻腿合并；不选路、不绕行、无候选评分。
//   Path：逐腿**最终裁定**（RouteTask 用 Chassis_Path_CompileLegToW 显式窗口/tail/speed 编译，
//     Path 用自己的 pth_sweep（静态块边朝向 25mm / 十字侧 0）给最终结论；本层预筛不替代它）。
// 路来源（C，2026-10-28 批准）：90° = 预计算通道模板；180°（原料<->粗加工）= 站端 pivot
//   （站端转向段 + x=1200 直行）。转向只允许落在该折线「45° 包络安全且不在中央十字通行区」
//   的连续弧长窗内；窗口/tail 搜索只发生在**同一条几何折线**上（rt_try_single）。
// 禁止：T/S 双空间/cell 图/Dijkstra/节点图/候选框架（rt_cand_*/评分/detour/three）；
//   运行时安全网/重试/超时。纯逻辑：无堆、无 STL、无动态内存、无状态机；不可行如实返回 false。
// 腿集择优（F1，2026-10-28 批准）：**只在同一条唯一折线的两种切分之间**择优——① 整条单腿 /
//   ②③ 模板内点切分腿集，各自先过 Path 最终编译（CompileLegToW + 扫掠余量 ≥ −RT_EPS_MM），
//   再按 Path 编译总时长取优（容差 RT_MERGE_TOL_S）。**不是候选选路**：不生成不同路径、
//   不评分、不绕行，Route 仍只产出一条折线；速度/窗口/tail/几何与安全判据一字未改。
//   实现在 §7b（rt_legset_path_compile / rt_legset_submit）与 §8 的选腿段落。
// 坐标/单位：场地系 x 右（正东）、y 下（正南），原点左上，2400×2400mm；mm / deg。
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
// relax 允许的最大"转角增量"（S1）：内点松弛只许微调转向角，不许把顺拐/直角改成折返。
static const double RT_RELAX_TURN_ADD_MAX = 90.0;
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
// 声明区起点接受状态：只有"最近站点在声明区内且标称点可发车"时才允许起点可行化。
static bool g_zone_ok = false;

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
// has_ring：4/5（粗加工/暂存）有三环真值 ⇒ 到站锚定；其余站无可纠的真值，只走不纠。
static const route_station_t RT_ST[ROUTE_ST_COUNT] = {
    {2250.0f,  150.0f, 180.0f, 0},   // 0 启停区1
    {2250.0f, 2250.0f, 180.0f, 0},   // 1 启停区2
    {2050.0f, 1200.0f,  90.0f, 0},   // 2 二维码（朝南；用户事实 2026-10-28：车心到站位）
    {1200.0f,  350.0f, 180.0f, 0},   // 3 原料区（与 planner GRID 节点 2,0 同值）
    {1200.0f, 2050.0f,   0.0f, 1},   // 4 粗加工（用户事实：区在 (1200,2050)）
    { 350.0f, 1200.0f,  90.0f, 1},   // 5 暂存区（用户事实：区在 (350,1200)）
};

static double rt_snap(double v) { return floor(v * 1.0e6 + 0.5) / 1.0e6; }

static double rt_wrap180(double d) {
    while (d > 180.0) d -= 360.0;
    while (d <= -180.0) d += 360.0;
    return d;
}

// ─────────────────────────────────────────────────────────────────────────
// 1) 余量（唯一判据；两类障碍两套公式，混用会算错）
//    场边界 = 车在框内 ⇒ 到四墙距离 − 半宽；
//    静态块 = 车在框外 ⇒ 车体方框与矩形的有符号距离。
//    雷达点不在本层（用户架构裁决：雷达只由 Avoid 消费，Route/Path 只判静态几何）。
// ─────────────────────────────────────────────────────────────────────────
static bool rt_ok(double margin) { return margin >= -RT_EPS_MM; }

// 包络半宽：车体 300×300 在航向 θ 下的轴对齐包络（cardinal ⇒ 150；45° ⇒ 212.13）。
static double rt_half_at(double h_deg) {
    const double a = h_deg * RT_DEG2RAD;
    return rt_snap(RT_HALF * (fabs(cos(a)) + fabs(sin(a))));
}

// 余量（Route 预筛口径）：实体障碍 = 四个静态方块；**场地边界不是实体障碍**
// （用户 2026-10-27 裁决），不参与 Route 预筛；最终由 Path 的逐拍 OBB 扫掠裁定。
static double rt_margin_oh(double x, double y, double hw) {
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
    return rt_snap(m);
}

static double rt_margin(double x, double y, double h_deg) {
    return rt_margin_oh(x, y, rt_half_at(h_deg));
}

// 定航向直线段的扫掠余量（纯平移腿、cell 边、入位段）。5mm 采样；上限 512 点
// 是为了 2400mm 级长段仍保持 ~5mm 采样。
static double rt_seg_margin(double ax, double ay, double bx, double by, double h_deg) {
    const double dx = bx - ax, dy = by - ay;
    const double len = sqrt(dx * dx + dy * dy);
    int n = 1;
    if (len > 0.0) { n = (int)(len / 5.0) + 1; if (n > 512) n = 512; }
    double m = 1.0e30;
    for (int s = 0; s <= n; ++s) {
        const double t = (double)s / (double)n;
        const double d = rt_margin(ax + dx * t, ay + dy * t, h_deg);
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

// ─────────────────────────────────────────────────────────────────────────
// 2) T/S 空间的矩形分解（临界线围成的 cell 图）
//    障碍全轴对齐 ⇒ 自由集的边界只可能落在这些临界线上 ⇒ 该集合保持连通性，
// ── 折线缓冲（静态；唯一路折线 ≤96 点）──
#define RT_MAXP    96
#define RT_MAXSAMP 2400
typedef struct { double x[RT_MAXP], y[RT_MAXP]; int n; } rt_poly_t;
// 探针采样附加量（旋转窗搜索/十字区裁窗用）
static float   g_sx[RT_MAXSAMP], g_sy[RT_MAXSAMP];
static uint8_t g_scross[RT_MAXSAMP];
// 旋转窗判据（与 Path 的 StaticRotMargin 同口径：45° 包络对静态块；不含场地边界）。
// 窗口只决定"哪里可以转"，不决定走哪条路。
static double rt_rot_margin45(double x, double y) {
    return rt_snap((double)Chassis_Path_StaticRotMargin((float)x, (float)y));
}

// 静态判据预筛（定义见 §6；rt_make_leg 需要前向引用）
static bool rt_leg_static_ok(const chassis_path_t *plan, float sx, float sy, float *min_clear);

static void rt_poly_add(rt_poly_t *p, double x, double y) {
    if (p->n > 0 && hypot(p->x[p->n - 1] - x, p->y[p->n - 1] - y) < 0.6) return;
    if (p->n >= RT_MAXP) return;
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

static bool rt_t_seg_ok(double ax, double ay, double bx, double by);

// 内点转角（deg，带符号）：入向 v1 = p[i-1]→p[i]，出向 v2 = p[i]→p[i+1]（wrap 到 ±180）。
static double rt_turn_deg(double ax, double ay, double bx, double by) {
    if (!(fabs(ax) + fabs(ay) > 1.0e-9) || !(fabs(bx) + fabs(by) > 1.0e-9)) return 0.0;
    return rt_wrap180((atan2(by, bx) - atan2(ay, ax)) * RT_RAD2DEG);
}

// 折线顶点松弛：把靠近"车道中心线"（场地固定骨架 x/y = 275/1200/2125，T 空间净余 50mm）
// 的转角点吸附上去。为什么值得做：路径层对角点做内切圆角（90° 每侧切 ~150mm 切线、向内
// 切 ~30mm），若角点本来就贴在 T 边界（余量 0）就会被切穿；吸附到车道中心后余量 50mm，
// 切角后仍有余量 ⇒ 这条腿就能整段走完（单腿化），不必再拆腿停车。
static void rt_poly_relax(rt_poly_t *p) {
    static const double LANE[3] = {275.0, 1200.0, 2125.0};
    if (!p || p->n < 3) return;
    for (int i = 1; i + 1 < p->n; ++i) {
        const double ox = p->x[i], oy = p->y[i];
        double best_m = rt_margin(ox, oy, 0.0);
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
            // ── relax 否决（S1，2026-10-28 Lead 裁决）──
            // 松弛只为"给 45° 包络让出宽度"，**不得改变折线的转向类别**：
            //   ① 不许造出折返尖点：|Δψ_新| > CHASSIS_PATH_TURN_MAX_DEG(179.5°) ⇒ 否决
            //      （Path 对 |转角|>179.5° 的折返按退化输入拒绝，整条切分规则随之全死）；
            //   ② 不许把"顺拐/直角"改成"折返"：|Δψ_新| > |Δψ_旧| + RT_RELAX_TURN_ADD_MAX(90°) ⇒ 否决。
            //      （180° 站端 pivot：模板内点 (1200,500) 在 y 向车道中心上被判"余量 50→134.6 更宽"，
            //       实际被吸到 (1200,275)：折线先向北再折返向南，内点 Δψ 由 ~0.2° 变成 ~177°，
            //       rule② 死 ⇒ 掉到 rule③ 把 180° 摊到 1550mm 长腿（130mm/s、14.19s）。S1 在此拦下。）
            // 为什么不用"折线不许变长"当判据（Lead 原提议 ②）：QR→原料的**合法**松弛也变长
            //   102mm（1753.7→1856.1），而正是它把可用旋转窗从 421mm 拓到 794mm —— 不松弛时
            //   那条单腿会被 Path 直接否决。长度不是病灶，"折返"才是，故按转向类别否决。
            {
                const double turn_o = rt_turn_deg(ox - p->x[i - 1], oy - p->y[i - 1],
                                                  p->x[i + 1] - ox, p->y[i + 1] - oy);
                const double turn_n = rt_turn_deg(nx - p->x[i - 1], ny - p->y[i - 1],
                                                  p->x[i + 1] - nx, p->y[i + 1] - ny);
                if (fabs(turn_n) > (double)CHASSIS_PATH_TURN_MAX_DEG) continue;
                if (fabs(turn_n) > fabs(turn_o) + RT_RELAX_TURN_ADD_MAX) continue;
            }
            if (!rt_ok(rt_margin(nx, ny, 0.0))) continue;
            if (!rt_t_seg_ok(p->x[i-1], p->y[i-1], nx, ny)) continue;
            if (!rt_t_seg_ok(nx, ny, p->x[i+1], p->y[i+1])) continue;
            const double m = rt_margin(nx, ny, 0.0);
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
static bool rt_t_seg_ok(double ax, double ay, double bx, double by) {
    return rt_ok(rt_seg_margin(ax, ay, bx, by, 0.0));
}
// ─────────────────────────────────────────────────────────────────────────
// 3) 腿级可执行性：Stage 层（rt_make_leg）只做 Path 公开口径的静态预筛；
//    真实逐拍 OBB 扫掠由 RouteTask 的 Chassis_Path_CompileLegToW 最终裁定。
// ─────────────────────────────────────────────────────────────────────────
// ── 一条候选腿（编译并复核通过的腿）─────────────────────────────────────
typedef struct {
    uint8_t      n_wp;
    chassis_wp_t wp[CHASSIS_PATH_MAX_WP];
    float        end_h_deg;
    float        w0, w1, tail_mm;
    double       dur_s;     // 真实 Chassis_Path_Duration
    double       margin_mm; // 真实扫掠最小余量
    double       min_static_mm;  // 静态判据（Path 边朝向 25mm 口径）最小余量（预筛诊断）
    double       len_mm;
    double       wheel_acc_ratio;  // 轮加速度需求/上限（path 层给；≤1 = 不触发逆解限幅）
    double       speed_mm_s;       // 实际采用的该腿速度上限（到站腿跟踪约束可能下调）
    double       rot_w_pk_dps;     // 旋转 ω 峰值（有符号；到站腿跟踪约束诊断）
    double       win_s_min;        // 旋转窗口 45° 包络最小余量 mm（G8 口径）
    double       win_len_mm;       // 旋转窗口弧长 mm（w0/w1 之间）
    uint8_t      pure_turn;        // 1 = 站端原地转腿（位移 0；不进腿合并，win_len 无意义）
    uint8_t      golden;           // 1 = 来自 RT_GOLDEN（实测钉死参数；不进 F1 取优/不进腿合并）
} rt_legsel_t;

typedef struct {
    uint8_t     n_leg;
    rt_legsel_t leg[ROUTE_MAX_LEG];
    double      est;       // 逐腿时长 + MOVE_SETTLE_MS（与执行端一致）
    double      mmin;
} rt_legset_t;

static chassis_path_t g_cp;           // 编译暂存（BuildToW 目标）
static chassis_path_t g_probe;        // 探针计划（不转向，用于取几何/速度剖面）

static float   g_sarc[RT_MAXSAMP];    // 探针采样点累计弧长
static float   g_smar[RT_MAXSAMP];    // 探针采样点 45° 包络余量（mm，S 空间；选窗用）
static uint8_t g_sok[RT_MAXSAMP];     // 探针采样点 45° 包络余量 ≥ 0（S 安全）
static int     g_ns;                  // 采样点数
static double  g_dts;                 // 采样间隔 s
static double  g_L;                   // 整腿弧长 mm

static void rt_legset_reset(rt_legset_t *c) {
    memset(c, 0, sizeof(*c));
    c->mmin = 1.0e30;
}
static void rt_legset_add(rt_legset_t *c, const rt_legsel_t *sel) {
    if (c->n_leg >= ROUTE_MAX_LEG) return;
    c->leg[c->n_leg++] = *sel;
    c->est += sel->dur_s + (double)MOVE_SETTLE_MS * 0.001;
    if (sel->margin_mm < c->mmin) c->mmin = sel->margin_mm;
}
static void rt_legset_recalc(rt_legset_t *c) {
    c->est = 0.0;
    c->mmin = 1.0e30;
    for (uint8_t k = 0; k < c->n_leg; ++k) {
        c->est += c->leg[k].dur_s + (double)MOVE_SETTLE_MS * 0.001;
        if (c->leg[k].margin_mm < c->mmin) c->mmin = c->leg[k].margin_mm;
    }
}

// 本命令的到站点：腿末点落在该点上 ⇒ 该腿是到站腿（满足航向跟踪约束
// ω_pk ≤ PATH_ROT_W_TRACK_MAX_DPS）；由 rt_plan_core 在开规划前设置。
static double g_arr_x = 1.0e30, g_arr_y = 1.0e30;

static int g_rt_why = 0;   // 调试用：腿编译失败原因码
static int g_rt_stage = 0; // 调试用：单腿尝试的失败阶段
static double g_rt_m = 0.0;

static bool rt_make_leg(rt_legsel_t *sel, const chassis_wp_t *wp, uint8_t n,
                        double sx, double sy, double sh, double end_h,
                        double tail_mm, double w0, double w1, double speed,
                        double tol_mm) {
    if (n < 2 || n > CHASSIS_PATH_MAX_WP) { g_rt_why = 1; return false; }
    (void)tol_mm;   // 真实扫掠/容差由 Path CompileLegToW 最终裁定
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
    float static_clear = 0.0f;
    if (!rt_leg_static_ok(&g_cp, (float)sx, (float)sy, &static_clear)) {
        g_rt_why = 4; g_rt_m = (double)static_clear; return false;
    }
    // 末点/末航向/真实 OBB 扫掠的最终裁定在 RouteTask 的 Chassis_Path_CompileLegToW（Path 层）。

    sel->n_wp = n;
    for (uint8_t k = 0; k < n; ++k) sel->wp[k] = wp[k];
    sel->end_h_deg = (float)end_h;
    sel->w0 = (float)w0;
    sel->w1 = (float)w1;
    sel->tail_mm = (float)tail_mm;
    sel->dur_s = dur;
    sel->margin_mm = (double)static_clear;   // 预筛口径（Path 边朝向 25mm）
    sel->min_static_mm = (double)static_clear;
    sel->wheel_acc_ratio = (double)g_cp.wheel_acc_ratio;
    sel->speed_mm_s = speed_eff;
    sel->rot_w_pk_dps = (double)g_cp.rot_w_pk_dps;
    sel->win_s_min = 0.0;
    sel->win_len_mm = 0.0;
    sel->pure_turn = 0u;
    sel->golden = 0u;
    double L = hypot((double)wp[0].x_mm - sx, (double)wp[0].y_mm - sy);
    for (uint8_t k = 1; k < n; ++k)
        L += hypot((double)wp[k].x_mm - (double)wp[k - 1].x_mm,
                   (double)wp[k].y_mm - (double)wp[k - 1].y_mm);
    sel->len_mm = L;
    return true;
}

// ── B（Lead 2026-10-28）：180° 站端 pivot 的**原地转腿**（位移 0，航向交给 Path 的时间域剖面）──
// 为什么：原 pivot 腿"边走边转 152mm"，转完正好把 45° 包络压到禁行区边界（余量仅 7.2mm）；
//   站心实测 45° 余量 41.8mm（x=1200,y=348 探针），原地转完再满速直行 ⇒ 更安全也更快。
// 硬约束一个不放宽：站心必须"45° 包络余量 ≥ ROUTE_WIN_S_MIN_MM(2mm)"**且**不在中央十字通行区
//   （这条判据就是"能不能原地转"的安全裁定：站心不动、航向转 180°，45° 包络是扫过的最大包络）。
// 本腿**不经 Path 编译**：route_leg_t.pure_turn 显式标志直达执行端，main 调 Chassis_TurnTo(end_h)
//   （实机验证过的阻塞转向动作）；时长用解析口径 Chassis_Path_RotDurDegAt(dh, PATH_ROT_W_TURN_TARGET_DPS)
//   （与 Path 的旋转时长同源），供腿集择优（F1）与 [R] 诊断。
// 返回 false = 这条腿不适合原地转（角度不接近 180° / 站心转身空间不够 / 在十字内）。
static bool rt_make_turn_leg(rt_legsel_t *sel, double sx, double sy, double sh, double gh,
                             double speed) {
    const double dh_s = rt_wrap180(gh - sh);
    const double dh = fabs(dh_s);
    if (!(dh >= (double)CHASSIS_PATH_TURN_MAX_DEG)) { g_rt_why = 10; return false; }
    // 硬约束只有一条：十字通行区内禁止任何航向变化（用户 2026-10-27 裁决）。
    // 45° 包络余量只作诊断上报（站心原地转的真实安全性由 Path 的逐拍 OBB 扫掠裁定）。
    const double rot_m = (double)Chassis_Path_StaticRotMargin((float)sx, (float)sy);
    if (Chassis_Path_InCrossZone((float)sx, (float)sy)) { g_rt_why = 12; return false; }
    const float dur = Chassis_Path_RotDurDegAt((float)dh, PATH_ROT_W_TURN_TARGET_DPS);
    if (!(dur > 0.0f)) { g_rt_why = 13; return false; }
    sel->n_wp = 2;
    sel->wp[0].x_mm = (float)sx;
    sel->wp[0].y_mm = (float)sy;
    sel->wp[1].x_mm = (float)sx;
    sel->wp[1].y_mm = (float)sy;
    sel->end_h_deg = (float)gh;
    sel->w0 = 0.0f;
    sel->w1 = 1.0f;
    sel->tail_mm = 0.0f;
    sel->dur_s = (double)dur;
    sel->margin_mm = rot_m;
    sel->min_static_mm = rot_m;
    sel->wheel_acc_ratio = (double)PATH_W_DOT_TARGET * RT_DEG2RAD *
                           (double)PATH_WHEEL_LEVER_MM / (double)PATH_WHEEL_ACC_MM_S2;
    sel->speed_mm_s = speed;   // 纯转向腿不使用平移速度（执行端 TurnTo 由航向环驱动）；保留请求值供诊断
    // 诊断用 ω 峰值（梯形反解；真值以 Path 回报为准）
    const double w_dot = (double)PATH_W_DOT_TARGET;
    const double disc = (double)dur * (double)dur - 4.0 * dh / w_dot;
    const double wpk = (disc > 0.0) ? (0.5 * w_dot * ((double)dur - sqrt(disc)))
                                    : (dh / (double)dur);
    sel->rot_w_pk_dps = (dh_s >= 0.0) ? wpk : -wpk;
    sel->win_s_min = rot_m;
    sel->win_len_mm = 0.0;
    sel->len_mm = 0.0;
    sel->pure_turn = 1u;
    return true;
}

// ── 探针采样：用"不转向"计划（end_h = sh）取几何/速度剖面 —— 几何与航向窗口无关
static bool rt_probe(const chassis_wp_t *wp, uint8_t n, double sx, double sy, double sh,
                     double speed, double *out_total) {
    if (!Chassis_Path_BuildToW(&g_probe, wp, n, (float)speed, (float)sx, (float)sy,
                               (float)sh, (float)sh, 0.0f, 0.0f, 1.0f)) return false;
    const double total = (double)Chassis_Path_Duration(&g_probe);
    if (!(total > 0.0)) return false;
    int ns = (int)(total / 0.006) + 2;   // 6ms 采样：预筛足够；最终由 Path 复核
    if (ns > RT_MAXSAMP) ns = RT_MAXSAMP;
    if (ns < 8) ns = 8;
    const double dt = total / (double)(ns - 1);
    double x = sx, y = sy, s = 0.0;
    for (int i = 0; i < ns; ++i) {
        chassis_path_out_t o;
        Chassis_Path_At(&g_probe, (float)((double)i * dt), &o);
        g_sarc[i] = (float)s;
        {
            const double sm = rt_rot_margin45(x, y);
            g_smar[i] = (float)sm;   // 45° 最坏姿态包络余量：**只作诊断**（win_s_min），不否决
            // 窗口合法性的唯一否决 = 中央十字通行区（用户 2026-10-27 裁决）；
            // 45° 最坏姿态包络不再否决窗口（用户 2026-10-28 裁决：那种预检比最终裁定严得多，
            // 会把合法解否掉，实测 ROUGH→TEMP 只有拐角点能过 +3.25mm ⇒ 窗口被挤成一点、ω 拉高）。
            // 真实碰撞一律由 Chassis_Path 的 pth_sweep（真实逐拍 OBB，按真实航向）裁定。
            g_sok[i] = 1u;
            g_sx[i] = (float)x;
            g_sy[i] = (float)y;
            g_scross[i] = Chassis_Path_InCrossZone((float)x, (float)y) ? 1u : 0u;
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

// ── 在探针轨迹上找窗口（10.26 口径）：① 45° 余量全程 ≥ROUTE_WIN_S_MIN_MM 的**最长连续段**，
//    ② 兜底整段"非十字"连续区间。45° 余量只作**排序偏好/诊断**，不作否决（用户 2026-10-28 裁决）；
//    真实碰撞由 Chassis_Path 的 pth_sweep（真实逐拍 OBB，按真实航向）最终裁定。
//    十字通行区仍是硬约束：窗口一律由"非十字连续段"生成、天然被十字边界切断。
static int rt_find_windows(double *w0_arc, double *w1_arc) {
    struct win_t { int i, j; double dur; float smin; int cls; };
    static win_t cand[8];
    int nc = 0;
    for (int i = 0; i < g_ns;) {
        if (!g_sok[i] || g_scross[i]) { ++i; continue; }
        int j = i;
        while (j + 1 < g_ns && g_sok[j + 1] && !g_scross[j + 1]) ++j;
        // ① 高 45° 余量子区间（排序偏好；不否决）
        int h = i;
        while (h <= j) {
            while (h <= j && g_smar[h] < (float)ROUTE_WIN_S_MIN_MM) ++h;
            if (h > j) break;
            int e = h;
            while (e + 1 <= j && g_smar[e + 1] >= (float)ROUTE_WIN_S_MIN_MM) ++e;
            if (nc < 8) { cand[nc].i = h; cand[nc].j = e;
                          cand[nc].dur = (double)(e - h) * g_dts; cand[nc].smin = g_smar[h];
                          cand[nc].cls = 0; ++nc; }
            h = e + 1;
        }
        {   // ② 兜底：整段非十字区间（45° 余量低也照用）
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
static double rt_legalize(double x, double y, double sh,
                          double tol, double *ox, double *oy) {
    const double m0 = rt_margin(x, y, sh);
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
            if (rt_margin(px, py, sh) < RT_EPS_MM) continue;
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
static void rt_poly_trim_tail(rt_poly_t *p, double min_last_mm) {
    while (p->n >= 3) {
        const double L = hypot(p->x[p->n - 1] - p->x[p->n - 2],
                               p->y[p->n - 1] - p->y[p->n - 2]);
        if (L >= min_last_mm) break;
        const int k = p->n - 2;
        if (!rt_t_seg_ok(p->x[k - 1], p->y[k - 1], p->x[k + 1], p->y[k + 1])) break;
        p->x[k] = p->x[k + 1];
        p->y[k] = p->y[k + 1];
        --p->n;
    }
}

static bool rt_try_single(const rt_poly_t *poly_in, double sx, double sy, double sh, double gh,
                          double speed, rt_legsel_t *out) {
    g_pTry = *poly_in;
    rt_poly_simplify(&g_pTry);
    rt_poly_relax(&g_pTry);
    rt_poly_trim_tail(&g_pTry, 200.0);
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
                        -RT_EPS_MM)) {
            out->win_s_min = rt_win_smin(0.0, 1.0);
            out->win_len_mm = g_L;
            return true;
        }
        g_rt_stage = 14; return false;
    }

    double total = 0.0;
    if (!rt_probe(wp, n, sx, sy, sh, speed, &total)) { g_rt_stage = 1; return false; }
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
                    if (rt_make_leg(out, wp, n, sx, sy, sh, gh, tail, wa, wb, speed,
                                    -RT_EPS_MM)) {
                        out->win_s_min = rt_win_smin(wa, wb);
                        out->win_len_mm = (wb - wa) * g_L;
                        return true;
                    }
                } else if (rt_make_leg(out, wp, n, sx, sy, sh, gh, tail, ca, cb, speed,
                                       -RT_EPS_MM)) {
                    out->win_s_min = rt_win_smin(ca, cb);
                    out->win_len_mm = (cb - ca) * g_L;
                    return true;
                }
                // 合同 §3.1：w0/w1 只有"该腿弧长比例"这一种解释；不得做时间比例兜底探针。
                if (rt_make_leg(out, wp, n, sx, sy, sh, gh, tail, wa, wb, speed,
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

// 原折线直接编译成一条腿（不插路线层圆角点；也用作"缩短前缀换全速直线"的比较基准）
static bool rt_try_leg_plain(rt_legsel_t *sel, const rt_poly_t *base, double sx, double sy,
                             double sh, double end_h, double speed) {
    chassis_wp_t wp[CHASSIS_PATH_MAX_WP];
    uint8_t n = rt_poly_to_wp(base, sx, sy, wp);
    if (n < 2) return false;
    return rt_make_leg(sel, wp, n, sx, sy, sh, end_h, 0.0, 0.0, 1.0, speed,
                       -RT_EPS_MM);
}

// ─────────────────────────────────────────────────────────────────────────
// 6) 折线 → 定航向多腿（每腿 ≥2 点；末点必须落在折线终点）
// ─────────────────────────────────────────────────────────────────────────
static bool rt_emit_fixed(rt_legset_t *c, const rt_poly_t *p, double sx, double sy,
                          double h, double speed) {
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
                                 -RT_EPS_MM);
            } else {
                g_pChunk.n = 0;
                rt_poly_add(&g_pChunk, cx, cy);
                for (int k = 0; k < tk; ++k) rt_poly_add(&g_pChunk, p->x[idx + k], p->y[idx + k]);
                if (g_pChunk.n < 2) continue;
                // 这一支是"全速直线"比较基准：只试原折线，不做圆角
                ok = rt_try_leg_plain(&sel, &g_pChunk, cx, cy, h, h, speed);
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
                if (rt_try_leg_plain(&sel, &g_pChunk, cx, cy, h, h, speed)) {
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
            rt_legset_add(c, &best_sel);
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
                         -RT_EPS_MM)) return false;
        if (c->n_leg >= ROUTE_MAX_LEG) return false;
        rt_legset_add(c, &sel);
        cx = tx; cy = ty;
        ++idx;
    }
    return true;
}
// ── 腿合并后处理：相邻两腿能合并成一条（真实编译+扫掠通过）就合并 ────────────
// 为什么值得合并：每少一次停走就少一次 MOVE_SETTLE 的轮速中断，轨迹更连续（用户诉求）；
// 合并后若稍慢一点也接受（阈值 RT_MERGE_TOL_S），因为"停走次数"本身是质量指标。
// 合并会改变转向窗口的可用弧长区间 —— 所以必须重新走 rt_try_single 的窗口搜索与复核。
#define RT_MERGE_TOL_S 0.35
static void rt_merge_pass(rt_legset_t *c, double sx, double sy, double sh, double speed) {
    int i = 0;
    double cx = sx, cy = sy, h = sh;
    while (i + 1 < (int)c->n_leg) {
        g_rt_stage = 0;
        rt_legsel_t *a = &c->leg[i];
        const rt_legsel_t *b = &c->leg[i + 1];
        // 只合并无旋转相邻腿：含旋转的合并要重搜长窗（探针成本高且几乎不可能通过时间容差）
        // 纯转向腿（pure_turn）永不参与合并：它位移 0，并进去会变成"边走边转"（正是要消灭的形态）。
        if (!a->pure_turn && !b->pure_turn && !a->golden && !b->golden &&
            a->win_len_mm <= 0.0 && b->win_len_mm <= 0.0 &&
            (int)a->n_wp + (int)b->n_wp <= CHASSIS_PATH_MAX_WP) {
            static rt_poly_t mp;
            mp.n = 0;
            rt_poly_add(&mp, cx, cy);
            for (uint8_t k = 0; k < a->n_wp; ++k)
                rt_poly_add(&mp, (double)a->wp[k].x_mm, (double)a->wp[k].y_mm);
            for (uint8_t k = 0; k < b->n_wp; ++k)
                rt_poly_add(&mp, (double)b->wp[k].x_mm, (double)b->wp[k].y_mm);
            rt_legsel_t sel;
            const bool mok = rt_try_single(&mp, cx, cy, h, (double)b->end_h_deg, speed,
                                           &sel);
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
                    rt_legset_recalc(c);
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
// ─────────────────────────────────────────────────────────────────────────
// 5) 路来源（唯一一条折线）：C 通道模板（90° 通道解 / 180° 站端 pivot）或通道骨架回退
//    Route 只在这条折线上生成腿级可执行性（窗口/tail/speed_eff），不选路、不绕行。
// ─────────────────────────────────────────────────────────────────────────
typedef struct {
    uint8_t n_wp;
    struct { float x_mm, y_mm; } wp[CHASSIS_PATH_MAX_WP];
    float end_h_deg;                 // NAN = 本腿不做航向变化（模板内部语义；此处只取点位）
} rt_tpl_leg_t;
typedef struct {
    uint8_t from, to;
    uint8_t n_leg;
    rt_tpl_leg_t leg[ROUTE_MAX_LEG];
} rt_tpl_t;

static const rt_tpl_t RT_TPL[] = {
    {ROUTE_ST_DOCK1, ROUTE_ST_QR, 1, {
        {2, {{2125.0f, 625.0f}, {2050.0f, 1200.0f}}, 90.0f},
    }},
    {ROUTE_ST_DOCK2, ROUTE_ST_QR, 1, {
        {2, {{2125.0f, 1675.0f}, {2050.0f, 1200.0f}}, 90.0f},
    }},
    {ROUTE_ST_QR, ROUTE_ST_RAW, 1, {
        {2, {{2025.0f, 275.0f}, {1200.0f, 350.0f}}, 180.0f},
    }},
    // 180°：严格单路 pivot（站端转向段 + x=1200 直行；模板只提供唯一折线）
    {ROUTE_ST_RAW, ROUTE_ST_ROUGH, 2, {
        {1, {{1200.0f, 500.0f}}, 0.0f},
        {1, {{1200.0f, 2050.0f}}, NAN},
    }},
    {ROUTE_ST_ROUGH, ROUTE_ST_TEMP, 1, {
        {2, {{275.0f, 2125.0f}, {350.0f, 1200.0f}}, 90.0f},
    }},
    {ROUTE_ST_TEMP, ROUTE_ST_RAW, 1, {
        {2, {{275.0f, 275.0f}, {1200.0f, 350.0f}}, 180.0f},
    }},
    {ROUTE_ST_TEMP, ROUTE_ST_DOCK1, 1, {
        {2, {{275.0f, 275.0f}, {2250.0f, 150.0f}}, 180.0f},
    }},
    {ROUTE_ST_TEMP, ROUTE_ST_DOCK2, 1, {
        {2, {{275.0f, 2025.0f}, {2250.0f, 2250.0f}}, 180.0f},
    }},
};

// 折线按弧长切两段（pre 含切点、suf 含切点；s 越界则整段落在 pre）
static void rt_poly_cut(const rt_poly_t *p, double s_cut, rt_poly_t *pre, rt_poly_t *suf) {
    pre->n = 0;
    suf->n = 0;
    if (!p || p->n < 2) return;
    rt_poly_add(pre, p->x[0], p->y[0]);
    double acc = 0.0;
    bool cut_done = false;
    for (int i = 1; i < p->n; ++i) {
        const double dx = p->x[i] - p->x[i - 1];
        const double dy = p->y[i] - p->y[i - 1];
        const double seg = hypot(dx, dy);
        if (!cut_done && seg > 1.0e-9 && acc + seg >= s_cut) {
            const double t = (s_cut - acc) / seg;
            const double cx = p->x[i - 1] + dx * t;
            const double cy = p->y[i - 1] + dy * t;
            rt_poly_add(pre, cx, cy);
            rt_poly_add(suf, cx, cy);
            cut_done = true;
        }
        if (!cut_done) {
            rt_poly_add(pre, p->x[i], p->y[i]);
        } else {
            rt_poly_add(suf, p->x[i], p->y[i]);
        }
        acc += seg;
    }
    if (!cut_done) {   // s_cut 超过折线长：全在 pre，suf 取末点退化
        rt_poly_add(suf, p->x[p->n - 1], p->y[p->n - 1]);
    }
}

// 折线上距给定点最近的弧长（用于把模板内点映射到折线切分点）
static double rt_arc_of_point(const rt_poly_t *p, double x, double y) {
    double best_d = 1.0e30, best_s = -1.0, acc = 0.0;
    for (int i = 1; i < p->n; ++i) {
        const double dx = p->x[i] - p->x[i - 1];
        const double dy = p->y[i] - p->y[i - 1];
        const double len2 = dx * dx + dy * dy;
        const double seg = sqrt(len2);
        double t = 0.0;
        if (len2 > 1.0e-12) t = ((x - p->x[i - 1]) * dx + (y - p->y[i - 1]) * dy) / len2;
        if (t < 0.0) t = 0.0;
        if (t > 1.0) t = 1.0;
        const double px = p->x[i - 1] + dx * t, py = p->y[i - 1] + dy * t;
        const double d = hypot(x - px, y - py);
        if (d < best_d) { best_d = d; best_s = acc + seg * t; }
        acc += seg;
    }
    return best_s;
}

// 角点 = "来向线 × 去向线"的交点（2026-10-28 用户裁决）：
//   来向线 = 过起点、沿**起点朝向**的轴；去向线 = 过目标站、沿**到站航向**的轴。
// 为什么不用车道中心线角点：模板角点 (275,2125) 在车道上、站心 y=2050 ⇒ 先南偏 75mm 再转 99.27°；
//   交点式给出 (350,2050)，转角正好 +90.00°、腿更短。
// 两条线平行 / 角点离起终点太近 ⇒ 返回 false（保持模板的车道中心线角点）。
// 交点角点**安全性不在这里判**：由 Path 的真实逐拍 OBB 扫掠裁定；整计划不可行时
//   rt_plan_core 会用车道角点重算一次（顺序固定，不搜候选）。
static bool rt_corner_axes(double sx, double sy, double sh, double gx, double gy, double gh,
                           double *cx, double *cy) {
    const double d1x = cos(sh * RT_DEG2RAD), d1y = sin(sh * RT_DEG2RAD);
    const double d2x = cos(gh * RT_DEG2RAD), d2y = sin(gh * RT_DEG2RAD);
    const double den = d1x * d2y - d1y * d2x;
    if (fabs(den) < 1.0e-6) return false;                 // 平行：没有交点
    const double rx = gx - sx, ry = gy - sy;
    const double t = (rx * d2y - ry * d2x) / den;
    const double px = sx + t * d1x, py = sy + t * d1y;
    if (hypot(px - sx, py - sy) < 30.0) return false;     // 角点贴着起点 ⇒ 无意义
    if (hypot(gx - px, gy - py) < 30.0) return false;     // 角点贴着终点 ⇒ 无意义
    *cx = px; *cy = py;
    return true;
}

// 角点模式：0 = 交点角点（默认）／1 = 车道中心线角点（真实扫掠否决后的回退，只用一次）
static int  g_corner_mode = 0;
static bool g_corner_axis_used = false;   // 本次 build 是否真的用了交点角点（用则跳过 relax）

// 路来源：模板折线（唯一路）或通道骨架回退；返回 false = 无可用路（reason 由调用方给）。
static bool rt_build_path(uint8_t from, uint8_t to,
                          double sx, double sy, double sh,
                          const avoid_channel_t *ch,
                          rt_poly_t *out,
                          chassis_wp_t split[CHASSIS_PATH_MAX_WP], uint8_t *n_split,
                          uint8_t *n_tpl_leg) {
    const route_station_t *st = &RT_ST[to];
    out->n = 0;
    if (n_split) *n_split = 0;
    if (n_tpl_leg) *n_tpl_leg = 0;
    rt_poly_add(out, sx, sy);
    const rt_tpl_t *tpl = NULL;
    for (size_t i = 0; i < sizeof(RT_TPL) / sizeof(RT_TPL[0]); ++i)
        if (RT_TPL[i].from == from && RT_TPL[i].to == to) { tpl = &RT_TPL[i]; break; }
    if (tpl) {
        if (n_tpl_leg) *n_tpl_leg = tpl->n_leg;   // ≥2 段 = 180° 站端 pivot 模板（声明了专属转向段）
        for (uint8_t L = 0; L < tpl->n_leg; ++L)
            for (uint8_t k = 0; k < tpl->leg[L].n_wp; ++k) {
                const float wx = tpl->leg[L].wp[k].x_mm, wy = tpl->leg[L].wp[k].y_mm;
                // 模板内点 = 唯一路的设计转向点（供固定规则切分；不做候选评分）
                if (n_split && *n_split < CHASSIS_PATH_MAX_WP &&
                    hypot((double)wx - sx, (double)wy - sy) > 30.0 &&
                    hypot((double)wx - (double)st->x_mm, (double)wy - (double)st->y_mm) > 30.0) {
                    split[*n_split].x_mm = wx;
                    split[*n_split].y_mm = wy;
                    ++(*n_split);
                }
                rt_poly_add(out, wx, wy);
            }
    }
    // 模板点必须落在可通行区（静态块判据；雷达点由 Avoid 消费 = 通道已含雷达结论）。
    // 不可通行时回退通道骨架；仍只走一条路，不绕行改道。
    bool tpl_ok = (out->n >= 2);
    for (int i = 1; i < out->n && tpl_ok; ++i)
        if (rt_margin(out->x[i], out->y[i], 0.0) < -RT_EPS_MM) tpl_ok = false;
    if (!tpl_ok) {
        if (!ch || ch->n < 2) return false;
        out->n = 0;
        rt_poly_add(out, sx, sy);
        for (uint8_t i = 1; i < ch->n; ++i) {
            const double x = (double)ch->pt[i].x_mm, y = (double)ch->pt[i].y_mm;
            if (hypot(x - sx, y - sy) < 10.0) continue;
            if (hypot(x - (double)st->x_mm, y - (double)st->y_mm) < 10.0) continue;
            rt_poly_add(out, x, y);
        }
    }
    rt_poly_add(out, st->x_mm, st->y_mm);
    if (out->n < 2) return false;
    rt_poly_simplify(out);
    // 角点：交点式（用户 2026-10-28 裁决）——把**唯一折线**的内点换成"来向线 × 去向线"交点。
    // 只在模板恰好一个内点时报（多内点模板是 180° pivot 的站端结构，不动）。
    // 换了以后**跳过 relax**：relax 会把交点吸回车道中心线，正好抵消这条规则。
    g_corner_axis_used = false;
    if (g_corner_mode == 0 && tpl && split && n_split && *n_split == 1 && out->n == 3) {
        double acx = 0.0, acy = 0.0;
        if (rt_corner_axes(sx, sy, sh, st->x_mm, st->y_mm, st->heading_deg, &acx, &acy)) {
            // 两个角点都合法时按用户裁决取"**折返角最小 + 腿长最短**"的那个：
            //   · ROUGH→TEMP：车道角点 +99.27° / 交点 +90.00° ⇒ 取交点（正是"先南偏 75mm"要消除的）；
            //   · DOCK2→QR 这类车道角点几乎共线（+3.29°）的站对 ⇒ 保留车道角点（不人为造 90° 折角）。
            const double t_lane = fabs(rt_turn_deg(out->x[1] - out->x[0], out->y[1] - out->y[0],
                                                   out->x[2] - out->x[1], out->y[2] - out->y[1]));
            const double t_axis = fabs(rt_turn_deg(acx - sx, acy - sy, st->x_mm - acx, st->y_mm - acy));
            const double l_lane = hypot(out->x[1] - sx, out->y[1] - sy) +
                                  hypot(st->x_mm - out->x[1], st->y_mm - out->y[1]);
            const double l_axis = hypot(acx - sx, acy - sy) + hypot(st->x_mm - acx, st->y_mm - acy);
            const bool use_axis = (t_axis < t_lane - 1.0e-9) ||
                                  (fabs(t_axis - t_lane) <= 1.0e-9 && l_axis < l_lane);
            if (use_axis) {
                out->x[1] = acx;
                out->y[1] = acy;
                split[0].x_mm = (float)acx;   // 切分点也跟着走（② 规则用）
                split[0].y_mm = (float)acy;
                g_corner_axis_used = true;
                RT_TRACE("   [corner] axis (%.0f,%.0f) turn=%.2f (lane %.2f) len=%.0f (lane %.0f)\n",
                         acx, acy, t_axis, t_lane, l_axis, l_lane);
            }
        }
    }
    if (!g_corner_axis_used) rt_poly_relax(out);
    // 逐点可通行校验（通道内、不穿障碍）：任一越界 ⇒ 不在这条路上硬走，如实判不可行
    for (int i = 1; i < out->n; ++i)
        if (rt_margin(out->x[i], out->y[i], 0.0) < -RT_EPS_MM) return false;
    return out->n >= 2;
}

// ─────────────────────────────────────────────────────────────────────────
// 6) 静态判据预筛（Path 公开的边朝向 25mm 口径；最终仍由 Path CompileLegToW 裁定）
//    返回 false = 判据不满足（负余量超容差）；*min_clear 给判据口径最小值。
// ─────────────────────────────────────────────────────────────────────────
static bool rt_leg_static_ok(const chassis_path_t *plan, float sx, float sy, float *min_clear) {
    const double total = (double)Chassis_Path_Duration(plan);
    double x = sx, y = sy, t = 0.0, m = 1.0e30;
    for (int guard = 0; guard < 40000; ++guard) {
        chassis_path_out_t o;
        Chassis_Path_At(plan, (float)t, &o);
        const double d = (double)Chassis_Path_StaticClearMm((float)x, (float)y, o.heading_deg);
        if (d < m) m = d;
        if (!(t < total)) break;
        double dt = 0.020;
        const double v = hypot((double)o.vx_field_mm_s, (double)o.vy_field_mm_s);
        if (v > 1.0) { const double q = 20.0 / v; if (q < dt) dt = q; }   // 预筛：20mm 步长
        const double wr = fabs((double)o.heading_rate_dps);
        if (wr > 1.0) { const double q = 1.0 / wr; if (q < dt) dt = q; }
        if (dt < 0.001) dt = 0.001;
        double t2 = t + dt;
        if (t2 > total) t2 = total;
        x += (double)o.vx_field_mm_s * (t2 - t);
        y += (double)o.vy_field_mm_s * (t2 - t);
        t = t2;
    }
    if (min_clear) *min_clear = (float)m;
    return m >= -RT_EPS_MM;
}

// ─────────────────────────────────────────────────────────────────────────
// 7) 旋转点搜索（固定规则）：只在本折线的探针上找 45° 包络安全且不在十字区的连续弧长窗
//    按 rt_find_windows 顺序返回窗口弧长比例（不做候选评分；由 Plan 按固定优先级切分）
// ─────────────────────────────────────────────────────────────────────────
static int rt_find_rot(const rt_poly_t *base, double sx, double sy, double sh,
                       double speed, double w0_out[], double w1_out[]) {
    chassis_wp_t wp[CHASSIS_PATH_MAX_WP];
    uint8_t nwp = rt_poly_to_wp(base, sx, sy, wp);
    if (nwp == 1) {   // 起终点直连：补共线名义中点（Path 契约 ≥2 点）
        wp[1] = wp[0];
        wp[0].x_mm = (float)(0.5 * (sx + (double)wp[1].x_mm));
        wp[0].y_mm = (float)(0.5 * (sy + (double)wp[1].y_mm));
        nwp = 2;
    }
    if (nwp < 2) return 0;
    double total = 0.0;
    if (!rt_probe(wp, nwp, sx, sy, sh, speed, &total)) return 0;
    int nw = rt_find_windows(w0_out, w1_out);
    // 十字通行区内禁止任何转弯：把窗口按采样点裁到不含十字区（窗口只保留非十字段）
    int keep = 0;
    for (int k = 0; k < nw; ++k) {
        const double a = w0_out[k], b = w1_out[k];
        // rt_find_windows 已按"连续合法段（S 安全 且 非十字）"生成窗口；这里做一次**整段**显式复核
        // （不是"取首末非十字点"——那样跨十字的长窗会被误当成合法窗）：窗口内只要有一个十字采样，
        // 整窗丢弃（S3③）。首末点仍用于把窗口收紧到采样网格，避免端点落进未采样的缝里。
        int i0 = -1, i1 = -1;
        bool cross_in = false;
        for (int i = 0; i < g_ns; ++i) {
            const double afrac = (g_L > 1.0) ? (double)g_sarc[i] / g_L : 0.0;
            if (afrac < a - 1.0e-6 || afrac > b + 1.0e-6) continue;
            if (g_scross[i]) { cross_in = true; break; }
            if (i0 < 0) i0 = i;
            i1 = i;
        }
        if (cross_in || i0 < 0 || i1 <= i0) continue;
        const double na = (double)g_sarc[i0] / g_L;
        const double nb = (double)g_sarc[i1] / g_L;
        if (nb - na < 0.004) continue;
        w0_out[keep] = na;
        w1_out[keep] = nb;
        ++keep;
    }
    return keep;
}

static void rt_legset_append(rt_legset_t *dst, const rt_legset_t *src) {
    for (uint8_t i = 0; i < src->n_leg; ++i) rt_legset_add(dst, &src->leg[i]);
}

// ─────────────────────────────────────────────────────────────────────────
// 7b) 腿集择优（F1，2026-10-28 批准）：同一条唯一折线的两种**合法切分方式**按 Path 编译时长择优
//
// 语义边界（红线，勿误读）：
//   · 比较对象 = **同一条唯一折线**上的两种切分：① 整条单腿 / ②③ 模板内点切分腿集；
//     **不是候选选路**——不生成不同路径、不做评分/打分表/绕行/BFS，Route 仍然只产出一条折线，
//     择优只决定"这条折线怎么切成腿"，不决定"走哪条路"。
//   · 判据 = Path 最终裁定：每个候选腿集必须**先**逐腿通过 Chassis_Path_CompileLegToW
//     （与 Chassis_RouteTask ③ 同一调用、同一速度/窗口/tail）且扫掠余量 ≥ −RT_EPS_MM；
//     失败的候选直接弃（不兜底、不重试、不放宽）。安全判据一个字没动。
//   · 速度/窗口/tail/几何仍由既有 rt_try_single / rt_make_leg / rt_poly_* 决定，这里只挑腿集。
//   · 为什么用 Path 口径而不是 Route 的 dur_s：两者对"到站腿"定义不同（Route 用 wp 末点 ≈ 到站点，
//     Path 用 isfinite(end_h)），本段实测差 0.6~1.2s，用 Route 口径会挑错（见
//     temp/design/ROUTE_START_SENSITIVITY.md §6.1）。
//   · 容差沿用 RT_MERGE_TOL_S：时长相近（≤0.35s）时保留先到者（优先级 ① > ② > ③），
//     少一次停走优于抢 0.x 秒，同时避免窗口/边界附近在两方案间频繁翻转。
static rt_legset_t g_best_set;   // 择优结果（静态 1688B：避免抬高规划任务栈帧）

// 候选腿集 → Path 最终编译（**与 Chassis_RouteTask ③ 逐字同口径**：只给折线/窗口/tail/速度）。
// 为什么口径必须一致：Route 预筛判否、而 Path 最终裁定本可通过 ⇒ 假不可行（ARRIVED(2) 中止整链）；
//   两边都只吃静态几何口径（雷达只由 Avoid 消费），因此不存在"带不带雷达点"的分歧。
// 纯转向腿（pure_turn）例外：它不经 Path 编译，时长用解析口径 Chassis_Path_RotDurDegAt（与 Path 的
//   旋转时长同源）——它的安全性已由 rt_make_turn_leg 的"站心 45° 包络余量 ≥2mm 且非十字"裁定。
// 返回 false = 该腿集被 Path 否决（任一腿失败或扫掠余量越界）。
static bool rt_legset_path_compile(const rt_legset_t *c, double sx, double sy, double sh,
                                   double *est_s) {
    if (!c || c->n_leg == 0) return false;
    double est = 0.0;
    double lx = sx, ly = sy, lh = sh;
    for (uint8_t L = 0; L < c->n_leg; ++L) {
        const rt_legsel_t *s = &c->leg[L];
        if (s->pure_turn) {
            // 原地转腿：解析时长（解析口径已在 rt_make_turn_leg 内算好），位姿不变
            est += (double)s->dur_s + (double)MOVE_SETTLE_MS * 0.001;
            lh = (double)s->end_h_deg;
            continue;
        }
        chassis_path_leg_t pl;
        // 速度按落地下发的整数值复现（route_leg_t.speed_mm_s 是 uint16_t），否则口径不一致
        if (!Chassis_Path_CompileLegToW(&pl, s->wp, s->n_wp,
                                        (uint16_t)(s->speed_mm_s + 0.5),
                                        (float)lx, (float)ly, (float)lh, s->end_h_deg,
                                        s->tail_mm, s->w0, s->w1)) {
            return false;
        }
        if (!((double)pl.min_margin_mm >= -RT_EPS_MM)) return false;
        est += (double)pl.est_s + (double)MOVE_SETTLE_MS * 0.001;
        lx = (double)pl.wp[pl.n_wp - 1].x_mm;
        ly = (double)pl.wp[pl.n_wp - 1].y_mm;
        lh = (double)pl.h_end_deg;
    }
    *est_s = est;
    return true;
}

// 提交一个候选腿集：Path 编译通过 ⇒ 返回 true（合法）；再按"比当前最优快 > RT_MERGE_TOL_S"
// 决定是否取代（先到者优先 ⇒ ① 优先，少停走优先）。
static bool rt_legset_submit(const rt_legset_t *cand, double sx, double sy, double sh,
                             rt_legset_t *best, double *best_est) {
    double est = 0.0;
    if (!rt_legset_path_compile(cand, sx, sy, sh, &est)) return false;
    if (best->n_leg == 0 || est + RT_MERGE_TOL_S < *best_est) {
        *best = *cand;
        *best_est = est;
    }
    return true;
}

// ═════════════════════════════════════════════════════════════════════════
// 7c) Golden 腿表（2026-10-28 用户裁决）：外廊站对的**实测钉死参数**，直接发射固化腿
//
// 语义（与"腿集择优"的边界必须分清）：
//   · 表内站对 ⇒ Route **直接发射**下表腿：wp / end_h / w0 / w1 / tail / speed 全部用表值，
//     **不做窗口搜索、不做速度反解、不进 F1 腿集择优**（它不是候选，是定值）；
//   · Path 仍是**最终裁定**：仍用 Chassis_Path_CompileLegToW（显式 w0/w1/tail/speed）做 C2 编译 +
//     真实逐拍 OBB 扫掠；再加一道"45° 窗口余量 ≥ ROUTE_WIN_S_MIN_MM 且窗口内无十字采样"的复核
//     （与 rt_find_windows 同一口径，只是**只验不算**）。任一不过 ⇒ 该 golden 腿弃用，
//     该站对**回退常规流程（A+B）**——判据一个不放宽，也不因表值而丢可行性。
//   · 表外站对 ⇒ 常规流程不变。
// 为什么需要它：外廊轨迹的窗口/速度是按几何反解的，但实机"好用"的一版是运营实测值；
//   用户要求照搬固定，不在运行期重新优化。
// ─────────────────────────────────────────────────────────────────────────
typedef struct {
    uint8_t      from, to;
    uint8_t      n_wp;
    chassis_wp_t wp[CHASSIS_PATH_MAX_WP];   // 场地系点位（不含起点；末点 = 到站位置）
    float        end_h_deg;
    float        w0, w1;                    // 航向窗口（占该腿弧长比例；实测钉死）
    float        tail_mm;                   // 末段直线入位（实测钉死）
    uint16_t     speed_mm_s;                // 腿速（实测钉死；不参与跟踪约束反解以外的任何搜索）
} rt_golden_t;

// 首张表**暂时为空**（2026-10-28 用户裁决）：ROUGH↔TEMP 的"一口气猛拐"真因是 45° 最坏姿态**预检否决**
// 把窗口挤成一点；删掉该否决、恢复 10.26 的"最长高余量段"选窗后，这两段已由常规流程给出更长窗/更低 ω
// （见 temp/design/WIN_RULE_1026.md）。表机制保留，供后续需要"实测钉死"的站对使用：
// 填一条 {from,to,n_wp,wps,end_h,w0,w1,tail,speed} 即生效（w0/w1/tail/speed 为定值，不参与任何搜索）。
static const rt_golden_t RT_GOLDEN[] = {
    // {ROUTE_ST_xxx, ROUTE_ST_yyy, 2, {{x,y},{x,y}}, end_h, w0, w1, tail, speed},
};

// 查表 + 用表值编译（Path 最终裁定）+ 45°/十字复核；命中则填 out（单腿腿集）。
// 返回 false = 该站对不在表内，或表值在本起点下不可用（调用方回退常规流程）。
static bool rt_try_golden(uint8_t from, uint8_t to, double sx, double sy, double sh,
                          rt_legset_t *out, double *est_out) {
    const rt_golden_t *g = NULL;
    for (size_t i = 0; i < sizeof(RT_GOLDEN) / sizeof(RT_GOLDEN[0]); ++i)
        if (RT_GOLDEN[i].from == from && RT_GOLDEN[i].to == to) { g = &RT_GOLDEN[i]; break; }
    if (!g || g->n_wp < 2) return false;
    // 表腿的末点必须就是目标站点（表是站对定值；站点表改动后不会静默发错腿）
    const route_station_t *st = &RT_ST[to];
    if (hypot((double)g->wp[g->n_wp - 1].x_mm - (double)st->x_mm,
              (double)g->wp[g->n_wp - 1].y_mm - (double)st->y_mm) > 1.0) {
        g_rt_why = 20;
        return false;
    }
    // Path 最终裁定：显式 w0/w1/tail/speed 编译（不搜索、不反解）
    chassis_path_leg_t pl;
    memset(&pl, 0, sizeof(pl));
    if (!Chassis_Path_CompileLegToW(&pl, g->wp, g->n_wp, g->speed_mm_s, (float)sx, (float)sy,
                                   (float)sh, g->end_h_deg, g->tail_mm, g->w0, g->w1)) {
        g_rt_why = 21;
        return false;
    }
    if (!((double)pl.min_margin_mm >= -RT_EPS_MM)) { g_rt_why = 22; return false; }
    // 45° 窗口余量（G8）+ 十字禁转：在**同一几何**上复核表值的窗口（只验不算）
    double total = 0.0;
    if (!rt_probe(pl.wp, pl.n_wp, sx, sy, sh, (double)pl.speed_mm_s, &total)) {
        g_rt_why = 23;
        return false;
    }
    {
        // 表窗口是"编译后腿长"的比例；探针腿长与之略有差（圆角），按比例换算后复核
        double a = (double)g->w0 * (double)pl.len_mm / g_L;
        double b = (double)g->w1 * (double)pl.len_mm / g_L;
        if (a < 0.0) a = 0.0;
        if (b > 1.0) b = 1.0;
        if (!(b > a)) { g_rt_why = 24; return false; }
        // 45° 余量只作诊断（win_s_min 照上报），不否决——否决权归 Path 的真实逐拍 OBB 扫掠
        const double s0 = a * g_L, s1 = b * g_L;
        for (int i = 0; i < g_ns; ++i) {
            const double s = (double)g_sarc[i];
            if (s < s0 - 0.5 || s > s1 + 0.5) continue;
            if (g_scross[i]) { g_rt_why = 26; return false; }   // 窗口压十字 ⇒ 表值不可用
        }
    }
    rt_legsel_t sel;
    memset(&sel, 0, sizeof(sel));
    sel.n_wp = pl.n_wp;
    for (uint8_t k = 0; k < pl.n_wp; ++k) sel.wp[k] = pl.wp[k];
    sel.end_h_deg = pl.end_h_deg;
    sel.w0 = pl.w0;
    sel.w1 = pl.w1;
    sel.tail_mm = pl.tail_mm;
    sel.dur_s = (double)pl.est_s;
    sel.margin_mm = (double)pl.min_margin_mm;
    sel.min_static_mm = (double)pl.min_static_margin_mm;
    sel.len_mm = (double)pl.len_mm;
    sel.wheel_acc_ratio = (double)pl.wheel_acc_ratio;
    sel.speed_mm_s = (double)pl.speed_mm_s;
    sel.rot_w_pk_dps = (double)pl.rot_w_pk_dps;
    sel.win_s_min = (double)pl.win_s_min_mm;
    sel.win_len_mm = (double)pl.win_len_mm;
    sel.pure_turn = 0u;
    sel.golden = 1u;                 // 标记来源：实测钉死表（不参与 F1 取优/质量判据）
    rt_legset_reset(out);
    rt_legset_add(out, &sel);
    if (est_out) *est_out = out->est;
    return true;
}

// ─────────────────────────────────────────────────────────────────────────
// 8) 主规划：唯一路 → 腿级可执行性（固定规则；无候选评分；只有 ①/②③ 两种切分按 Path 时长择优）
// ─────────────────────────────────────────────────────────────────────────
static bool rt_plan_core(uint8_t from, uint8_t to,
                         double sx, double sy, double sh,
                         const avoid_channel_t *ch,
                         double speed, route_plan_t *out) {
    const route_station_t *st = &RT_ST[to];
    const double gx = (double)st->x_mm;
    const double gy = (double)st->y_mm;
    const double gh = (double)st->heading_deg;

    // ── 起点接受模型（站点声明区；与 ae72fa1 同语义，去掉 T/S）──
    double sx_p = sx, sy_p = sy;
    double head_est = 0.0;
    g_zone_ok = false;
    out->start_zone_sid = 0xFF;
    out->start_in_zone = 0;
    out->start_dx_mm = 0.0f;
    out->start_dy_mm = 0.0f;
    out->start_dh_deg = 0.0f;
    out->start_legalize_mm = 0.0f;
    out->start_plan_x_mm = (float)sx;
    out->start_plan_y_mm = (float)sy;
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
            double nx, ny;
            const bool nominal_ok = (zd <= RT_ZONE) && (fabs(zdh) <= RT_ZONE_DEG) &&
                rt_legalize((double)RT_ST[zs].x_mm, (double)RT_ST[zs].y_mm,
                            (double)RT_ST[zs].heading_deg,
                            (double)ROUTE_ST_SOFT_MM, &nx, &ny) >= 0.0;
            if (nominal_ok) {
                g_zone_ok = true;
                out->start_in_zone = 1;
            }
        }
    }
    if (g_zone_ok) {
        double px, py;
        const double d = rt_legalize(sx, sy, sh, RT_ZONE, &px, &py);
        if (d < 0.0) { out->reason = 2; return false; }
        if (d > 0.0) {
            sx_p = px; sy_p = py;
            out->start_legalize_mm = (float)d;
            out->start_plan_x_mm = (float)px;
            out->start_plan_y_mm = (float)py;
            if (d < 3.0) head_est = (double)rt_translate_time(d, speed);
        }
    } else if (rt_margin(sx, sy, sh) < -RT_EPS_MM) {
        out->reason = 2;
        return false;
    }

    // ── 路来源：唯一一条折线 ──
    static rt_poly_t base;   // 单线程使用：避免 1.5KB 级局部数组抬高静态栈帧
    static chassis_wp_t split_pt[CHASSIS_PATH_MAX_WP];
    uint8_t n_split = 0;
    uint8_t n_tpl_leg = 0;
    if (!rt_build_path(from, to, sx_p, sy_p, sh, ch, &base, split_pt, &n_split,
                       &n_tpl_leg)) {
        out->reason = 5;
        return false;
    }
    g_arr_x = gx;
    g_arr_y = gy;

    const double dh = fabs(rt_wrap180(gh - sh));
    static rt_legset_t plan;        // 当前候选腿集（路线层口径；最终结果是 g_best_set 的拷贝）
    rt_legset_reset(&plan);
    rt_legset_reset(&g_best_set);
    double best_est = 0.0;          // g_best_set 的 Path 编译总时长（含每腿停稳）
    bool ok = false;
    int reason = 6;
    // ── Golden 腿表优先（表内站对）：定值腿，跳过窗口/速度搜索，**不参与 F1 取优**。
    //    表值不可用时（本起点下 Path 判否 / 45° 或十字复核不过）自动回退下面的常规流程。
    ok = rt_try_golden(from, to, sx_p, sy_p, sh, &plan, &best_est);
    RT_TRACE("   [golden] %u->%u ok=%d why=%d\n", (unsigned)from, (unsigned)to, (int)ok, g_rt_why);
    if (ok) {
        // 表内命中：plan 已是定值单腿；不走 ①/②③、不进 rt_legset_submit
    } else if (dh < RT_ROT_MIN_DEG) {
        if (rt_emit_fixed(&plan, &base, sx_p, sy_p, sh, speed) && plan.n_leg > 0) ok = true;
        else reason = 4;
    } else {
        // ① 整条单腿（仅 dh<179.5°）：同几何窗口/tail 搜索，可执行性由 **Path 编译** 判定。
        //    · 180° 不试整条：站端短窗装不下，整腿会被 Path 压成爬行 ⇒ 固定走模板 pivot 切分
        //      （实测 3→4 单腿 29.59s vs 两腿 6.27s ⇒ 取优也必须把它排除在外）。
        //    · 判据从"窗口时长/请求速度 ≥ 1.02·RotDurDeg"（几何代理量）换成 Path 编译：该代理量
        //      在崖线附近（953~960mm/s 随起点漂）会把**合法**单腿判否，回退切分反而慢 4.3 倍
        //      （16.78s vs 3.92s，见 temp/design/ROUTE_START_SENSITIVITY.md）。
        if (dh < 179.5) {
            rt_legsel_t sel;
            if (rt_try_single(&base, sx_p, sy_p, sh, gh, speed, &sel)) {
                rt_legset_reset(&plan);
                rt_legset_add(&plan, &sel);
                rt_legset_submit(&plan, sx_p, sy_p, sh, &g_best_set, &best_est);
            }
        }
        bool have_split = false;
        // ①' 站端**原地转**候选（B 阶段，Lead 2026-10-28；由 ROUTE_PIVOT_IN_PLACE 同批开关控制）：
        //   180° pivot 模板（模板 ≥2 段）声明"站端把航向转完" ⇒ 站心原地转（位移 0）+ 定航向直行。
        //   与 ①/②③ 一样是"同一条唯一折线"的切分方式，走同一 Path 编译 + 取优框架（F1）。
        //   注释里写清：路线仍是唯一一条折线，只是把它切成"原地转腿 + 直行腿"，不是候选选路。
#if ROUTE_PIVOT_IN_PLACE
        if (n_tpl_leg >= 2 && dh >= (double)CHASSIS_PATH_TURN_MAX_DEG) {
            rt_legsel_t turn;
            if (rt_make_turn_leg(&turn, sx_p, sy_p, sh, gh, speed)) {
                static rt_legset_t straight;
                rt_legset_reset(&straight);
                if (rt_emit_fixed(&straight, &base, sx_p, sy_p, gh, speed) &&
                    straight.n_leg > 0) {
                    rt_legset_reset(&plan);
                    rt_legset_add(&plan, &turn);
                    rt_legset_append(&plan, &straight);
                    have_split = rt_legset_submit(&plan, sx_p, sy_p, sh, &g_best_set, &best_est);
                }
            }
            RT_TRACE("   [pivot] in-place turn ok=%d why=%d m=%.2f\n",
                     (int)have_split, g_rt_why, g_rt_m);
        }
#endif
        // ② 模板内点优先固定切分（模板内点 = 唯一路的设计转向点；按顺序取第一个 Path 编译通过者）
        for (uint8_t sp = 0; sp < n_split && !have_split; ++sp) {
            const double s_cut = rt_arc_of_point(&base, split_pt[sp].x_mm, split_pt[sp].y_mm);
            if (!(s_cut > 30.0) || s_cut > rt_poly_len(&base) - 30.0) continue;
            static rt_poly_t pre, suf;
            rt_poly_cut(&base, s_cut, &pre, &suf);
            if (pre.n < 2 || suf.n < 2) continue;
            {   // 规则②：转向腿 = 起点→模板内点（end_h=到站航向）+ 定航向腿到站
                rt_legsel_t sel;
                if (rt_try_single(&pre, sx_p, sy_p, sh, gh, speed, &sel)) {
                    static rt_legset_t tail;
                    rt_legset_reset(&tail);
                    if (rt_emit_fixed(&tail, &suf, pre.x[pre.n - 1], pre.y[pre.n - 1],
                                      gh, speed) && tail.n_leg > 0) {
                        rt_legset_reset(&plan);
                        rt_legset_add(&plan, &sel);
                        rt_legset_append(&plan, &tail);
                        // Path 否决（编译失败/扫掠越界）⇒ 直接弃，继续下一个切分点
                        have_split = rt_legset_submit(&plan, sx_p, sy_p, sh, &g_best_set,
                                                      &best_est);
                    }
                }
            }
            if (!have_split) {   // 规则③：定航向腿 = 起点→模板内点 + 转向腿到站
                static rt_legset_t fixed;
                rt_legset_reset(&fixed);
                if (rt_emit_fixed(&fixed, &pre, sx_p, sy_p, sh, speed) &&
                    fixed.n_leg > 0) {
                    rt_legsel_t sel;
                    if (rt_try_single(&suf, pre.x[pre.n - 1], pre.y[pre.n - 1], sh, gh,
                                      speed, &sel)) {
                        rt_legset_reset(&plan);
                        rt_legset_append(&plan, &fixed);
                        rt_legset_add(&plan, &sel);
                        have_split = rt_legset_submit(&plan, sx_p, sy_p, sh, &g_best_set,
                                                      &best_est);
                    }
                }
            }
        }
        // ③ 探针窗固定规则切分（模板内点不适用时的兜底；仍只在本折线上）
        if (!have_split) {
            // S3④：**180° 站端 pivot 模板**（模板 ≥2 段）把"在这里把航向转完"声明在第一条模板腿上
            //（站端转向段 + x=1200 直行）。兜底切分必须尊重这个声明 ⇒ 转向腿窗口只许落在
            // [0, s_pivot]（s_pivot = 第一个模板内点的折线弧长）；不许把 179.5° 摊到 1550mm 长腿上
            //（那会把整条长腿压到 ~130mm/s）。90° 单段模板 / 无模板（骨架回退）不加此约束。
            double s_pivot = 1.0e30;
            if (n_tpl_leg >= 2 && n_split > 0) {
                const double sp = rt_arc_of_point(&base, split_pt[0].x_mm, split_pt[0].y_mm);
                if (sp > 30.0) s_pivot = sp;
            }
            double a0[4], a1[4];
            const int nw = rt_find_rot(&base, sx_p, sy_p, sh, speed, a0, a1);
            for (int k = 0; k < nw && !have_split; ++k) {
                const double s0 = a0[k] * g_L;
                double s1 = a1[k] * g_L;
                if (s1 > s_pivot) s1 = s_pivot;                 // 裁到站端 pivot 段内
                if (!(s1 - s0 > 12.0)) continue;                // 被裁空 ⇒ 该窗不可用
                static rt_poly_t pre, suf;
                rt_poly_cut(&base, s1, &pre, &suf);
                if (pre.n >= 2) {
                    rt_legsel_t sel;
                    if (rt_try_single(&pre, sx_p, sy_p, sh, gh, speed, &sel)) {
                        static rt_legset_t tail;
                        rt_legset_reset(&tail);
                        if (rt_emit_fixed(&tail, &suf, pre.x[pre.n - 1], pre.y[pre.n - 1],
                                          gh, speed) && tail.n_leg > 0) {
                            rt_legset_reset(&plan);
                            rt_legset_add(&plan, &sel);
                            rt_legset_append(&plan, &tail);
                            have_split = rt_legset_submit(&plan, sx_p, sy_p, sh, &g_best_set,
                                                          &best_est);
                        }
                    }
                }
                if (have_split) break;
                rt_poly_cut(&base, s0, &pre, &suf);
                if (pre.n >= 2 && suf.n >= 2) {
                    static rt_legset_t fixed;
                    rt_legset_reset(&fixed);
                    if (rt_emit_fixed(&fixed, &pre, sx_p, sy_p, sh, speed) &&
                        fixed.n_leg > 0) {
                        rt_legsel_t sel;
                        if (rt_try_single(&suf, pre.x[pre.n - 1], pre.y[pre.n - 1], sh, gh,
                                          speed, &sel)) {
                            rt_legset_reset(&plan);
                            rt_legset_append(&plan, &fixed);
                            rt_legset_add(&plan, &sel);
                            have_split = rt_legset_submit(&plan, sx_p, sy_p, sh, &g_best_set,
                                                          &best_est);
                        }
                    }
                }
            }
        }
        // ── 择优落地：① 与 ②③ 各自过 Path 编译后，取 Path 总时长最短者 ──
        // 容差内（≤RT_MERGE_TOL_S）保留先到者：优先级 ① > ② > ③，少一次停走优先。
        if (g_best_set.n_leg > 0) {
            plan = g_best_set;
            ok = true;
        }
        if (!ok) reason = 6;
    }
    // ── 角点回退（用户 2026-10-28 裁决，顺序固定、不搜候选）──
    // 交点角点（来向线 × 去向线）被**真实逐拍 OBB 扫掠**否决时，用模板的车道中心线角点重算一次；
    // 两条都已按"Path 最终裁定"跑过，这里不再做任何别的兜底（第二次也失败就如实不可行）。
    if (!ok && g_corner_mode == 0) {
        g_corner_mode = 1;
        const bool retry_ok = rt_plan_core(from, to, sx, sy, sh, ch, speed, out);
        g_corner_mode = 0;
        if (retry_ok) {
            RT_TRACE("   [corner] axis corner rejected by sweep -> lane corner used\n");
            return true;
        }
        return false;   // out->reason 已由回退那次给出（真实原因）
    }
    if (!ok) { out->reason = (uint8_t)reason; return false; }

    // ── 腿合并后处理（少停走；仅合并本方案相邻腿）──
    rt_merge_pass(&plan, sx_p, sy_p, sh, speed);

    // ── 起点可行化腿（A→P，2 点纯平移，计划第一条腿；0<d<3mm 不加退化腿）──
    if (out->start_legalize_mm >= 3.0f) {
        if (plan.n_leg >= ROUTE_MAX_LEG) { out->reason = 4; return false; }
        chassis_wp_t wp[2];
        wp[0].x_mm = (float)(0.5 * (sx + sx_p));
        wp[0].y_mm = (float)(0.5 * (sy + sy_p));
        wp[1].x_mm = (float)sx_p;
        wp[1].y_mm = (float)sy_p;
        rt_legsel_t sel;
        if (!rt_make_leg(&sel, wp, 2, sx, sy, sh, sh, 0.0, 0.0, 1.0, speed,
                         -RT_EPS_MM)) {
            out->reason = 2;
            return false;
        }
        for (int k = (int)plan.n_leg; k > 0; --k) plan.leg[k] = plan.leg[k - 1];
        plan.leg[0] = sel;
        ++plan.n_leg;
        head_est = sel.dur_s + (double)MOVE_SETTLE_MS * 0.001;
        if (sel.margin_mm < plan.mmin) plan.mmin = sel.margin_mm;
    }

    // ── 末点/末航向自检（唯一路必须真的到站）──
    {
        const rt_legsel_t *last = &plan.leg[plan.n_leg - 1];
        const chassis_wp_t *lp = &last->wp[last->n_wp - 1];
        if (hypot((double)lp->x_mm - gx, (double)lp->y_mm - gy) > 1.0) { out->reason = 4; return false; }
        if (fabs(rt_wrap180((double)last->end_h_deg - gh)) > 0.5) { out->reason = 4; return false; }
    }

    // ── 落地 ──
    out->n_leg = plan.n_leg;
    double len = 0.0;
    double mmin = (plan.mmin > 1.0e29) ? 0.0 : plan.mmin;
    for (uint8_t k = 0; k < plan.n_leg; ++k) {
        const rt_legsel_t *src = &plan.leg[k];
        route_leg_t *dst = &out->leg[k];
        memset(dst, 0, sizeof(*dst));
        // 纯转向腿不产出位移点位（n_wp = 0）：执行端只认 end_h + pure_turn，不会被"重合点位"误导
        dst->n_wp = src->pure_turn ? 0u : src->n_wp;
        for (uint8_t j = 0; j < dst->n_wp; ++j) dst->wp[j] = src->wp[j];
        dst->speed_mm_s = (uint16_t)(src->speed_mm_s + 0.5);
        dst->end_h_deg = src->end_h_deg;
        dst->w0 = src->w0;
        dst->w1 = src->w1;
        dst->tail_mm = src->tail_mm;
        dst->dur_s = (float)src->dur_s;
        dst->len_mm = (float)src->len_mm;
        dst->wheel_acc_ratio = (float)src->wheel_acc_ratio;
        dst->rot_w_pk_dps = (float)src->rot_w_pk_dps;
        dst->win_s_min_mm = (float)src->win_s_min;
        dst->win_len_mm = (float)src->win_len_mm;
        dst->min_margin_mm = (float)src->margin_mm;
        dst->min_static_margin_mm = (float)src->min_static_mm;
        dst->pure_turn = src->pure_turn;                       // 显式标志：执行端走 TurnTo（不编译位移腿）
        dst->golden = src->golden;                            // 实测钉死腿（诊断/测试识别）
        dst->turn_dur_s = src->pure_turn ? (float)src->dur_s : 0.0f;
        len += src->len_mm;
    }
    if (out->start_legalize_mm > 0.0f && out->start_legalize_mm < 3.0f)
        len += (double)out->start_legalize_mm;
    out->est_s = (float)(plan.est + head_est);
    out->est_len_mm = (float)len;
    out->min_margin_mm = (float)mmin;
    out->feasible = true;
    out->reason = 0;
    return true;
}

// ─────────────────────────────────────────────────────────────────────────
// 9) 公开 API
// ─────────────────────────────────────────────────────────────────────────
bool Chassis_Route_Station(uint8_t station_id, route_station_t *out) {
    if (station_id >= (uint8_t)ROUTE_ST_COUNT || !out) return false;
    *out = RT_ST[station_id];
    return true;
}

bool Chassis_Route_StationZone(uint8_t station_id, route_zone_t *out) {
    if (station_id >= (uint8_t)ROUTE_ST_COUNT || !out) return false;
    out->x0_mm = (float)((double)RT_ST[station_id].x_mm - RT_ZONE);
    out->y0_mm = (float)((double)RT_ST[station_id].y_mm - RT_ZONE);
    out->x1_mm = (float)((double)RT_ST[station_id].x_mm + RT_ZONE);
    out->y1_mm = (float)((double)RT_ST[station_id].y_mm + RT_ZONE);
    return true;
}

bool Chassis_Route_NearestStation(float x_mm, float y_mm, uint8_t *station_id) {
    if (!station_id || !isfinite(x_mm) || !isfinite(y_mm)) return false;
    int best = 0;
    double best_d = 1.0e30;
    for (int i = 0; i < (int)ROUTE_ST_COUNT; ++i) {
        const double dx = (double)RT_ST[i].x_mm - (double)x_mm;
        const double dy = (double)RT_ST[i].y_mm - (double)y_mm;
        const double d = dx * dx + dy * dy;
        if (d < best_d - 1.0e-9) { best_d = d; best = i; }
    }
    *station_id = (uint8_t)best;
    return true;
}

bool Chassis_Route_Plan(uint8_t from_station_id, uint8_t to_station_id,
                        float sx_mm, float sy_mm, float sh_deg,
                        const avoid_channel_t *channel,
                        uint16_t speed_mm_s, route_plan_t *out) {
    if (!out) return false;
    memset(out, 0, sizeof(*out));
    out->reason = 1;
    out->start_zone_sid = 0xFF;
    if (from_station_id >= (uint8_t)ROUTE_ST_COUNT) { out->reason = 3; return false; }
    if (to_station_id >= (uint8_t)ROUTE_ST_COUNT) { out->reason = 3; return false; }
    if (!isfinite(sx_mm) || !isfinite(sy_mm) || !isfinite(sh_deg)) { out->reason = 2; return false; }
    const double speed = (speed_mm_s > 0) ? (double)speed_mm_s
                                          : (double)PATH_SPEED_DEFAULT_MM_S;
    const route_station_t *st = &RT_ST[to_station_id];
    // 路来源必须有可通行通道（模板 + 回退骨架都以它为可通行区依据）
    if (!channel || channel->n < 2 || channel->reason != AVOID_OK) { out->reason = 5; return false; }
    // 已在站内且航向已对：没有腿（main 直接回 ARRIVED，不空跑）
    if (hypot((double)sx_mm - (double)st->x_mm, (double)sy_mm - (double)st->y_mm)
            <= (double)ROUTE_STATION_OK_MM
        && fabs((double)Chassis_Path_Wrap180((float)((double)sh_deg - (double)st->heading_deg))) <= 5.0) {
        out->feasible = true;
        out->reason = 0;
        out->min_margin_mm = (float)rt_margin((double)sx_mm, (double)sy_mm, (double)sh_deg);
        out->start_zone_sid = to_station_id;
        out->start_dx_mm = sx_mm - st->x_mm;
        out->start_dy_mm = sy_mm - st->y_mm;
        out->start_dh_deg = (float)Chassis_Path_Wrap180((float)((double)sh_deg - (double)st->heading_deg));
        out->start_in_zone = (fabsf(out->start_dx_mm) <= ROUTE_ST_ZONE_MM &&
                              fabsf(out->start_dy_mm) <= ROUTE_ST_ZONE_MM &&
                              fabsf(out->start_dh_deg) <= ROUTE_ST_ZONE_DEG) ? 1 : 0;
        out->start_plan_x_mm = sx_mm;
        out->start_plan_y_mm = sy_mm;
        return true;
    }
    return rt_plan_core(from_station_id, to_station_id,
                        (double)sx_mm, (double)sy_mm, (double)sh_deg,
                        channel, speed, out);
}
