// ═══════════════════════════════════════════════════════════════
// 雷达障碍物识别：场地系聚类 + 近场剔除 + 上报
//
// 职责：消费 x3_lidar 整圈点云，把每个原始点经 Map_RadarToField() 换算到场地系，
// 按角度跳变并簇、按点数/尺寸过滤，多圈确认后上报。场地系换算与坐标基准只归 Map；
// 聚类在固件侧完成，桥与 web 只读"已经算好的场地系障碍物"。
//
// 处理链（每次 RADAR_OBST_PERIOD_MS）：
//   取最新整圈 → 按原始角排序 → 找最大角间隙作为起点（自然处理跨 0° 环绕）
//   → 逐点 point_passes()：剔除自身扇区回波(raw∈[265°,385°] 且 ≤450mm)/绝对近底
//     (<250mm)/超远裁掉/只留场地内，并经 Map_RadarToField 换算场地坐标
//   → 相邻点 2D 间距跳变断簇（距离自适应门限）→ 点数/尺寸过滤
//     尺寸两条判据都要过：① 包围盒边长 ≤ RADAR_OBST_MAX_SIZE_MM
//                          ② 沿扫描方向真实长度 path_mm ≤ RADAR_OBST_MAX_PATH_MM
//     ② 拦"掠射长弧"：一段面/环的包围盒可卡在上限之下，沿弧长度却远超（不是物体）。
//   → 多圈命中匹配（质心 <RADAR_OBST_MATCH_MM 记 hits）→ hits>=MIN_HITS 才上报
//   → 按到车距离升序，最多 RADAR_OBST_MAX_REPORT 条
//
// 上报帧（线上 16B = AA 0E FE <cmd> + 11B + CRC8，与 app/protocol.py 对齐、大端）：
//   0x2C 每条障碍一帧：
//        [0]    idx       u8   本条序号
//        [1..2] x         i16  场地系质心 x (mm)
//        [3..4] y         i16  场地系质心 y (mm)
//        [5]    w         u8   包围盒宽 (cm，上限 255=2550mm)
//        [6]    h         u8   包围盒高 (cm)
//        [7]    n         u8   簇内点数（上限 255）
//        [8..9] dist      u16  到车中心最近距离 (mm)
//        [10]   flags     u8   bit0=本批最后一帧 bit1=多圈确认(hits>1)
//   0x2D 每次更新一帧统计（11B）：
//        [0..1] rx,ry     i16  雷达场地位置 (mm)
//        [4]    blind     u8   自身回波扇区剔除距离上限，单位 10mm（450→45；web 画盲区圈）
//        [5..6] pts       u16  本圈处理点数
//        [7..8] rej       u16  剔除点数（近场扇区 + 超远 + 场外）
//        [9]    ncls      u8   本圈簇数（含未达确认门槛的）
//        [10]   flags     u8   bit0=已标定(雷达位姿有效) bit1=本批结束
//        kept 不单独发：固件里 kept 恒等于 pts − rej，桥端推导即可。
// ═══════════════════════════════════════════════════════════════

#include "radar_obst.h"

#include <Arduino.h>
#include <math.h>
#include <stdlib.h>

#include "chassis/Map.h"
#include "config/lidar.h"
#include "config/radar_obst.h"
#include "devices/x3_lidar/x3_lidar.h"
#include "link/link.h"

#if RADAR_OBST_EN

// ── Map 接口适配：Map 只给物理量 float，本模块的点云/上报字段是整型 ──────
// 取整只在本文件做；场地系换算仍唯一在 Map 内。
static inline int32_t ro_i32(float v) { return (int32_t)lroundf(v); }

static void ro_car_pos_i32(int32_t *x_mm, int32_t *y_mm) {
    float x = 0.0f, y = 0.0f, h_deg = 0.0f;
    Map_Pose(&x, &y, &h_deg);
    *x_mm = ro_i32(x);
    *y_mm = ro_i32(y);
}

static bool ro_radar_origin_i32(int32_t *x_mm, int32_t *y_mm) {
    float x = 0.0f, y = 0.0f;
    const bool ok = Map_RadarOrigin(&x, &y);
    *x_mm = ro_i32(x);
    *y_mm = ro_i32(y);
    return ok;
}

typedef struct {
    int32_t  cx, cy;                 // 场地系质心
    int32_t  minx, miny, maxx, maxy; // 场地系包围盒
    uint16_t n;                      // 点数
    uint16_t dmin;                   // 到车中心最近距离
    uint8_t  hits;                   // 连续命中圈数
    // 诊断用：本簇的原始角跨度与距离跨度（决定"阶梯门"参数的事实依据）
    int32_t  raw_lo, raw_hi;         // 原始角（0.01°，簇内首点的相对展开，可 >36000）
    uint16_t d_lo, d_hi;             // 距离 min/max
    // 簇沿扫描方向的真实长度（相邻点距离累加，mm）；与包围盒边长并行做尺寸过滤。
    // 掠射/背景回波连成长弧时包围盒可能不超上限，而沿弧长度远超 —— 靠它拦。
    uint16_t path_mm;
} ro_cluster_t;

static bool         s_acc_on;                                 // 本轮是否投累积栅格（供扫描函数读）
static x3_scan_t    s_scan;                                   // 4800B：静态，勿进栈
static ro_cluster_t s_now[RADAR_OBST_MAX_CLUSTERS];
static ro_cluster_t s_prv[RADAR_OBST_MAX_CLUSTERS];
static uint8_t      s_nnow, s_nprv;
static uint32_t     s_last_ms;
static uint32_t     s_last_seq;

// 最近一次"够格上报"的结果（供 radar_obst_get 读，也给判读行打印）
static ro_cluster_t s_pub[RADAR_OBST_MAX_CLUSTERS];
static uint8_t      s_npub;

static int cmp_ang(const void *a, const void *b) {
    const x3_point_t *p = (const x3_point_t *)a;
    const x3_point_t *q = (const x3_point_t *)b;
    return (int)p->ang_cdeg - (int)q->ang_cdeg;
}

// raw 角是否落在"雷达自身回波"扇区（from > to 表示跨 0°）
static bool in_self_sector(int32_t ang_cdeg) {
    int32_t a = ang_cdeg % 36000;
    if (a < 0) a += 36000;
    const int32_t f = RADAR_OBST_SELF_RAW_FROM_CDEG;
    const int32_t t = RADAR_OBST_SELF_RAW_TO_CDEG;
    if (f <= t) return (a >= f && a <= t);
    return (a >= f || a <= t);
}

#if RADAR_OBST_ACC_EN
static void acc_deposit(int32_t fx, int32_t fy);   // 定义在下方累积块，扫描循环先用到
#endif

static uint16_t dist_to_car(int32_t fx, int32_t fy, int32_t carx, int32_t cary) {
    const float dx = (float)(fx - carx), dy = (float)(fy - cary);
    const float d = sqrtf(dx * dx + dy * dy);
    return (d > 65535.0f) ? 65535u : (uint16_t)lroundf(d);
}

// 单点的全部剔除规则（唯一实现）：距离硬底/超远、自身回波扇区、场地盒。
// 抽成函数：原始点云导出也要用同一份判据标 kept/rej，两处各写一份必然不一致。
// 返回 true = 通过（保留）；同时回填场地坐标。
static bool point_passes(int32_t raw_c, int32_t d, int32_t *fx, int32_t *fy) {
    if (d < RADAR_OBST_MIN_MM || d > RADAR_OBST_MAX_MM) return false;
    if (d <= RADAR_OBST_SELF_MAX_MM && in_self_sector(raw_c)) return false;
    if (!Map_RadarToField(raw_c, d, fx, fy)) return false;        // 换算不可用（未标定/外参无效）
#if RADAR_OBST_FIELD_ONLY
    {
        const int32_t lo = -RADAR_OBST_FIELD_MARGIN_MM;
        const int32_t hi = RADAR_OBST_FIELD_MM + RADAR_OBST_FIELD_MARGIN_MM;
        if (*fx < lo || *fx > hi || *fy < lo || *fy > hi) return false;
    }
#endif
    return true;
}

// 簇收尾：点数/尺寸过滤后收进本圈结果。
// 尺寸两条口径任一超限即丢：
//   ① 包围盒边长 —— 二维上就很大的团块；
//   ② 沿扫描方向的真实长度 path_mm —— 长弧（包围盒可能不超限，弧长会超）。
static void commit_cluster(const ro_cluster_t *c) {
    if (c->n < RADAR_OBST_MIN_PTS) return;
    if ((c->maxx - c->minx) > RADAR_OBST_MAX_SIZE_MM) return;
    if ((c->maxy - c->miny) > RADAR_OBST_MAX_SIZE_MM) return;
    if (c->path_mm > RADAR_OBST_MAX_PATH_MM) return;
    if (s_nnow >= RADAR_OBST_MAX_CLUSTERS) return;
    s_now[s_nnow++] = *c;
}

// 以单个已保留点为起点开一簇（同时初始化诊断用的角/距离跨度）
static void cluster_begin(ro_cluster_t *c, int32_t fx, int32_t fy, int32_t d, int32_t raw_u,
                          int32_t carx, int32_t cary) {
    c->cx = fx; c->cy = fy;
    c->minx = c->maxx = fx; c->miny = c->maxy = fy;
    c->n = 1;
    c->dmin = dist_to_car(fx, fy, carx, cary);
    c->raw_lo = c->raw_hi = raw_u;
    c->d_lo = c->d_hi = (uint16_t)d;
    c->path_mm = 0;
}

static void obst_cluster_scan(int32_t carx, int32_t cary, uint16_t *pts_out, uint16_t *rej_out, uint16_t *kept_out) {
    uint16_t pts = 0, rej = 0, kept = 0;
    s_nnow = 0;
    if (s_scan.n < 2) { *pts_out = 0; *rej_out = 0; *kept_out = 0; return; }

    qsort(s_scan.pts, s_scan.n, sizeof(x3_point_t), cmp_ang);

    // 环扫起点 = 最大角间隙之后（避免把跨 0° 的同一障碍切成两簇）
    uint32_t gap = 0; uint16_t i0 = 0;
    for (uint16_t i = 0; i < s_scan.n; i++) {
        const uint16_t a0 = s_scan.pts[i].ang_cdeg;
        const uint16_t a1 = s_scan.pts[(uint16_t)((i + 1) % s_scan.n)].ang_cdeg;
        const uint32_t g = (uint32_t)((a1 + 36000u - a0) % 36000u);
        if (g > gap) { gap = g; i0 = (uint16_t)((i + 1) % s_scan.n); }
    }

    ro_cluster_t cur;
    bool open = false;
    int32_t prevx = 0, prevy = 0;
    // 原始角"展开"（unwrapped）：排序后的序列在环扫起点之后单调增，只在跨 0° 处掉一次；
    // 展开后可直接用 raw_lo..raw_hi 表达一个簇的角跨度（诊断/阶梯门都要这个事实）。
    int32_t raw_off = 0, prev_raw_c = 0;

    for (uint16_t k = 0; k < s_scan.n; k++) {
        const uint16_t i = (uint16_t)((i0 + k) % s_scan.n);
        const int32_t d = (int32_t)s_scan.pts[i].dist_mm;
        const int32_t raw_c = (int32_t)s_scan.pts[i].ang_cdeg;
        if (k > 0 && raw_c < prev_raw_c) raw_off += 36000;   // 跨 0° 一次
        prev_raw_c = raw_c;
        const int32_t raw_u = raw_c + raw_off;
        pts++;

        int32_t fx = 0, fy = 0;
        const bool ok = point_passes(raw_c, d, &fx, &fy);
        if (!ok) {                       // 剔除点同时断簇（点被剔掉 = 该处没有可用回波）
            rej++;
            if (open) { commit_cluster(&cur); open = false; }
            continue;
        }
        kept++;
#if RADAR_OBST_ACC_EN
        if (s_acc_on) acc_deposit(fx, fy);    // 多圈累积：只投通过剔除的点
#endif

        if (!open) {
            cluster_begin(&cur, fx, fy, d, raw_u, carx, cary);
            open = true;
        } else {
            const float jdx = (float)(fx - prevx), jdy = (float)(fy - prevy);
            const float jump = sqrtf(jdx * jdx + jdy * jdy);
            const float lim_abs = (float)RADAR_OBST_JUMP_MM;
            const float lim_rel = (float)d * RADAR_OBST_JUMP_RATIO;
            const float lim = (lim_abs > lim_rel) ? lim_abs : lim_rel;
            if (jump > lim) {            // 跳变：收尾并另起一簇
                commit_cluster(&cur);
                cluster_begin(&cur, fx, fy, d, raw_u, carx, cary);
            } else {                     // 并入当前簇
                if (fx < cur.minx) cur.minx = fx;
                if (fx > cur.maxx) cur.maxx = fx;
                if (fy < cur.miny) cur.miny = fy;
                if (fy > cur.maxy) cur.maxy = fy;
                cur.cx += fx; cur.cy += fy; cur.n++;
                if (raw_u < cur.raw_lo) cur.raw_lo = raw_u;
                if (raw_u > cur.raw_hi) cur.raw_hi = raw_u;
                // 沿扫描方向的真实长度：相邻两点的距离累加（跳变点已在上面的
                // jump>lim 分支断簇，所以这里累加的都是"同一目标上的相邻回波"）。
                const uint32_t step = (uint32_t)lroundf(jump);
                cur.path_mm = (uint16_t)((cur.path_mm + step > 65535u) ? 65535u : cur.path_mm + step);
                if (d < cur.d_lo) cur.d_lo = (uint16_t)d;
                if (d > cur.d_hi) cur.d_hi = (uint16_t)d;
                const uint16_t dd = dist_to_car(fx, fy, carx, cary);
                if (dd < cur.dmin) cur.dmin = dd;
            }
        }
        prevx = fx; prevy = fy;
    }
    if (open) commit_cluster(&cur);

    // 质心 = 累加和 / n
    for (uint8_t c = 0; c < s_nnow; c++) {
        if (s_now[c].n > 0) {
            s_now[c].cx /= (int32_t)s_now[c].n;
            s_now[c].cy /= (int32_t)s_now[c].n;
        }
    }

    *pts_out = pts; *rej_out = rej; *kept_out = kept;
}

// 跨圈命中匹配：质心距离 < RADAR_OBST_MATCH_MM 视为同一障碍
static void obst_persist_and_publish(void) {
    for (uint8_t c = 0; c < s_nnow; c++) {
        s_now[c].hits = 1;
        for (uint8_t p = 0; p < s_nprv; p++) {
            const int32_t dx = s_now[c].cx - s_prv[p].cx;
            const int32_t dy = s_now[c].cy - s_prv[p].cy;
            if ((int32_t)lroundf(sqrtf((float)(dx * dx + dy * dy))) <= RADAR_OBST_MATCH_MM) {
                const uint16_t h = (uint16_t)s_prv[p].hits + 1u;
                s_now[c].hits = (h > 250u) ? 250u : (uint8_t)h;
                break;
            }
        }
    }
    memcpy(s_prv, s_now, sizeof(ro_cluster_t) * s_nnow);
    s_nprv = s_nnow;

    // 够格的收集出来，按到车距离升序（最多 MAX_REPORT 条）
    s_npub = 0;
    for (uint8_t c = 0; c < s_nnow && s_npub < RADAR_OBST_MAX_CLUSTERS; c++) {
        if (s_now[c].hits < RADAR_OBST_MIN_HITS) continue;
        s_pub[s_npub++] = s_now[c];
    }
    for (uint8_t a = 1; a < s_npub; a++) {            // 插入排序（最多 8 条）
        const ro_cluster_t key = s_pub[a];
        int16_t b = (int16_t)a - 1;
        while (b >= 0 && s_pub[b].dmin > key.dmin) { s_pub[b + 1] = s_pub[b]; b--; }
        s_pub[b + 1] = key;
    }
    if (s_npub > RADAR_OBST_MAX_REPORT) s_npub = RADAR_OBST_MAX_REPORT;
}

// ═══ 多圈累积栅格（场地系）═══════════════════════════════════════
// 赛时障碍物不动 ⇒ 把每圈回波投到场地系栅格反复叠加，轮廓由"多圈合并"长出来，
// 弥补 X3 单圈 0.66°/点 的稀疏（单圈 0.7m 处柱子只有 2~4 点）。
// 只在【车没动】时累积：车一动，同一场地格仍会被新回波命中，但旧格因持续衰减
// 自然淡出；因此不需要额外判静止（衰减就是时间窗）。
#if RADAR_OBST_ACC_EN
#define RO_GW ((RADAR_OBST_GRID_SPAN_MM + RADAR_OBST_GRID_MM - 1) / RADAR_OBST_GRID_MM)
#define RO_GN (RO_GW * RO_GW)
static uint8_t  s_grid[RO_GN];                 // 命中累积值（u8）
static uint32_t s_acc_frames;                  // 累积过多少圈（诊断）
static uint32_t s_acc_cleared_ms;              // 最近一次清零时刻
static uint16_t s_decay_ctr;                   // 衰减节流计数
static int32_t  s_prev_carx = INT32_MIN, s_prev_cary = INT32_MIN;
static int32_t  s_radar_ox, s_radar_oy;        // 本帧雷达场地位置（沉积算束间距用）

static inline int ro_gx(int32_t fx) { return (int)(fx / RADAR_OBST_GRID_MM); }
static inline int ro_gidx(int gx, int gy) { return gy * RO_GW + gx; }
static inline bool ro_in(int gx, int gy) {
    return gx >= 0 && gy >= 0 && gx < RO_GW && gy < RO_GW;
}

void radar_obst_accum_clear(void) {
    memset(s_grid, 0, sizeof s_grid);
    s_acc_frames = 0;
    s_decay_ctr = 0;
    s_prev_carx = INT32_MIN; s_prev_cary = INT32_MIN;
    s_acc_cleared_ms = millis();
}

static void acc_bump(int gx, int gy) {
    if (!ro_in(gx, gy)) return;
    const uint16_t nv = (uint16_t)s_grid[ro_gidx(gx, gy)] + RADAR_OBST_ACC_HIT;
    s_grid[ro_gidx(gx, gy)] = (uint8_t)(nv > RADAR_OBST_ACC_MAX ? RADAR_OBST_ACC_MAX : nv);
}

// 把本圈点投进栅格（只投"已通过剔除"的点，调用方保证）。
// fx 为场地系 x；束间距用 |fx|（雷达场地 x 近 0 时距离最小，端点近似够用）。
// 关键：束间距 > 栅格时膨胀成 3×3，让"同一物体被相邻两束打到"的两格连起来。
static void acc_deposit(int32_t fx, int32_t fy) {
    const int gx = ro_gx(fx), gy = ro_gx(fy);
    // 束间距(mm) = 距离(mm) × 角步长(rad)；用场地 x 与雷达 x 之差近似距离
    const int32_t dxr = fx - s_radar_ox, dyr = fy - s_radar_oy;
    const int32_t r2 = dxr * dxr + dyr * dyr;
    const int32_t spacing_mm =
        (int32_t)(sqrtf((float)r2) * (float)RADAR_OBST_ANG_STEP_CDEG / 10000.0f * 0.0174533f);
    if (spacing_mm > RADAR_OBST_GRID_MM) {          // 膨胀：连起相邻束
        for (int dy = -1; dy <= 1; dy++)
            for (int dx = -1; dx <= 1; dx++) acc_bump(gx + dx, gy + dy);
    } else {
        acc_bump(gx, gy);
    }
}

// 每圈统一衰减（近似时间窗：ACC_HIT 圈内没再被命中就掉到门限下）
static void acc_decay(void) {
    for (uint32_t i = 0; i < RO_GN; i++) {
        const uint8_t v = s_grid[i];
        if (v == 0) continue;
        s_grid[i] = (uint8_t)(v - 1);          // 下界 0（v=1 时减到 0）
    }
}

// 按"车在动/静止"选择衰减节奏：
//   静止 → 每 RADAR_OBST_ACC_DECAY_EVERY 帧减 1（长记忆 ~10s，静态障碍累积轮廓）
//   移动 → 每帧减 1（短记忆 ~1.2s，旧位置快速淡出，不留幽灵障碍）
static void acc_decay_step(int32_t carx, int32_t cary) {
    bool moving = true;
    if (s_prev_carx != INT32_MIN) {
        const int32_t dx = carx - s_prev_carx, dy = cary - s_prev_cary;
        moving = (dx * dx + dy * dy) > (int32_t)RADAR_OBST_ACC_MOVE_MM * RADAR_OBST_ACC_MOVE_MM;
    }
    s_prev_carx = carx; s_prev_cary = cary;
    if (moving) { s_decay_ctr = 0; acc_decay(); return; }
    if (++s_decay_ctr >= RADAR_OBST_ACC_DECAY_EVERY) { s_decay_ctr = 0; acc_decay(); }
}

// 连通域聚类（8 邻域，迭代式栈；无递归、无动态分配）
// 输出到 s_now（复用同一结构：cx/cy 为质心，min/max 为包围盒，n 为命中格数）
static uint8_t s_seen[RO_GN];                  // 访问标记（按帧清）
static uint16_t s_stack[RO_GN];                // 迭代栈
static void acc_cluster(int32_t carx, int32_t cary) {
    s_nnow = 0;
    memset(s_seen, 0, sizeof s_seen);
    for (int gy = 0; gy < (int)RO_GW; gy++) {
        for (int gx = 0; gx < (int)RO_GW; gx++) {
            const int idx0 = ro_gidx(gx, gy);
            if (s_seen[idx0] || s_grid[idx0] < RADAR_OBST_ACC_MIN) continue;
            // 泛洪
            int sp = 0;
            s_stack[sp++] = (uint16_t)idx0;
            s_seen[idx0] = 1;
            int32_t sumx = 0, sumy = 0, mnx = 0, mxx = 0, mny = 0, mxy = 0, cnt = 0;
            int32_t dmin = 0x7FFFFFFF;
            while (sp > 0) {
                const uint16_t ci = s_stack[--sp];
                const int cx = ci % RO_GW, cy = ci / RO_GW;
                const int32_t px = (int32_t)cx * RADAR_OBST_GRID_MM + RADAR_OBST_GRID_MM / 2;
                const int32_t py = (int32_t)cy * RADAR_OBST_GRID_MM + RADAR_OBST_GRID_MM / 2;
                if (cnt == 0) { mnx = mxx = px; mny = mxy = py; }
                else {
                    if (px < mnx) mnx = px; if (px > mxx) mxx = px;
                    if (py < mny) mny = py; if (py > mxy) mxy = py;
                }
                sumx += px; sumy += py; cnt++;
                const int32_t dd = (int32_t)dist_to_car(px, py, carx, cary);
                if (dd < dmin) dmin = dd;
                for (int dy = -1; dy <= 1; dy++) {
                    for (int dx = -1; dx <= 1; dx++) {
                        const int nx = cx + dx, ny = cy + dy;
                        if (!ro_in(nx, ny)) continue;
                        const int ni = ro_gidx(nx, ny);
                        if (s_seen[ni] || s_grid[ni] < RADAR_OBST_ACC_MIN) continue;
                        s_seen[ni] = 1;
                        if (sp < (int)RO_GN) s_stack[sp++] = (uint16_t)ni;
                    }
                }
            }
            // 尺寸过滤（累积域放宽上限，墙仍挡）
            if ((mxx - mnx) > RADAR_OBST_ACC_MAX_SIZE_MM) continue;
            if ((mxy - mny) > RADAR_OBST_ACC_MAX_SIZE_MM) continue;
            if (s_nnow >= RADAR_OBST_MAX_CLUSTERS) continue;
            ro_cluster_t c;
            c.cx = sumx / cnt; c.cy = sumy / cnt;
            c.minx = mnx; c.maxx = mxx; c.miny = mny; c.maxy = mxy;
            c.n = (uint16_t)(cnt > 65535 ? 65535 : cnt);
            c.dmin = (uint16_t)(dmin > 65535 ? 65535 : dmin);
            c.hits = RADAR_OBST_MIN_HITS;      // 栅格簇天然是多圈观测，标为已确认
            s_now[s_nnow++] = c;
        }
    }
}
#else   // RADAR_OBST_ACC_EN == 0
void radar_obst_accum_clear(void) {}
#endif  // RADAR_OBST_ACC_EN

// ── 上报 ──────────────────────────────────────────────────────
static void send_obst_frame(uint8_t idx, const ro_cluster_t *c, bool last) {
    int32_t wmm = c->maxx - c->minx, hmm = c->maxy - c->miny;
    uint8_t w = (uint8_t)((wmm + 5) / 10); if (w == 0) w = 1;   // cm，上限 255
    uint8_t h = (uint8_t)((hmm + 5) / 10); if (h == 0) h = 1;
    uint8_t n = (uint8_t)(c->n > 255u ? 255u : c->n);
    const uint16_t x = (uint16_t)(int16_t)c->cx, y = (uint16_t)(int16_t)c->cy;
    const uint8_t fl = (uint8_t)((last ? 0x01 : 0x00) | (c->hits > 1 ? 0x02 : 0x00));
    const uint8_t f[13] = {0xFE, 0x2C, idx,
                           (uint8_t)(x >> 8), (uint8_t)x,
                           (uint8_t)(y >> 8), (uint8_t)y,
                           w, h, n,
                           (uint8_t)(c->dmin >> 8), (uint8_t)c->dmin, fl};
    link_tx_usb(f, sizeof f);
}

static void send_stat_frame(uint16_t pts, uint16_t rej, uint8_t ncls) {
    int32_t ox = 0, oy = 0;
    const bool have = ro_radar_origin_i32(&ox, &oy);
    // 自身回波扇区的距离上限上报给网页画盲区圈（圈内 + 扇区内的点不报，是已知代价）
    const uint8_t ub = (uint8_t)(RADAR_OBST_SELF_MAX_MM / 10);   // 10mm 单位
    const uint16_t ux = (uint16_t)(int16_t)ox, uy = (uint16_t)(int16_t)oy;
    const uint8_t f[13] = {0xFE, 0x2D,
                           (uint8_t)(ux >> 8), (uint8_t)ux,
                           (uint8_t)(uy >> 8), (uint8_t)uy,
                           ub,
                           (uint8_t)(pts >> 8), (uint8_t)pts,
                           (uint8_t)(rej >> 8), (uint8_t)rej,
                           ncls,
                           (uint8_t)((have ? 0x01 : 0x00) | 0x02)};
    link_tx_usb(f, sizeof f);
}

void radar_obst_tick(void) {
    const uint32_t now = millis();
    if (now - s_last_ms < RADAR_OBST_PERIOD_MS) return;
    s_last_ms = now;
    if (!x3_lidar_take_scan(&s_scan)) return;
    if (s_scan.seq == s_last_seq) return;          // 同一圈不重复算/重复发
    s_last_seq = s_scan.seq;

    int32_t carx = 0, cary = 0;
    ro_car_pos_i32(&carx, &cary);

#if RADAR_OBST_RAWDUMP_EN
    // ── 原始点云导出（排障）───────────────────────────────────
    // 目的：假簇到底是"哪些原始点连起来的、在哪一段 raw/距离上"，只能看原始点云。
    // 格式：[ROP] <i> <raw_cdeg> <dist_mm> <fx> <fy> <kept|rej>
    //   raw_cdeg 用原始角（0.01°）；fx/fy = 场地系（未通过剔除的点也打印，便于看边界）
    {
        int32_t ox = 0, oy = 0;
        ro_radar_origin_i32(&ox, &oy);
        float hx = 0.0f, hy = 0.0f, h_deg = 0.0f;
        Map_Pose(&hx, &hy, &h_deg);
        Serial.printf("[ROD] seq=%lu n=%u car(%ld,%ld) yaw=%d radar(%ld,%ld) b0=%d pts=%u\n",
                      (unsigned long)s_scan.seq, (unsigned)s_scan.n,
                      (long)carx, (long)cary, (int)lroundf(h_deg * 100.0f),
                      (long)ox, (long)oy, (int)RADAR_ZERO_CW_CDEG, (unsigned)s_scan.n);
        for (uint16_t i = 0; i < s_scan.n; i++) {
            const int32_t d = (int32_t)s_scan.pts[i].dist_mm;
            const int32_t raw_c = (int32_t)s_scan.pts[i].ang_cdeg;
            int32_t fx = 0, fy = 0;
            const bool ok = point_passes(raw_c, d, &fx, &fy);   // 与主链同一份判据
            Serial.printf("[ROP] %u %ld %ld %ld %ld %s\n",
                          (unsigned)i, (long)raw_c, (long)d, (long)fx, (long)fy,
                          ok ? "kept" : "rej");
        }
        Serial.println("[RODEND]");
    }
#endif

    uint16_t pts = 0, rej = 0, kept = 0;
#if RADAR_OBST_ACC_EN
    // 累积模式：本圈点先衰减+投栅格，再用栅格连通域聚类当"本圈结果"
    s_acc_on = true;
    ro_radar_origin_i32(&s_radar_ox, &s_radar_oy);   // 沉积算束间距用
    acc_decay_step(carx, cary);
    obst_cluster_scan(carx, cary, &pts, &rej, &kept);   // 内部顺带 acc_deposit
    s_acc_on = false;
    s_acc_frames++;
    acc_cluster(carx, cary);                            // 用累积栅格出簇
    s_nprv = 0;                                         // 栅格簇自带时间窗，无需跨圈匹配
    s_npub = 0;
    for (uint8_t c = 0; c < s_nnow && s_npub < RADAR_OBST_MAX_CLUSTERS; c++) {
        s_pub[s_npub++] = s_now[c];
    }
    for (uint8_t a = 1; a < s_npub; a++) {
        const ro_cluster_t key = s_pub[a];
        int16_t b = (int16_t)a - 1;
        while (b >= 0 && s_pub[b].dmin > key.dmin) { s_pub[b + 1] = s_pub[b]; b--; }
        s_pub[b + 1] = key;
    }
    if (s_npub > RADAR_OBST_MAX_REPORT) s_npub = RADAR_OBST_MAX_REPORT;
#else
    obst_cluster_scan(carx, cary, &pts, &rej, &kept);
    obst_persist_and_publish();
#endif

    for (uint8_t i = 0; i < s_npub; i++) send_obst_frame(i, &s_pub[i], false);
    send_stat_frame(pts, rej, s_nnow);             // 统计帧收尾（flags bit1=本批结束）

#if RADAR_MAP_DIAG_EN
    Serial.printf("[RO] pts=%u rej=%u kept=%u cls=%u rep=%u", pts, rej, kept, s_nnow, s_npub);
#if RADAR_OBST_ACC_EN
    Serial.printf(" acc=%lu圈/%umm格", (unsigned long)s_acc_frames, (unsigned)RADAR_OBST_GRID_MM);
#endif
    for (uint8_t i = 0; i < s_npub; i++) {
        Serial.printf(" | #%u (%ld,%ld) %ldx%ldmm n=%u d=%umm h=%u",
                      (unsigned)i, (long)s_pub[i].cx, (long)s_pub[i].cy,
                      (long)(s_pub[i].maxx - s_pub[i].minx), (long)(s_pub[i].maxy - s_pub[i].miny),
                      (unsigned)s_pub[i].n, (unsigned)s_pub[i].dmin, (unsigned)s_pub[i].hits);
        // 原始角/距离跨度 + 沿弧长度：判"真障碍（紧致）vs 掠射面/环（长弧）"的事实依据
        Serial.printf(" rawU=%ld..%ld rng=%u..%u path=%u",
                      (long)s_pub[i].raw_lo, (long)s_pub[i].raw_hi,
                      (unsigned)s_pub[i].d_lo, (unsigned)s_pub[i].d_hi,
                      (unsigned)s_pub[i].path_mm);
    }
    Serial.println();
#endif
}

uint8_t radar_obst_count(void) { return s_npub; }

bool radar_obst_get(uint8_t idx, int32_t *fx, int32_t *fy,
                    uint16_t *w, uint16_t *h, uint16_t *n, uint16_t *dist) {
    if (idx >= s_npub) return false;
    const ro_cluster_t *c = &s_pub[idx];
    if (fx) *fx = c->cx;
    if (fy) *fy = c->cy;
    if (w)  *w  = (uint16_t)(c->maxx - c->minx);
    if (h)  *h  = (uint16_t)(c->maxy - c->miny);
    if (n)  *n  = c->n;
    if (dist) *dist = c->dmin;
    return true;
}

#else   // RADAR_OBST_EN == 0

void radar_obst_tick(void) {}
void radar_obst_accum_clear(void) {}     // 0x06 标定入口无条件调用，关闭时给空实现
uint8_t radar_obst_count(void) { return 0; }
bool radar_obst_get(uint8_t, int32_t *, int32_t *, uint16_t *, uint16_t *, uint16_t *, uint16_t *) { return false; }

#endif  // RADAR_OBST_EN
