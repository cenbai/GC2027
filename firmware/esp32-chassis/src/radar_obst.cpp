// ═══════════════════════════════════════════════════════════════
// 雷达障碍物识别：场地系聚类 + 近场剔除 + 上报（2026-10-06）
//
// 为什么做在 ESP32：点云→场地系的换算只有 map.cpp 有（外参 config/lidar.h），
// 按架构红线"地图唯一维护者 = ESP32 map.cpp，上位机绝不自己推算位置"，
// 所以聚类也在固件侧完成，只把"已经算好的场地系障碍物"发给桥与 web。
//
// 双核执行位置（RADAR_TASK_EN=1 默认）：聚类 2.8~3.4ms/次（5Hz）是 core1 实时路径
// 上唯一 >1ms 的稳态尖峰，搬到 core0 后台任务；core1 主循环只读结果快照、发帧。
// 跨核数据只有两份不可变快照（seqlock）：map 位姿（core1→core0）与聚类结果
// （core0→core1）。共享可变数据只有两个单写标志（s_task_ok、s_acc_clear_gen），
// USB 发送统一经 usb_tx 队列（core0 usbtx 单写者，见 link/usb_tx.h）。
// 原始点云导出（RAWDUMP）要逐点打印，打开时自动退回 loop 内联（见下方开关）。
//
// 处理链（每次 RADAR_OBST_PERIOD_MS）：
//   取最新整圈 → 按原始角排序 → 找最大角间隙作为起点（自然处理跨 0° 环绕）
//   → 逐点 point_passes()：剔除自身扇区回波(raw∈[265°,385°] 且 ≤450mm)/绝对近底
//     (<250mm)/超远裁掉/只留场地内，并通过 map_radar_to_field_at（位姿用快照）
//     换算场地坐标
//   → 相邻点 2D 间距跳变断簇（距离自适应门限）→ 点数/尺寸过滤
//     尺寸用两条判据（都要过）：① 包围盒边长 ≤ MAX_SIZE_MM
//                                ② **沿扫描方向真实长度 path_mm ≤ MAX_PATH_MM**
//     ② 是 2026-10-07 排假簇时补的：掠射长弧的包围盒可能卡在上限之下（实测
//     1035×1128mm < 1200），但沿弧长度 1546mm 明显不是物体。详见技术债 §9.32。
//   → 多圈命中匹配（质心 <RADAR_OBST_MATCH_MM 记 hits）→ hits>=MIN_HITS 才上报
//   → 按到车距离升序，最多 RADAR_OBST_MAX_REPORT 条
//
// 上报帧（15B 定长，payload = 0xFE <cmd> + 11B，与 app/protocol.py 对齐、大端）：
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
//        [4]    blind     u8   自身回波扇区剔除距离上限，单位 10mm（450→45）
//                              （web 用它画"盲区圈"）
//        [5..6] pts       u16  本圈处理点数
//        [7..8] rej       u16  剔除点数（近场扇区 + 超远 + 场外）
//        [9]    ncls      u8   本圈簇数（含未达确认门槛的）
//        [10]   flags     u8   bit0=已标定(雷达位姿有效) bit1=本批结束
//        kept 不单独发：固件里 kept 恒等于 pts − rej，桥端推导即可。
//        （v1 把 pts/rej 放 u8，实测 310 点时双双饱和成 255，读数骗人。）
// ═══════════════════════════════════════════════════════════════

#include "radar_obst.h"

#include <Arduino.h>
#include "link/usb_tx.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "chassis_config.h"
#include "map.h"
#include "devices/x3_lidar/x3_lidar.h"
#include "link/link.h"

#if RADAR_OBST_EN

// ── 执行位置开关 ─────────────────────────────────────────────────
// 原始点云导出（排障）依赖逐点 Serial 打印，且 USB 只能有 core1 一个写者，
// 因此导出打开时强制回到 loop 内联聚类（单核路径，行为与旧实现一致）。
#if RADAR_OBST_RAWDUMP_EN
#undef RADAR_TASK_EN
#define RADAR_TASK_EN 0
#endif

typedef struct {
    int32_t  cx, cy;                 // 场地系质心
    int32_t  minx, miny, maxx, maxy; // 场地系包围盒
    uint16_t n;                      // 点数
    uint16_t dmin;                   // 到车中心最近距离
    uint8_t  hits;                   // 连续命中圈数
    // 诊断用：本簇的原始角跨度与距离跨度（决定"阶梯门"参数的事实依据）
    int32_t  raw_lo, raw_hi;         // 原始角（0.01°，簇内首点的相对展开，可 >36000）
    uint16_t d_lo, d_hi;             // 距离 min/max
    // 【实测依据 2026-10-07】簇沿扫描方向的**真实长度**（相邻点距离累加，mm）。
    // 为什么必须用它而不是包围盒边长：掠射/背景回波会连成一条**长弧**，
    // 弧的 bbox 对角线以下可能不到上限，但沿弧的真实长度远超上限。实测假簇
    // raw 114.6°..147.4°（32.8°）@2.4m ⇒ 弧长 ≈2450×0.573 ≈ **1404mm**，
    // 而 bbox 只有 1050×860mm（<1200 上限）⇒ 旧判据放过了它；
    // 同一圈真障碍 raw 149.0°..150.8°（1.9°）@715mm ⇒ 弧长仅 ≈23mm。
    uint16_t path_mm;
} ro_cluster_t;

// ── 聚类状态：归"聚类执行者"所有（core0 任务；未下放时是 loop）──────────
// 下放后 core1 不读这些变量，只读下面的结果快照（s_res→s_emit），单写者语义。
static bool         s_acc_on;                                 // 本轮是否投累积栅格（供扫描函数读）
static x3_scan_t    s_scan;                                   // 4800B：静态，勿进栈
static ro_cluster_t s_now[RADAR_OBST_MAX_CLUSTERS];
static ro_cluster_t s_prv[RADAR_OBST_MAX_CLUSTERS];
static uint8_t      s_nnow, s_nprv;
static uint32_t     s_last_ms;                                // 内联回退路径的节流
static uint32_t     s_last_seq;                               // 已消费圈序号
// 最近一次"够格上报"的结果（聚类执行者写，跨核时经下方快照发布）
static ro_cluster_t s_pub[RADAR_OBST_MAX_CLUSTERS];
static uint8_t      s_npub;

// ── 结果快照（core0 → core1）：seqlock，单写者 core0 / 单读者 core1 ────
typedef struct {
    ro_cluster_t pub[RADAR_OBST_MAX_REPORT];
    int32_t  ox, oy;        // 本批位姿快照里的雷达场地位置（0x2D 用）
    uint32_t seq;           // 批次序号（每算完一批 +1）
    uint32_t acc_frames;    // 累积模式圈数（诊断；ACC 关闭时恒 0）
    uint16_t pts, rej;
    uint8_t  npub, ncls;
    uint8_t  calib_ok;
} ro_result_t;

static ro_result_t       s_res;              // core0 写
static volatile uint32_t s_res_seq;          // 奇=写入中
static uint32_t          s_res_produced;     // core0：已产出的批次数

// core1 侧：最近一次已发送结果（radar_obst_get/count 与判读行读它）
static ro_cluster_t s_emit[RADAR_OBST_MAX_REPORT];
static uint8_t      s_nemit;
static uint8_t      s_ncls_emit;
static uint16_t     s_pts_emit, s_rej_emit;
static uint32_t     s_acc_frames_emit;
static uint32_t     s_last_emit_ms;          // 最近一次成功发批的时刻（批次健康判据）

#if RADAR_TASK_EN
static volatile bool s_task_ok;              // 任务创建成功；否则 tick 回退内联
// 清累积栅格的"世代"：core1 只 ++gen，core0 记已清理到的 gen。
// 不用"置位/清位"请求位：core0 读→memset→写 false 的窗口里会吞掉 core1 的新置位。
static volatile uint32_t s_acc_clear_gen;
// 硬约束：聚类任务必须在 core0。放到 core1 会以 prio3 抢占 loopTask(prio1)，
// 直接推翻"core1 实时域不被后台工作打断"这一前提。
static_assert(RADAR_TASK_CORE == 0, "radar task must run on core0 (core1 = realtime domain)");
#endif

// 结果快照发布/读取（与 map 位姿快照同一套 seqlock 约定：序号奇=写入中，
// 双侧 __sync_synchronize() 建立 release/acquire；有界重试不阻塞）。
static void res_publish(const ro_result_t *r) {
    s_res_seq++;
    __sync_synchronize();
    s_res = *r;
    __sync_synchronize();
    s_res_seq++;
}

static bool res_read(ro_result_t *out) {
    for (uint32_t i = 0; i < 64; i++) {
        const uint32_t s1 = s_res_seq;
        if (s1 & 1u) continue;
        __sync_synchronize();
        const ro_result_t r = s_res;
        __sync_synchronize();
        if (s1 == s_res_seq) { *out = r; return true; }
    }
    return false;
}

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

// 单点的全部剔除规则（**唯一实现**）：距离硬底/超远、自身回波扇区、场地盒。
// 为什么抽成函数：原始点云导出（RADAR_OBST_RAWDUMP_EN）也要标出"这个点会被保留还是
// 剔除"。若在导出里各写一份判断，两边迟早不一致，排障时就会看到"导出说 kept、
// 主链却说 rej"这种自己骗自己的数据（本文件 2026-10-07 排假簇时就靠它对齐）。
// 返回 true = 通过（保留）；同时回填场地坐标。
// pose 由调用方给（core0 用 map 快照；内联回退同样用快照）——本函数不读全局状态，
// 因此可以直接在 core0 任务里跑。
static bool point_passes(const map_radar_pose_t *pose, int32_t raw_c, int32_t d,
                         int32_t *fx, int32_t *fy) {
    if (d < RADAR_OBST_MIN_MM || d > RADAR_OBST_MAX_MM) return false;
    if (d <= RADAR_OBST_SELF_MAX_MM && in_self_sector(raw_c)) return false;
    if (!map_radar_to_field_at(pose, raw_c, d, fx, fy)) return false;   // 未标定
#if RADAR_OBST_FIELD_ONLY
    {
        const int32_t lo = -RADAR_OBST_FIELD_MARGIN_MM;
        const int32_t hi = RADAR_OBST_FIELD_MM + RADAR_OBST_FIELD_MARGIN_MM;
        if (*fx < lo || *fx > hi || *fy < lo || *fy > hi) return false;
    }
#endif
    return true;
}

// 簇收尾：点数/尺寸过滤后收进本圈结果
// 尺寸过滤用两个口径，任一超限即丢：
//   ① 包围盒边长（旧口径）——抓"二维上就很大"的团块；
//   ② **沿扫描方向的真实长度** path_mm（2026-10-07 新增）——抓**长弧**。
// ②是必须的：实测假簇是一段 raw 32.8° @2.4m 的掠射弧，bbox 1050×860mm
// 卡在 1200 上限之下（旧口径放过），而弧长 1404mm（新口径拦下）。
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

static void obst_cluster_scan(const map_radar_pose_t *pose, int32_t carx, int32_t cary,
                              uint16_t *pts_out, uint16_t *rej_out, uint16_t *kept_out) {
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
        const bool ok = point_passes(pose, raw_c, d, &fx, &fy);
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

// 真正的清零动作：只能由"栅格所有者"执行（core0 任务；未下放时是 loop）。
static void acc_clear_now(void) {
    memset(s_grid, 0, sizeof s_grid);
    s_acc_frames = 0;
    s_decay_ctr = 0;
    s_prev_carx = INT32_MIN; s_prev_cary = INT32_MIN;
    s_acc_cleared_ms = millis();
}

// 清空多圈累积栅格（map_calibrate 在 core1 调用）。下放时栅格归 core0 任务所有：
// 这里只递增世代号，任务下一批起始比较并执行——core1 不写 core0 的数据结构。
void radar_obst_accum_clear(void) {
#if RADAR_TASK_EN
    if (s_task_ok) { s_acc_clear_gen++; __sync_synchronize(); return; }
#endif
    acc_clear_now();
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

// ── 聚类主流程（唯一实现：core0 任务与 loop 内联回退共用）────────────
// 输入 s_scan（已由 x3_lidar_take_scan 拷好）+ 位姿快照；输出到模块静态
// s_now/s_nnow、s_pub/s_npub。无阻塞、无 USB 写、无日志 ⇒ 可以整体搬核。
static void radar_process_scan(const map_radar_pose_t *pose,
                               uint16_t *pts_out, uint16_t *rej_out, uint16_t *kept_out) {
    const int32_t carx = pose->cx, cary = pose->cy;
    uint16_t pts = 0, rej = 0, kept = 0;
#if RADAR_OBST_ACC_EN
#if RADAR_TASK_EN
    static uint32_t s_acc_cleared_gen;       // 仅聚类执行者（core0）读写
    if (s_acc_clear_gen != s_acc_cleared_gen) {
        acc_clear_now();
        s_acc_cleared_gen = s_acc_clear_gen;
    }
#endif
    // 累积模式：本圈点先衰减+投栅格，再用栅格连通域聚类当"本圈结果"
    s_acc_on = true;
    s_radar_ox = pose->ox;
    s_radar_oy = pose->oy;      // 沉积算束间距用
    acc_decay_step(carx, cary);
    obst_cluster_scan(pose, carx, cary, &pts, &rej, &kept);   // 内部顺带 acc_deposit
    s_acc_on = false;
    s_acc_frames++;
    acc_cluster(carx, cary);
    s_nprv = 0;                                          // 栅格簇自带时间窗，无需跨圈匹配
    s_npub = 0;
    for (uint8_t c = 0; c < s_nnow && s_npub < RADAR_OBST_MAX_CLUSTERS; c++) {
        s_pub[s_npub++] = s_now[c];
    }
    for (uint8_t a = 1; a < s_npub; a++) {               // 按到车距离升序
        const ro_cluster_t key = s_pub[a];
        int16_t b = (int16_t)a - 1;
        while (b >= 0 && s_pub[b].dmin > key.dmin) { s_pub[b + 1] = s_pub[b]; b--; }
        s_pub[b + 1] = key;
    }
    if (s_npub > RADAR_OBST_MAX_REPORT) s_npub = RADAR_OBST_MAX_REPORT;
#else
    obst_cluster_scan(pose, carx, cary, &pts, &rej, &kept);
    obst_persist_and_publish();
#endif
    *pts_out = pts;
    *rej_out = rej;
    *kept_out = kept;
}

#if RADAR_TASK_EN
// ── core0 聚类任务：取圈 → 读位姿快照 → 聚类（2.8~3.4ms）→ 发布结果 ────
// 不写 USB、不打印、不阻塞（只 vTaskDelay），core1 实时域完全不受影响。
static void radar_task(void *arg) {
    (void)arg;
    uint32_t last_ms = 0;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(RADAR_TASK_POLL_MS));
        const uint32_t now = millis();
        if ((uint32_t)(now - last_ms) < RADAR_OBST_PERIOD_MS) continue;
        last_ms = now;
        map_radar_pose_t pose;
        if (!map_get_radar_pose(&pose)) continue;     // 撞上发布窗口：本拍不消费扫描
        if (!x3_lidar_take_scan(&s_scan)) continue;   // 单消费者游标现在归 core0
        if (s_scan.seq == s_last_seq) continue;       // 同一圈不重复算
        s_last_seq = s_scan.seq;

        uint16_t pts = 0, rej = 0, kept = 0;
        radar_process_scan(&pose, &pts, &rej, &kept);

        ro_result_t r;
        memset(&r, 0, sizeof r);
        r.seq = ++s_res_produced;
#if RADAR_OBST_ACC_EN
        r.acc_frames = s_acc_frames;
#endif
        r.pts = pts;
        r.rej = rej;
        r.ncls = s_nnow;
        r.calib_ok = pose.calib_done;
        r.ox = pose.ox;
        r.oy = pose.oy;
        uint8_t n = s_npub;
        if (n > RADAR_OBST_MAX_REPORT) n = RADAR_OBST_MAX_REPORT;
        for (uint8_t i = 0; i < n; i++) r.pub[i] = s_pub[i];
        r.npub = n;
        res_publish(&r);
    }
}
#endif  // RADAR_TASK_EN

void radar_obst_init(void) {
    // 批次健康从 init 起算（两种执行模式共用），避免开机首拍把"尚未产批"误报成陈旧。
    if (s_last_emit_ms == 0) s_last_emit_ms = millis();
#if RADAR_TASK_EN
    if (s_task_ok) return;
    if (xTaskCreatePinnedToCore(radar_task, "radar", RADAR_TASK_STACK, nullptr,
                                RADAR_TASK_PRIO, nullptr, RADAR_TASK_CORE) == pdPASS) {
        s_task_ok = true;                  // 先建任务再置位：置位后 clear 请求才走跨核通道
    } else {
        LOG.println("[RO] !! radar core0 task create FAIL：回退 loop 内联聚类");
    }
#endif
}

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

// 统计帧用聚类批次里的雷达位姿（下放后 core1 不再现算位姿，避免跨核读状态）。
// 语义变化：rx/ry/have 从"发送时刻实时值"变为"批次时刻快照值"（≤1 个批次，约 200ms 龄）；
// 桥只用它画盲区圈，不影响障碍判据。
static void send_stat_frame(uint16_t pts, uint16_t rej, uint8_t ncls,
                            int32_t ox, int32_t oy, bool have) {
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

// ── 批次健康（只告警，不回退）──────────────────────────────────────
// 只在"确认没有新批次"的路径上调用：core1 被同步长阻塞（臂校准等）恢复后必有一批
// 新结果待读，不会误报；只有 core0 聚类任务真停摆才会走到这里。回退 inline 会与
// core0 抢 take 游标，所以只告警；桥端另有 age_s 判据。雷达未接线时 x3 idle 会变大，
// 不在本行重复报（由 [R] X3 行表达）。
#define RADAR_BATCH_STALE_MS ((RADAR_OBST_PERIOD_MS * 4) > 1500 ? (RADAR_OBST_PERIOD_MS * 4) : 1500)
static void radar_batch_health(void) {
    const uint32_t now_h = millis();
    if ((uint32_t)(now_h - s_last_emit_ms) > (uint32_t)RADAR_BATCH_STALE_MS &&
        x3_lidar_ms_since_data() < 1000) {
        static uint32_t warn_ms = 0;
        if (now_h - warn_ms >= 2000) {
            warn_ms = now_h;
            LOG.printf("[RO] !! 雷达批次陈旧 %lums（点云在来但聚类/任务停摆？）\n",
                          (unsigned long)(now_h - s_last_emit_ms));
        }
    }
}

// core1 主循环入口。两种执行模式：
//  · RADAR_TASK_EN=1 且任务创建成功：聚类已在 core0 完成——这里只读结果快照，
//    拷贝到 core1 侧 s_emit 并发 0x2C/0x2D（输出入 usb_tx 队列，无 200ms 门）。
//  · 否则（RAWDUMP 排障 / 任务创建失败）：旧单核行为，在 loop 内联聚类+打印。
void radar_obst_tick(void) {
    uint16_t pts = 0, rej = 0;
    uint8_t  ncls = 0;
    int32_t  ox = 0, oy = 0;
    bool     calib_ok = false;

#if RADAR_TASK_EN
    if (s_task_ok) {
        static uint32_t last_seq = 0;
        ro_result_t r;
        if (!res_read(&r)) return;          // 撞上发布窗口：下拍再读（不阻塞）
        if (r.seq == last_seq) { radar_batch_health(); return; }   // 无新批：查 core0 是否停摆
        last_seq = r.seq;

        s_nemit = (r.npub > RADAR_OBST_MAX_REPORT) ? RADAR_OBST_MAX_REPORT : r.npub;
        for (uint8_t i = 0; i < s_nemit; i++) s_emit[i] = r.pub[i];
        s_ncls_emit = r.ncls;
        s_pts_emit = r.pts;
        s_rej_emit = r.rej;
        s_acc_frames_emit = r.acc_frames;
        pts = r.pts; rej = r.rej; ncls = r.ncls;
        ox = r.ox; oy = r.oy; calib_ok = (r.calib_ok != 0);
    } else
#endif
    {
        // ── 单核内联回退：旧行为（排障 / core0 任务创建失败）────────────
        const uint32_t now = millis();
        if (now - s_last_ms < RADAR_OBST_PERIOD_MS) return;
        s_last_ms = now;
        if (!x3_lidar_take_scan(&s_scan)) { radar_batch_health(); return; }
        if (s_scan.seq == s_last_seq) { radar_batch_health(); return; }   // 同一圈不重复算/重复发
        s_last_seq = s_scan.seq;

        map_radar_pose_t pose;
        if (!map_get_radar_pose(&pose)) return;    // 快照尚未发布：下拍再试

#if RADAR_OBST_RAWDUMP_EN
        // ── 原始点云导出（排障）───────────────────────────────────
        // 目的：假簇到底是"哪些原始点连起来的、在哪一段 raw/距离上"，只能看原始点云。
        // 格式：[ROP] <i> <raw_cdeg> <dist_mm> <fx> <fy> <kept|rej>
        //   fx/fy = 场地系（未通过剔除的点也打印，便于看边界）
        {
            int32_t carx = 0, cary = 0; int16_t car_yaw = 0;
            map_get(&carx, &cary, &car_yaw);
            LOG.printf("[ROD] seq=%lu n=%u car(%ld,%ld) yaw=%d radar(%ld,%ld) b0=%d pts=%u\n",
                          (unsigned long)s_scan.seq, (unsigned)s_scan.n,
                          (long)carx, (long)cary, (int)car_yaw,
                          (long)pose.ox, (long)pose.oy, (int)RADAR_ZERO_CW_CDEG,
                          (unsigned)s_scan.n);
            for (uint16_t i = 0; i < s_scan.n; i++) {
                const int32_t d = (int32_t)s_scan.pts[i].dist_mm;
                const int32_t raw_c = (int32_t)s_scan.pts[i].ang_cdeg;
                int32_t fx = 0, fy = 0;
                const bool ok = point_passes(&pose, raw_c, d, &fx, &fy);  // 与主链同一份判据
                LOG.printf("[ROP] %u %ld %ld %ld %ld %s\n",
                              (unsigned)i, (long)raw_c, (long)d, (long)fx, (long)fy,
                              ok ? "kept" : "rej");
            }
            LOG.println("[RODEND]");
        }
#endif

        uint16_t kept = 0;
        radar_process_scan(&pose, &pts, &rej, &kept);

        s_nemit = (s_npub > RADAR_OBST_MAX_REPORT) ? RADAR_OBST_MAX_REPORT : s_npub;
        for (uint8_t i = 0; i < s_nemit; i++) s_emit[i] = s_pub[i];
        s_ncls_emit = s_nnow;
        s_pts_emit = pts;
        s_rej_emit = rej;
        s_acc_frames_emit = 0;
        ncls = s_nnow;
        ox = pose.ox; oy = pose.oy; calib_ok = (pose.calib_done != 0);
#if RADAR_OBST_ACC_EN
        s_acc_frames_emit = s_acc_frames;
#endif
    }

    for (uint8_t i = 0; i < s_nemit; i++) send_obst_frame(i, &s_emit[i], false);
    send_stat_frame(pts, rej, ncls, ox, oy, calib_ok);   // 统计帧收尾（flags bit1=本批结束）
    s_last_emit_ms = millis();                           // 批次健康判据（只有新批才走到这里）

#if RADAR_MAP_DIAG_EN
    LOG.printf("[RO] pts=%u rej=%u kept=%u cls=%u rep=%u",
                  s_pts_emit, s_rej_emit, (unsigned)(s_pts_emit - s_rej_emit),
                  s_ncls_emit, s_nemit);
#if RADAR_OBST_ACC_EN
    LOG.printf(" acc=%lu圈/%umm格", (unsigned long)s_acc_frames_emit, (unsigned)RADAR_OBST_GRID_MM);
#endif
    for (uint8_t i = 0; i < s_nemit; i++) {
        LOG.printf(" | #%u (%ld,%ld) %ldx%ldmm n=%u d=%umm h=%u",
                      (unsigned)i, (long)s_emit[i].cx, (long)s_emit[i].cy,
                      (long)(s_emit[i].maxx - s_emit[i].minx),
                      (long)(s_emit[i].maxy - s_emit[i].miny),
                      (unsigned)s_emit[i].n, (unsigned)s_emit[i].dmin,
                      (unsigned)s_emit[i].hits);
        // 原始角/距离跨度 + 沿弧长度：判"真障碍（紧致）vs 掠射面/环（长弧）"的事实依据
        LOG.printf(" rawU=%ld..%ld rng=%u..%u path=%u",
                      (long)s_emit[i].raw_lo, (long)s_emit[i].raw_hi,
                      (unsigned)s_emit[i].d_lo, (unsigned)s_emit[i].d_hi,
                      (unsigned)s_emit[i].path_mm);
    }
    LOG.println();
#endif
}

uint8_t radar_obst_count(void) { return s_nemit; }

bool radar_obst_get(uint8_t idx, int32_t *fx, int32_t *fy,
                    uint16_t *w, uint16_t *h, uint16_t *n, uint16_t *dist) {
    if (idx >= s_nemit) return false;
    const ro_cluster_t *c = &s_emit[idx];
    if (fx) *fx = c->cx;
    if (fy) *fy = c->cy;
    if (w)  *w  = (uint16_t)(c->maxx - c->minx);
    if (h)  *h  = (uint16_t)(c->maxy - c->miny);
    if (n)  *n  = c->n;
    if (dist) *dist = c->dmin;
    return true;
}

#else   // RADAR_OBST_EN == 0

void radar_obst_init(void) {}
void radar_obst_tick(void) {}
void radar_obst_accum_clear(void) {}     // map_calibrate 无条件调用，关闭时给空实现
uint8_t radar_obst_count(void) { return 0; }
bool radar_obst_get(uint8_t, int32_t *, int32_t *, uint16_t *, uint16_t *, uint16_t *, uint16_t *) { return false; }

#endif  // RADAR_OBST_EN
