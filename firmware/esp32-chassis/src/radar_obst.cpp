// ═══════════════════════════════════════════════════════════════
// 雷达障碍物识别：场地系聚类 + 近场剔除 + 上报（2026-10-06）
//
// 为什么做在 ESP32：点云→场地系的换算只有 map.cpp 有（外参 config/lidar.h），
// 按架构红线"地图唯一维护者 = ESP32 map.cpp，上位机绝不自己推算位置"，
// 所以聚类也在固件侧完成，只把"已经算好的场地系障碍物"发给桥与 web。
//
// 处理链（每次 RADAR_OBST_PERIOD_MS）：
//   取最新整圈 → 按原始角排序 → 找最大角间隙作为起点（自然处理跨 0° 环绕）
//   → 逐点：剔除自身扇区回波(raw∈[265°,385°] 且 ≤450mm)/绝对近底(<250mm)/
//     超远裁掉/只留场地内 → map_radar_to_field
//   → 相邻点 2D 间距跳变断簇（距离自适应门限）→ 点数/尺寸过滤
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
#include <math.h>
#include <stdlib.h>

#include "chassis_config.h"
#include "map.h"
#include "devices/x3_lidar/x3_lidar.h"
#include "link/link.h"

#if RADAR_OBST_EN

typedef struct {
    int32_t  cx, cy;                 // 场地系质心
    int32_t  minx, miny, maxx, maxy; // 场地系包围盒
    uint16_t n;                      // 点数
    uint16_t dmin;                   // 到车中心最近距离
    uint8_t  hits;                   // 连续命中圈数
} ro_cluster_t;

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

static uint16_t dist_to_car(int32_t fx, int32_t fy, int32_t carx, int32_t cary) {
    const float dx = (float)(fx - carx), dy = (float)(fy - cary);
    const float d = sqrtf(dx * dx + dy * dy);
    return (d > 65535.0f) ? 65535u : (uint16_t)lroundf(d);
}

// 簇收尾：点数/尺寸过滤后收进本圈结果
static void commit_cluster(const ro_cluster_t *c) {
    if (c->n < RADAR_OBST_MIN_PTS) return;
    if ((c->maxx - c->minx) > RADAR_OBST_MAX_SIZE_MM) return;
    if ((c->maxy - c->miny) > RADAR_OBST_MAX_SIZE_MM) return;
    if (s_nnow >= RADAR_OBST_MAX_CLUSTERS) return;
    s_now[s_nnow++] = *c;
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

    for (uint16_t k = 0; k < s_scan.n; k++) {
        const uint16_t i = (uint16_t)((i0 + k) % s_scan.n);
        const int32_t d = (int32_t)s_scan.pts[i].dist_mm;
        const int32_t raw_c = (int32_t)s_scan.pts[i].ang_cdeg;
        pts++;

        int32_t fx = 0, fy = 0;
        bool ok = (d >= RADAR_OBST_MIN_MM) && (d <= RADAR_OBST_MAX_MM);
        // 自身回波：固定 raw 扇区 + 足够近（详见 config/radar_obst.h 的实测依据）
        if (ok && d <= RADAR_OBST_SELF_MAX_MM && in_self_sector(raw_c)) ok = false;
        if (ok && !map_radar_to_field((int32_t)s_scan.pts[i].ang_cdeg, d, &fx, &fy)) ok = false;  // 未标定
#if RADAR_OBST_FIELD_ONLY
        if (ok) {
            const int32_t lo = -RADAR_OBST_FIELD_MARGIN_MM;
            const int32_t hi = RADAR_OBST_FIELD_MM + RADAR_OBST_FIELD_MARGIN_MM;
            if (fx < lo || fx > hi || fy < lo || fy > hi) ok = false;
        }
#endif
        if (!ok) {                       // 剔除点同时断簇（点被剔掉 = 该处没有可用回波）
            rej++;
            if (open) { commit_cluster(&cur); open = false; }
            continue;
        }
        kept++;

        if (!open) {
            cur.cx = fx; cur.cy = fy;
            cur.minx = cur.maxx = fx; cur.miny = cur.maxy = fy;
            cur.n = 1;
            cur.dmin = dist_to_car(fx, fy, carx, cary);
            open = true;
        } else {
            const float jdx = (float)(fx - prevx), jdy = (float)(fy - prevy);
            const float jump = sqrtf(jdx * jdx + jdy * jdy);
            const float lim_abs = (float)RADAR_OBST_JUMP_MM;
            const float lim_rel = (float)d * RADAR_OBST_JUMP_RATIO;
            const float lim = (lim_abs > lim_rel) ? lim_abs : lim_rel;
            if (jump > lim) {            // 跳变：收尾并另起一簇
                commit_cluster(&cur);
                cur.cx = fx; cur.cy = fy;
                cur.minx = cur.maxx = fx; cur.miny = cur.maxy = fy;
                cur.n = 1;
                cur.dmin = dist_to_car(fx, fy, carx, cary);
            } else {                     // 并入当前簇
                if (fx < cur.minx) cur.minx = fx;
                if (fx > cur.maxx) cur.maxx = fx;
                if (fy < cur.miny) cur.miny = fy;
                if (fy > cur.maxy) cur.maxy = fy;
                cur.cx += fx; cur.cy += fy; cur.n++;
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
    const bool have = map_radar_origin(&ox, &oy);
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

    int32_t carx = 0, cary = 0; int16_t car_yaw = 0;
    map_get(&carx, &cary, &car_yaw);

    uint16_t pts = 0, rej = 0, kept = 0;
    obst_cluster_scan(carx, cary, &pts, &rej, &kept);
    obst_persist_and_publish();

    for (uint8_t i = 0; i < s_npub; i++) send_obst_frame(i, &s_pub[i], false);
    send_stat_frame(pts, rej, s_nnow);             // 统计帧收尾（flags bit1=本批结束）

#if RADAR_MAP_DIAG_EN
    Serial.printf("[RO] pts=%u rej=%u kept=%u cls=%u rep=%u", pts, rej, kept, s_nnow, s_npub);
    for (uint8_t i = 0; i < s_npub; i++) {
        Serial.printf(" | #%u (%ld,%ld) %ldx%ldmm n=%u d=%umm h=%u",
                      (unsigned)i, (long)s_pub[i].cx, (long)s_pub[i].cy,
                      (long)(s_pub[i].maxx - s_pub[i].minx), (long)(s_pub[i].maxy - s_pub[i].miny),
                      (unsigned)s_pub[i].n, (unsigned)s_pub[i].dmin, (unsigned)s_pub[i].hits);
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
uint8_t radar_obst_count(void) { return 0; }
bool radar_obst_get(uint8_t, int32_t *, int32_t *, uint16_t *, uint16_t *, uint16_t *, uint16_t *) { return false; }

#endif  // RADAR_OBST_EN
