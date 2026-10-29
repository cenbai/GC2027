// Chassis_Avoid.cpp — 可通行区域/通道（固定静态块 + 雷达点 -> 通道骨架 + 半宽）
//
// 职责与契约见 Chassis_Avoid.h。实现要点：
//   1) 可通行判定 = 300x300 车方形不碰四角块（150mm）且不进入雷达点 CSO（225mm）；
//   2) 100mm 栅格上 BFS（8 邻接，斜向需两正交邻格皆通）求一条连通骨架，再按通行判据
//      做视线简化（步长 20mm），输出骨架折线；
//   3) 每点 half_w = min(到四块距离 - 150, 到雷达点距离 - 225)，下限 0；
//   4) 只输出"可通行区几何 + 半宽"，不判断能否转向、不产出候选路线（Route 的职责）。
// 纯逻辑：无堆/无 STL/无动态内存/无状态机；失败如实返回 false。
#include "Chassis_Avoid.h"

#include <math.h>
#include <string.h>

// ── 场地固定静态障碍：四个 450x450 四角块（与 Chassis_Path 的 PTH_BLOCK 同几何）──
typedef struct { float x0, y0, x1, y1; } av_rect_t;
static const av_rect_t AV_BLK[4] = {
    {550.0f, 550.0f, 1000.0f, 1000.0f},
    {1400.0f, 550.0f, 1850.0f, 1000.0f},
    {550.0f, 1400.0f, 1000.0f, 1850.0f},
    {1400.0f, 1400.0f, 1850.0f, 1850.0f},
};

// 点到矩形的欧氏距离（矩形内为 0）
static float av_rect_dist(float x, float y, const av_rect_t *r) {
    const float dx = (x < r->x0) ? (r->x0 - x) : ((x > r->x1) ? (x - r->x1) : 0.0f);
    const float dy = (y < r->y0) ? (r->y0 - y) : ((y > r->y1) ? (y - r->y1) : 0.0f);
    return sqrtf(dx * dx + dy * dy);
}

// 车心 (x,y) 处车方形是否不碰四角块（150mm）
static bool av_blocks_free(float x, float y) {
    for (int i = 0; i < 4; ++i) {
        const av_rect_t *r = &AV_BLK[i];
        if (x + AVOID_HALF_MM > r->x0 && x - AVOID_HALF_MM < r->x1 &&
            y + AVOID_HALF_MM > r->y0 && y - AVOID_HALF_MM < r->y1) {
            return false;
        }
    }
    return true;
}

// 通道构建用的保守判据：静态块按 150+25mm 车方形判（把 Path 的外廊/静态块 25mm 判据前移），
// 雷达点 CSO 仍按 150+75mm（与 Path 的雷达 75mm 同源）。公开的 PointPassable 仍是物理可通行。
static bool av_chan_ok(float x, float y, const avoid_obst_t *obs, uint8_t n_obs) {
    const float h = AVOID_HALF_MM + 25.0f;
    for (int i = 0; i < 4; ++i) {
        const av_rect_t *r = &AV_BLK[i];
        if (x + h > r->x0 && x - h < r->x1 && y + h > r->y0 && y - h < r->y1) return false;
    }
    if (obs) {
        const float cso = AVOID_HALF_MM + AVOID_R_OBST_MM;
        for (uint8_t i = 0; i < n_obs; ++i) {
            if (!isfinite(obs[i].x_mm) || !isfinite(obs[i].y_mm)) continue;
            if (fabsf(x - obs[i].x_mm) < cso && fabsf(y - obs[i].y_mm) < cso) return false;
        }
    }
    return true;
}

bool Chassis_Avoid_PointPassable(float x_mm, float y_mm,
                                 const avoid_obst_t *obs, uint8_t n_obs) {
    if (!isfinite(x_mm) || !isfinite(y_mm)) return false;
    if (!av_blocks_free(x_mm, y_mm)) return false;
    if (obs) {
        const float cso = AVOID_HALF_MM + AVOID_R_OBST_MM;
        for (uint8_t i = 0; i < n_obs; ++i) {
            if (!isfinite(obs[i].x_mm) || !isfinite(obs[i].y_mm)) continue;
            if (fabsf(x_mm - obs[i].x_mm) < cso && fabsf(y_mm - obs[i].y_mm) < cso) {
                return false;
            }
        }
    }
    return true;
}

// ── 100mm 栅格（0..2400，25x25） ──
#define AV_N 25
#define AV_STEP 100.0f
static uint8_t  s_free[AV_N][AV_N];
static int16_t  s_par[AV_N * AV_N];
static uint16_t s_queue[AV_N * AV_N];

static inline float av_coord(int i) { return (float)i * AV_STEP; }

static int av_nearest_free(float x, float y, float max_dist) {
    int best = -1;
    double best_d = 1.0e30;
    for (int j = 0; j < AV_N; ++j) {
        for (int i = 0; i < AV_N; ++i) {
            if (!s_free[j][i]) continue;
            const double dx = (double)av_coord(i) - (double)x;
            const double dy = (double)av_coord(j) - (double)y;
            const double d = dx * dx + dy * dy;
            if (d < best_d) { best_d = d; best = j * AV_N + i; }
        }
    }
    if (best < 0) return -1;
    if (sqrt(best_d) > (double)max_dist) return -1;
    return best;
}

// 视线简化：a -> b 每 20mm 采样均通行则返回 true
static bool av_los(float ax, float ay, float bx, float by,
                   const avoid_obst_t *obs, uint8_t n_obs) {
    const float dx = bx - ax, dy = by - ay;
    const float len = sqrtf(dx * dx + dy * dy);
    const int n = (int)(len / 20.0f) + 1;
    for (int k = 0; k <= n; ++k) {
        const float t = (float)k / (float)n;
        if (!av_chan_ok(ax + dx * t, ay + dy * t, obs, n_obs)) return false;
    }
    return true;
}

static float av_half_width(float x, float y, const avoid_obst_t *obs, uint8_t n_obs) {
    float m = 1.0e30f;
    for (int i = 0; i < 4; ++i) m = fminf(m, av_rect_dist(x, y, &AV_BLK[i]));
    m -= AVOID_HALF_MM;
    if (obs) {
        const float cso = AVOID_HALF_MM + AVOID_R_OBST_MM;
        for (uint8_t i = 0; i < n_obs; ++i) {
            if (!isfinite(obs[i].x_mm) || !isfinite(obs[i].y_mm)) continue;
            const float c = hypotf(x - obs[i].x_mm, y - obs[i].y_mm) - cso;
            m = fminf(m, c);
        }
    }
    return (m > 0.0f) ? m : 0.0f;
}

bool Chassis_Avoid_BuildChannel(float sx_mm, float sy_mm, float gx_mm, float gy_mm,
                                const avoid_obst_t *obs, uint8_t n_obs,
                                avoid_channel_t *out) {
    if (!out) return false;
    memset(out, 0, sizeof(*out));
    out->reason = AVOID_ERR_BAD_INPUT;
    if (!isfinite(sx_mm) || !isfinite(sy_mm) || !isfinite(gx_mm) || !isfinite(gy_mm)) return false;
    if (n_obs > 16) return false;
    if (obs == NULL) n_obs = 0;

    // 1) 可通行栅格（雷达点 NaN 条目忽略：雷达任务可能给空点）
    for (int j = 0; j < AV_N; ++j) {
        for (int i = 0; i < AV_N; ++i) {
            s_free[j][i] = av_chan_ok(av_coord(i), av_coord(j), obs, n_obs) ? 1 : 0;
        }
    }

    // 2) 起终点最近可通行格（起点允许位姿残差 <=600mm；目标必须可通行）
    const int s_cell = av_nearest_free(sx_mm, sy_mm, 600.0f);
    if (s_cell < 0) { out->reason = AVOID_ERR_START_BLOCKED; return false; }
    const int g_cell = av_nearest_free(gx_mm, gy_mm, 100.0f);
    if (g_cell < 0) { out->reason = AVOID_ERR_GOAL_BLOCKED; return false; }
    if (!av_blocks_free(gx_mm, gy_mm) ||
        !Chassis_Avoid_PointPassable(gx_mm, gy_mm, obs, n_obs)) {
        out->reason = AVOID_ERR_GOAL_BLOCKED;
        return false;
    }

    // 3) BFS（8 邻接；斜向要求两正交邻格都通）
    for (int k = 0; k < AV_N * AV_N; ++k) s_par[k] = -2;
    int head = 0, tail = 0;
    s_queue[tail++] = (uint16_t)s_cell;
    s_par[s_cell] = -1;
    static const int di[8] = {1, -1, 0, 0, 1, 1, -1, -1};
    static const int dj[8] = {0, 0, 1, -1, 1, -1, 1, -1};
    bool found = false;
    while (head < tail) {
        const int cur = s_queue[head++];
        if (cur == g_cell) { found = true; break; }
        const int ci = cur % AV_N, cj = cur / AV_N;
        for (int k = 0; k < 8; ++k) {
            const int ni = ci + di[k], nj = cj + dj[k];
            if (ni < 0 || nj < 0 || ni >= AV_N || nj >= AV_N) continue;
            const int nidx = nj * AV_N + ni;
            if (!s_free[nj][ni] || s_par[nidx] != -2) continue;
            if (k >= 4 && (!s_free[cj][ni] || !s_free[nj][ci])) continue;
            s_par[nidx] = (int16_t)cur;
            s_queue[tail++] = (uint16_t)nidx;
        }
    }
    if (!found) { out->reason = AVOID_ERR_NO_PATH; return false; }

    // 4) 回溯成栅格路径（起点格 -> 终点格）
    uint16_t cells[AV_N * AV_N];
    int nc = 0;
    for (int cur = g_cell; cur >= 0; cur = s_par[cur]) {
        if (nc >= AV_N * AV_N) break;
        cells[nc++] = (uint16_t)cur;
    }
    // 反转
    for (int i = 0; i < nc / 2; ++i) {
        const uint16_t t = cells[i];
        cells[i] = cells[nc - 1 - i];
        cells[nc - 1 - i] = t;
    }

    // 5) 视线简化（贪心保留拐点）
    float px = sx_mm, py = sy_mm;
    out->pt[0].x_mm = sx_mm;
    out->pt[0].y_mm = sy_mm;
    out->pt[0].half_w_mm = av_half_width(sx_mm, sy_mm, obs, n_obs);
    out->n = 1;
    int idx = 0;
    while (idx < nc - 1 && out->n < AVOID_CH_MAX_PT - 1) {
        int best = idx + 1;
        for (int k = nc - 1; k > idx + 1; --k) {
            const float bx = av_coord(cells[k] % AV_N);
            const float by = av_coord(cells[k] / AV_N);
            if (av_los(px, py, bx, by, obs, n_obs)) { best = k; break; }
        }
        const float bx = av_coord(cells[best] % AV_N);
        const float by = av_coord(cells[best] / AV_N);
        if (hypotf(bx - gx_mm, by - gy_mm) < 20.0f) break;
        out->pt[out->n].x_mm = bx;
        out->pt[out->n].y_mm = by;
        out->pt[out->n].half_w_mm = av_half_width(bx, by, obs, n_obs);
        ++out->n;
        px = bx; py = by;
        idx = best;
    }
    if (out->n >= AVOID_CH_MAX_PT) { out->reason = AVOID_ERR_BAD_INPUT; return false; }

    // 6) 终点精确落在目标坐标
    out->pt[out->n].x_mm = gx_mm;
    out->pt[out->n].y_mm = gy_mm;
    out->pt[out->n].half_w_mm = av_half_width(gx_mm, gy_mm, obs, n_obs);
    ++out->n;

    out->reason = AVOID_OK;
    return true;
}

// ── 3×3 节点图：常量走廊中线（与 RT_ST 站点坐标同源：站点 2/3/4/5 正落在节点上）──
static const float AV_LINE[AVOID_GRID_N] = { 350.0f, 1200.0f, 2050.0f };

bool Chassis_Avoid_NodeXY(uint8_t idx, float *x_mm, float *y_mm) {
    if (idx >= AVOID_GRID_NODE_N) return false;
    if (x_mm) *x_mm = AV_LINE[idx % AVOID_GRID_N];
    if (y_mm) *y_mm = AV_LINE[idx / AVOID_GRID_N];
    return true;
}

bool Chassis_Avoid_NearestNode(float x_mm, float y_mm, uint8_t *idx) {
    if (!idx || !isfinite(x_mm) || !isfinite(y_mm)) return false;
    uint8_t col = 0, row = 0;
    float best = 1.0e30f;
    for (uint8_t i = 0; i < AVOID_GRID_N; ++i) {
        const float d = fabsf(x_mm - AV_LINE[i]);
        if (d < best) { best = d; col = i; }
    }
    best = 1.0e30f;
    for (uint8_t i = 0; i < AVOID_GRID_N; ++i) {
        const float d = fabsf(y_mm - AV_LINE[i]);
        if (d < best) { best = d; row = i; }
    }
    *idx = (uint8_t)(row * AVOID_GRID_N + col);
    return true;
}

// 边可用性：沿恒定走廊段等距采样判通行（几何判据仍只有 PointPassable 一处）。
static bool av_edge_usable(uint8_t a, uint8_t b, const avoid_obst_t *obs, uint8_t n_obs) {
    float ax = 0.0f, ay = 0.0f, bx = 0.0f, by = 0.0f;
    if (!Chassis_Avoid_NodeXY(a, &ax, &ay) || !Chassis_Avoid_NodeXY(b, &bx, &by)) return false;
    const float dx = bx - ax, dy = by - ay;
    const float len = sqrtf(dx * dx + dy * dy);
    int n = (int)(len / AVOID_ROUTE_SAMPLE_MM + 0.5f);
    if (n < 1) n = 1;
    for (int i = 0; i <= n; ++i) {
        const float t = (float)i / (float)n;
        if (!Chassis_Avoid_PointPassable(ax + dx * t, ay + dy * t, obs, n_obs)) return false;
    }
    return true;
}

// 站点行驶序列：9 节点定长 Dijkstra（边权 = 相邻节点间距常量；无堆、无动态内存、确定性）。
// 等距时取索引更小者 ⇒ 同一输入逐位一致（不做形态择优，选路只认"最短且可通行"）。

// ══ 内部判定层：5×5 细网格（只影响"判定"，输出仍是 3×3 节点序列）══════════════
// 为什么内部要 5×5：中心十字走廊内部是 5 个格子（4 条臂 + 中心格）。
//   · 障碍落在**臂格**里 ⇒ 只有那条臂断，十字其余部分仍连通（南北/西向照走）；
//   · 只有障碍压在**中心格**里，十字才整体不可用。
// 3×3 的节点压在交叉点上、一条臂只是"某条 850mm 边的一半"，没有表达"臂格"的单元；
// 425mm 的细网格才把 4 条臂和中心格分成可分别判定的格子。
// 输出侧仍按 3×3 收缩（下游只需要知道"这次走不走十字"）：细网格上的路径去掉 12 个
// 度数为 2 的过路点，就还原成 3×3 节点序列——格式与数值口径不变。
#define AV5_N        5
#define AV5_NODE_N   (AV5_N * AV5_N)
static const float AV5_LINE[AV5_N] = { 350.0f, 775.0f, 1200.0f, 1625.0f, 2050.0f };

// 细网格节点索引：row * 5 + col；落在四角块内的 4 个点不可用（与静态几何同源）
static bool av5_node_free(uint8_t idx) {
    const int row = idx / AV5_N;
    const int col = idx % AV5_N;
    const float x = AV5_LINE[col];
    const float y = AV5_LINE[row];
    for (int i = 0; i < 4; ++i) {
        if (x > AV_BLK[i].x0 && x < AV_BLK[i].x1 && y > AV_BLK[i].y0 && y < AV_BLK[i].y1) return false;
    }
    return true;
}

static bool av5_node_xy(uint8_t idx, float *x_mm, float *y_mm) {
    if (idx >= AV5_NODE_N) return false;
    if (x_mm) *x_mm = AV5_LINE[idx % AV5_N];
    if (y_mm) *y_mm = AV5_LINE[idx / AV5_N];
    return true;
}

// 细网格边可用性：沿 425mm 段每 50mm 采样判通行（几何判据仍只有 PointPassable 一处）
static bool av5_edge_usable(uint8_t a, uint8_t b, const avoid_obst_t *obs, uint8_t n_obs) {
    float ax = 0, ay = 0, bx = 0, by = 0;
    if (!av5_node_xy(a, &ax, &ay) || !av5_node_xy(b, &bx, &by)) return false;
    if (!Chassis_Avoid_PointPassable(ax, ay, obs, n_obs) &&
        !Chassis_Avoid_PointPassable(bx, by, obs, n_obs)) {
        // 两端都不可通行：本段直接不可用（中途更不可能通过）
        return false;
    }
    const float dx = bx - ax, dy = by - ay;
    const float len = sqrtf(dx * dx + dy * dy);
    int n = (int)(len / AVOID_ROUTE_SAMPLE_MM + 0.5f);
    if (n < 1) n = 1;
    for (int i = 0; i <= n; ++i) {
        const float t = (float)i / (float)n;
        if (!Chassis_Avoid_PointPassable(ax + dx * t, ay + dy * t, obs, n_obs)) return false;
    }
    return true;
}

// 5×5 上的最短路（21 个自由节点；定长 Dijkstra，无堆）
static bool av5_route(uint8_t s, uint8_t g, const avoid_obst_t *obs, uint8_t n_obs,
                      uint8_t *path, uint8_t *n_path) {
    float   dist[AV5_NODE_N];
    int8_t  prev[AV5_NODE_N];
    bool    fixed[AV5_NODE_N];
    for (uint8_t i = 0; i < AV5_NODE_N; ++i) { dist[i] = 1.0e30f; prev[i] = -1; fixed[i] = false; }
    dist[s] = 0.0f;
    for (uint8_t iter = 0; iter < AV5_NODE_N; ++iter) {
        int best = -1;
        float bd = 1.0e30f;
        for (uint8_t i = 0; i < AV5_NODE_N; ++i) {
            if (fixed[i] || dist[i] >= 1.0e30f) continue;
            if (dist[i] < bd) { bd = dist[i]; best = (int)i; }
        }
        if (best < 0) break;
        fixed[best] = true;
        if (best == (int)g) break;
        const int row = best / AV5_N, col = best % AV5_N;
        static const int8_t DR[4] = { -1, 1, 0, 0 };
        static const int8_t DC[4] = { 0, 0, -1, 1 };
        for (uint8_t k = 0; k < 4; ++k) {
            const int r = row + DR[k], c = col + DC[k];
            if (r < 0 || r >= AV5_N || c < 0 || c >= AV5_N) continue;
            const uint8_t nb = (uint8_t)(r * AV5_N + c);
            if (fixed[nb] || !av5_node_free(nb)) continue;
            if (!av5_edge_usable((uint8_t)best, nb, obs, n_obs)) continue;
            const float w = fabsf(AV5_LINE[col] - AV5_LINE[c]) + fabsf(AV5_LINE[row] - AV5_LINE[r]);
            const float nd = dist[best] + w;
            if (nd < dist[nb]) { dist[nb] = nd; prev[nb] = (int8_t)best; }
        }
    }
    if (dist[g] >= 1.0e30f) return false;
    uint8_t rev[AV5_NODE_N];
    uint8_t n = 0;
    int cur = (int)g;
    while (cur >= 0 && n < AV5_NODE_N) { rev[n++] = (uint8_t)cur; cur = prev[cur]; }
    if (cur >= 0 || rev[n - 1] != s) return false;
    for (uint8_t i = 0; i < n; ++i) path[i] = rev[n - 1 - i];
    *n_path = n;
    return true;
}

bool Chassis_Avoid_PlanRoute(uint8_t start_node, uint8_t goal_node,
                             const avoid_obst_t *obs, uint8_t n_obs, avoid_route_t *out) {
    if (!out) return false;
    memset(out, 0, sizeof(*out));
    if (start_node >= AVOID_GRID_NODE_N || goal_node >= AVOID_GRID_NODE_N) {
        out->reason = AVOID_ERR_BAD_INPUT;
        return false;
    }
    // 3×3 节点 → 5×5 节点（3×3 的第 k 条线 = 5×5 的第 2k 条线）
    const uint8_t s5 = (uint8_t)(((start_node / AVOID_GRID_N) * 2) * AV5_N + (start_node % AVOID_GRID_N) * 2);
    const uint8_t g5 = (uint8_t)(((goal_node / AVOID_GRID_N) * 2) * AV5_N + (goal_node % AVOID_GRID_N) * 2);
    if (!av5_node_free(s5) || !av5_node_free(g5)) {
        out->reason = AVOID_ERR_NO_PATH;   // 起终点落在静态块上（不应发生）
        return false;
    }
    uint8_t path[AV5_NODE_N];
    uint8_t n_path = 0;
    if (!av5_route(s5, g5, obs, n_obs, path, &n_path)) {
        out->reason = AVOID_ERR_NO_PATH;
        return false;
    }
    // 收缩：细网格路径里只保留 3×3 节点（行列都是偶数）；度数为 2 的过路点不带入输出。
    for (uint8_t i = 0; i < n_path; ++i) {
        const int row = path[i] / AV5_N;
        const int col = path[i] % AV5_N;
        if ((row & 1) || (col & 1)) continue;
        if (out->n >= AVOID_ROUTE_MAX_NODE) break;
        out->node[out->n++] = (uint8_t)((row / 2) * AVOID_GRID_N + (col / 2));
    }
    if (out->n == 0 || out->node[0] != start_node || out->node[out->n - 1] != goal_node) {
        out->n = 0;
        out->reason = AVOID_ERR_NO_PATH;
        return false;
    }
    // 收缩后必须仍是 3×3 相邻链（同行 ±1 / 同列 ±3）：细网格路径若在十字内部横向借道，
    // 收缩会丢掉中间的奇数列节点、留下不相邻的两个 3×3 节点——那种序列执行端会走成斜线，
    // 必须如实判不可行，不能偷偷接受。
    for (uint8_t i = 1; i < out->n; ++i) {
        const int a = (int)out->node[i - 1];
        const int b = (int)out->node[i];
        const bool same_row = (a / AVOID_GRID_N) == (b / AVOID_GRID_N) && (b == a + 1 || b == a - 1);
        const bool same_col = (a % AVOID_GRID_N) == (b % AVOID_GRID_N) && (b == a + AVOID_GRID_N || b == a - AVOID_GRID_N);
        if (!same_row && !same_col) {
            out->n = 0;
            out->reason = AVOID_ERR_NO_PATH;
            return false;
        }
    }
    out->reason = AVOID_OK;
    return true;
}
