// ══ 有向腿 2D 补偿（滚动统计 + 逐轴显著性门）════════════════════════════════
// 职责：把 0x16 暴露的**物理**落点偏差中**系统性**的分量按有向腿学成场地系补偿 c，
//       供 0x1A 规划时加在目标点上。纯数据 + 纯算术：不发命令、不读传感器、不碰 Map/KF、
//       无状态机、无判据、无配额。
// 为什么用滚动统计而不是逐样本 ILC（实机 11 轮 22 个 code=0 样本实测）：
//   0x16 残差约 70% 是逐腿随机滑移（σ≈30~38mm）；4→5 常值分量不显著（t_x=0.89/t_y=0.40），
//   5→4 显著（t_x=5.33/t_y=2.11）。逐样本学习会把滑移学进补偿并在噪声里抖动，
//   滚动均值 + 显著性门只吸收"跨多轮仍在"的分量。
#include "Chassis_Learn.h"

#include <math.h>

#include "Chassis_Config.h"

typedef struct {
    // ── 有效样本统计（w = c_comp，场地系 mm；全程累计，非窗口）──
    uint16_t n;                  // 有效样本数 N
    uint8_t  n_axis_x, n_axis_y; // 该轴已参与判决的样本数（两轴同步累加，保留分轴计数便于核对）
    float    mean_x, mean_y;     // 均值
    float    m2_x, m2_y;         // Welford 离差平方和（方差 = m2/(n−1)）
    // ── 学习量 u = w + c 的累计统计（判决与收敛都用它，见 learn_u_from_w）──
    uint16_t un;                 // u 的样本数
    float    u_mean_x, u_mean_y; // u 的均值
    float    um2_x, um2_y;       // u 的 Welford 离差平方和
    // ── 补偿（2D 合成门启用；两轴同时生效）──
    float    c_x, c_y;
    uint8_t  en_2d;              // 1 = 已通过 2D 显著性门（**唯一启用依据**）
    uint8_t  frozen;             // 1 = 已锁定（连续 2 次异常样本）
    uint8_t  bad_streak;         // 连续异常样本计数（≥2 才 latch frozen）
} learn_slot_t;

static learn_slot_t s_tab[CHASSIS_LEARN_SLOTS];

// 当前位姿锚定状态（main.cpp 在 0x06 / 0x16 事件里设置；默认未锚定 = 不学习）。
static uint8_t s_anchor_kind = (uint8_t)CHASSIS_LEARN_ANCHOR_NONE;
// 应用开关：与 traj-analyst 共享向量对齐前默认"只学不用"（Lead 裁决）。
static uint8_t s_apply_enable = (uint8_t)LEARN_APPLY_DEFAULT_ENABLE;

// ── 视觉航向锚：0x17 成功 → 紧随的 0x06 判断"这次重锚是视觉驱动的" ────────────
// 只存站号 + 时刻（航向真值走 0x06 参数，本模块只管"来源类型"）。
// 为什么需要：视觉驱动的 0x06 每站都会发生，若按人工 0x06 语义清统计，ILC 永远学不出来；
// 而人工摆放/三参数 calibrate 的 0x06 必须清（基准是人给的，历史证据不再可比）。
typedef struct {
    uint8_t  valid;   // 1 = 有未消费的标志
    uint8_t  sid;     // 标记时的站点号
    uint32_t t_ms;    // 标记时刻（millis）
} learn_vis_heading_t;

// "最近 0x1A 到站站号"latch：**不随 0x16 站点重锚清除**。
// 为什么必须独立于 Map：Map_Calibrate 会把 Map 的 s_station_target 清成 -1，
// 而现场顺序是 0x1A → 0x16 → 0x17 → 0x06，等 0x17/0x06 再读 Map_StationTarget()
// 就已经是 -1 了（rawlog 实证：[ILC] 恒为"人工重播种"、样本 n 恒 1）。
static int16_t s_latch_sid = -1;
static learn_vis_heading_t s_vis_h = {0u, 0u, 0u};

// 有向腿 → 槽位（同站/越界返回 -1）。
static int learn_idx(uint8_t from_sid, uint8_t to_sid) {
    if (from_sid >= CHASSIS_LEARN_N || to_sid >= CHASSIS_LEARN_N) return -1;
    if (from_sid == to_sid) return -1;
    return (int)from_sid * CHASSIS_LEARN_N + (int)to_sid;
}

// ── 符号约定（**唯一转换点**；符号若需修正，只改这一个函数）──────────────────
// 两个量必须分清命名，**验收侧只认 e_landing**：
//   · **e_landing** = actual − reference（物理落点偏差：车实际停在哪、相对站点参考偏多少）
//   · **c_comp**    = reference − actual = **−e_landing**（本模块学的量）
// 推导：0x16 的 df0/dr0 = "从实际落点走到参考位姿"所需的车体位移（f=车头前、r=车体右），
//   即 reference = actual + R(h)·(df0,dr0) ⇒ R(h)·(df0,dr0) = −e_landing = c_comp。
// 车体→场地：车头(f) → (cos h, sin h)；车体右(r) → (−sin h, cos h)；
// 与 Chassis_AlignRing 把 (df,dr) 转成场地移动量的公式逐字一致（同源，不另立口径）。
static void learn_c_comp_from_0x16(float df0_mm, float dr0_mm, float heading_deg,
                                   float *cx_mm, float *cy_mm) {
    const float h = heading_deg * (float)M_PI / 180.0f;
    const float c = cosf(h), s = sinf(h);
    *cx_mm = df0_mm * c - dr0_mm * s;
    *cy_mm = df0_mm * s + dr0_mm * c;
}

// ── 学习量 u（**唯一观测量定义**）────────────────────────────────────────────
// u := w + c，w = c_comp（本次 0x16 给出的"应补量"），c = 判定后生效的补偿。
// 为什么是 u：plant 关系 w = −(c + d)（d = 物理偏差）⇒ u = w + c = −d，与 c 无关的无偏观测。
// 直接对 w 求均值会解出 c = −d/2（只补一半）；u 才能收敛到 −d。
static void learn_u_from_w(float wx, float wy, float cx, float cy, float *ux, float *uy) {
    *ux = wx + cx;
    *uy = wy + cy;
}

// ── 显著性判决（**唯一判决点**）──────────────────────────────────────────────
// **只用 2D 合成门**：t_2D = |mean(u)| / (sd_2D/√N)，其中
//   sd_2D = sqrt((var_ux + var_uy)/2)   ← **pooled**（两轴方差取算术平均再开方）
// var 为 n−1 样本方差。N ≥ LEARN_MIN_N 且 t_2D > LEARN_T_GATE ⇒ c = mean(u)（两轴同时赋值）。
//
// sd_2D 必须用 **pooled**（= temp/ilc/shared_vectors.json 的 gate.sd_2D 定义），不能用
// hypot(sd_x, sd_y)：两者数值不同且会改变启用轮次 —— pooled 下 5→4 在 N=10 t=4.28 启用
// （与 Lead 给的 c=(-37.62,-27.45) 一致），hypot 下 N=11 也只有 2.98（永不启用，与实测不符）。
//
// 为什么**不能**逐轴独立判：4→5 在第 6 轮 t_x=2.26、t_y=0.19 —— 逐轴门会在那里**错误启用**
// 4→5（而 4→5 连"保持 0"都是验收要求）。t_x/t_y/en_x/en_y 只作诊断输出。
static void learn_decide(float mean_x, float mean_y, float m2_x, float m2_y, uint16_t n,
                         float *cx, float *cy, uint8_t *en2d) {
    if (n < (uint16_t)LEARN_MIN_N) return;               // 样本不足：不动
    const float nf = (float)n;
    float vx = (nf > 1.0f) ? (m2_x / (nf - 1.0f)) : 0.0f;
    float vy = (nf > 1.0f) ? (m2_y / (nf - 1.0f)) : 0.0f;
    if (vx < 0.0f) vx = 0.0f;
    if (vy < 0.0f) vy = 0.0f;
    // pooled 标准差 → 均值标准误
    const float sd_2d = sqrtf(0.5f * (vx + vy));
    const float se = sd_2d / sqrtf(nf);
    // se 极小（样本几乎无散布）时 t 会爆掉：绝对下限兜住，避免除零与虚假显著。
    const float se_eff = (se > 1.0e-3f) ? se : 1.0e-3f;
    const float t2 = hypotf(mean_x, mean_y) / se_eff;
    if (t2 > LEARN_T_GATE) {
        *cx = mean_x;                                    // 赋值（非积分）
        *cy = mean_y;
        *en2d = 1u;
    }
}

// 补偿总量限幅（向量模长 ≤ LEARN_COMP_MAX_MM，等比缩放不改方向）。
static void learn_clamp_comp(float *cx, float *cy) {
    const float mag = hypotf(*cx, *cy);
    if (mag > LEARN_COMP_MAX_MM && mag > 1.0e-6f) {
        const float k = LEARN_COMP_MAX_MM / mag;
        *cx *= k;
        *cy *= k;
    }
}

// ── 视觉航向锚：记录 / 校验 / 消费 ────────────────────────────────────────
// ── "最近 0x1A 到站站号"latch ─────────────────────────────────────────────
void Chassis_Learn_LatchStation(uint8_t station_id) {
    s_latch_sid = (int16_t)station_id;
}

void Chassis_Learn_ClearLatchedStation(void) { s_latch_sid = -1; }

int16_t Chassis_Learn_LatchedStation(void) { return s_latch_sid; }

void Chassis_Learn_NoteVisualHeading(int16_t station_id, uint32_t now_ms) {
    // station_id < 0 ⇒ 用 latch 的站号。这正是现场顺序（0x1A→0x16→0x17→0x06）下的
    // 正常路径：0x16 已把 Map 的站号清掉，但 latch 还在。
    int16_t sid = station_id;
    if (sid < 0) sid = s_latch_sid;
    if (sid < 0) {                    // 连 latch 都没有：没有站号可归，不记锚
        s_vis_h.valid = 0u;
        return;
    }
    // 直接覆盖旧标志：只关心"最近一次 0x17 量测"，旧的未消费标志没有保留价值
    // （它对应的是更早的站/更早的时刻，本来就会被站号或时间窗判为无效）。
    s_vis_h.valid = 1u;
    s_vis_h.sid = (uint8_t)sid;
    s_vis_h.t_ms = now_ms;
}

bool Chassis_Learn_VisualHeadingValid(uint8_t station_id, uint32_t now_ms) {
    if (!s_vis_h.valid) return false;
    if (s_vis_h.sid != station_id) return false;                 // 跨站不认
    if ((uint32_t)(now_ms - s_vis_h.t_ms) > CHASSIS_LEARN_VIS_HEADING_WINDOW_MS)
        return false;                                            // 超时不认
    return true;
}

bool Chassis_Learn_ConsumeVisualHeading(uint8_t station_id, uint32_t now_ms) {
    if (!Chassis_Learn_VisualHeadingValid(station_id, now_ms)) return false;
    s_vis_h.valid = 0u;   // 只能消费一次：消费即清，后续人工 0x06 不会被误判
    return true;
}

// ── 量测合理性（双重防线；不改变 0x17 的量测公式）──────────────────────────
// |h_true − Map_h| 超限 ⇒ 该量测不适合用于"视觉重锚"（ref_psi 跨站失效 / 三环 180° 翻转
// 都会给出这种结果）。工具侧已用同一口径把关；固件这里再判一次，防止工具漏判时把
// 一个明显错误的航向真值写进基准并让 ILC 统计继续累积。
// 注意：这不是"失败/放弃"判据——本次 0x06 照常执行，只是按人工语义（清统计）处理。
bool Chassis_Learn_VisualHeadingConsistent(float h_true_deg, float map_h_deg) {
    const float dev = fabsf(Chassis_Path_Wrap180(h_true_deg - map_h_deg));
    return dev <= CHASSIS_LEARN_VIS_HEADING_MAX_DEV_DEG;
}

void Chassis_Learn_SetAnchor(uint8_t anchor_kind) {
    s_anchor_kind = (anchor_kind == (uint8_t)CHASSIS_LEARN_ANCHOR_STATION)
                        ? (uint8_t)CHASSIS_LEARN_ANCHOR_STATION
                        : (uint8_t)CHASSIS_LEARN_ANCHOR_NONE;
}

uint8_t Chassis_Learn_GetAnchor(void) { return s_anchor_kind; }

void Chassis_Learn_SetApplyEnable(uint8_t on) {
    s_apply_enable = on ? 1u : 0u;
}

uint8_t Chassis_Learn_GetApplyEnable(void) { return s_apply_enable; }

void Chassis_Learn_Reset(void) {
    s_anchor_kind = (uint8_t)CHASSIS_LEARN_ANCHOR_NONE;
    s_vis_h.valid = 0u;
    s_vis_h.sid = 0u;
    s_vis_h.t_ms = 0u;
    s_latch_sid = -1;
    for (int i = 0; i < CHASSIS_LEARN_SLOTS; ++i) {
        s_tab[i].n = 0;
        s_tab[i].n_axis_x = s_tab[i].n_axis_y = 0;
        s_tab[i].mean_x = s_tab[i].mean_y = 0.0f;
        s_tab[i].m2_x = s_tab[i].m2_y = 0.0f;
        s_tab[i].un = 0;
        s_tab[i].u_mean_x = s_tab[i].u_mean_y = 0.0f;
        s_tab[i].um2_x = s_tab[i].um2_y = 0.0f;
        s_tab[i].c_x = s_tab[i].c_y = 0.0f;
        s_tab[i].en_2d = 0;
        s_tab[i].frozen = 0;
        s_tab[i].bad_streak = 0;
    }
}

void Chassis_Learn_ClearStats(uint8_t from_sid, uint8_t to_sid) {
    // 保留已验证的补偿 c 与 enabled，只清统计与冻结标志（复位事件后需重新积累证据）。
    const int idx = learn_idx(from_sid, to_sid);
    if (idx < 0) return;
    learn_slot_t *t = &s_tab[idx];
    t->n = 0;
    t->n_axis_x = t->n_axis_y = 0;
    t->mean_x = t->mean_y = 0.0f;
    t->m2_x = t->m2_y = 0.0f;
    t->bad_streak = 0;
    t->frozen = 0;              // 复位事件解除冻结（Lead 裁决）
}

void Chassis_Learn_ClearStatsAll(void) {
    for (int a = 0; a < CHASSIS_LEARN_N; ++a)
        for (int b = 0; b < CHASSIS_LEARN_N; ++b)
            if (a != b) Chassis_Learn_ClearStats((uint8_t)a, (uint8_t)b);
}

chassis_learn_rc_t Chassis_Learn_AddSample(uint8_t from_sid, uint8_t to_sid,
                                           float df0_mm, float dr0_mm, float heading_deg) {
    const int idx = learn_idx(from_sid, to_sid);
    if (idx < 0) return CHASSIS_LEARN_REJECT_BAD_ID;
    if (!isfinite(df0_mm) || !isfinite(dr0_mm) || !isfinite(heading_deg))
        return CHASSIS_LEARN_REJECT_ANOMALY;
    // 样本有效性：上一锚点必须是 0x16 站点重锚（人工摆放 / 0x06 三参数 calibrate 后的
    // 首腿不学习——那时 Map 与场地的关系是人给的，残差里混着摆放误差）。
    if (s_anchor_kind != (uint8_t)CHASSIS_LEARN_ANCHOR_STATION)
        return CHASSIS_LEARN_REJECT_BAD_ANCHOR;

    float wx = 0.0f, wy = 0.0f;
    learn_c_comp_from_0x16(df0_mm, dr0_mm, heading_deg, &wx, &wy);

    learn_slot_t *t = &s_tab[idx];
    // 模长超限 = 不是本腿的稳定工况（换站/顶撞/视觉误检）：不进统计。
    // 连续 2 次才 latch frozen（单次异常可能只是撞到东西），复位事件可解除。
    if (hypotf(wx, wy) > LEARN_E_LIMIT_MM) {
        if (t->bad_streak < 0xFFu) ++t->bad_streak;
        if (t->bad_streak >= LEARN_BAD_STREAK_LATCH) t->frozen = 1;
        return CHASSIS_LEARN_REJECT_ANOMALY;
    }
    t->bad_streak = 0;                       // 正常样本打断连续计数

    if (t->frozen) return CHASSIS_LEARN_REJECT_FROZEN;

    // 累计统计（Welford，数值稳定；全程累计，非窗口）。
    // 顺序：本样本先计入统计（u 用本轮执行时的 c）→ 再判门 → 结果供下一轮使用。
    ++t->n;
    {
        const float dx = wx - t->mean_x;
        t->mean_x += dx / (float)t->n;
        t->m2_x += dx * (wx - t->mean_x);
        const float dy = wy - t->mean_y;
        t->mean_y += dy / (float)t->n;
        t->m2_y += dy * (wy - t->mean_y);
    }
    ++t->n_axis_x;
    ++t->n_axis_y;

    // ── 学习量 u = w + c，用**本轮执行时生效的 c**（= 上一轮判决结果）──────────
    // 与 shared_vectors replay 口径一致：第 9 轮起 w=(−55.8,5.0) 得到 u=(−82.5,−19.9)，
    // 因为此时 c 已生效（c≈+26.7）。"把补偿加回去"才是对 −d 的无偏观测。
    float ux = 0.0f, uy = 0.0f;
    learn_u_from_w(wx, wy, t->c_x, t->c_y, &ux, &uy);
    ++t->un;
    {
        const float dx = ux - t->u_mean_x;
        t->u_mean_x += dx / (float)t->un;
        t->um2_x += dx * (ux - t->u_mean_x);
        const float dy = uy - t->u_mean_y;
        t->u_mean_y += dy / (float)t->un;
        t->um2_y += dy * (uy - t->u_mean_y);
    }

    // ── 2D 合成门判决（唯一启用依据）：本轮 u 已计入统计，结果供**下一轮**执行 ──
    const float cx0 = t->c_x, cy0 = t->c_y;
    learn_decide(t->u_mean_x, t->u_mean_y, t->um2_x, t->um2_y, t->un,
                 &t->c_x, &t->c_y, &t->en_2d);
    learn_clamp_comp(&t->c_x, &t->c_y);      // 总量限幅（cap=LEARN_COMP_MAX_MM）

    const bool moved = (t->c_x != cx0) || (t->c_y != cy0);
    return moved ? CHASSIS_LEARN_ACCEPT : CHASSIS_LEARN_HELD;
}

bool Chassis_Learn_GetComp(uint8_t from_sid, uint8_t to_sid, float *cx_mm, float *cy_mm) {
    const int idx = learn_idx(from_sid, to_sid);
    if (idx < 0) {
        if (cx_mm) *cx_mm = 0.0f;
        if (cy_mm) *cy_mm = 0.0f;
        return false;
    }
    const learn_slot_t *t = &s_tab[idx];
    // 未通过显著性门 / 未开启应用 ⇒ 输出 0（"只学不用"时学习照样进行，只是不施加）。
    const bool usable = (s_apply_enable != 0u) && (t->en_2d != 0u);
    if (cx_mm) *cx_mm = usable ? t->c_x : 0.0f;
    if (cy_mm) *cy_mm = usable ? t->c_y : 0.0f;
    return usable;
}

// 学习结果查询（不受 apply 开关影响；供诊断/验收核对"学了什么"）。
bool Chassis_Learn_PeekComp(uint8_t from_sid, uint8_t to_sid, float *cx_mm, float *cy_mm) {
    const int idx = learn_idx(from_sid, to_sid);
    if (idx < 0) {
        if (cx_mm) *cx_mm = 0.0f;
        if (cy_mm) *cy_mm = 0.0f;
        return false;
    }
    const learn_slot_t *t = &s_tab[idx];
    if (cx_mm) *cx_mm = t->c_x;
    if (cy_mm) *cy_mm = t->c_y;
    return t->en_2d != 0u;
}

uint16_t Chassis_Learn_Samples(uint8_t from_sid, uint8_t to_sid) {
    const int idx = learn_idx(from_sid, to_sid);
    return (idx < 0) ? 0u : s_tab[idx].n;
}

bool Chassis_Learn_Mean(uint8_t from_sid, uint8_t to_sid, float *mx, float *my) {
    const int idx = learn_idx(from_sid, to_sid);
    if (idx < 0 || s_tab[idx].n == 0u) {
        if (mx) *mx = 0.0f;
        if (my) *my = 0.0f;
        return false;
    }
    if (mx) *mx = s_tab[idx].mean_x;
    if (my) *my = s_tab[idx].mean_y;
    return true;
}

bool Chassis_Learn_Sd(uint8_t from_sid, uint8_t to_sid, float *sx, float *sy) {
    const int idx = learn_idx(from_sid, to_sid);
    if (idx < 0 || s_tab[idx].n < 2u) {
        if (sx) *sx = 0.0f;
        if (sy) *sy = 0.0f;
        return false;
    }
    const float k = 1.0f / (float)(s_tab[idx].n - 1u);
    if (sx) *sx = sqrtf(s_tab[idx].m2_x * k);
    if (sy) *sy = sqrtf(s_tab[idx].m2_y * k);
    return true;
}

bool Chassis_Learn_TStat(uint8_t from_sid, uint8_t to_sid, float *tx, float *ty) {
    const int idx = learn_idx(from_sid, to_sid);
    if (idx < 0 || s_tab[idx].n < (uint16_t)LEARN_MIN_N) {
        if (tx) *tx = 0.0f;
        if (ty) *ty = 0.0f;
        return false;
    }
    const learn_slot_t *t = &s_tab[idx];
    // 逐轴 t（**仅诊断**）：与判决同口径用 u。
    const float nf = (float)t->un;
    if (nf < 1.0f) { if (tx) *tx = 0.0f; if (ty) *ty = 0.0f; return false; }
    float vx = (nf > 1.0f) ? (t->um2_x / (nf - 1.0f)) : 0.0f;
    float vy = (nf > 1.0f) ? (t->um2_y / (nf - 1.0f)) : 0.0f;
    if (vx < 0.0f) vx = 0.0f;
    if (vy < 0.0f) vy = 0.0f;
    const float se_x = sqrtf(vx) / sqrtf(nf);
    const float se_y = sqrtf(vy) / sqrtf(nf);
    if (tx) *tx = fabsf(t->u_mean_x) / ((se_x > 1.0e-3f) ? se_x : 1.0e-3f);
    if (ty) *ty = fabsf(t->u_mean_y) / ((se_y > 1.0e-3f) ? se_y : 1.0e-3f);
    return true;
}

uint8_t Chassis_Learn_Enabled(uint8_t from_sid, uint8_t to_sid) {
    const int idx = learn_idx(from_sid, to_sid);
    return (idx < 0) ? 0u : ((s_tab[idx].en_2d != 0u) ? 1u : 0u);
}

// 逐轴 t 值（**仅诊断**：不参与启用判决，故不提供 enabled-per-axis）。
bool Chassis_Learn_TStat2D(uint8_t from_sid, uint8_t to_sid, float *t2) {
    const int idx = learn_idx(from_sid, to_sid);
    if (idx < 0 || s_tab[idx].n < (uint16_t)LEARN_MIN_N) {
        if (t2) *t2 = 0.0f;
        return false;
    }
    const learn_slot_t *t = &s_tab[idx];
    // 与判决同口径：用 **u** 统计量（不是 w），否则诊断值与实际门判定不一致。
    const float nf = (float)t->un;
    if (nf < 1.0f) { if (t2) *t2 = 0.0f; return false; }
    float vx = (nf > 1.0f) ? (t->um2_x / (nf - 1.0f)) : 0.0f;
    float vy = (nf > 1.0f) ? (t->um2_y / (nf - 1.0f)) : 0.0f;
    if (vx < 0.0f) vx = 0.0f;
    if (vy < 0.0f) vy = 0.0f;
    // 必须与判决同口径（pooled），否则诊断值与实际门判定不一致。
    const float se = sqrtf(0.5f * (vx + vy)) / sqrtf(nf);
    const float se_eff = (se > 1.0e-3f) ? se : 1.0e-3f;
    if (t2) *t2 = hypotf(t->u_mean_x, t->u_mean_y) / se_eff;
    return true;
}

uint8_t Chassis_Learn_Frozen(uint8_t from_sid, uint8_t to_sid) {
    const int idx = learn_idx(from_sid, to_sid);
    return (idx < 0) ? 0u : s_tab[idx].frozen;
}
