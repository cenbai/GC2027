// ── getring 实现：定位协调骨架 ──────────────────────────────────────
// 旧策略（扫描一次 → 列出全部候选逐个对齐 → 环号筛选 / 空结果反复扫描）已删除。
// 现存流程（骨架，供新策略替换/扩展）：
//   发现（scan 给定窗口）→ 取第一条观测 → align 精对齐 → 交付一个已验证位姿。
// 结果交付语义不变（pending 一次一个，取走即消费）；新策略的多环链式交付在此扩展。
// 本模块不做任何视觉换算：像素/bearing → 位姿只在 align 内发生一次。

#include "manip/arm/getring/getring.h"

#include <Arduino.h>
#include "link/usb_tx.h"
#include <string.h>

#include "chassis_config.h"
#include "link/arm_cam.h"
#include "manip/arm/ctrl/ctrl.h"
#include "manip/arm/getring/ring_geom.h"    // 半径↔伸缩读数唯一换算点（scan/align 共用）

static getring_status_t s;
static getring_request_t req;
static arm_ring_hint_t  s_hint;      // 本轮候选观测（骨架：扫描取到的第一条）
// 本轮"期望平面半径带"（mm；0 = 不约束）。与 s_hint 平行：hint 是公共协议类型
// （arm_ring_hint_t 只表达观测构型），期望半径是**定位策略**，故留在本模块内，
// 由 start_align() 转交 align_request_t.accept_radius_mm。
// 为什么必须逐环给：对中流程本身"无记忆"（只问画面里有没有够大的环），
// 环2 在画面里比环3 更大 ⇒ 三次对中会各自收敛到同一个最近环（实测三环间距塌缩到 2.7/2.9mm）。
static float            s_hint_accept_r_mm;
// 半径验收不过（ALIGN_R_WRONG_TARGET）后的**按几何先验重新定位**。
// 思路：期望半径是固定几何量（环3 237.4 / 环2 186.2 / 环1 预测值），
// 由它反算出该环的标称伸缩读数 d_expected，先把伸缩开环送到那儿，
// 再起一次对中 —— 视觉只需要在当前视野里做小范围精修，不必再从任意位置搜。
// 这是"先到该环标称半径，再视觉对中"，用的是三环半径这个固定几何量，
// **不是拟合曲线、不是新参数**，也不必退化成"再扫一次仍按面积抛硬币"。
// 只做一次：retry 过还用不上就如实上报观测类失败，交由上层（不新增重试次数门）。
static bool             s_relocate_pending;   // 有待执行的"送到标称半径"移动
static bool             s_relocate_tried;     // 本目标是否已经重新定位过一次
static bool             s_relocate_moving;    // 移动命令已下发、正在等轴到位
static float            s_relocate_d_mm;      // 要送到的伸缩读数（mm）
static bool             s_hint_valid;
static bool             active;
static bool             aligning;    // 当前是否已把候选交给 align
static uint8_t          s_delivered; // 已交付位姿数（骨架：0/1）
static arm_ring_pose_result_t pending;   // 已算出但尚未被取走的结果
static bool             pending_valid;
static uint32_t         t0;

// 环1 预测 → 移动 → 对中（链路最后一环，做完整验收）
static float s_pred_psi_deg, s_pred_d_mm, s_pred_z_mm, s_pred_r_mm;   // r = 递推出的环1 期望半径
static bool  s_ring1_aligning;
static arm_ring_pose_result_t s_ring3_res, s_ring2_res;   // 验收时显式配对（视觉环号可能误读）

// ── 逐环期望半径（**唯一取用点**）────────────────────────────────────
// 环3 用标定绝对值（它是本轮锚点，定位时还没有任何实测）；环2 改用
// "本环实测的环3 半径 − 环间距"现场推导；环1 用几何递推值（原本就是递推）。
// 为什么不直接用 ARM_RING2_EXPECT_R_MM 当门：那个绝对值把标定当天的**伸缩零点**
// 一起写死了。零点/装配一旦漂移，绝对期望就变成"永远差一截的门"：
//   · 2026-10-22 实机：三环实测 d 比标定期整体大 19~28mm ⇒ 环2 正确观测
//     R=161.6 被 186.2±22 拒掉，而偏差较小的环3 观测 R=219.4 正好落进
//     237.4±22，被当成环2 接受 ⇒ 三环塌缩到同一点（间距 1~4mm）。
// 环间距是差值，零点漂移对它无影响，因此它才是稳定的那个判据。
static float s_R3_obs_mm;   // 本环实测的环3 平面半径（0 = 尚未定位到环3）
static float expected_r_for(uint8_t ring) {
    if (ring == 3u) return ARM_RING3_EXPECT_R_MM;
    if (ring == 2u) {
        const bool anchored = (s_R3_obs_mm > 0.5f) && isfinite(s_R3_obs_mm);
        return anchored ? (s_R3_obs_mm - ARM_RING_SPACING_MM) : ARM_RING2_EXPECT_R_MM;
    }
    return s_pred_r_mm;
}

// ── 链式交付模式（上层 task/chain 用）──────────────────────────────
// 语义：每定位出一环就交一个结果，交完暂停（GETRING_PAUSED）等上层来取；
//       上层取走后做完该环的取放，再调 getring_next() 从这里继续下一环。
// 为什么必须逐环交付：定位出来的坐标要立刻用于取放，等三环都定位完再动臂
// 等于让定位与动作串成两段，且看不到"哪一环定位失败"。
// step 用**定位顺序**而不是视觉环号：视觉环号会误读（实测有），而几何链的
// 顺序（环3→环2→环1）是流程自身决定的，可靠性更高。
static bool    s_chain_mode;
static uint8_t s_chain_step;      // 0=下一个是环3 1=环2 2=环1 3=链已走完

// 已定位环表（本轮；不跨轮持久化）。表项在结果"通过最终确认"时写入。
static getring_ring_t s_rings[GETRING_RING_SLOTS];
static uint8_t        s_ring_n;

// 伸缩读数 → 真实平面半径：**实现已收敛到 ring_geom.h**（与 scan/align 共用一处）。
// 这里不再保留本地副本，避免出现第二套口径。

// 对外唯一换算（arm 门面用）：同上式，不得在模块外复制。
float getring_ring_radius_mm(float retract_mm) { return ring_radius_mm(retract_mm); }

static void ring_table_clear(void) {
    memset(s_rings, 0, sizeof(s_rings));
    s_ring_n = 0;
}
static void ring_table_add(const arm_ring_pose_result_t &res) {
    if (s_ring_n >= GETRING_RING_SLOTS) return;   // 满：不覆盖已定位结果
    getring_ring_t &r = s_rings[s_ring_n];
    r.ring_no = res.ring_no;
    r.pose = res.pose;
    r.verified = res.verified;
    ++s_ring_n;
}

// ── 环2 搜索弧：由环3 精确位姿 + 环心距 + 臂长可达范围推出 ────────────
// 环2 在"以环3 为圆心、环心距 G 为半径"的圆上；该圆与臂的可达半径环带
// [Rlo,Rhi]（R = ARM_VIS_R0_MM − 伸缩读数，伸缩 ∈ [0, 最大行程]）相交，
// 得到环2 可能出现的位置弧（只取环列方向先验的一侧）。输出该弧的 ψ 端点与对应伸缩读数。
typedef struct {
    bool  valid;
    float sign;             // 相对环3 方位的方向（−1/+1）
    float phi_lo, phi_hi;   // 相对角范围（rad，已带方向）
    float psi_a, psi_b;     // 弧端点（转臂命令角，度）
    float d_a_mm, d_b_mm;   // 端点对应伸缩读数（收回读数，mm）
    float r_a_mm, r_b_mm;   // 端点对应距升降轴半径（mm）
} ring_arc_t;

static float clampf_local(float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

// 转臂命令角归一化到 [0,360)：atan2f 返回 (-180,180]，环列转过 180° 时会给
// 出负角（实测 ψ=-172.6°，而转臂量程是 0..ARM_ROT_SOFT_MAX_DEG）⇒ 命令被拒、
// 整条扫弧白扫。归一化后才与量程同口径。
static float norm_psi_deg(float deg) {
    if (!isfinite(deg)) return deg;
    while (deg < 0.0f) deg += 360.0f;
    while (deg >= 360.0f) deg -= 360.0f;
    return deg;
}

static void ring2_arc_from_ring3(const arm_ring_pose_result_t &r3,
                                 ring_arc_t out[2]) {
    out[0].valid = out[1].valid = false;
    const float psi3 = r3.pose.rotate_cmd_deg;
    const float R3 = ARM_VIS_R0_MM - r3.pose.retract_mm;   // 环3 距升降轴
    const float G = ARM_RING_PITCH_MM;
    // 扫弧可达的伸缩上限：机械软限位与实测可缩回极限取小（深位缩回会顶底盘）。
    const float d_soft = (float)ARM_EXTEND_MAX_PULSES / ARM_EXTEND_COUNTS_PER_MM;
    const float d_max = (ARM_RING2_SWEEP_RETRACT_MAX_MM < d_soft)
                            ? ARM_RING2_SWEEP_RETRACT_MAX_MM : d_soft;
    const float Rhi = ARM_VIS_R0_MM;          // 伸缩读数 0（伸长端）
    const float Rlo = ARM_VIS_R0_MM - d_max;  // 伸缩到扫弧可达极限
    if (!(R3 > 0.0f) || !(G > 0.0f)) return;

    // 环2 相对环3 的位移方向角 φ（相对环3 方位）满足：
    //   R² = R3² + G² + 2·R3·G·cosφ ∈ [Rlo², Rhi²]
    // ⇒ cosφ ∈ [clo, chi]
    const float den = 2.0f * R3 * G;
    float clo = (Rlo * Rlo - R3 * R3 - G * G) / den;
    float chi = (Rhi * Rhi - R3 * R3 - G * G) / den;
    if (clo > chi) { const float t = clo; clo = chi; chi = t; }
    clo = clampf_local(clo, -1.0f, 1.0f);
    chi = clampf_local(chi, -1.0f, 1.0f);
    if (clo > chi) return;
    const float phi_lo = acosf(chi);   // 相对角下界（rad）
    const float phi_hi = acosf(clo);   // 相对角上界（rad）

    // 环2 只出现在环3 的同一侧（环列是一条直线、环3 是端点）⇒ 只算先验侧一条弧。
    for (int side = 0; side < 2; ++side) {
        const float sgn = (side == 0) ? -1.0f : 1.0f;
        if (sgn != ARM_RING2_ARC_SIDE) continue;
        const float phis[2] = { sgn * phi_lo, sgn * phi_hi };
        float psis[2], ds[2], rs[2];
        bool ok = true;
        for (int k = 0; k < 2; ++k) {
            const float vdir = psi3 * 0.017453292519943295f + phis[k];  // 位移方向
            const float px = R3 * cosf(psi3 * 0.017453292519943295f) + G * cosf(vdir);
            const float py = R3 * sinf(psi3 * 0.017453292519943295f) + G * sinf(vdir);
            const float R = sqrtf(px * px + py * py);
            psis[k] = norm_psi_deg(atan2f(py, px) / 0.017453292519943295f);
            rs[k] = R;
            ds[k] = ARM_VIS_R0_MM - R;
            if (R < Rlo - 1.0f || R > Rhi + 1.0f) ok = false;
        }
        if (!ok) continue;
        out[side].valid = true;
        out[side].sign = sgn;
        out[side].phi_lo = phi_lo; out[side].phi_hi = phi_hi;
        out[side].psi_a = psis[0]; out[side].psi_b = psis[1];
        out[side].d_a_mm = ds[0]; out[side].d_b_mm = ds[1];
        out[side].r_a_mm = rs[0]; out[side].r_b_mm = rs[1];
    }
}

// ── 环2 扫掠：沿上述弧（环2 可能出现的位置）逐站画弧、逐站取帧找环2 ────
// 臂端沿"以环3 为圆心、环心距为半径"的圆走 → 环2 必在该圆上，走一遍就能看到。
// 扫弧路径：先从弧中点出发向内端（伸缩加大、半径变小）扫，再反向扫到外端。
#define RING2_SWEEP_INNER_STEPS 4
#define RING2_SWEEP_OUTER_STEPS 8
#define RING2_SWEEP_PATH_MAX    (1 + RING2_SWEEP_INNER_STEPS + RING2_SWEEP_OUTER_STEPS)
static float   s_path_t[RING2_SWEEP_PATH_MAX];   // 弧参数 t ∈ [0,1]：0=外端(d=0)，1=内端(d_max)
static uint8_t s_path_n;
static struct {
    bool     active;
    uint8_t  arc_i, step;
    bool     moving;
    bool     aligning_ring2;       // 正在对中扫到的环2
    bool     ring2_aligned;        // 环2 已对中（不再重复）
    bool     hit_center_pending;   // 看到环2 后已下发居中，等它停稳再起对中
    float    station_psi;          // 当前站转臂命令角
    uint8_t  hits;                 // 环2 观测计数
    arm_ring_pose_result_t ring3;  // 扫完再交付的环3 结果
    ring_arc_t arc[2];
    float    psi3_deg, R3_mm;
} s_sweep;

static bool axes_idle(void);          // 定义在下方（扫掠需要判"本站已停"）
static void fail(uint8_t reason);    // 定义在下方
static bool start_align(const arm_ring_hint_t *h);   // 定义在下方（扫弧中对中环2 用）
static void chain_deliver(const arm_ring_pose_result_t &res);   // 定义在下方

// ── 链式交付原语 ───────────────────────────────────────────────
// 把一个已验证位姿放进 pending 队列并进入"已交付"状态：上层取走后，
// 定位链暂停（GETRING_PAUSED），等上层调 getring_next() 再继续下一环。
// 相机在这一刻就该退掉周期采集 —— 上层要动臂去取放，画面在这段时间没有用途，
// 留着周期上行只会白占 UART（实测断流/丢帧都与之相关）。
static void chain_deliver(const arm_ring_pose_result_t &res) {
    pending = res;
    pending_valid = true;
    aligning = false;
    s_hint_valid = false;
    arm_cam_set_capture_mode(ARM_CAP_STANDBY);
    arm_cam_clear_queue();
    s.state = GETRING_RESULT_READY;
    active = false;        // busy 由 arm_scan_busy/align_busy 兜住；这里不再自占
}

static void sweep_cam_off(void) {
    arm_cam_set_capture_mode(ARM_CAP_STANDBY);
    arm_cam_clear_queue();
}

// 弧参数 t（0=外端 d=0，1=内端 d_max）处的（ψ, 伸缩读数）
static void sweep_station(const ring_arc_t &arc, float t, float *psi, float *d_mm) {
    const float deg2rad = 0.017453292519943295f;
    const float phi = arc.phi_lo + (arc.phi_hi - arc.phi_lo) * t;       // rad（相对角）
    const float vdir = s_sweep.psi3_deg * deg2rad + arc.sign * phi;     // 环2−环3 位移方向
    const float px = s_sweep.R3_mm * cosf(s_sweep.psi3_deg * deg2rad) +
                     ARM_RING_PITCH_MM * cosf(vdir);
    const float py = s_sweep.R3_mm * sinf(s_sweep.psi3_deg * deg2rad) +
                     ARM_RING_PITCH_MM * sinf(vdir);
    const float R = sqrtf(px * px + py * py);
    const float d_soft = (float)ARM_EXTEND_MAX_PULSES / ARM_EXTEND_COUNTS_PER_MM;
    const float d_max = (ARM_RING2_SWEEP_RETRACT_MAX_MM < d_soft)
                            ? ARM_RING2_SWEEP_RETRACT_MAX_MM : d_soft;
    *psi = norm_psi_deg(atan2f(py, px) / deg2rad);
    *d_mm = clampf_local(ARM_VIS_R0_MM - R, 0.0f, d_max);
}

static void sweep_build_path(void) {
    uint8_t n = 0;
    s_path_t[n++] = 0.5f;                                  // 先到弧中点
    for (int k = 1; k <= RING2_SWEEP_INNER_STEPS; ++k)     // 中点 → 内端
        s_path_t[n++] = 0.5f + 0.5f * (float)k / (float)RING2_SWEEP_INNER_STEPS;
    for (int k = 1; k <= RING2_SWEEP_OUTER_STEPS; ++k)     // 内端 → 中点 → 外端
        s_path_t[n++] = 1.0f - (float)k / (float)RING2_SWEEP_OUTER_STEPS;
    s_path_n = n;
}

static bool sweep_next_valid_arc(void) {
    while (s_sweep.arc_i < 2 && !s_sweep.arc[s_sweep.arc_i].valid) ++s_sweep.arc_i;
    return s_sweep.arc_i < 2;
}

// 开始扫弧：相机切周期采集，准备逐站运动。返回 false=无可用弧（直接交付环3）。
static bool sweep_begin(const arm_ring_pose_result_t &res, const ring_arc_t arc[2]) {
    if (!arc[0].valid && !arc[1].valid) return false;
    s_sweep.active = true;
    s_sweep.ring3 = res;
    s_sweep.arc[0] = arc[0];
    s_sweep.arc[1] = arc[1];
    s_sweep.psi3_deg = res.pose.rotate_cmd_deg;
    s_sweep.R3_mm = ARM_VIS_R0_MM - res.pose.retract_mm;
    s_sweep.arc_i = 0; s_sweep.step = 0; s_sweep.moving = false; s_sweep.hits = 0;
    s_sweep.aligning_ring2 = false; s_sweep.ring2_aligned = false; s_sweep.station_psi = 0.0f;
    if (!s_sweep.arc[0].valid && !s_sweep.arc[1].valid) return false;
    sweep_build_path();
    for (int i = 0; i < 2; ++i) {
        ring_arc_t &a = s_sweep.arc[i];
        if (!a.valid) continue;
        float psi_o = 0.0f, d_o = 0.0f, psi_m = 0.0f, d_m = 0.0f, psi_i = 0.0f, d_i = 0.0f;
        sweep_station(a, 0.0f, &psi_o, &d_o);   // 外端
        sweep_station(a, 0.5f, &psi_m, &d_m);   // 中点
        sweep_station(a, 1.0f, &psi_i, &d_i);   // 内端
        LOG.printf("[GR] 扫弧 弧%d：中点 ψ=%.1f°(d=%.1f) → 内端 ψ=%.1f°(d=%.1f) → 外端 ψ=%.1f°(d=%.1f)\n",
                      i, (double)psi_m, (double)d_m, (double)psi_i, (double)d_i,
                      (double)psi_o, (double)d_o);
    }
    // 保持对中结束时的深度（视觉工作高度）直接扫弧；不额外抬升降。
    arm_cam_set_capture_mode(ARM_CAP_PERIODIC);
    arm_cam_clear_queue();
    LOG.println("[GR] 扫弧开始：从中点出发先向内弧扫，再扫外弧");
    return true;
}

// 扫弧一拍：下发下一站 → 等轴停 → 取最新帧找环2 → 下一站；两条弧走完交付环3。
static void sweep_step(void) {
    if (!s_sweep.active) return;
    if (ctrl_is_faulted()) {
        sweep_cam_off();
        fail(3);
        return;
    }
    if (s_sweep.moving) {
        if (!axes_idle()) return;               // 本站还在动
        s_sweep.moving = false;

        // 上一拍是"看到环2 后先居中"：居中已到位 ⇒ 现在起对中（用居中后的位姿作种子）。
        if (s_sweep.hit_center_pending) {
            s_sweep.hit_center_pending = false;
            memset(&s_hint, 0, sizeof(s_hint));
            s_hint.bearing_deg = ctrl_rotate_command_deg();   // 居中后的实际命令角
            s_hint.observe_retract_mm = 0.0f;                 // <=0：保持当前半径
            s_hint_accept_r_mm = expected_r_for(2u);   // 环2 带（锚在实测环3 半径上）
            s_relocate_tried = false;                      // 新目标 ⇒ 重新给一次几何先验机会
            s_hint_valid = true;
            if (start_align(&s_hint)) {
                aligning = true;
                s_sweep.aligning_ring2 = true;
                sweep_cam_off();
                s.state = GETRING_ALIGNING;
                LOG.printf("[GR] 环2 已居中 → 起对中（ψ=%.1f° 期望R=%.1f）\n",
                              (double)ctrl_rotate_command_deg(), (double)ARM_RING2_EXPECT_R_MM);
            } else {
                // 轴还在收尾：保留标记，下拍再试（不是失败）。
                s_sweep.hit_center_pending = true;
            }
            return;
        }

        // 取最新一帧：记录本站在视场里的环号，环号 2 即环2 候选。
        arm_cam_item_t items[ARM_CAM_MAX_ITEMS];
        uint8_t n = 0, m = 0;
        uint32_t age = 0, fid = 0;
        bool have = false;
        while (arm_cam_pop(items, &n, &age, &fid)) { m = n; have = true; }
        const float cur_d = (float)ctrl_axis_counts(ARM_AXIS_EXTEND) / ARM_EXTEND_COUNTS_PER_MM;
        char rings[32];
        int rl = 0;
        bool hit2 = false;
        for (uint8_t i = 0; i < m; ++i) {
            if (!(items[i].flags & ARM_CAM_IF_VALID)) continue;
            if (items[i].ring_no != 0 && rl < (int)sizeof(rings) - 2)
                rings[rl++] = (char)('0' + (items[i].ring_no % 10));
            if (items[i].ring_no == 2) hit2 = true;
        }
        rings[rl] = 0;
        if (hit2) {
            if (s_sweep.hits < 255) ++s_sweep.hits;
            LOG.printf("[GR] 扫弧 弧%u 站%u：看到环2（d=%.1fmm）\n",
                          (unsigned)s_sweep.arc_i, (unsigned)s_sweep.step, (double)cur_d);
        } else {
            LOG.printf("[GR] 扫弧 弧%u 站%u：环=%s\n", (unsigned)s_sweep.arc_i,
                          (unsigned)s_sweep.step, have ? rings : "无帧");
        }
        (void)age; (void)fid;
        if (++s_sweep.step >= s_path_n) {
            s_sweep.step = 0;
            ++s_sweep.arc_i;
        }
        // 扫到环2 ⇒ 就地接入对中，拿到环2 精确坐标后继续扫完剩余弧。
        if (hit2 && !s_sweep.ring2_aligned && !s_sweep.aligning_ring2 &&
            sweep_next_valid_arc()) {
            // ⚠ 先做一次开环居中（与扫描同一组实测增益），再起对中。
            // 扫弧站看到的环2 经常贴在画面边缘（实测 v=73px 贴下边）：
            // 直接把这种候选交给 align，它横向纵向都判"贴边"，会一路纵向回收
            // 直到伸缩软限位才失败（实测 FAIL reason=9，d 已顶到 144.25mm）。
            // 居中后再对中，候选就在画面中心附近，精修窗才拿得到可信的 u/v。
            const arm_cam_item_t *hit_box = NULL;
            uint8_t best_area = 0;
            for (uint8_t i = 0; i < m; ++i) {
                if (!(items[i].flags & ARM_CAM_IF_VALID)) continue;
                if (items[i].ring_no != 2) continue;
                if (items[i].w_px == 0 || items[i].h_px == 0) continue;
                const uint32_t area = (uint32_t)items[i].w_px * items[i].h_px;
                if (area > best_area) { best_area = area; hit_box = &items[i]; }
            }
            if (hit_box) {
                arm_scan_center_box(hit_box);
                // 居中是一段真实运动：标成"本站还在动"，下拍等它停稳再起对中。
                s_sweep.moving = true;
                s_sweep.hit_center_pending = true;
                LOG.printf("[GR] 扫弧站看到环2（cu=%.0f cv=%.0f）→ 先开环居中再对中\n",
                              (double)hit_box->cu_px, (double)hit_box->cv_px);
                return;
            }
            // 拿不到框（理论上不会走到：hit2 就是从框里来的）：退回按站角起对中。
            memset(&s_hint, 0, sizeof(s_hint));
            s_hint.bearing_deg = s_sweep.station_psi;   // 当前站角作粗方位
            s_hint.observe_retract_mm = 0.0f;           // <=0：保持当前半径
            s_hint_accept_r_mm = expected_r_for(2u);   // 同为环2 对中（只是方位来自站角）
            s_relocate_tried = false;
            s_hint_valid = true;
            if (start_align(&s_hint)) {
                aligning = true;
                s_sweep.aligning_ring2 = true;
                sweep_cam_off();
                s.state = GETRING_ALIGNING;
                LOG.printf("[GR] 扫弧站看到环2 → 就地起对中（ψ=%.1f°）\n",
                              (double)s_sweep.station_psi);
                return;
            }
        }
        if (!sweep_next_valid_arc()) {
            sweep_cam_off();
            s_sweep.active = false;
            ring_table_add(s_sweep.ring3);
            if (s_chain_mode) {
                // 链式：环2 是整条链的必需一环，扫完所有站都没找到 ⇒ 如实失败。
                // 不静默结束：少一环等于少放一个物料，必须让上层知道（赛时仍要能
                // 继续跑剩下的环，但状态必须如实反映）。
                LOG.printf("[GR!] 链式：扫完全部弧仍未找到环2（命中 %u 次）⇒ 链中止\n",
                              (unsigned)s_sweep.hits);
                fail(3);
                return;
            }
            LOG.printf("[GR] 搜环结束：环2 命中 %u 次，环3 入表（不交付取放序列）\n",
                          (unsigned)s_sweep.hits);
            s.state = GETRING_DONE;
            active = false;
        }
        return;
    }
    if (!sweep_next_valid_arc()) {          // 没有弧可扫（只入环表，不交付）
        sweep_cam_off();
        s_sweep.active = false;
        ring_table_add(s_sweep.ring3);
        if (s_chain_mode) {
            LOG.println("[GR!] 链式：无可扫弧，环2 无法定位 ⇒ 链中止");
            fail(3);
            return;
        }
        LOG.println("[GR] 搜环结束：无可用扫弧，环3 入表（不交付取放序列）");
        s.state = GETRING_DONE;
        active = false;
        return;
    }
    const uint8_t arc_i = s_sweep.arc_i;
    const float t = (s_sweep.step < s_path_n) ? s_path_t[s_sweep.step] : 0.0f;
    float psi = 0.0f, d_mm = 0.0f;
    sweep_station(s_sweep.arc[arc_i], t, &psi, &d_mm);
    LOG.printf("[GR] 扫弧-> 弧%u 站%u/%u t=%.2f ψ=%.1f° d=%.1fmm\n",
                  (unsigned)arc_i, (unsigned)s_sweep.step + 1, (unsigned)s_path_n,
                  (double)t, (double)psi, (double)d_mm);
    s_sweep.station_psi = psi;
    // 站点半径上限已在 ring2_arc_from_ring3 里按"深位缩回会顶底盘"的实测值封顶
    // （ARM_RING2_SWEEP_RETRACT_MAX_MM），这里不再重复叠一层几何地图判定：
    // 那张地图是"降到底盘高度以下"的口径，套到工作深度上会拒掉实测可用的站点。
    const bool ok = ctrl_retract_to_mm(d_mm) && ctrl_rotate_to_deg(psi);
    if (!ok) {
        // 单站命令被拒：不让整条搜索中断，跳过该站继续画弧。
        LOG.println("[GR!] 扫弧站命令被拒，跳过该站");
        if (++s_sweep.step >= s_path_n) { s_sweep.step = 0; ++s_sweep.arc_i; }
        return;
    }
    s_sweep.moving = true;
}

bool getring_init(void) {
    memset(&s, 0, sizeof(s));
    memset(&req, 0, sizeof(req));
    memset(&s_hint, 0, sizeof(s_hint));
    memset(&s_sweep, 0, sizeof(s_sweep));
    s.state = GETRING_IDLE;
    s_pred_r_mm = 0.0f;
    active = false; aligning = false; s_hint_valid = false; s_hint_accept_r_mm = 0.0f;
    s_relocate_pending = false; s_relocate_tried = false; s_relocate_moving = false;
    s_relocate_d_mm = 0.0f;
    s_delivered = 0; pending_valid = false;
    ring_table_clear();
    return true;
}

static void update_elapsed(void) {
    s.elapsed_ms = active ? (millis() - t0) : s.elapsed_ms;
    s.poses_verified = s_delivered;
}

static void fail(uint8_t reason) {
    s.state = GETRING_FAILED;
    s.reason = reason;
    active = false;
    aligning = false;
}

static bool axes_ready(void) {
    return !ctrl_is_faulted() && ctrl_is_present() && ctrl_is_calibrated();
}
static bool axes_idle(void) { return !ctrl_is_busy() && !ctrl_rotate_busy(); }

// 当前"发现"阶段要找的是哪一环（按定位顺序；非链式为请求环号）。
static uint8_t scan_target_ring(void) {
    if (s_chain_mode) {
        return (s_chain_step == 0) ? 3u : (s_chain_step == 1 ? 2u : 1u);
    }
    return req.requested_ring_no;
}

// 进入"发现"阶段：起窗口扫描（轴/器件前置条件不满足才失败；轴忙则下拍再试）。
static void scan_step(void) {
    if (!axes_ready()) { fail(3); return; }
    if (!axes_idle()) return;
    // scan 选框的期望半径**必须在下发扫描前**填好（scan 一启动就取帧）：
    // 让它按"半径接近哪个环"择优，而不是按面积抛硬币——入口姿态下两个 ~150px
    // 环框面积只差 0.3%，按面积择优等于随机（实测会导致径向走错方向）。
    // 环3/环2 用固定几何量；环1 用递推半径（未递推出则为 0 = 不约束）。
    {
        // 逐环期望半径走统一入口（环2 已是"实测环3 − 环间距"的现场值）。
        req.scan.expected_r_mm = expected_r_for(scan_target_ring());   // 0 = 不约束
    }
    if (!arm_scan_start(&req.scan)) {
        LOG.println("[GR!] 发现扫描启动被拒（窗口/构型/器件准入）");
        fail(3);
        return;
    }
    s.state = GETRING_SCANNING;
    s_hint_valid = false;
}

// ── 按几何先验重新定位（ALIGN_R_WRONG_TARGET 的恢复路径）──────────────
// 由期望半径反算该环的标称伸缩读数，开环把伸缩送过去，然后重新起一次对中。
// 目的：把"视觉在错误半径上收敛"变成"臂先站到正确的环半径上再看"。
// 为什么可行：三环半径是固定几何量（环3 237.4 / 环2 186.2），d_expected 是确定的
// （环3 ≈44.09mm、环2 ≈100.66mm、环1 由递推），两端相差 ~56.6mm，按限速 ~0.5s 可达。
// 为什么只需一次：若站到标称半径后视觉仍判环不对，说明现场摆位/物体与几何先验不符，
// 继续重试只是空转（且会变成隐式重试门），因此交给上层如实上报观测类失败。
static void begin_relocate(float accept_r_mm) {
    s_relocate_pending = true;
    s_relocate_tried = true;
    s_relocate_d_mm = ring_d_of_radius_mm(accept_r_mm);
    LOG.printf("[GR] 半径验收不过 ⇒ 按几何先验重新定位：期望R=%.1f ⇒ 先送伸缩到 d=%.2fmm（当前 d=%.2fmm）\n",
                  (double)accept_r_mm, (double)s_relocate_d_mm,
                  (double)((float)ctrl_axis_counts(ARM_AXIS_EXTEND) / ARM_EXTEND_COUNTS_PER_MM));
}
// 执行"送到标称半径"。返回 true = 已送达（或本就到位），false = 还在动。
// 走既有 ctrl 接口，软限位由 ctrl/device 自己夹取，本模块不重复限幅。
static bool relocate_step(void) {
    if (!s_relocate_pending) return true;
    if (!axes_idle()) return false;
    if (s_relocate_moving) {
        s_relocate_moving = false;
        s_relocate_pending = false;
        // 到位后丢弃旧观测：站到新半径上了，旧的那条观测是在别的构型下看到的。
        s_hint_valid = false;
        LOG.println("[GR] 已到标称半径 ⇒ 丢弃旧观测，重新起对中");
        return true;
    }
    if (!ctrl_retract_to_mm(s_relocate_d_mm)) {
        LOG.println("[GR!] 重新定位的伸缩命令被拒（构型/器件准入）");
        s_relocate_pending = false;
        s_hint_valid = false;
        fail(3);
        return true;
    }
    s_relocate_moving = true;
    return false;
}

// 把一条观测交给 align（唯一换算入口是 align，本模块不碰像素/坐标）。
static bool start_align(const arm_ring_hint_t *h) {
    if (!axes_ready()) { fail(3); return false; }
    if (!axes_idle()) return false;            // 忙 → 下拍再试
    align_request_t ar;
    memset(&ar, 0, sizeof(ar));
    ar.hint = *h;
    ar.track_id = h->track_id;
    // 目标角 = 该观测的臂系方位角；半径 = 观测时的伸缩位置（保半径就地起对中）。
    ar.rotate_cmd_deg = h->bearing_deg;
    ar.retract_mm = h->observe_retract_mm;
    ar.accept_radius_mm = s_hint_accept_r_mm;   // 0 = 不约束（原行为）
    if (!align_start(&ar)) {
        LOG.println("[GR!] 精对齐启动被拒（构型/器件准入）");
        fail(3);
        return false;
    }
    return true;
}

// 环1 预测（不做对中）：三环共线等距，环2 是环1/环3 的中点 ⇒ P1 = 2·P2 − P3。
// 只做几何递推，输出预测的（ψ, 伸缩读数, 半径）并在环表里按"未验证"记录。
static void predict_ring1_from(const arm_ring_pose_result_t &r3res,
                               const arm_ring_pose_result_t &r2res) {
    const float deg2rad = 0.017453292519943295f;
    const float R3v = ring_radius_mm(r3res.pose.retract_mm);
    const float R2v = ring_radius_mm(r2res.pose.retract_mm);
    const float a3 = r3res.pose.rotate_cmd_deg * deg2rad;
    const float a2 = r2res.pose.rotate_cmd_deg * deg2rad;
    const float p3x = R3v * cosf(a3), p3y = R3v * sinf(a3);
    const float p2x = R2v * cosf(a2), p2y = R2v * sinf(a2);
    const float p1x = 2.0f * p2x - p3x, p1y = 2.0f * p2y - p3y;
    const float R1 = sqrtf(p1x * p1x + p1y * p1y);
    const float psi1 = norm_psi_deg(atan2f(p1y, p1x) / deg2rad);
    // 反算预测伸缩读数（把平面半径按同一标定换回读数）
    const float d1 = (ARM_VIS_R0_MM - R1 - ARM_RING_D_OFFSET_MM) / ARM_RING_D_SCALE;
    const float z1 = r2res.pose.lower_mm;    // 三环同一平面：沿用环2 的深度
    LOG.printf("[GR] 环1 预测（P1=2P2−P3）：ψ=%.2f° d=%.2fmm r=%.1fmm z=%.2fmm\n",
                  (double)psi1, (double)d1, (double)R1, (double)z1);
    s_pred_psi_deg = psi1; s_pred_d_mm = d1; s_pred_z_mm = z1; s_pred_r_mm = R1;
}

// 环1 预测 + 移动（非链式口径：搜索阶段走完一次完整链）。
static void predict_ring1(void) {
    const getring_ring_t *r3 = NULL;
    const getring_ring_t *r2 = NULL;
    for (uint8_t i = 0; i < s_ring_n; ++i) {
        if (s_rings[i].ring_no == 3) r3 = &s_rings[i];
        else if (s_rings[i].ring_no == 2) r2 = &s_rings[i];
    }
    if (!r3 || !r2) return;
    arm_ring_pose_result_t a = {}, b = {};
    a.pose = r3->pose; b.pose = r2->pose;
    predict_ring1_from(a, b);
    // 移动到预测位置（先径向到位再转臂，避免深位大角度横摆带载扫过底盘），
    // 到位后接对中做精修（预测只做粗种子）。
    LOG.println("[GR] → 移动到环1 预测位，随后对中环1");
    // 同链式：安全高度上改半径/角度，工作深度的下降交给 align 的预置③。
    const float safe_z = (float)ARM_LIFT_TURNTABLE_SAFE_PULSES / ARM_LIFT_COUNTS_PER_MM;
    const bool ok_l = ctrl_lower_to_mm(safe_z);
    const bool ok_d = ctrl_retract_to_mm(s_pred_d_mm);
    const bool ok_p = ctrl_rotate_to_deg(s_pred_psi_deg);
    if (!ok_l || !ok_d || !ok_p) {
        LOG.printf("[GR!] 环1 预测位命令被拒（lift=%d ext=%d rot=%d）\n",
                      (int)ok_l, (int)ok_d, (int)ok_p);
    }
}

// 完整验收：环1 预测误差 + 三环共线/等距自检（都在机械臂极坐标口径内）。
static void log_chain_acceptance(const arm_ring_pose_result_t &r1) {
    const float deg2rad = 0.017453292519943295f;
    const float R0 = ARM_VIS_R0_MM;
    const float Rp = ring_radius_mm(s_pred_d_mm), Ra = ring_radius_mm(r1.pose.retract_mm);
    const float ppx = Rp * cosf(s_pred_psi_deg * deg2rad);
    const float ppy = Rp * sinf(s_pred_psi_deg * deg2rad);
    const float apx = Ra * cosf(r1.pose.rotate_cmd_deg * deg2rad);
    const float apy = Ra * sinf(r1.pose.rotate_cmd_deg * deg2rad);
    LOG.printf("[GR] 环1 预测误差：Δψ=%.2f° Δd=%.2fmm 平面=%.2fmm\n",
                  (double)(r1.pose.rotate_cmd_deg - s_pred_psi_deg),
                  (double)(r1.pose.retract_mm - s_pred_d_mm),
                  (double)sqrtf((apx-ppx)*(apx-ppx) + (apy-ppy)*(apy-ppy)));
    // 显式用"环3/环2/环1"各自的对中结果配对（视觉环号会误读，不能拿环号查表）。
    const float R3v = ring_radius_mm(s_ring3_res.pose.retract_mm);
    const float R2v = ring_radius_mm(s_ring2_res.pose.retract_mm);
    const float a3 = s_ring3_res.pose.rotate_cmd_deg * deg2rad;
    const float a2 = s_ring2_res.pose.rotate_cmd_deg * deg2rad;
    const float a1 = r1.pose.rotate_cmd_deg * deg2rad;
    const float p3x = R3v*cosf(a3), p3y = R3v*sinf(a3);
    const float p2x = R2v*cosf(a2), p2y = R2v*sinf(a2);
    const float p1x = Ra*cosf(a1),  p1y = Ra*sinf(a1);
    const float d32 = sqrtf((p3x-p2x)*(p3x-p2x) + (p3y-p2y)*(p3y-p2y));
    const float d21 = sqrtf((p2x-p1x)*(p2x-p1x) + (p2y-p1y)*(p2y-p1y));
    const float resx = p1x - 2.0f*p2x + p3x, resy = p1y - 2.0f*p2y + p3y;
    LOG.printf("[GR] 三环验收：间距 3-2=%.1fmm 2-1=%.1fmm 共线残差=%.2fmm\n",
                  (double)d32, (double)d21, (double)sqrtf(resx*resx + resy*resy));
}

// 环2 对中结束（成功/失败）后回到扫弧，继续画完剩余弧段。
static void sweep_resume_after_align(void) {
    s_sweep.aligning_ring2 = false;
    aligning = false;
    s_hint_valid = false;
    arm_cam_set_capture_mode(ARM_CAP_PERIODIC);
    arm_cam_clear_queue();
    s.state = GETRING_SWEEPING;
}

static void aligning_step(void) {
    if (pending_valid) { s.state = GETRING_RESULT_READY; return; }

    // 重新定位优先：先把伸缩送到该环标称读数，再**就地**重新起对中。
    // 放在最前面，避免"还没站到位就又被视觉拉回去"。
    // 注意：到位后不能走 scan_step() —— 那会把臂送回入口姿态（arm_scan_start 无条件
    // 下发入口位姿），重新定位的成果就白费了。就在这里以当前构型起对中。
    if (s_relocate_pending) {
        if (!relocate_step()) return;      // 还在动
        // 到位：以当前构型起对中（hint 半径位置 = 实测读数，保持；方位角 = 当前命令角）
        memset(&s_hint, 0, sizeof(s_hint));
        s_hint.bearing_deg = ctrl_rotate_command_deg();
        s_hint.observe_retract_mm = 0.0f;   // <=0：保持当前半径（已由重新定位站好）
        s_hint_valid = true;
        aligning = false;
        s.state = GETRING_ALIGNING;
    }

    if (!aligning) {
        // 骨架：只处理"刚发现的那条观测"；没有观测 ⇒ 重新扫描（恢复路径，不是失败）。
        if (!s_hint_valid) { scan_step(); return; }
        if (!start_align(&s_hint)) return;
        aligning = true;
        s.state = GETRING_ALIGNING;
        return;
    }

    if (align_busy()) return;
    if (align_result_available()) {
        arm_ring_pose_result_t res;
        if (align_take_result(&res) && res.pose_valid && res.verified) {
            if (s_ring1_aligning) {
                // 环1 对中成功。
                s_ring1_aligning = false;
                ring_table_add(res);
                LOG.printf("[GR] 环1 精确坐标 ψ=%.2f° z=%.2fmm d=%.2fmm\n",
                              (double)res.pose.rotate_cmd_deg, (double)res.pose.lower_mm,
                              (double)res.pose.retract_mm);
                log_chain_acceptance(res);
                if (s_chain_mode) {
                    // 链式：环1 立即交付，链走完。
                    s_chain_step = 3;
                    chain_deliver(res);
                    return;
                }
                LOG.println("[GR] 搜环结束：环3/环2/环1 已入环表（不交付取放序列）");
                aligning = false;
                s_hint_valid = false;
                s.state = GETRING_DONE;
                active = false;
                return;
            }
            if (s_sweep.active && s_sweep.aligning_ring2) {
                // 扫弧中发现的环2 对中成功：记精确坐标 ⇒ 扫弧到此结束，不再继续扫。
                ring_table_add(res);
                s_ring2_res = res;
                s_sweep.ring2_aligned = true;
                LOG.printf("[GR] 环2 精确坐标 ψ=%.2f° z=%.2fmm d=%.2fmm ⇒ 扫弧结束\n",
                              (double)res.pose.rotate_cmd_deg, (double)res.pose.lower_mm,
                              (double)res.pose.retract_mm);
                ring_table_add(s_sweep.ring3);
                sweep_cam_off();
                s_sweep.active = false;
                aligning = false;
                s_hint_valid = false;
                if (s_chain_mode) {
                    // 链式：环2 立即交付，上层取放完再来要环1。
                    s_chain_step = 2;
                    chain_deliver(res);
                    return;
                }
                predict_ring1();      // 环3/环2 ⇒ 递推环1 预测位姿并移动到预测位（暂不对中）
                LOG.println("[GR] 搜环结束：环3/环2 已入环表（不交付取放序列）");
                s.state = GETRING_PRED_MOVE;   // 等预测位到位；期间保持 busy 防任务侧停臂
                return;
            }
            LOG.printf("[GR] 环%d 精确坐标 ψ=%.2f° z=%.2fmm d=%.2fmm\n",
                          (unsigned)res.ring_no, (double)res.pose.rotate_cmd_deg,
                          (double)res.pose.lower_mm, (double)res.pose.retract_mm);
            if (s_chain_mode) {
                // ── 链式模式：按定位顺序逐环交付 ─────────────────────
                // step 0 ⇒ 这是环3（链的第一环）：交付，并把环2 的搜索弧算好备用；
                // step 2 ⇒ 这是环1（链的最后一环）：交付，链走完。
                // step 1（环2）在扫弧分支里交付，走不到这里。
                if (s_chain_step == 0) {
                    ring_arc_t arc[2];
                    ring2_arc_from_ring3(res, arc);
                    s_sweep.arc[0] = arc[0];
                    s_sweep.arc[1] = arc[1];
                    s_sweep.psi3_deg = res.pose.rotate_cmd_deg;
                    s_sweep.R3_mm = ARM_VIS_R0_MM - res.pose.retract_mm;
                    s_ring3_res = res;
                    // 环3 是本轮的半径锚点：环2 的期望半径由它现场推导（见 expected_r_for）。
                    s_R3_obs_mm = ring_radius_mm(res.pose.retract_mm);
                    LOG.printf("[GR] 半径锚点：环3 实测 R=%.1fmm ⇒ 环2 期望=%.1fmm（间距 %.1f）\n",
                                  (double)s_R3_obs_mm, (double)expected_r_for(2u),
                                  (double)ARM_RING_SPACING_MM);
                    s_chain_step = 1;
                    ring_table_add(res);
                    chain_deliver(res);
                    return;
                }
                if (s_chain_step == 2) {
                    s_chain_step = 3;
                    ring_table_add(res);
                    chain_deliver(res);
                    return;
                }
                // 链式模式下位置不对的结果（例如视觉把环2 读成了别的号）：
                // 不入表、不交付，继续按几何链往下走（这里交回上层也没用）。
                LOG.println("[GR] 链式：本条结果不合链序，丢弃后继续按几何链推进");
                aligning = false;
                s_hint_valid = false;
                s.state = GETRING_PAUSED;
                active = false;
                return;
            }
            if (res.ring_no == 3 || res.ring_no == 0) {
                ring_arc_t arc[2];
                ring2_arc_from_ring3(res, arc);
                for (int i = 0; i < 2; ++i) {
                    if (!arc[i].valid) continue;
                    LOG.printf("[GR] 环2 搜索弧%d：ψ=%.1f°(d=%.1fmm,r=%.1f) → ψ=%.1f°(d=%.1fmm,r=%.1f)\n",
                                  i, (double)arc[i].psi_a, (double)arc[i].d_a_mm,
                                  (double)arc[i].r_a_mm, (double)arc[i].psi_b,
                                  (double)arc[i].d_b_mm, (double)arc[i].r_b_mm);
                }
                s_ring3_res = res;
                if (sweep_begin(res, arc)) {   // 沿弧扫掠找环2，扫完再交付环3
                    aligning = false;
                    s.state = GETRING_SWEEPING;
                    return;
                }
            }
            pending = res;
            pending_valid = true;
            ring_table_add(res);      // 已验证位姿入表（几何递推/多环交付用）
            aligning = false;
            s.state = GETRING_RESULT_READY;
        } else {
            if (s_ring1_aligning) {
                s_ring1_aligning = false;
                LOG.println("[GR] 环1 对中未通过确认 ⇒ 结束（保留环1 预测位姿）");
                aligning = false;
                s_hint_valid = false;
                s.state = GETRING_DONE;
                active = false;
                return;
            }
            if (s_sweep.active && s_sweep.aligning_ring2) {
                LOG.println("[GR] 环2 对中未通过确认 ⇒ 继续扫弧");
                sweep_resume_after_align();
                return;
            }
            // 位姿未通过最终确认：这不是器件故障，丢弃该观测重新发现（恢复路径）。
            LOG.println("[GR] 精对齐结果未通过确认 ⇒ 重新发现");
            aligning = false; s_hint_valid = false; scan_step();
        }
        return;
    }
    const align_status_t *as = align_get_status();
    if (as->reason == ALIGN_R_OFFLINE || as->reason == ALIGN_R_MOVE_FAIL ||
        as->reason == ALIGN_R_ABORTED) {
        LOG.printf("[GR!] 精对齐真实故障（state=%u reason=%u）\n",
                      (unsigned)as->state, (unsigned)as->reason);
        fail(3);
        return;
    }
    // ── 半径验收不过（观测类，不是器件故障）──────────────────────────
    // 轴是好的，只是最后交付的那个环半径不对（看到的是隔壁环）。
    // **绝不可落进上面的 fail(3) 分支** —— 那会把整条链判死。
    // 恢复路径：按几何先验把伸缩送到该环标称读数，再重新起一次对中。
    if (as->reason == ALIGN_R_WRONG_TARGET) {
        aligning = false;
        if (!s_relocate_tried && s_hint_accept_r_mm > 0.0f && isfinite(s_hint_accept_r_mm)) {
            LOG.printf("[GR] 环%d 半径验收不过 ⇒ 重新定位（观测类失败，不判死）\n",
                          (unsigned)(s_chain_mode ? (s_chain_step == 0 ? 3 : (s_chain_step == 1 ? 2 : 1))
                                                  : req.requested_ring_no));
            begin_relocate(s_hint_accept_r_mm);
            s.state = GETRING_ALIGNING;
            return;
        }
        // 已按几何先验重新定位过一次仍然半径不对（先验与观测二次矛盾）。
        // 仍**不判死**：按本模块对观测类失败的既有做法，丢弃观测重新发现。
        // 注意重扫已不是"按面积抛硬币"——scan_step() 会按当前目标环下发
        // expected_r_mm，按半径接近度择优。继续推进的判据始终是观测，
        // 不是累计时间/次数，因此这里不设失败门。
        LOG.printf("[GR] 环%d 半径验收仍不过（已重新定位过一次）⇒ 丢弃观测重新发现（观测类，不判死）\n",
                      (unsigned)(s_chain_mode ? (s_chain_step == 0 ? 3 : (s_chain_step == 1 ? 2 : 1))
                                              : req.requested_ring_no));
        aligning = false;
        s_hint_valid = false;
        scan_step();
        return;
    }
    if (s_ring1_aligning) {
        s_ring1_aligning = false;
        LOG.printf("[GR] 环1 对中未成（state=%u reason=%u）⇒ 结束（保留环1 预测位姿）\n",
                      (unsigned)as->state, (unsigned)as->reason);
        aligning = false;
        s_hint_valid = false;
        s.state = GETRING_DONE;
        active = false;
        return;
    }
    if (s_sweep.active && s_sweep.aligning_ring2) {
        LOG.printf("[GR] 环2 对中未成（state=%u reason=%u）⇒ 继续扫弧\n",
                      (unsigned)as->state, (unsigned)as->reason);
        sweep_resume_after_align();
        return;
    }
    // 候选不成立（NO_RING 等观测类失败）：不是器件故障 ⇒ 丢弃观测、重新发现。
    LOG.printf("[GR] 观测未对齐成（state=%u reason=%u）⇒ 重新发现\n",
                  (unsigned)as->state, (unsigned)as->reason);
    aligning = false; s_hint_valid = false; scan_step();
}

void getring_tick(void) {
    if (!active) return;
    update_elapsed();

    if (s.state == GETRING_SCANNING) {
        if (arm_scan_busy()) return;            // 扫描自己按状态机走，这里只等它结束
        arm_scan_status_t scan_status = {};
        arm_scan_get_status(&scan_status);
        if (scan_status.state == SCAN_FAIL && scan_status.reason != ARM_SCAN_R_BOUNDARY) {
            fail(3);
            return;
        }
        if (arm_scan_pop_hint(&s_hint)) {
            s_hint_valid = true;
            s.hints_found = 1;
        } else if (scan_status.state == SCAN_DONE) {
            // 扫描已完成"入口姿态 + 一次开环粗定位"：环3已被拉到画面中心附近，
            // 就地起对中（保持当前半径），成功即得到环3的精确坐标（已验证位姿）。
            memset(&s_hint, 0, sizeof(s_hint));
            s_hint.bearing_deg = scan_status.psi_cmd;
            s_hint.observe_retract_mm = 0.0f;   // <=0：保持当前半径
            // ⚠ 这里原来硬编码环3 的期望半径：链式在"环2 重发现"时也会走到本分支，
            //   于是用环3 的带（237.4±22）去收环2 的观测——2026-10-22 实测正是这一步
            //   把环3 位姿收成了环2（R=219.4 落进 237.4±22）。改为按**当前目标环**取。
            s_hint_accept_r_mm = expected_r_for(scan_target_ring());
            // 段内重启扫描（WRONG_TARGET 的重发现路径）**不清** s_relocate_tried：
            // 否则"重新定位 → 重发现 → 再重新定位"会无限交替，几何先验机会变成无限重试。
            // 该标志只在新目标开始时清（getring_start / getring_next / 环1 预测对中）。
            s_hint_valid = true;
            s.hints_found = 1;
            // （scan 选框的期望半径在 scan_step() 里下发 —— 必须早于 arm_scan_start。）
            LOG.printf("[GR] 粗定位完成 → 对中环%u（ψ=%.1f，保半径，期望R=%.1f）\n",
                          (unsigned)scan_target_ring(), (double)scan_status.psi_cmd,
                          (double)s_hint_accept_r_mm);
        } else {
            return;   // 扫描尚未结束
        }
        // 进入"精对齐"阶段：轴若还在收尾就下拍重试（不要退回重新扫描丢观测）。
        aligning = false;
        s.state = GETRING_ALIGNING;
        aligning_step();
        return;
    }

    if (s.state == GETRING_PRED_MOVE) {
        if (ctrl_is_faulted()) { fail(3); return; }
        if (!axes_idle()) return;
        LOG.println("[GR] 环1 预测位已到位 → 对中环1");
        // 以预测位为粗种子起对中（保当前半径），精修后得到环1 精确坐标。
        memset(&s_hint, 0, sizeof(s_hint));
        s_hint.bearing_deg = s_pred_psi_deg;
        s_hint.observe_retract_mm = 0.0f;
        // 环1 的期望半径来自几何递推 R1（三环共线等距，已在 predict_ring1_from 算好）。
        // 不用固定宏：环1 半径就是链式递推的结果，写死常量等于在别处复制一份口径。
        s_hint_accept_r_mm = s_pred_r_mm;
        s_relocate_tried = false;
        s_hint_valid = true;
        if (start_align(&s_hint)) {
            aligning = true;
            s_ring1_aligning = true;
            s.state = GETRING_ALIGNING;
            LOG.printf("[GR] 环1 对中启动（ψ=%.1f°，保半径，期望R=%.1f）\n",
                          (double)s_pred_psi_deg, (double)s_pred_r_mm);
        } else {
            LOG.println("[GR!] 环1 对中启动被拒 ⇒ 结束");
            s.state = GETRING_DONE;
            active = false;
        }
        return;
    }
    if (s.state == GETRING_SWEEPING) { sweep_step(); return; }
    if (s.state == GETRING_ALIGNING || s.state == GETRING_RESULT_READY) aligning_step();
    // GETRING_PAUSED：链式模式下一环已交付、等上层做完取放再 getring_next()。
    // 这里刻意什么都不做（不重扫、不推进）：推进权在上层，避免定位链自己
    // 在臂正忙着取料的时候抢轴。
}

bool getring_make_pick_request(uint8_t ring_no, getring_request_t *out) {
    if (!out || ring_no > 3) return false;
    *out = {};
    out->requested_ring_no = ring_no;
    // 骨架默认发现窗口：从扫描初始入口姿态起扫（实机示教：ψ135° / 62.52mm / 65.64mm）。
    // 新策略由上层按预测方位/半径下发自己的窗口。
    out->scan.rotate_start_deg = ARM_SCAN_ENTRY_PSI_DEG;
    out->scan.rotate_end_deg   = 220.0f;
    out->scan.step_deg         = 10.0f;
    out->scan.lower_mm   = ARM_SCAN_ENTRY_LIFT_COUNTS / ARM_LIFT_COUNTS_PER_MM;
    out->scan.retract_mm = ARM_SCAN_ENTRY_RETRACT_COUNTS / ARM_EXTEND_COUNTS_PER_MM;
    // 链式第一环总是环3 ⇒ 入口扫描就按环3 半径择优选框。
    // （链后续环用扫弧/预测起对中，不走本入口扫描，故这里固定填环3 即可。）
    out->scan.expected_r_mm = (ring_no == 3) ? ARM_RING3_EXPECT_R_MM : 0.0f;
    return true;
}

bool getring_start(const getring_request_t *r) {
    if (active || pending_valid || arm_scan_busy() || align_busy() || !r) return false;
    if (r->requested_ring_no > 3) return false;
    req = *r;
    active = true;
    aligning = false; s_hint_valid = false;
    s_delivered = 0; pending_valid = false;
    memset(&s_hint, 0, sizeof(s_hint));
    memset(&s_sweep, 0, sizeof(s_sweep));
    s_ring1_aligning = false;
    s_R3_obs_mm = 0.0f;   // 新目标：半径锚点失效，等本轮重新定位出环3 再建立
    s_pred_psi_deg = s_pred_d_mm = s_pred_z_mm = 0.0f;
    memset(&s_ring3_res, 0, sizeof(s_ring3_res));
    memset(&s_ring2_res, 0, sizeof(s_ring2_res));
    ring_table_clear();
    s.state = GETRING_SCANNING;
    s.reason = 0;
    s.hints_found = 0;
    s.poses_verified = 0;
    s_chain_mode = (r->chain_mode != 0);
    s_chain_step = 0;
    s_relocate_pending = false; s_relocate_tried = false; s_relocate_moving = false;
    s_relocate_d_mm = 0.0f;
    t0 = millis();
    s.elapsed_ms = 0;
    if (s_chain_mode) LOG.println("[GR] 链式模式：逐环交付（环3→环2→环1）");
    scan_step();
    if (s.state == GETRING_FAILED) { active = false; return false; }
    return true;
}

// ── 链式模式：一环已交付并取走后，继续找下一环 ────────────────────
// 从**当前臂位姿**接着走（不回入口姿态）：上层取放结束后臂就停在该环的
// 精确位姿上，扫弧/预测直接从这里接 —— 这是轨迹连续性的落点。
//   环3 之后 ⇒ 沿环2 可能出现弧扫掠（sweep 已由环3 结果算好）
//   环2 之后 ⇒ P1 = 2P2 − P3 预测环1，移动到预测位后对中
//   环1 之后 ⇒ false（链走完）
bool getring_next(void) {
    if (pending_valid) return false;             // 上一结果还没被取走
    if (s_chain_step >= 3) {
        // 链走完：三环都已交付。这里返回 false 让上层收尾。
        s.state = GETRING_DONE;
        active = false;
        return false;
    }
    if (!axes_ready()) { fail(3); return false; }
    if (!axes_idle()) return false;              // 轴在收尾：下拍再试（不是失败）

    active = true;
    t0 = millis();
    aligning = false;
    s_hint_valid = false;
    s.reason = 0;
    // 新目标（下一环）⇒ 重新给一次几何先验机会。
    s_relocate_pending = false; s_relocate_tried = false; s_relocate_moving = false;
    s_relocate_d_mm = 0.0f;

    if (s_chain_step == 1) {
        // 环3 已交付 ⇒ 扫弧找环2。环3 结果与弧参数在交付时已存进 s_sweep。
        ring_arc_t arc[2] = { s_sweep.arc[0], s_sweep.arc[1] };
        arm_ring_pose_result_t r3 = s_ring3_res;
        // ⚠ 扫弧必须在**视觉工作深度**上进行：扫弧站的伸缩/像素增益都是在那个深度
        // 标定的。链式流程里臂刚在环面放下料并抬离（≈94mm），不回到工作深度就扫，
        // 框尺度/增益全错，扫到了也对不上。非链式流程本来就停在工作深度，不用动。
        if (!ctrl_lower_to_mm((float)ARM_LIFT_GROUND_CONTACT_COUNTS /
                              ARM_LIFT_COUNTS_PER_MM)) {
            LOG.println("[GR!] 链式：扫弧前回到工作深度的命令被拒");
            fail(3);
            return false;
        }
        LOG.printf("[GR] 链式：扫弧前回到工作深度 z=%.2fmm\n",
                      (double)((float)ARM_LIFT_GROUND_CONTACT_COUNTS / ARM_LIFT_COUNTS_PER_MM));
        if (!sweep_begin(r3, arc)) {
            // 没有可用弧（环3 在可达边缘、半径推不出环2 的圆）：如实结束链，
            // 不静默跳过 —— 少一环就是少放一个物料，必须让上层知道。
            LOG.println("[GR!] 链式：无可用的环2 搜索弧，链无法继续");
            fail(3);
            return false;
        }
        s.state = GETRING_SWEEPING;
        // 标成"本站还在动"：上面刚下发了回到工作深度的升降命令，
        // sweep_step 会等轴停稳后才取第一帧/下发第一站。
        // 否则会在升降还在下降时就用旧深度画面判环2（框尺度与增益全错）。
        s_sweep.moving = true;
        LOG.println("[GR] 链式：环3 已交付 ⇒ 扫弧找环2");
        return true;
    }

    if (s_chain_step == 2) {
        // 环2 已交付 ⇒ 预测环1 并移动到预测位（movement 由 tick 的 PRED_MOVE 接）。
        // 预测用**保存的环3/环2 结果**，不查环表（视觉环号会误读）。
        predict_ring1_from(s_ring3_res, s_ring2_res);
        LOG.println("[GR] 链式：环2 已交付 ⇒ 预测环1 并移动到预测位");
        // ⚠ 只在**安全高度**上把半径与角度对到预测值，**不**在工作深度上做径向移动。
        // 为什么：在工作深度（≈144.8mm，末端贴环面）横着改半径，末端会直接顶在
        // 环壁/地面上 ⇒ 电机瞬时堵转（实测 t50：EXT 目标 23147、位置 24918，
        // 99ms 内一步没动，堵转保护置位 ⇒ 整条链中止）。
        // 正确顺序：抬到转臂安全高度 → 改半径 → 转臂 → 再下降（下降由 align 的
        // 预置③"工作高度"完成，它保留当前半径，正好接上这一步摆好的构型）。
        const float safe_z = (float)ARM_LIFT_TURNTABLE_SAFE_PULSES / ARM_LIFT_COUNTS_PER_MM;
        const bool ok_l = ctrl_lower_to_mm(safe_z);
        const bool ok_d = ctrl_retract_to_mm(s_pred_d_mm);
        const bool ok_p = ctrl_rotate_to_deg(s_pred_psi_deg);
        if (!ok_l || !ok_d || !ok_p) {
            LOG.printf("[GR!] 链式：环1 预测位命令被拒（lift=%d ext=%d rot=%d）\n",
                          (int)ok_l, (int)ok_d, (int)ok_p);
            fail(3);
            return false;
        }
        LOG.printf("[GR] 链式：在安全高度 z=%.1fmm 摆好环1 预测构型（d=%.2f ψ=%.2f），"
                      "随后由对中下降到工作深度\n",
                      (double)safe_z, (double)s_pred_d_mm, (double)s_pred_psi_deg);
        s.state = GETRING_PRED_MOVE;
        return true;
    }

    fail(3);
    return false;
}

void getring_abort(void) {
    arm_scan_abort();
    align_abort();
    if (s_sweep.active) sweep_cam_off();
    s_sweep.active = false;
    s.state = GETRING_FAILED;
    s.reason = 2;
    active = false;
    aligning = false;
    pending_valid = false;
}

bool getring_busy(void) {
    return active || arm_scan_busy() || align_busy();
}

bool getring_get_status(getring_status_t *out) {
    update_elapsed();
    if (out) *out = s;
    return true;
}

// ── 单观测直接精对齐（新策略的"几何预测 → 精对齐"接入点）──────────────
// 与"发现"流程互斥：扫描/对齐在跑时拒绝，避免两条链同时驱动机械臂。
// 成功受理后，结果同样走 pending/结果队列，语义一致（已验证位姿）。
bool getring_locate_hint(const arm_ring_hint_t *hint) {
    if (!hint) return false;
    if (active || arm_scan_busy() || align_busy()) return false;
    if (pending_valid) return false;         // 上一结果还没被取走：不覆盖

    s_hint = *hint;
    s_hint_valid = true;
    aligning = false;
    if (!start_align(&s_hint)) return false;

    memset(&req, 0, sizeof(req));
    active = true;
    aligning = true;
    pending_valid = false;
    s_delivered = 0;
    ring_table_clear();
    s.state = GETRING_ALIGNING;
    s.reason = 0;
    s.hints_found = 1;
    s.poses_verified = 0;
    t0 = millis();
    s.elapsed_ms = 0;
    return true;
}

bool getring_locate_busy(void) {
    return active && (s.state == GETRING_ALIGNING || s.state == GETRING_SWEEPING);
}

bool getring_result_available(void) {
    return pending_valid;
}

uint8_t getring_ring_count(void) { return s_ring_n; }

bool getring_ring_get(uint8_t idx, getring_ring_t *out) {
    if (idx >= s_ring_n) return false;
    if (out) *out = s_rings[idx];
    return true;
}

bool getring_take_result(arm_ring_pose_result_t *out) {
    if (!pending_valid) return false;
    if (out) *out = pending;
    pending_valid = false;
    if (++s_delivered > 255) s_delivered = 255;
    if (s_chain_mode) {
        // 链式：取走一环不等于整轮结束，暂停等上层做完该环的取放再 getring_next()。
        // 这里**不能**置 active=false 后就地 DONE：上层还要回来要下一环。
        s.state = GETRING_PAUSED;
        active = false;
        return true;
    }
    // 非链式：一次流程交付一个位姿，取走即结束。
    if (active) { s.state = GETRING_DONE; active = false; }
    return true;
}
