// ── getring 实现：定位协调骨架 ──────────────────────────────────────
// 旧策略（扫描一次 → 列出全部候选逐个对齐 → 环号筛选 / 空结果反复扫描）已删除。
// 现存流程（骨架，供新策略替换/扩展）：
//   发现（scan 给定窗口）→ 取第一条观测 → align 精对齐 → 交付一个已验证位姿。
// 结果交付语义不变（pending 一次一个，取走即消费）；新策略的多环链式交付在此扩展。
// 本模块不做任何视觉换算：像素/bearing → 位姿只在 align 内发生一次。

#include "manip/arm/getring/getring.h"

#include <Arduino.h>
#include <string.h>

#include "chassis_config.h"
#include "link/arm_cam.h"
#include "manip/arm/ctrl/ctrl.h"

static getring_status_t s;
static getring_request_t req;
static arm_ring_hint_t  s_hint;      // 本轮候选观测（骨架：扫描取到的第一条）
static bool             s_hint_valid;
static bool             active;
static bool             aligning;    // 当前是否已把候选交给 align
static uint8_t          s_delivered; // 已交付位姿数（骨架：0/1）
static arm_ring_pose_result_t pending;   // 已算出但尚未被取走的结果
static bool             pending_valid;
static uint32_t         t0;

// 环1 预测 → 移动 → 对中（链路最后一环，做完整验收）
static float s_pred_psi_deg, s_pred_d_mm, s_pred_z_mm;
static bool  s_ring1_aligning;
static arm_ring_pose_result_t s_ring3_res, s_ring2_res;   // 验收时显式配对（视觉环号可能误读）

// 已定位环表（本轮；不跨轮持久化）。表项在结果"通过最终确认"时写入。
static getring_ring_t s_rings[GETRING_RING_SLOTS];
static uint8_t        s_ring_n;

// 伸缩读数 → 真实平面半径（含系统性比例/零点修正，见 ARM_RING_D_SCALE 注释）。
static float ring_radius_mm(float d_read_mm) {
    return ARM_VIS_R0_MM - (ARM_RING_D_SCALE * d_read_mm + ARM_RING_D_OFFSET_MM);
}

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
            psis[k] = atan2f(py, px) / 0.017453292519943295f;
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
    float    station_psi;          // 当前站转臂命令角
    uint8_t  hits;                 // 环2 观测计数
    arm_ring_pose_result_t ring3;  // 扫完再交付的环3 结果
    ring_arc_t arc[2];
    float    psi3_deg, R3_mm;
} s_sweep;

static bool axes_idle(void);          // 定义在下方（扫掠需要判"本站已停"）
static void fail(uint8_t reason);    // 定义在下方
static bool start_align(const arm_ring_hint_t *h);   // 定义在下方（扫弧中对中环2 用）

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
    *psi = atan2f(py, px) / deg2rad;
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
        Serial.printf("[GR] 扫弧 弧%d：中点 ψ=%.1f°(d=%.1f) → 内端 ψ=%.1f°(d=%.1f) → 外端 ψ=%.1f°(d=%.1f)\n",
                      i, (double)psi_m, (double)d_m, (double)psi_i, (double)d_i,
                      (double)psi_o, (double)d_o);
    }
    // 保持对中结束时的深度（视觉工作高度）直接扫弧；不额外抬升降。
    arm_cam_set_capture_mode(ARM_CAP_PERIODIC);
    arm_cam_clear_queue();
    Serial.println("[GR] 扫弧开始：从中点出发先向内弧扫，再扫外弧");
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
            Serial.printf("[GR] 扫弧 弧%u 站%u：看到环2（d=%.1fmm）\n",
                          (unsigned)s_sweep.arc_i, (unsigned)s_sweep.step, (double)cur_d);
        } else {
            Serial.printf("[GR] 扫弧 弧%u 站%u：环=%s\n", (unsigned)s_sweep.arc_i,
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
            memset(&s_hint, 0, sizeof(s_hint));
            s_hint.bearing_deg = s_sweep.station_psi;   // 当前站角作粗方位
            s_hint.observe_retract_mm = 0.0f;           // <=0：保持当前半径
            s_hint_valid = true;
            if (start_align(&s_hint)) {
                aligning = true;
                s_sweep.aligning_ring2 = true;
                sweep_cam_off();
                s.state = GETRING_ALIGNING;
                Serial.printf("[GR] 扫弧站看到环2 → 就地起对中（ψ=%.1f°）\n",
                              (double)s_sweep.station_psi);
                return;
            }
        }
        if (!sweep_next_valid_arc()) {
            sweep_cam_off();
            s_sweep.active = false;
            ring_table_add(s_sweep.ring3);
            Serial.printf("[GR] 搜环结束：环2 命中 %u 次，环3 入表（不交付取放序列）\n",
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
        Serial.println("[GR] 搜环结束：无可用扫弧，环3 入表（不交付取放序列）");
        s.state = GETRING_DONE;
        active = false;
        return;
    }
    const uint8_t arc_i = s_sweep.arc_i;
    const float t = (s_sweep.step < s_path_n) ? s_path_t[s_sweep.step] : 0.0f;
    float psi = 0.0f, d_mm = 0.0f;
    sweep_station(s_sweep.arc[arc_i], t, &psi, &d_mm);
    Serial.printf("[GR] 扫弧-> 弧%u 站%u/%u t=%.2f ψ=%.1f° d=%.1fmm\n",
                  (unsigned)arc_i, (unsigned)s_sweep.step + 1, (unsigned)s_path_n,
                  (double)t, (double)psi, (double)d_mm);
    s_sweep.station_psi = psi;
    const bool ok = ctrl_retract_to_mm(d_mm) && ctrl_rotate_to_deg(psi);
    if (!ok) {
        // 单站命令被拒：不让整条搜索中断，跳过该站继续画弧。
        Serial.println("[GR!] 扫弧站命令被拒，跳过该站");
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
    active = false; aligning = false; s_hint_valid = false;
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

// 进入"发现"阶段：起窗口扫描（轴/器件前置条件不满足才失败；轴忙则下拍再试）。
static void scan_step(void) {
    if (!axes_ready()) { fail(3); return; }
    if (!axes_idle()) return;
    if (!arm_scan_start(&req.scan)) {
        Serial.println("[GR!] 发现扫描启动被拒（窗口/构型/器件准入）");
        fail(3);
        return;
    }
    s.state = GETRING_SCANNING;
    s_hint_valid = false;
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
    if (!align_start(&ar)) {
        Serial.println("[GR!] 精对齐启动被拒（构型/器件准入）");
        fail(3);
        return false;
    }
    return true;
}

// 环1 预测（不做对中）：三环共线等距，环2 是环1/环3 的中点 ⇒ P1 = 2·P2 − P3。
// 只做几何递推，输出预测的（ψ, 伸缩读数, 半径）并在环表里按"未验证"记录。
static void predict_ring1(void) {
    const getring_ring_t *r3 = NULL;
    const getring_ring_t *r2 = NULL;
    for (uint8_t i = 0; i < s_ring_n; ++i) {
        if (s_rings[i].ring_no == 3) r3 = &s_rings[i];
        else if (s_rings[i].ring_no == 2) r2 = &s_rings[i];
    }
    if (!r3 || !r2) return;
    const float deg2rad = 0.017453292519943295f;
    const float R3v = ring_radius_mm(r3->pose.retract_mm);
    const float R2v = ring_radius_mm(r2->pose.retract_mm);
    const float a3 = r3->pose.rotate_cmd_deg * deg2rad;
    const float a2 = r2->pose.rotate_cmd_deg * deg2rad;
    const float p3x = R3v * cosf(a3), p3y = R3v * sinf(a3);
    const float p2x = R2v * cosf(a2), p2y = R2v * sinf(a2);
    const float p1x = 2.0f * p2x - p3x, p1y = 2.0f * p2y - p3y;
    const float R1 = sqrtf(p1x * p1x + p1y * p1y);
    float psi1 = atan2f(p1y, p1x) / deg2rad;
    if (psi1 < 0.0f) psi1 += 360.0f;
    // 反算预测伸缩读数（把平面半径按同一标定换回读数）
    const float d1 = (ARM_VIS_R0_MM - R1 - ARM_RING_D_OFFSET_MM) / ARM_RING_D_SCALE;
    const float z1 = r2->pose.lower_mm;      // 三环同一平面：沿用环2 的深度
    Serial.printf("[GR] 环1 预测（P1=2P2−P3）：ψ=%.2f° d=%.2fmm r=%.1fmm z=%.2fmm\n",
                  (double)psi1, (double)d1, (double)R1, (double)z1);
    s_pred_psi_deg = psi1; s_pred_d_mm = d1; s_pred_z_mm = z1;
    // 移动到预测位置（先径向到位再转臂，避免深位大角度横摆带载扫过底盘），
    // 到位后接对中做精修（预测只做粗种子）。
    Serial.println("[GR] → 移动到环1 预测位，随后对中环1");
    ctrl_lower_to_mm(z1);
    ctrl_retract_to_mm(d1);
    ctrl_rotate_to_deg(psi1);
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
    Serial.printf("[GR] 环1 预测误差：Δψ=%.2f° Δd=%.2fmm 平面=%.2fmm\n",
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
    Serial.printf("[GR] 三环验收：间距 3-2=%.1fmm 2-1=%.1fmm 共线残差=%.2fmm\n",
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
                // 环1 对中成功 ⇒ 三环全部精确坐标到手，做完整验收后结束。
                s_ring1_aligning = false;
                ring_table_add(res);
                Serial.printf("[GR] 环1 精确坐标 ψ=%.2f° z=%.2fmm d=%.2fmm\n",
                              (double)res.pose.rotate_cmd_deg, (double)res.pose.lower_mm,
                              (double)res.pose.retract_mm);
                log_chain_acceptance(res);
                Serial.printf("[GR] 搜环结束：环3/环2/环1 已入环表（不交付取放序列）\n");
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
                Serial.printf("[GR] 环2 精确坐标 ψ=%.2f° z=%.2fmm d=%.2fmm ⇒ 扫弧结束\n",
                              (double)res.pose.rotate_cmd_deg, (double)res.pose.lower_mm,
                              (double)res.pose.retract_mm);
                // 搜索阶段：结果只入环表，不交付取放序列（不触发后续取放动作）。
                ring_table_add(s_sweep.ring3);
                predict_ring1();      // 环3/环2 ⇒ 递推环1 预测位姿并移动到预测位（暂不对中）
                sweep_cam_off();
                s_sweep.active = false;
                aligning = false;
                s_hint_valid = false;
                Serial.println("[GR] 搜环结束：环3/环2 已入环表（不交付取放序列）");
                s.state = GETRING_PRED_MOVE;   // 等预测位到位；期间保持 busy 防任务侧停臂
                return;
            }
            Serial.printf("[GR] 环%d 精确坐标 ψ=%.2f° z=%.2fmm d=%.2fmm\n",
                          (unsigned)res.ring_no, (double)res.pose.rotate_cmd_deg,
                          (double)res.pose.lower_mm, (double)res.pose.retract_mm);
            if (res.ring_no == 3 || res.ring_no == 0) {
                ring_arc_t arc[2];
                ring2_arc_from_ring3(res, arc);
                for (int i = 0; i < 2; ++i) {
                    if (!arc[i].valid) continue;
                    Serial.printf("[GR] 环2 搜索弧%d：ψ=%.1f°(d=%.1fmm,r=%.1f) → ψ=%.1f°(d=%.1fmm,r=%.1f)\n",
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
                Serial.println("[GR] 环1 对中未通过确认 ⇒ 结束（保留环1 预测位姿）");
                aligning = false;
                s_hint_valid = false;
                s.state = GETRING_DONE;
                active = false;
                return;
            }
            if (s_sweep.active && s_sweep.aligning_ring2) {
                Serial.println("[GR] 环2 对中未通过确认 ⇒ 继续扫弧");
                sweep_resume_after_align();
                return;
            }
            // 位姿未通过最终确认：这不是器件故障，丢弃该观测重新发现（恢复路径）。
            Serial.println("[GR] 精对齐结果未通过确认 ⇒ 重新发现");
            aligning = false; s_hint_valid = false; scan_step();
        }
        return;
    }
    const align_status_t *as = align_get_status();
    if (as->reason == ALIGN_R_OFFLINE || as->reason == ALIGN_R_MOVE_FAIL ||
        as->reason == ALIGN_R_ABORTED) {
        Serial.printf("[GR!] 精对齐真实故障（state=%u reason=%u）\n",
                      (unsigned)as->state, (unsigned)as->reason);
        fail(3);
        return;
    }
    if (s_ring1_aligning) {
        s_ring1_aligning = false;
        Serial.printf("[GR] 环1 对中未成（state=%u reason=%u）⇒ 结束（保留环1 预测位姿）\n",
                      (unsigned)as->state, (unsigned)as->reason);
        aligning = false;
        s_hint_valid = false;
        s.state = GETRING_DONE;
        active = false;
        return;
    }
    if (s_sweep.active && s_sweep.aligning_ring2) {
        Serial.printf("[GR] 环2 对中未成（state=%u reason=%u）⇒ 继续扫弧\n",
                      (unsigned)as->state, (unsigned)as->reason);
        sweep_resume_after_align();
        return;
    }
    // 候选不成立（NO_RING 等观测类失败）：不是器件故障 ⇒ 丢弃观测、重新发现。
    Serial.printf("[GR] 观测未对齐成（state=%u reason=%u）⇒ 重新发现\n",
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
            s_hint_valid = true;
            s.hints_found = 1;
            Serial.printf("[GR] 粗定位完成 → 对中环3（ψ=%.1f，保半径）\n",
                          (double)scan_status.psi_cmd);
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
        Serial.println("[GR] 环1 预测位已到位 → 对中环1");
        // 以预测位为粗种子起对中（保当前半径），精修后得到环1 精确坐标。
        memset(&s_hint, 0, sizeof(s_hint));
        s_hint.bearing_deg = s_pred_psi_deg;
        s_hint.observe_retract_mm = 0.0f;
        s_hint_valid = true;
        if (start_align(&s_hint)) {
            aligning = true;
            s_ring1_aligning = true;
            s.state = GETRING_ALIGNING;
            Serial.printf("[GR] 环1 对中启动（ψ=%.1f°，保半径）\n", (double)s_pred_psi_deg);
        } else {
            Serial.println("[GR!] 环1 对中启动被拒 ⇒ 结束");
            s.state = GETRING_DONE;
            active = false;
        }
        return;
    }
    if (s.state == GETRING_SWEEPING) { sweep_step(); return; }
    if (s.state == GETRING_ALIGNING || s.state == GETRING_RESULT_READY) aligning_step();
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
    s_pred_psi_deg = s_pred_d_mm = s_pred_z_mm = 0.0f;
    memset(&s_ring3_res, 0, sizeof(s_ring3_res));
    memset(&s_ring2_res, 0, sizeof(s_ring2_res));
    ring_table_clear();
    s.state = GETRING_SCANNING;
    s.reason = 0;
    s.hints_found = 0;
    s.poses_verified = 0;
    t0 = millis();
    s.elapsed_ms = 0;
    scan_step();
    if (s.state == GETRING_FAILED) { active = false; return false; }
    return true;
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
    // 骨架：一次流程交付一个位姿；新策略的多环链式交付在多目标状态机里扩展。
    if (active) { s.state = GETRING_DONE; active = false; }
    return true;
}
