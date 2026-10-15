#include "manip/arm/getring/scan/scan_observe.h"

#include <math.h>
#include "chassis_config.h"

static bool usable(const arm_cam_item_t &it) {
    if (!(it.flags & ARM_CAM_IF_VALID) || (it.flags & ARM_CAM_IF_IS_BALL) ||
        !isfinite(it.cu_px) || !isfinite(it.cv_px)) return false;
    // 与对中计数同口径的形状门，再加尺寸下限：实测 210° 顶部 125×11 细条、
    // 图像角落 20×28px 背景团都不是环，不能成为扫描候选。
    // 下限取长边 ≥ ARM_VIS_ACQUIRE_MIN_PX(64)：贴边真环实测仍有 88×108、113×256，
    // 不会被误杀；is_ring()（对中环计数）不受影响，这里只约束扫描候选。
    // 再加**面积**下限 = 采集门的平方(64×64)：只看长边会被细长碎角骗过 ——
    // 实测（2026-10-13）ψ200 的 34×69 角点碎片长边 69 过门，却被判据选进“三环”，
    // 报出 rel=0.063 的假成功。真环再斜也有几十像素的短边。
    const uint16_t a = it.w_px > it.h_px ? it.w_px : it.h_px;
    const uint16_t b = it.w_px < it.h_px ? it.w_px : it.h_px;
    if (!b || a < ARM_VIS_ACQUIRE_MIN_PX) return false;
    if ((float)a / b > ARM_VIS_COUNT_ASPECT_MAX) return false;
    return (uint32_t)it.w_px * it.h_px >=
           (uint32_t)ARM_VIS_ACQUIRE_MIN_PX * (uint32_t)ARM_VIS_ACQUIRE_MIN_PX;
}

static bool overlaps(const arm_cam_item_t &a, const arm_cam_item_t &b) {
    // 仅比较同一画面里的可见外接框；不使用 ring_no、目标角或固定角差。
    return fabsf(a.cu_px - b.cu_px) * 2.0f < (float)a.w_px + b.w_px &&
           fabsf(a.cv_px - b.cv_px) * 2.0f < (float)a.h_px + b.h_px;
}

void arm_scan_seed(arm_scan_tracker_t *tracker, const arm_cam_item_t *confirmed, uint32_t pose_epoch) {
    if (!tracker) return;
    tracker->pose_epoch = pose_epoch;
    tracker->frame_id = 0;
    tracker->have_known = confirmed && usable(*confirmed);
    if (tracker->have_known) tracker->known = *confirmed;
}

static arm_scan_observation_t associate_known(arm_scan_tracker_t *tracker,
    const arm_cam_item_t *items, uint8_t n, uint8_t *candidate_index) {
    // 先关联已确认物体；同帧多个框都碰到其上一位置，或其离开画面，身份就不确定。
    int known = -1;
    for (uint8_t i = 0; i < n; ++i) {
        if (!usable(items[i]) || !overlaps(tracker->known, items[i])) continue;
        if (known >= 0) { tracker->have_known = false; return ARM_SCAN_UNKNOWN; }
        known = i;
    }
    if (known < 0) { tracker->have_known = false; return ARM_SCAN_UNKNOWN; }
    // 先检查整帧再更新跟踪锚，避免首个看似新目标掩盖后面的歧义。
    int fresh = -1;
    for (uint8_t i = 0; i < n; ++i) {
        if (i == known || !usable(items[i])) continue;
        if (overlaps(items[known], items[i])) return ARM_SCAN_UNKNOWN;
        if (fresh >= 0) return ARM_SCAN_UNKNOWN;
        fresh = i;
    }
    tracker->known = items[known];
    if (fresh < 0) return ARM_SCAN_KNOWN_ONLY;
    if (candidate_index) *candidate_index = (uint8_t)fresh;
    return ARM_SCAN_NEW_VISIBLE;
}

arm_scan_observation_t arm_scan_observe(arm_scan_tracker_t *tracker,
    const arm_cam_item_t *items, uint8_t n, uint32_t pose_epoch, uint8_t *candidate_index) {
    if (candidate_index) *candidate_index = UINT8_MAX;
    if (!tracker || !tracker->have_known || !items) return ARM_SCAN_UNKNOWN;
    if (pose_epoch != tracker->pose_epoch) { tracker->have_known = false; return ARM_SCAN_UNKNOWN; }
    return associate_known(tracker, items, n, candidate_index);
}

void arm_scan_seed_frame(arm_scan_tracker_t *tracker, const arm_cam_item_t *confirmed, uint32_t frame_id) {
    if (!tracker) return;
    tracker->frame_id = frame_id;
    tracker->have_known = frame_id && confirmed && usable(*confirmed);
    if (tracker->have_known) tracker->known = *confirmed;
}

arm_scan_observation_t arm_scan_observe_frame(arm_scan_tracker_t *tracker,
    const arm_cam_item_t *items, uint8_t n, uint32_t frame_id, uint8_t *candidate_index) {
    if (candidate_index) *candidate_index = UINT8_MAX;
    if (!tracker || !tracker->have_known || !items) return ARM_SCAN_UNKNOWN;
    if (!frame_id || frame_id - tracker->frame_id != 1u) {
        tracker->have_known = false; return ARM_SCAN_UNKNOWN;
    }
    tracker->frame_id = frame_id;
    return associate_known(tracker, items, n, candidate_index);
}

// ── 多目标跟踪（扫描去重的正解）────────────────────────────────────
// 关联代价 = 中心距离² + 尺寸差²（与对中 read_target 同思路的软代价，但不是同一个
// 代码路径）：既有位置连续性又有尺度连续性，避免两个邻近框之间跳选。
// 命中门按框尺度自适应（±45%），转臂时框会明显变化也不会断链。
static float track_cost(const arm_cam_item_t &a, const arm_cam_item_t &b) {
    const float dx = a.cu_px - b.cu_px, dy = a.cv_px - b.cv_px;
    const float dw = (float)a.w_px - (float)b.w_px, dh = (float)a.h_px - (float)b.h_px;
    return dx * dx + dy * dy + 0.5f * (dw * dw + dh * dh);
}
static bool track_gate(const arm_cam_item_t &a, const arm_cam_item_t &b) {
    const float rx = 0.55f * (float)(a.w_px + b.w_px);
    const float ry = 0.55f * (float)(a.h_px + b.h_px);
    if (fabsf(a.cu_px - b.cu_px) > rx || fabsf(a.cv_px - b.cv_px) > ry) return false;
    const float lo = 0.55f, hi = 1.80f;
    const float wr = (float)b.w_px / (float)(a.w_px ? a.w_px : 1);
    const float hr = (float)b.h_px / (float)(a.h_px ? a.h_px : 1);
    return wr >= lo && wr <= hi && hr >= lo && hr <= hi;
}

void arm_scan_multi_reset(arm_scan_multi_t *multi) {
    if (!multi) return;
    for (uint8_t i = 0; i < ARM_SCAN_MAX_TRACKS; ++i) multi->tracks[i] = (arm_scan_track_t){};
    for (uint8_t i = 0; i < ARM_SCAN_MAX_RETIRED; ++i) multi->retired[i] = (arm_cam_item_t){};
    const uint8_t slots = (uint8_t)(ARM_SCAN_MAX_TRACKS + ARM_SCAN_MAX_RETIRED);
    for (uint8_t i = 0; i < slots; ++i) {
        multi->best[i] = (arm_scan_candidate_t){};
        multi->best_area[i] = 0; multi->best_used[i] = false;
        multi->best_clipped[i] = false;
    }
    multi->n = 0; multi->n_retired = 0; multi->n_best = 0;
    multi->frame_id = 0; multi->have_frame = false;
}

// 每个已确认环分配一个记录槽（跨退役保留：环离开视场后旧记录不被顶掉）。
static void assign_slot(arm_scan_multi_t *multi, arm_scan_track_t &tr) {
    if (tr.slot != 0xFF) return;
    const uint8_t slots = (uint8_t)(ARM_SCAN_MAX_TRACKS + ARM_SCAN_MAX_RETIRED);
    if (multi->n_best >= slots) return;
    tr.slot = multi->n_best++;
}

// 框是否被画面边缘裁切：被裁切的框中心不可信（θ 会偏），所以记录时优先取未裁切的那次。
static bool box_clipped(const arm_cam_item_t &b) {
    const float x0 = b.cu_px - 0.5f * (float)b.w_px, y0 = b.cv_px - 0.5f * (float)b.h_px;
    const float x1 = b.cu_px + 0.5f * (float)b.w_px, y1 = b.cv_px + 0.5f * (float)b.h_px;
    return x0 <= 0.0f || y0 <= 0.0f ||
           x1 >= (float)ARM_VIS_IMAGE_W_PX || y1 >= (float)ARM_VIS_IMAGE_H_PX;
}

void arm_scan_record_sightings(arm_scan_multi_t *multi, float psi_deg) {
    if (!multi) return;
    for (uint8_t t = 0; t < multi->n; ++t) {
        arm_scan_track_t &tr = multi->tracks[t];
        if (!tr.confirmed) continue;
        const uint16_t area = (uint16_t)tr.box.w_px * tr.box.h_px;
        if (tr.slot == 0xFF) continue;
        const bool clipped = box_clipped(tr.box);
        // 字典序：未裁切 > 裁切；同档取面积大者。
        const bool better = !multi->best_used[tr.slot] ||
            (multi->best_clipped[tr.slot] && !clipped) ||
            (multi->best_clipped[tr.slot] == clipped && area > multi->best_area[tr.slot]);
        if (better) {
            multi->best[tr.slot].box = tr.box;
            multi->best[tr.slot].psi_deg = psi_deg;
            multi->best_area[tr.slot] = area;
            multi->best_clipped[tr.slot] = clipped;
            multi->best_used[tr.slot] = true;
        }
        // 跨姿态方位角一致性：在**每个**姿态都算一次（不只记最好那一帧）。
        // 真环 B=ψ−u/k 与 ψ 无关 ⇒ 两次不同转臂角的 B 必须吻合；垃圾框/被切变形的框不吻合。
        const float th = arm_scan_bearing_deg(tr.box, psi_deg);
        if (!tr.have_b0) {
            tr.have_b0 = true; tr.b_psi0 = psi_deg; tr.b_th0 = th;
        } else if (!tr.bearing_ok &&
                   fabsf(psi_deg - tr.b_psi0) >= ARM_SCAN_BEARING_BASE_DEG) {
            tr.bearing_ok = fabsf(th - tr.b_th0) <= ARM_SCAN_BEARING_TOL_DEG;
        }
    }
}

bool arm_scan_strong_record(const arm_scan_multi_t *m, uint8_t idx) {
    if (!m || idx >= m->n_best || !m->best_used[idx]) return false;
    if (m->best_clipped[idx]) return false;                       // 裁切框中心不可信
    return (uint32_t)m->best_area[idx] >= (uint32_t)ARM_SCAN_STRONG_AREA;
}

bool arm_scan_bearing_ok(const arm_scan_multi_t *m, uint8_t idx) {
    if (!m || idx >= m->n_best) return false;
    for (uint8_t t = 0; t < m->n; ++t) {
        if (m->tracks[t].slot == idx) return m->tracks[t].bearing_ok;
    }
    return false;   // 已退役的环不再作为“就地交给对中”的候选
}

bool arm_scan_best(const arm_scan_multi_t *multi, uint8_t idx, arm_scan_candidate_t *out) {
    if (!multi || !out || idx >= multi->n_best || !multi->best_used[idx]) return false;
    *out = multi->best[idx];
    return true;
}

uint8_t arm_scan_multi_update(arm_scan_multi_t *multi,
    const arm_cam_item_t *items, uint8_t n, uint32_t frame_id) {
    if (!multi || !items) return 0;
    // ⚠ 不能要求“帧号严格连续”才累计命中：ESP32 侧 arm_cam_pop 只取最新帧、会丢积压，
    //   相机 ~59FPS 恒快于控制拍 ~50Hz ⇒ 帧号天然会跳。身份仍然可靠，因为“命中”本身
    //   就要求与已有轨迹位置+尺寸双连续（见 track_gate），一次闪烁的噪声框匹配不上。
    //   只有帧号**倒退**（相机/固件重启）才整体复位，避免拿旧帧当新观测。
    if (multi->have_frame && frame_id && frame_id < multi->frame_id) arm_scan_multi_reset(multi);
    const bool continuous = true;
    multi->frame_id = frame_id; multi->have_frame = true;

    bool matched[ARM_SCAN_MAX_TRACKS] = {false};
    bool used_item[ARM_CAM_MAX_ITEMS] = {false};
    // 1) 现有轨迹按最优代价认领本帧的框（先全局挑最近的一对，避免顺序偏见）。
    for (;;) {
        int best_t = -1, best_i = -1; float best_c = 1.0e18f;
        for (uint8_t t = 0; t < multi->n; ++t) {
            if (matched[t]) continue;
            for (uint8_t i = 0; i < n; ++i) {
                if (used_item[i] || !usable(items[i])) continue;
                if (!track_gate(multi->tracks[t].box, items[i])) continue;
                const float c = track_cost(multi->tracks[t].box, items[i]);
                if (c < best_c) { best_c = c; best_t = t; best_i = i; }
            }
        }
        if (best_t < 0) break;
        arm_scan_track_t &tr = multi->tracks[best_t];
        tr.box = items[best_i]; tr.missed = 0;
        if (tr.hits < 255) ++tr.hits;
        if (tr.hits >= ARM_SCAN_TRACK_CONFIRM) {
            tr.confirmed = true;
            assign_slot(multi, tr);   // 首次确认即分配记录槽，之后跨退役保留
        }
        matched[best_t] = true; used_item[best_i] = true;
    }
    // 2) 未被认领的轨迹累积未命中；短暂丢失不立即删除（换环时目标会移出视野）。
    for (uint8_t t = 0; t < multi->n; ++t) {
        if (matched[t]) continue;
        if (multi->tracks[t].missed < 255) ++multi->tracks[t].missed;
    }
    // 3) 未匹配的框：先与**已退役**的环比一次。单向扫描中目标移出视野再移回来，
    //    仍是同一个物理环，不能再新建（实机 998 帧双向重放多出的那一个就出在这）。
    for (uint8_t i = 0; i < n; ++i) {
        if (used_item[i] || !usable(items[i])) continue;
        bool was_seen = false;
        for (uint8_t r = 0; r < multi->n_retired; ++r) {
            if (track_gate(multi->retired[r], items[i])) { was_seen = true; break; }
        }
        if (was_seen) continue;
        if (multi->n >= ARM_SCAN_MAX_TRACKS) break;
        arm_scan_track_t &tr = multi->tracks[multi->n++];
        tr = (arm_scan_track_t){};
        tr.box = items[i]; tr.hits = 1; tr.missed = 0; tr.confirmed = false;
        tr.slot = 0xFF;
    }
    // 4) 超期未命中的轨迹退役：已确认的存档（保留身份、不再匹配），未确认的直接丢弃。
    uint8_t w = 0;
    for (uint8_t t = 0; t < multi->n; ++t) {
        if (multi->tracks[t].missed > ARM_SCAN_TRACK_MAX_MISS) {
            if (multi->tracks[t].confirmed && multi->n_retired < ARM_SCAN_MAX_RETIRED) {
                multi->retired[multi->n_retired++] = multi->tracks[t].box;
            }
            continue;
        }
        if (w != t) multi->tracks[w] = multi->tracks[t];
        ++w;
    }
    multi->n = w;
    return arm_scan_confirmed_count(multi);
}

uint8_t arm_scan_confirmed_count(const arm_scan_multi_t *multi) {
    if (!multi) return 0;
    uint8_t c = 0;
    for (uint8_t t = 0; t < multi->n; ++t) if (multi->tracks[t].confirmed) ++c;
    return (uint8_t)(c + multi->n_retired);   // 含已退役：累计看过多少个不同环
}

// 臂系方位角：把像素环心按对中同一增益模型折算到“相对轴的角度”。
// k_psi 随框尺度变（k = ARM_VIS_K_PSI·w/ARM_VIS_CAL_W_PX），所以用该次观测自己的尺度。
// 尺度取 **max(w,h)**：环是圆的，被切的那一维不是真实直径。取被切的小宽度会低估直径
//    ⇒ k 被放大 ⇒ 方位角被系统性拉偏。实测（2026-10-13 ψ200）：框 129×255 贴左边（宽被切），
//    用 w=129 得 k=4.06 ⇒ B=216.2；用 h=255 得 k=8.03 ⇒ B=208.2，而对中闭环实测该环在
//    208.54° —— 用 max(w,h) 后三环间隔 33.8/34.7、rel 从 0.234 降到 0.026。
// 符号是 **减**：对中粗修对 u>0 是**减 ψ**（实测 u=62.9 → 步 −3.1°），即 u>0 ⇒
//    环在比 ψ **小**的方位上，B = ψ − u/k。原来写成加号 ⇒ 方向敏感的三环判据被系统性破坏。
//    实测（2026-10-13，ψ180 d=11040）：现场唯一检出 cu=189.5 ⇒ 加号得 θ=187.5，
//    减号得 θ=172.55，而对中闭环实测该环在 172.95° —— 减号才对。
// 日志/判据**共用这一个函数**（曾各自算一套：日志留加号、判据已改减号，
//    于是日志显示的和判据实际用的不是同一个角度，排查被误导）。
float arm_scan_bearing_deg(const arm_cam_item_t &box, float psi_deg) {
    const uint16_t side = box.w_px > box.h_px ? box.w_px : box.h_px;
    const float w = (float)(side ? side : (uint16_t)ARM_VIS_CAL_W_PX);
    const float k = ARM_VIS_K_PSI * w / ARM_VIS_CAL_W_PX;
    if (k < 1.0f) return psi_deg;
    return psi_deg - (box.cu_px - ARM_VIS_CX_PX) / k;
}

float arm_scan_bearing_deg(const arm_scan_candidate_t &c) {
    return arm_scan_bearing_deg(c.box, c.psi_deg);
}

uint8_t arm_scan_select_triplet(const arm_scan_candidate_t *cands, uint8_t n,
    uint8_t idx[3], float *rel_dev) {
    if (rel_dev) *rel_dev = 0.0f;
    if (!cands || n < 3) return 0;
    // 必须覆盖**全部已记录候选**：记录槽有 MAX_TRACKS+MAX_RETIRED 个，只枚举前
    // MAX_TRACKS 个会在画面变乱（偏移/碎框多）时静默漏掉真正的三个环。
    float th[ARM_SCAN_MAX_TRACKS + ARM_SCAN_MAX_RETIRED];
    const uint8_t cap = (uint8_t)(ARM_SCAN_MAX_TRACKS + ARM_SCAN_MAX_RETIRED);
    const uint8_t m = (n > cap) ? cap : n;
    for (uint8_t i = 0; i < m; ++i) th[i] = arm_scan_bearing_deg(cands[i]);
    uint8_t best_i = 0, best_j = 0, best_k = 0; float best_rel = 1.0e9f; bool found = false;
    for (uint8_t i = 0; i < m; ++i) {
        for (uint8_t j = 0; j < m; ++j) {
            if (j == i) continue;
            for (uint8_t k = 0; k < m; ++k) {
                if (k == i || k == j) continue;
                const float d1 = th[i] - th[j];   // 左→中
                const float d2 = th[k] - th[i];   // 中→右
                if (d1 <= 0.0f || d2 <= 0.0f) continue;      // 必须单调排列（i 在中间）
                const float a1 = fabsf(d1), a2 = fabsf(d2);
                if (a1 < ARM_SCAN_MIN_SPACING_DEG || a2 < ARM_SCAN_MIN_SPACING_DEG) continue;
                // 三环必须来自**三个不同的转臂角**：在同一个视角里数出三个斑不叫扫描，
                // 而且同角度的“方位角间隔”没有意义。实测踩过：steps=1 就宣布成功，
                // 三条记录全来自 ψ140（外加 ψ150），其中还有角点碎片。
                if (fabsf(cands[i].psi_deg - cands[j].psi_deg) <= 0.5f ||
                    fabsf(cands[i].psi_deg - cands[k].psi_deg) <= 0.5f ||
                    fabsf(cands[j].psi_deg - cands[k].psi_deg) <= 0.5f) continue;
                const float rel = fabsf(a1 - a2) / (0.5f * (a1 + a2));
                if (rel < best_rel) { best_rel = rel; best_i = j; best_j = i; best_k = k; found = true; }
            }
        }
    }
    if (!found || best_rel > ARM_SCAN_SYM_MAX_REL) return 0;
    idx[0] = best_i; idx[1] = best_j; idx[2] = best_k;
    if (rel_dev) *rel_dev = best_rel;
    return 3;
}

bool arm_scan_confirmed_box(const arm_scan_multi_t *multi, uint8_t idx, arm_cam_item_t *out) {
    if (!multi) return false;
    uint8_t c = 0;
    for (uint8_t t = 0; t < multi->n; ++t) {
        if (!multi->tracks[t].confirmed) continue;
        if (c == idx) { if (out) *out = multi->tracks[t].box; return true; }
        ++c;
    }
    for (uint8_t r = 0; r < multi->n_retired; ++r, ++c) {
        if (c == idx) { if (out) *out = multi->retired[r]; return true; }
    }
    return false;
}
