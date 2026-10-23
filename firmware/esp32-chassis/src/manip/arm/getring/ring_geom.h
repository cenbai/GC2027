#ifndef MANIP_ARM_GETRING_RING_GEOM_H
#define MANIP_ARM_GETRING_RING_GEOM_H

// ── getring 域：半径↔读数换算 + （临时）参数唯一常量点 ──────────────────
// 职责：① 环心平面半径 R 与伸缩收回读数 d 的唯一换算（getring/scan/align 三方共用：
//          scan 选目标、align 判验收、getring 做几何递推与扫弧反算都取这一份）；
//        ② 本域**新增参数**的唯一临时定义点；
//        ③ 观测框可信性判据的唯一来源（scan 选框与 sweep 环2 候选共用，判据只此一份）。
// 单位：R、d、间距为 mm；像素增益为 px/mm 或 px/°；角度一律"度"，弧度只在换算内部出现。
// 依赖：<math.h> + config/manip.h（经 chassis_config.h）+ link/arm_cam.h（观测框类型）。
// 禁止：本头不定义可变状态、不 include 器件层头或任何 .cpp。
//
// ⚠ XXX 参数收口：②段的常量属于臂域参数，最终必须迁入 config/manip.h（唯一来源）。
//    迁入前此处是唯一数值定义点：迁移时整段替换为 manip.h 引用，**数值一字不改**；
//    在此之前不允许在任何 .cpp/.h 里复制这些数值。
//
// 标定口径：R = ARM_VIS_R0_MM − (ARM_RING_D_SCALE · d + ARM_RING_D_OFFSET_MM)
// d 是**收回读数**（数值越大 = 伸得越短 = 末端越靠近转轴）⇒ d 与 R 反向，反算别弄反方向。

#include <math.h>
#include "chassis_config.h"
#include "link/arm_cam.h"

// ── ① 半径 ↔ 伸缩读数换算（本域唯一口径）────────────────────────────────
// 收回读数（mm）→ 真实平面半径（mm）
static inline float ring_radius_mm(float d_read_mm) {
    return ARM_VIS_R0_MM - (ARM_RING_D_SCALE * d_read_mm + ARM_RING_D_OFFSET_MM);
}

// 真实平面半径（mm）→ 收回读数（mm）：ring_radius_mm 的严格反函数。
// d = (R0 − OFFSET − R) / SCALE
static inline float ring_d_of_radius_mm(float radius_mm) {
    return (ARM_VIS_R0_MM - ARM_RING_D_OFFSET_MM - radius_mm) / ARM_RING_D_SCALE;
}

// px/mm 纵向增益：像素纵向残差 → 伸缩 mm。与 align 侧 align_radius_observed_mm()
// 的兜底式 kd = 1/(ARM_RING_OD_MM/w) 同一条式子。w 非法时返回 0，调用方须自行判无效。
static inline float ring_kd_px_per_mm(float w_px) {
    if (!(w_px > 1.0f)) return 0.0f;
    const float kd = 1.0f / (ARM_RING_OD_MM / w_px);
    return (kd > 0.01f) ? kd : 0.0f;
}

// 由「当前伸缩读数 + 该候选框的纵向像素残差」推出该候选的观测半径（mm）。
// 口径：d_est = d_now + v/kd（v>0 ⇒ 框在画面下方 ⇒ 需加大收回读数才能把框拉到中心）。
// 返回 0 表示无法估算（w 非法），调用方应按"无先验"处理，不得当成半径 0。
static inline float ring_radius_observed_mm(float d_now_mm, float v_px, float w_px) {
    const float kd = ring_kd_px_per_mm(w_px);
    if (kd <= 0.0f) return 0.0f;
    return ring_radius_mm(d_now_mm + v_px / kd);
}

// ── ② 参数唯一临时定义点（XXX 待迁 config/manip.h）──────────────────────
// 度 → 弧度换算常数：整个 getring 域只此一处，禁止在 .cpp 里重抄这个字面量。
#ifndef ARM_DEG2RAD
#define ARM_DEG2RAD 0.017453292519943295f
#endif

// 环2 扫弧的站点数（沿"可能弧"从中点向内外端逐站观测）。
// 4 = 内段站数、8 = 外段站数；两者决定扫弧顺序与密度，属算法行为参数，改值必须重新实机验证。
#ifndef ARM_RING2_SWEEP_INNER_STEPS
#define ARM_RING2_SWEEP_INNER_STEPS 4
#endif
#ifndef ARM_RING2_SWEEP_OUTER_STEPS
#define ARM_RING2_SWEEP_OUTER_STEPS 8
#endif

// 扫弧端点可达容差（mm）：终点半径与该弧半径带比较时的数值余量，
// 只吸收浮点/插值误差，不是"安全余量"。
#ifndef ARM_RING2_ARC_EDGE_TOL_MM
#define ARM_RING2_ARC_EDGE_TOL_MM 1.0f
#endif

// 环3 实测半径作为"半径锚点"的有效下限（mm）：<= 此值视为尚未定位到环3，
// 环2 的期望半径退回标定绝对值。只判"有没有值"，不是半径验收门。
#ifndef GETRING_R_ANCHOR_MIN_MM
#define GETRING_R_ANCHOR_MIN_MM 0.5f
#endif

// 低位伸缩增益 kd（px/mm）的实测采信带：低于/高于此带视为标定失败（噪声/耦合），
// 保留上一次估计。取带上限 6.0 是因为 kd 一旦被低估，脉冲会按倍数放大（冲过头）。
#ifndef ALIGN_KD_MIN_PX_PER_MM
#define ALIGN_KD_MIN_PX_PER_MM 1.2f
#endif
#ifndef ALIGN_KD_MAX_PX_PER_MM
#define ALIGN_KD_MAX_PX_PER_MM 6.0f
#endif

// 到点复核（交付前的最后一道视觉确认）：最少等的新帧数、追加修正次数上限。
// 上限是"收敛式重发"的次数，不是失败门：次数到了仍按残余反算交付。
#ifndef ALIGN_VERIFY_MIN_FRAMES
#define ALIGN_VERIFY_MIN_FRAMES 3
#endif
#ifndef ALIGN_VERIFY_MAX_ITER
#define ALIGN_VERIFY_MAX_ITER 2
#endif

// 对中诊断遥测行周期（ms）：只打印，不作判据。
#ifndef ALIGN_DIAG_MS
#define ALIGN_DIAG_MS 2000U
#endif

// 残差反算的最小增益/尺度：低于它们说明测量不可用（除零保护），不是准入判据。
#ifndef ALIGN_KPSI_MIN_PX_PER_DEG
#define ALIGN_KPSI_MIN_PX_PER_DEG 0.1f
#endif
#ifndef ALIGN_KD_MIN_PX_PER_MM_CALC
#define ALIGN_KD_MIN_PX_PER_MM_CALC 0.01f
#endif

// ── align 粗段（保视/下降）判据常量 ─────────────────────────────────────
// 实测割线采信门：转臂增量太小/伸缩同时动过（耦合）都不采信。
#ifndef ALIGN_COARSE_LEARN_MIN_DEG
#define ALIGN_COARSE_LEARN_MIN_DEG 0.2f
#endif
#ifndef ALIGN_COARSE_LEARN_MAX_COUPLE_MM
#define ALIGN_COARSE_LEARN_MAX_COUPLE_MM 2.0f
#endif
// 割线斜率（px/°）的物理合理带；带外视为被噪声/回差污染。
#ifndef ALIGN_COARSE_SLOPE_MIN_PX_PER_DEG
#define ALIGN_COARSE_SLOPE_MIN_PX_PER_DEG 1.0f
#endif
#ifndef ALIGN_COARSE_SLOPE_MAX_PX_PER_DEG
#define ALIGN_COARSE_SLOPE_MAX_PX_PER_DEG 25.0f
#endif
// 实测割线的指数平滑权重（新样本占的比例）。
#ifndef ALIGN_COARSE_LEARN_EMA
#define ALIGN_COARSE_LEARN_EMA 0.5f
#endif
// 有实测割线时的步长阻尼（比只有模型时更敢走）。
#ifndef ALIGN_COARSE_DAMP_MEASURED
#define ALIGN_COARSE_DAMP_MEASURED 0.9f
#endif
// 割线确认门拒绝日志的节流周期（ms）。
#ifndef ALIGN_CONFIRM_LOG_MS
#define ALIGN_CONFIRM_LOG_MS 1000U
#endif
// 顶到伸缩极限时的径向探针：往回收这么多 mm 实测 Δv/Δd；位移小于下限不采信。
#ifndef ALIGN_KD_PROBE_MM
#define ALIGN_KD_PROBE_MM 4.0f
#endif
#ifndef ALIGN_KD_PROBE_MIN_MM
#define ALIGN_KD_PROBE_MIN_MM 1.0f
#endif

// ── align 精修/到点复核判据常量 ─────────────────────────────────────────
// 转臂量化步长（一个 PWM 步 = 0.17°）的"够不够发一条命令"的判据余量（度）。
#ifndef ALIGN_ROT_CMD_EPS_DEG
#define ALIGN_ROT_CMD_EPS_DEG 0.2f
#endif
#ifndef ALIGN_PSI_QUANT_EPS_DEG
#define ALIGN_PSI_QUANT_EPS_DEG 0.01f
#endif
// 转臂稳定窗：样本缓存上限、窗口裁剪余量（ms）、"已见响应"的最小像素位移（px）。
#ifndef ALIGN_PSI_WINDOW_CAP
#define ALIGN_PSI_WINDOW_CAP 64
#endif
#ifndef ALIGN_PSI_WINDOW_SLACK_MS
#define ALIGN_PSI_WINDOW_SLACK_MS 100
#endif
#ifndef ALIGN_PSI_SEEN_PX
#define ALIGN_PSI_SEEN_PX 2
#endif
// 精修窗样本缓存深度（窗长 = ARM_VIS_FINE_SAMPLES）。
#ifndef ALIGN_FINE_BUF_N
#define ALIGN_FINE_BUF_N 24
#endif
// 精修窗抖动门：窗口 σ 超过上限的这个倍数视为"目标还在动"，该窗丢弃重采。
#ifndef ALIGN_FINE_WINDOW_SIGMA_TOL
#define ALIGN_FINE_WINDOW_SIGMA_TOL 1.5f
#endif
// 纵向脉冲"有驱动无进展"判据：脉冲走完后位移小于该 counts 视为没动；连续这么多条判故障。
#ifndef ALIGN_FINE_D_NOPROG_COUNTS
#define ALIGN_FINE_D_NOPROG_COUNTS 40
#endif
#ifndef ALIGN_FINE_D_NOPROG_N
#define ALIGN_FINE_D_NOPROG_N 3
#endif
// 脉冲定时结束后再等这么久才判"走完"（电机内部斜坡收尾，ms）。
#ifndef ALIGN_FINE_D_PULSE_TAIL_MS
#define ALIGN_FINE_D_PULSE_TAIL_MS 80U
#endif
// 精修最小步 = 这个 PWM 步数（1 步低于转臂分辨率，落点改不动）。
#ifndef ALIGN_FINE_MIN_STEP_PWM
#define ALIGN_FINE_MIN_STEP_PWM 2.0f
#endif
// 精修段伸缩增益在线学习的位移信噪比门（mm）与 EMA 新样本权重。
#ifndef ALIGN_FINE_KD_MIN_MOVE_MM
#define ALIGN_FINE_KD_MIN_MOVE_MM 0.5f
#endif
#ifndef ALIGN_FINE_KD_EMA
#define ALIGN_FINE_KD_EMA 0.3f
#endif
// 水平步"连续无改善"计数饱和值（只统计，不判失败）。
#ifndef ALIGN_FINE_STALL_SAT
#define ALIGN_FINE_STALL_SAT 200
#endif
// 终态观察窗的最少新帧数：4 帧 ≈ 68ms@58.9FPS。
// 与 manip.h 对 ARM_VIS_SETTLE_MS 的声明口径一致（"按新帧数保证，不靠时长"）；
// ARM_VIS_SETTLE_MS=250 保留为兜底上限。
#ifndef ALIGN_SETTLE_MIN_FRAMES
#define ALIGN_SETTLE_MIN_FRAMES 4
#endif

// 终态（SETTLE）被判"落点偏置、退回精修"所需的最少越带新帧数与最短观察时间（ms）。
#ifndef ALIGN_SETTLE_KICK_FRAMES
#define ALIGN_SETTLE_KICK_FRAMES 8
#endif
#ifndef ALIGN_SETTLE_MIN_OBS_MS
#define ALIGN_SETTLE_MIN_OBS_MS 800U
#endif

// ── align 感知/跟踪常量 ─────────────────────────────────────────────────
// 目标关联的尺寸连续门：普通/贴边恢复两种状态下的上下限（倍率）。
#ifndef ALIGN_TRACK_MIN_FRAC
#define ALIGN_TRACK_MIN_FRAC 0.5f
#endif
#ifndef ALIGN_TRACK_MIN_FRAC_EDGE
#define ALIGN_TRACK_MIN_FRAC_EDGE 0.35f
#endif
#ifndef ALIGN_TRACK_MAX_FRAC
#define ALIGN_TRACK_MAX_FRAC 1.30f
#endif
#ifndef ALIGN_TRACK_MAX_FRAC_EDGE
#define ALIGN_TRACK_MAX_FRAC_EDGE 3.0f
#endif
// 低位剔除小环日志节流（ms）。
#ifndef ALIGN_DROP_LOG_MS
#define ALIGN_DROP_LOG_MS 500U
#endif
// 粗段水平带下限（px）：参考点偏左，窗口不能窄于框半宽。
#ifndef ALIGN_COARSE_U_BAND_MIN_PX
#define ALIGN_COARSE_U_BAND_MIN_PX 2.0f
#endif
// ACQUIRE 阶段采帧快照深度（诊断用，仅失败日志打印）。
#ifndef ALIGN_ACQ_LOG_N
#define ALIGN_ACQ_LOG_N 12
#endif

// ── scan / sweep 选框与退回常量 ─────────────────────────────────────────
// 观测框日志节流（scan 丢框/退回日志、sweep 无环号退回日志共用同一窗口，ms）。
#ifndef SCAN_LOG_THROTTLE_MS
#define SCAN_LOG_THROTTLE_MS 1000U
#endif
// 是否接受"无环号"候选（scan 选框 + sweep 环2 命中）：环号只作**择优倾向**，不作闸门。
// 为什么允许：相机端可关闭第二级环号分类以换帧率；此时所有框 ring_no 恒为 0，
//   若仍把环号当闸门，scan 选框永远为空、sweep 永远看不到环2（取帧段/扫弧都会卡）。
// 为什么安全：可信性判据（getring_box_trustworthy）与几何/半径带判据一个字没放宽，
//   环号只是"有没有读数"的元信息；有带环号候选时，选择结果与只认环号时完全一致。
// 怎么回退：置 0 ⇒ scan 只认带环号候选、sweep 只认 ring_no==2（只认环号的旧行为）。
#ifndef SCAN_ACCEPT_UNNUMBERED
#define SCAN_ACCEPT_UNNUMBERED 1
#endif
#ifndef SWEEP_ACCEPT_UNNUMBERED
#define SWEEP_ACCEPT_UNNUMBERED 1
#endif

// ── 观测框可信性判据（唯一来源：scan 选框 / sweep 环2 候选共用）──────────
// 框宽高比是否合格（与 align 侧 shape_ok() 同一判据、同一宏，不另立口径）。
// 裁切框最典型的露馅方式就是宽高比超标：贴着画面边被切掉一条边，剩下那条边变短
// ⇒ 长短比升高；完整环接近 1.0。
static inline bool getring_box_shape_ok(uint16_t w, uint16_t h) {
    if (w == 0 || h == 0) return false;
    return (float)(w > h ? w : h) <= (float)(w < h ? w : h) * ARM_VIS_BOX_ASPECT_MAX;
}

// 该框是否可信地完整（未被画面裁切）。判据是"有没有被切掉一块"的证据，
// 而不是"离边近不近"：正确对中的解天然贴边（参考点 cx=129.65 偏左，框宽 254 时
// 左距只剩 2.15px），按"贴边即拒"会杀掉正常轮次（align 侧 edge_sides() 同理不按贴边拒）。
//   ① 形状不合格（宽高比超标）⇒ 一定被切过，拒绝；
//   ② 尺寸小于首选环下限（ARM_VIS_ACQUIRE_MIN_PX）⇒ 碎片残框，拒绝；
//   ③ 同侧两条边同时贴边（左右都贴或上下都贴）⇒ 自相矛盾，无法判向，拒绝。
static inline bool getring_box_trustworthy(const arm_cam_item_t &it) {
    if (!getring_box_shape_ok(it.w_px, it.h_px)) return false;
    if (it.w_px < ARM_VIS_ACQUIRE_MIN_PX || it.h_px < ARM_VIS_ACQUIRE_MIN_PX) return false;
    const uint8_t edge = it.flags & ARM_CAM_IF_EDGE_MASK;
    const uint8_t lr = ARM_CAM_IF_EDGE_LEFT | ARM_CAM_IF_EDGE_RIGHT;
    const uint8_t tb = ARM_CAM_IF_EDGE_TOP | ARM_CAM_IF_EDGE_BOTTOM;
    if ((edge & lr) == lr || (edge & tb) == tb) return false;
    return true;
}
#endif
