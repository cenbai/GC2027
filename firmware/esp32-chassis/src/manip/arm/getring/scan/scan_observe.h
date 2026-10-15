#ifndef MANIP_ARM_GETRING_SCAN_OBSERVE_H
#define MANIP_ARM_GETRING_SCAN_OBSERVE_H

// ── 扫描观测：多目标跟踪 / 去重 / 方位角 / 三环几何判据 ─────────────────
// 纯计算模块：**不发送任何运动命令**，也不读控制器状态。scan.cpp 负责运动与
// 时序，本模块只回答"这一帧里有哪些不同的物理环、各自在哪个方位角"。
//
// 为什么必须做多目标跟踪：早期实现每帧都重报"另一个框"，同一物理环被反复当成新环
// （实机 998 帧重放报出 590 次）。扫描要的是"不同的物理环"，所以必须记住看过哪些框。
// 身份只来自图像域连续性与尺寸连续性，**不用 ring_no、不用命令角**。
//
// 实测依据（2026-10-13 实机 998 帧）：
//   ① 单向 ψ220→145 记录剔除后得 3 个不同环；来回扫描会数成 4 个 ⇒ 扫描方向必须单调；
//   ② 同一命令角重复经过时，同一环回到同一像素位置。

#include <stdbool.h>
#include <stdint.h>

#include "chassis_config.h"
#include "link/arm_cam.h"

#ifdef __cplusplus
extern "C" {
#endif

// ── 单目标排除器（同一姿态下的"另一个框"）────────────────────────
typedef enum {
    ARM_SCAN_UNKNOWN = 0,
    ARM_SCAN_KNOWN_ONLY,
    ARM_SCAN_NEW_VISIBLE
} arm_scan_observation_t;

typedef struct {
    arm_cam_item_t known;
    bool have_known;
    uint32_t pose_epoch;
    uint32_t frame_id;
} arm_scan_tracker_t;

void arm_scan_seed(arm_scan_tracker_t *tracker, const arm_cam_item_t *confirmed, uint32_t pose_epoch);
arm_scan_observation_t arm_scan_observe(arm_scan_tracker_t *tracker,
    const arm_cam_item_t *items, uint8_t n, uint32_t pose_epoch, uint8_t *candidate_index);
void arm_scan_seed_frame(arm_scan_tracker_t *tracker, const arm_cam_item_t *confirmed, uint32_t frame_id);
arm_scan_observation_t arm_scan_observe_frame(arm_scan_tracker_t *tracker,
    const arm_cam_item_t *items, uint8_t n, uint32_t frame_id, uint8_t *candidate_index);

// ── 多目标跟踪（去重的正解）──────────────────────────────────────
// 一个环的"最清晰观测"：框 + 当时的转臂命令角（固件没有机械角反馈）。
typedef struct {
    arm_cam_item_t box;
    float psi_deg;
} arm_scan_candidate_t;

#define ARM_SCAN_MAX_TRACKS    6
#define ARM_SCAN_MAX_RETIRED   8
#define ARM_SCAN_TRACK_CONFIRM 3    // 连续命中这么多帧才确认为一个环
#define ARM_SCAN_TRACK_MAX_MISS 12  // 连续这么多帧未见即退役（快转时目标会短暂丢失）

typedef struct {
    arm_cam_item_t box;   // 最近一次观测框
    uint8_t hits;         // 命中帧数（饱和）
    uint8_t missed;       // 连续未命中帧数
    bool confirmed;
    uint8_t slot;         // 记录槽：跨创建/退役保留"这个环的最清晰观测"
    // 方位角一致性：真环的 B=ψ−u/k 与 ψ **无关**，所以在两个不同转臂角上
    // 各算一次必须吻合；贴着视角动的垃圾框/被切到变形的框过不了这一关。
    bool  have_b0;
    float b_psi0, b_th0;
    bool  bearing_ok;
} arm_scan_track_t;

typedef struct {
    arm_scan_track_t tracks[ARM_SCAN_MAX_TRACKS];
    uint8_t n;
    arm_cam_item_t retired[ARM_SCAN_MAX_RETIRED];  // 已确认且已离开视场
    uint8_t n_retired;
    // "记录"：每个已确认环最清晰一次观测（未裁切优先、面积大者）+ 当时的命令角。
    arm_scan_candidate_t best[ARM_SCAN_MAX_TRACKS + ARM_SCAN_MAX_RETIRED];
    uint16_t best_area[ARM_SCAN_MAX_TRACKS + ARM_SCAN_MAX_RETIRED];
    bool best_clipped[ARM_SCAN_MAX_TRACKS + ARM_SCAN_MAX_RETIRED];
    bool best_used[ARM_SCAN_MAX_TRACKS + ARM_SCAN_MAX_RETIRED];
    uint8_t n_best;
    uint32_t frame_id;
    bool have_frame;
} arm_scan_multi_t;

void arm_scan_multi_reset(arm_scan_multi_t *multi);
uint8_t arm_scan_multi_update(arm_scan_multi_t *multi,
    const arm_cam_item_t *items, uint8_t n, uint32_t frame_id);
uint8_t arm_scan_confirmed_count(const arm_scan_multi_t *multi);
bool arm_scan_confirmed_box(const arm_scan_multi_t *multi, uint8_t idx, arm_cam_item_t *out);
void arm_scan_record_sightings(arm_scan_multi_t *multi, float psi_deg);
bool arm_scan_best(const arm_scan_multi_t *multi, uint8_t idx, arm_scan_candidate_t *out);
bool arm_scan_strong_record(const arm_scan_multi_t *m, uint8_t idx);
bool arm_scan_bearing_ok(const arm_scan_multi_t *m, uint8_t idx);

// ── 三环几何自检（判据＝共线等间距）──────────────────────────────
// 剔除的目标不是"凑到3个"，而是：剩下三个必须共线且间隔相同。
// 枚举哪个候选当中间环，取对称残差最小的一组；残差超门或凑不满三个 → 返回 0。
#define ARM_SCAN_SYM_MAX_REL    0.50f   // 两侧角距相对差 ≤50% 视为近似等间距
#define ARM_SCAN_BEARING_BASE_DEG 4.0f  // 两次观测的转臂角至少差这么多度才算"跨姿态"
#define ARM_SCAN_BEARING_TOL_DEG  4.0f  // 跨姿态方位角容差
#define ARM_SCAN_STRONG_AREA 12000      // "强观测"：未裁切 + 面积够大 ⇒ 一定是真环
#define ARM_SCAN_MIN_SPACING_DEG 4.0f   // 单侧角距下限：低于它不构成"另一侧的环"

uint8_t arm_scan_select_triplet(const arm_scan_candidate_t *cands, uint8_t n,
    uint8_t idx[3], float *rel_dev);

// 臂系方位角 B = ψ − (cu−CX)/k（k = ARM_VIS_K_PSI·max(w,h)/ARM_VIS_CAL_W_PX）。
// 判据与日志**必须**共用本函数：曾各自算一套（日志留加号、判据改减号），
// 日志显示的和判据实际用的不是同一个角度，排查被误导。
#ifdef __cplusplus
}
#endif

// C++ 引用重载（不属于 C 链接面，必须放在 extern "C" 之外）
float arm_scan_bearing_deg(const arm_cam_item_t &box, float psi_deg);
float arm_scan_bearing_deg(const arm_scan_candidate_t &c);

#endif
