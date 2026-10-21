#ifndef MANIP_ARM_GETRING_ALIGN_H
#define MANIP_ARM_GETRING_ALIGN_H

// ── align：视觉观测 → 可执行位姿的【唯一】换算点 ─────────────────────
// 输入一条扫描提示（arm_ring_hint_t，可选带目标角/半径），输出一个可执行绝对
// 位姿（arm_pose_t），并负责"到位 + 视觉确认"这一步。
//
// 全景只允许这里把像素/方位角换成 mm/度：
//    task 不得再用像素误差或 bearing_deg 重算位姿，否则同一目标会出现两套
//    坐标口径（重复换算＝口径偏差，这是重构要消除的问题之一）。
// 运行期只经 ctrl 下发运动，不直接碰 device / 舵机 / CAN。
//
// 实现沿用已实机验证的三器件闭环（转臂修水平、伸缩修垂直、升降先粗保视再下降
// 排他最后固定高度精修），状态机与判据来自 docs/机械臂视觉伺服对中设计.md。

#include <stdbool.h>
#include <stdint.h>

#include "manip/arm/arm_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    // 扫描给来的粗略目标。bearing_deg / observe_* 是本轮的起点：
    // 扫描是在某个构型上看见它的，就地从该构型起对中，否则环可能不在视野里。
    arm_ring_hint_t hint;
    // 启动时指定目标转臂命令角（< 0 表示用宏里的示教角）。
    float  rotate_cmd_deg;
    // 目标回缩绝对位置（mm；<= 0 表示保持当前半径）。这是**预置运动命令**，
    // 不是判据：>0 时 align 先主动把伸缩开到该读数（见 align_coarse 预置①）。
    float retract_mm;
    // 期望平面半径带（mm；> 0 启用，0 = 不约束 = 原行为）。
    // 与 retract_mm 故意分开：一个字段不能同时是"停到哪"（执行）和"接受哪个候选"（判据）。
    // 语义 = 只接受半径落在 accept_radius_mm ± ARM_ALIGN_RADIUS_BAND_MM 的候选，
    // 且执行段把伸缩夹在该带内，防止对中一路收敛到相邻环（三环塌缩的根因）。
    float accept_radius_mm;
    uint16_t track_id;      // 回带进结果的轨迹编号（0 = 不指定）
} align_request_t;

// 状态机阶段（对外只读；阶段实现在 align_core/coarse/fine）
typedef enum {
    ALIGN_IDLE = 0,
    ALIGN_PRESET,
    ALIGN_ACQUIRE,
    ALIGN_SELECT,
    ALIGN_COARSE,
    ALIGN_RANGE,
    ALIGN_EXCLUSIVE,
    ALIGN_FINE,
    ALIGN_SETTLE,
    ALIGN_VERIFY,
    ALIGN_DONE,
    ALIGN_FAIL,
} align_state_t;

typedef enum {
    ALIGN_R_OK = 0,
    ALIGN_R_NOT_CALIBRATED,
    ALIGN_R_BUSY,
    ALIGN_R_OFFLINE,
    ALIGN_R_NO_FRAME,
    ALIGN_R_NO_RING,
    ALIGN_R_MULTI_RING,
    ALIGN_R_MOVE_FAIL,
    ALIGN_R_TIMEOUT,      // 历史协议码保留；现行对中不按累计时间发此原因
    ALIGN_R_ABORTED,
    // 观测类失败：验收时发现交付的这个环半径不在期望带内（看到的是隔壁环）。
    // **不是器件故障**，上层必须按"丢弃观测、重新发现"处理，绝不可归入
    // OFFLINE/MOVE_FAIL/ABORTED 那条会把整条链判死的分支。
    // 与 MOVE_FAIL 的区别：MOVE_FAIL = 轴/器件真的动不了；本原因 = 轴好、环认错了。
    ALIGN_R_WRONG_TARGET
} align_reason_t;

typedef struct {
    uint8_t  state;        // align_state_t
    uint8_t  reason;       // align_reason_t
    uint8_t  n_rings;
    uint8_t  iters;
    uint8_t  psi_deg;      // 当前转臂命令角（整度，仅显示）
    int16_t  u_err;        // 最近水平误差 px
    int16_t  v_err;        // 最近垂直误差 px
    uint16_t w_px;
    uint16_t h_px;
    uint8_t  ring_no;
    uint8_t  hold;
    int32_t  d_counts;     // 伸缩计数（回读；不是公共位姿口径）
    int32_t  z_counts;     // 升降计数（回读）
    uint32_t elapsed_ms;
} align_status_t;

bool align_init(void);
void align_tick(void);

// 启动（非阻塞）。false = 参数非法 / 已在运行 / 未校准 / 轴忙 / 被安全校验拒。
bool align_start(const align_request_t *request);
// 便捷入口：只给目标转臂命令角（< 0 = 用宏里的示教角），半径用示教预置值。
bool align_start_rotate(float rotate_cmd_deg);
void align_abort(void);
bool align_busy(void);
const align_status_t *align_get_status(void);

// 结果交付：ALIGN_DONE 表示已到位且通过最终视觉确认。
// 取走即消费（同一结果不重复交付）。
bool align_result_available(void);
bool align_take_result(arm_ring_pose_result_t *out);

const char *align_state_name(uint8_t state);

#ifdef __cplusplus
}
#endif

#endif
