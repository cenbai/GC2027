#ifndef MANIP_ARM_GETRING_ALIGN_H
#define MANIP_ARM_GETRING_ALIGN_H

// ── align：三环视觉观测 → 可执行环位姿的【唯一】换算点 ───────────────────
// 职责：保留三环的预置/下降排他/选环与位姿交付；二维粗精修委托 vision_servo 会话，
//       交付一个"机械臂已到位且通过最终视觉确认"的绝对位姿。
// 单位：对外只出现 mm / 度 / px / ms；编码器计数不越过本模块的公开接口。
// 依赖：vision_servo（公共二维闭环）、ctrl.h（唯一运动入口）、link/arm_cam.h、config/manip.h。
// 禁止：① 模块外不得把像素/方位角再换算成位姿（重复换算 = 第二套口径）；
//       ② 本模块不得 include device.h / safe_geometry.h，不得直调 device_*/servo_*/zdt_*；
//       ③ 不设累计时间/次数失败门；只有真实器件故障与显式 STOP 才终止。

#include <stdbool.h>
#include <stdint.h>

#include "manip/arm/arm_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    // 扫描给来的粗略目标：bearing_deg / observe_* 是本轮的起点，就地起对中，
    // 否则环可能不在视野里（扫描是在某个半径上看见它的，半径必须带过来）。
    arm_ring_hint_t hint;
    // 目标转臂命令角（< 0 = 用宏里的示教目标角）。
    float  rotate_cmd_deg;
    // 目标伸缩收回读数（mm；<= 0 = 保持当前半径）。
    // 这是**预置运动命令**，不是判据：>0 时先主动把伸缩开到该读数（预置①）。
    float  retract_mm;
    uint16_t track_id;      // 回带进结果的轨迹编号（0 = 不指定）
    // 设计意图：**不设**"期望平面半径"验收字段。绝对半径带把标定当时的伸缩零点一并写死，
    // 零点/装配漂移后变成假门（正确观测被拒、隔壁环反而通过），且"运动后判错再重试"
    // 属于规范 §一.2 禁止的运行时门与迭代配额。选环交给当次观测的相对几何/环序
    // （见 getring/scan 与 sweep），交付只以最终视觉确认为准。
} align_request_t;

// 状态值与 align_status_t.state 一起走 0x31 上报（定值，不得重排）。
typedef enum {
    ALIGN_IDLE = 0,
    ALIGN_PRESET,       // 预置：抬离/摆转臂/到工作深度
    ALIGN_ACQUIRE,      // 等首个可信目标
    ALIGN_SELECT,
    ALIGN_COARSE,       // 粗保视（高位）
    ALIGN_RANGE,        // 下降放大目标
    ALIGN_EXCLUSIVE,    // 下降排他
    ALIGN_FINE,         // 低位精修
    ALIGN_SETTLE,       // 终态稳定观察
    ALIGN_VERIFY,       // 到点复核（最终视觉确认）
    ALIGN_DONE,
    ALIGN_FAIL,
} align_state_t;

// 原因码 = 0x31 reason 字节（定值，不得重排）。
typedef enum {
    ALIGN_R_OK = 0,
    ALIGN_R_NOT_CALIBRATED,
    ALIGN_R_BUSY,
    ALIGN_R_OFFLINE,
    ALIGN_R_NO_FRAME,
    ALIGN_R_NO_RING,
    ALIGN_R_MULTI_RING,
    ALIGN_R_MOVE_FAIL,    // 轴/器件真的动不了
    ALIGN_R_TIMEOUT,      // 协议码位保留；对中不按累计时间发此原因
    ALIGN_R_ABORTED,
    // 协议码位保留（定值，不得重排/删除）。**现行不产生**：绝对期望半径验收已移除，
    // 选环按当次观测的相对几何/环序完成，不在运动后再用半径门判错。
    ALIGN_R_WRONG_TARGET
} align_reason_t;

// 0x31 上报快照（只读，不参与控制计算）。
typedef struct {
    uint8_t  state;        // align_state_t
    uint8_t  reason;       // align_reason_t
    uint8_t  n_rings;
    uint8_t  iters;
    uint8_t  psi_deg;      // 当前转臂命令角（整度，仅显示）
    int16_t  u_err;        // 最近水平误差（px）
    int16_t  v_err;        // 最近垂直误差（px）
    uint16_t w_px;
    uint16_t h_px;
    uint8_t  ring_no;
    uint8_t  hold;
    int32_t  d_counts;     // 伸缩计数回读（遥测，不是公共位姿口径）
    int32_t  z_counts;     // 升降计数回读（遥测）
    uint32_t elapsed_ms;
} align_status_t;

bool align_init(void);
void align_tick(void);   // 10ms 自节流的闭环推进；无运行态立即返回

// 非阻塞启动。false = 参数非法 / 已在运行 / 未校准 / 轴忙 / 目标角越量程。
bool align_start(const align_request_t *request);
// 暂存区适配：1 = 本帧没有环类候选时，允许用物料框替代环目标（尺度按物料外径）。
void align_allow_material(bool on);
// 1 = 只认物料框（暂存区码垛批次）：环类检出框一律不参与选框。
void align_allow_material_only(bool on);
void align_abort(void);                 // 中止：停轴、状态置 FAIL/ABORTED
bool align_busy(void);
const align_status_t *align_get_status(void);

// 结果交付：ALIGN_DONE 表示"已到位且通过最终视觉确认"。取走即消费（不重复交付）。
bool align_result_available(void);
bool align_take_result(arm_ring_pose_result_t *out);

const char *align_state_name(uint8_t state);

#ifdef __cplusplus
}
#endif

#endif
