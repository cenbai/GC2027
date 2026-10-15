#ifndef MANIP_ARM_NEXT_TYPES_H
#define MANIP_ARM_NEXT_TYPES_H

// ── arm_next 公共数据类型（唯一口径，见 docs/new/机械臂模块重构设计_arm_next.md）──
// 本文件是 scan / align / getring / task / ctrl 共用的数据面：
//   · 姿态只认"校准零点坐标下的绝对位姿"，单位 mm 与度；
//   · 观测提示（hint）与精确定位结果（result）分开，防"把视觉观测量当执行量"；
//   · 设备协议单位（编码器计数 / 命令脉冲 / PWM / CAN）一律不外露，
//     只在 ctrl/device.cpp 内部出现（历史事故：计数与命令脉冲差 20.48 倍被混用）。

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// ── 可执行目标位姿 ────────────────────────────────────────────────
// 三个字段都是【绝对位置】，不是相对增量；语义按机构实际动作命名，
// 一眼能看出"数值变大时机构往哪走"：
//   lower_mm       从升降轴上端收拢零点向下的距离 ⇒ 增大 = 机械臂【下降】
//   retract_mm     从伸缩轴伸长端零点向回缩的距离 ⇒ 增大 = 机械臂【回缩】
//   rotate_cmd_deg 转臂舵机的【命令角】，不是机械实测角（该路无位置反馈）
// 不要再用 z_mm / d_mm 这类只表达坐标符号的命名：d 增大其实是回缩，
//    历史上"伸出距离"与"零点坐标"混用多次导致方向判错。
typedef struct {
    float lower_mm;
    float retract_mm;
    float rotate_cmd_deg;
} arm_pose_t;

// ── 完整校准结果（0x30 上报用）──────────────────────────────────
// 字段含义与旧 arm_calib_result_t 一一对应，仅换命名空间以避开旧符号冲突。
typedef struct {
    uint8_t  lift_hit;      // 1 = 升降命中硬端并置零
    uint8_t  lift_reason;   // 0=OK 1=超时 2=离线 3=参数非法 4=TX失败 5=正忙 6=被中止 7=超程
    uint8_t  rot_ok;        // 1 = 转臂舵机已回校准角；2 = 命令已发但等待超时
    uint8_t  ext_hit;       // 1 = 伸缩命中硬端并置零
    uint8_t  ext_reason;    // 同上
    uint8_t  zeroed;        // bit0 = 升降编码器已归零，bit1 = 伸缩编码器已归零
    uint32_t elapsed_ms;    // 本次校准真实耗时（只作统计，不作失败判据）
} arm_next_calib_result_t;

// ── 机械臂状态快照（只读）────────────────────────────────────────
// 约定：measured_pose.rotate_cmd_deg 也只是"最近命令角"的快照——
// 转臂没有机械位置反馈，任何字段都不得被解释成实测机械角。
typedef struct {
    arm_pose_t commanded_pose;         // 最近一次下发的目标位姿
    arm_pose_t measured_pose;          // 两轴为编码器回读；转臂仍是命令角
    bool lower_feedback_valid;         // 升降轴在线（响应级判据）
    bool retract_feedback_valid;       // 伸缩轴在线
    bool rotate_command_valid;         // 是否出过有效的转臂命令
    bool rotate_busy;                  // 转臂按速度估算仍在走（非实测到位）
    bool lower_busy;                   // 升降闭环进行中 / 停止未确认
    bool retract_busy;                 // 伸缩闭环进行中 / 停止未确认
    bool lower_present;                // 升降轴在线
    bool retract_present;              // 伸缩轴在线
    bool lower_fault;                  // 升降故障锁存（失联/无进展/限位/电机故障/TX）
    bool retract_fault;                // 伸缩故障锁存
    bool calibrated;                   // 本次上电零点是否可信
    bool released;                     // 维护态失能中（人工可自由搬动）
    bool stop_pending;                 // 停止帧已发但未 ACK
} arm_state_t;

// ── 扫描提示（scan → getring 的交付物）───────────────────────────
// 扫描只回答"某个环大概在哪个转臂方向"，不产出可执行位姿：
//   bearing_deg 是臂系粗略方位角，不是最终转臂目标角；
//   observe_* 是产生这条观测时的机构位姿快照，供 align 判断观测条件，
//   它们同样不是目标位姿。
typedef struct {
    uint16_t track_id;                 // 本次扫描内的轨迹编号（只在本轮内有效）
    uint8_t  ring_no;                  // 读出的环号 1..3；读不出为 0
    float    bearing_deg;              // 臂系粗略方向（扫描判据/去重使用）
    float    observe_rotate_cmd_deg;   // 观测时转臂命令角
    float    observe_lower_mm;         // 观测时升降绝对位置
    float    observe_retract_mm;       // 观测时伸缩绝对位置
    float    center_u_px;              // 检出框中心 x（像素，左上原点）
    float    center_v_px;              // 检出框中心 y
    uint16_t width_px;                 // 外接框宽（u8 饱和到 255）
    uint16_t height_px;                // 外接框高
    uint8_t  score_pct;                // 置信度 0..100
    uint8_t  edge_flags;               // 相机侧边缘预警位（bit3 总预警，bit4..7 方向）
    uint32_t frame_id;                 // 来源帧号（用于判"是否独立新帧"）
} arm_ring_hint_t;

// ── 精确定位结果（align / getring → task 的交付物）───────────────
// 语义：
//   pose_valid = align 已算出合法可执行位姿；
//   verified   = 机械臂已到达该位姿并通过最终视觉确认 ⇒ 才允许进入抓取。
// ⚠ pose 是"定位完成瞬间"的绝对位姿快照：task 后续移动机械臂后，
//   它不再表示机械臂当前所在位置，不得当作实时状态使用。
typedef struct {
    uint16_t track_id;                 // 与对应 hint 的轨迹编号一致
    uint8_t  ring_no;                  // 环号 1..3；未知为 0
    arm_pose_t pose;                   // 可执行目标位姿（绝对，mm/度）
    bool     pose_valid;               // 位姿是否已算出
    bool     verified;                 // 是否已到位并通过视觉确认
    float    residual_u_px;            // 终态水平残差（诊断，不回灌控制）
    float    residual_v_px;            // 终态垂直残差
    uint16_t final_width_px;           // 终态框宽
    uint16_t final_height_px;          // 终态框高
    uint8_t  final_ring_count;         // 终态画面内有效环数
    uint32_t source_frame_id;          // 确认所用帧号
    uint32_t elapsed_ms;               // 定位耗时（只作统计）
} arm_ring_pose_result_t;

#ifdef __cplusplus
}
#endif

#endif
