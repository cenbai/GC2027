#ifndef MANIP_ARM_TYPES_H
#define MANIP_ARM_TYPES_H

// ── arm 公共数据面（唯一定义处）────────────────────────────────────────
// 职责：ctrl / device / scan / align / getring / task 共用的物理量与结论类型。
// 单位：位姿只用 mm 与度；像素只在 arm_ring_hint_t / align 里出现。
// 依赖：无（本文件只依赖标准头）。
// 禁止：把编码器计数 / 命令脉冲 / 脉宽 / CAN 地址放进这里的公共类型；
//       它们只在 ctrl/device 实现内部存在。位姿只表达绝对位置，不表达增量。

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// 车载物料盘槽位数（槽位角表是 effector 的实现细节，业务层只认槽号）
#define ARM_TRAY_SLOT_COUNT 3

// 舵机选择子：数值与 0x21 协议 id、驱动层 servo_id_t 一一对应（device.cpp 静态断言锁定）。
typedef enum {
    ARM_SERVO_ROTATE  = 0,   // 转臂（校准闸门 + 软件上限归 arm）
    ARM_SERVO_MAST    = 1,   // 雷达收放（不属 arm，仅为编号对齐）
    ARM_SERVO_TRAY    = 2,   // 车载物料盘
    ARM_SERVO_GRIPPER = 3,   // 夹爪
    ARM_SERVO_COUNT   = 4
} arm_servo_id_t;

// 轴编号：只用于底层只读回读与日志（0x27/0x28 协议、device 内部）。
// 业务层目标位姿一律用 arm_pose_t，不用"轴号 + 裸数值"的接口。
typedef enum {
    ARM_AXIS_LIFT   = 0,   // 升降
    ARM_AXIS_EXTEND = 1,   // 伸缩
    ARM_AXIS_COUNT  = 2
} arm_axis_t;

// ── 可执行目标位姿（绝对位置，不是增量）──────────────────────────────
// 字段按机构动作命名，一眼能看出数值增大时机构往哪走：
//   lower_mm       升降轴从上端定位块零点向下的下降深度 ⇒ 增大 = 下降
//   retract_mm     伸缩轴从伸长端机械限位向里的收回读数 ⇒ 增大 = 缩回
//   rotate_cmd_deg 转臂舵机的命令角（该路无位置反馈，不是实测机械角）
// 不使用 z_mm / d_mm 这类纯坐标符号命名：d 增大其实是回缩，历史上混用导致方向判错。
typedef struct {
    float lower_mm;
    float retract_mm;
    float rotate_cmd_deg;
} arm_pose_t;

// ── 完整校准结果（0x30 上报用）────────────────────────────────────
typedef struct {
    uint8_t  lift_hit;      // 1 = 升降命中硬端并置零
    uint8_t  lift_reason;   // 0=OK 1=超时 2=离线 3=参数非法 4=TX失败 5=正忙 6=被中止 7=超程
    uint8_t  rot_ok;        // 1 = 转臂已回校准角；2 = 命令已发但等待超时
    uint8_t  ext_hit;       // 1 = 伸缩命中硬端并置零
    uint8_t  ext_reason;    // 同 lift_reason
    uint8_t  zeroed;        // bit0 = 升降已归零，bit1 = 伸缩已归零
    uint32_t elapsed_ms;    // 校准耗时（只作统计，不作判据）
} arm_calib_result_t;

// ── 动作被拒的原因（诊断口径，不是分级结果码）──────────────────────────
// 语义：入口拒绝下发时如实说明"哪一条判据不过"，只用于日志与调试。
// 动作对外只有"做了 / 没做"两种结果（bool），上层不得按本枚举分流控制逻辑。
// 判据归属：器件边界（校准/维护态/离线/行程）归 device；几何（包络/深度）归 ctrl。
typedef enum {
    ARM_SAFE_OK = 0,
    ARM_SAFE_NOT_CALIBRATED,   // 本次上电未完成校准 ⇒ 零点未建立，位姿无意义
    ARM_SAFE_RELEASED,         // 维护态失能中（人工摆位）
    ARM_SAFE_LOWER_RANGE,      // 升降目标越行程
    ARM_SAFE_RETRACT_RANGE,    // 伸缩目标越行程
    ARM_SAFE_ROTATE_RANGE,     // 转臂角越量程
    ARM_SAFE_AXIS_OFFLINE,     // 轴离线（响应级判据）
    ARM_SAFE_MECHANICAL_GUARD, // 转臂未就位时的深下降
    ARM_SAFE_SWEEP_ENVELOPE,   // 位姿越出转臂角↔收回读数实测包络
    ARM_SAFE_DEPTH_LIMIT,      // 下降深度超过该构型实测上限（72 / 170）
    ARM_SAFE_BUSY,             // 状态不可判（未取到快照）
} arm_safe_error_t;

// ── 机构状态快照（只读）─────────────────────────────────────────────
// measured_pose.rotate_cmd_deg 也只是最近命令角：转臂无位置反馈，
// 任何字段都不得被解释成实测机械角。
typedef struct {
    arm_pose_t commanded_pose;         // 最近一次下发的目标位姿
    arm_pose_t measured_pose;          // 两轴为编码器回读；转臂仍是命令角
    bool lower_feedback_valid;         // 升降轴在线（响应级判据）
    bool retract_feedback_valid;       // 伸缩轴在线
    bool rotate_command_valid;         // 是否出过有效的转臂命令
    bool rotate_busy;                  // 转臂按速度估算仍在走（非实测到位）
    bool lower_busy;                   // 升降闭环进行中
    bool retract_busy;                 // 伸缩闭环进行中
    bool lower_present;                // 升降轴在线
    bool retract_present;              // 伸缩轴在线
    bool calibrated;                   // 本次上电零点是否可信
    bool released;                     // 维护态失能中（人工可自由搬动）
} arm_state_t;

// ── 扫描提示（scan → getring 的交付物）─────────────────────────────
// 扫描只回答"某个环大概在哪个转臂方向"，不产出可执行位姿：
//   bearing_deg 是臂系粗略方位角，不是最终转臂目标角；
//   observe_* 是产生这条观测时的机构位姿快照，供 align 判断观测条件。
typedef struct {
    uint16_t track_id;                 // 本次扫描内的轨迹编号（只在本轮内有效）
    uint8_t  ring_no;                  // 读出的环号 1..3；读不出为 0
    float    bearing_deg;              // 臂系粗略方向（扫描判据/去重使用）
    float    observe_rotate_cmd_deg;   // 观测时转臂命令角
    float    observe_lower_mm;         // 观测时升降绝对位置
    float    observe_retract_mm;       // 观测时伸缩绝对位置
    float    center_u_px;              // 检出框中心 x（像素，左上原点）
    float    center_v_px;              // 检出框中心 y
    uint16_t width_px;                 // 外接框宽
    uint16_t height_px;                // 外接框高
    uint8_t  score_pct;                // 置信度 0..100
    uint8_t  edge_flags;               // 相机侧边缘预警位
    uint32_t frame_id;                 // 来源帧号（用于判"是否独立新帧"）
} arm_ring_hint_t;

// ── 精确定位结果（align / getring → task 的交付物）─────────────────
// pose 是"定位完成瞬间"的绝对位姿快照：task 后续移动机械臂后它不再代表当前位姿。
// verified = 机械臂已到达该位姿并通过最终视觉确认 ⇒ 才允许进入抓取。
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