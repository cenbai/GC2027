#ifndef MANIP_ARM_CTRL_H
#define MANIP_ARM_CTRL_H

// ── ctrl：臂域【唯一】运动控制入口 ────────────────────────────────
// 依赖方向固定：调用方 → ctrl → safe（准入判定） → device（器件边界强判+下发）。
//
// 本层不解释视觉语义：它只认 arm_pose_t（mm/度），不认像素、bearing 或环号。
//    视觉观测到可执行位姿的换算只在 align 里做一次，避免同一目标出现两套坐标口径。
//
// 安全的两层结构（都不是"各处分散自维护的门"）：
//   ① safe：**准入判定**——整条位姿一次性判完再下发，杜绝"半条命令"把机构
//      留在未知构型（部分轴已动、部分轴被拒）。同时给出可上报的拒绝原因。
//   ② device：**器件边界强判**——校准/行程/离线/停止未确认在真正下发前强制生效，
//      任何路径（含未来新增的入口）都绕不过去。这是机械安全的结构性落点：
//      安全由"所有下发必然经过同一处"保证，而不是靠每个调用点自己记得检查。

#include <stdbool.h>
#include <stdint.h>
#include "zdt_motor.h"
#include "manip/arm/arm_types.h"
#include "manip/arm/arm_settle.h"   // 零速保持语义档位（arm 公共口径）
// ⚠ 对外只有本头：本层**不** include ctrl/device.h 的有效接口面（只在 .cpp 内使用），
//   以免外部经 ctrl.h 间接拿到器件层；拒绝原因码定义在 arm_types.h（跨层共享结论码）。

#ifdef __cplusplus
extern "C" {
#endif

// 控制层状态：只描述"本层有没有在动"，不复制器件状态。
// 器件状态一律通过 arm_state_t 快照查询（device_get_state）。
typedef enum {
    CTRL_IDLE = 0,   // 无目标，轴停止
    CTRL_MOVING,     // 已下发目标，至少一根轴仍未确认停止
    CTRL_HOLDING,    // 目标已到（或已停车），保持位姿
    CTRL_STOPPING,   // 正在执行停止（等待停止 ACK）
    CTRL_FAILED,     // 上一条命令被拒绝或下发失败，error 里有原因
} ctrl_state_t;

typedef struct {
    ctrl_state_t     state;
    arm_pose_t       target_pose;   // 最近一次成功下发的目标位姿
    arm_state_t      arm_state;     // 最近一次刷新的机构状态快照
    arm_safe_error_t error;         // 最近一次安全拒绝原因
} ctrl_status_t;

bool ctrl_init(void);
void ctrl_tick(void);
// CAN 事件入口：转给器件层做位置跟踪/故障锁存（顶层 arm_handle_zdt_event 调用）。
void ctrl_handle_zdt_event(const zdt_event_t *event);

// ── 末端与物料盘（任务动作入口；槽位表等器件细节仍在 device）──────────
// 语义：夹爪 0..GRIPPER_MAX_DEG；物料盘槽号 1..ARM_TRAY_SLOT_COUNT。
// 参数合法性由本层判（越界拒绝、不下发）；器件安全由 device 在下发前强制。
bool ctrl_gripper_open(void);
bool ctrl_gripper_close(void);
bool ctrl_gripper_set_deg(float deg);
bool ctrl_tray_select(uint8_t slot);
bool ctrl_tray_set_deg(float deg);          // 直接给槽位角（序列模板里的中间角）
float ctrl_tray_slot_deg(uint8_t slot);     // 槽号→角（越界 -1）

// ── 几何安全查询（**ctrl 对外唯一的安全判据入口**）───────────────────
// 为什么在这里：几何地图是 ctrl 私有的实现细节（safe_geometry.*）。外部模块
// （scan 预检、task 落点校验）不得直接 include 它，只能经本入口询问，否则依赖图
// 会从树变成网、层次归属不可判定（历史问题）。
//
// 语义（⚠ 深度按"下降深度"读，数值越大＝越低/越深，禁用"高度/上面"表述）：
//   lower_mm   升降下降深度（零点在上端定位块，增大 = 下降）
//   retract_mm 伸缩收回读数（零点在伸长端限位，增大 = 缩回）
//   rotate_cmd_deg 转臂命令角（该路无位置反馈）
// 返回 true = 该构型在地图内。false 时 *reason 给出可打印的原因文本（可为 NULL）。
bool ctrl_geometry_ok(float lower_mm, float retract_mm, float rotate_cmd_deg,
                      const char **reason);
// 一段扫掠 [lo,hi]（固定半径）是否整体在地图内。
// 判据取区间内最紧点：覆盖 185° 用 185°，否则取较近端点；区间与 [140,230] 无交集
// 时该直线模型不适用，只做深度分档判定。
bool ctrl_sweep_geometry_ok(float lower_mm, float retract_mm,
                            float psi_lo, float psi_hi, const char **reason);

// ── 绝对目标位姿：一次提交三轴（全有或全无）─────────────────────
// lower_mm / retract_mm / rotate_cmd_deg 都是【绝对目标】，三轴各自闭环。
// 本层不做"先动谁再动谁"的阶段编排（那是 align/task 的职责）。
bool ctrl_pose_start(const arm_pose_t *pose);
bool ctrl_pose_busy(void);
bool ctrl_pose_get_status(ctrl_status_t *out);

// ── 单轴绝对目标（只动这一根轴，其余轴不下发）────────────────────
// 供分阶段控制器使用：三轴各自闭环、互不打断。
//
// settle 参数 = **这一动的终端位姿要不要"停稳证据"**（档位定义见 arm_settle.h）：
//   ARM_SETTLE_CONTACT（默认）= 满拍 ARM_SERVO_HOLD_TICKS（12 拍 / 240ms）：
//       终端位姿参与接触、决定爪指与物料的相对几何，或下一步立刻夹/放；
//   ARM_SETTLE_TRANSIT      = 短拍 ARM_SERVO_HOLD_TICKS_TRANSIT（4 拍 / 80ms）：
//       纯过渡步，后续动作是另一根轴或同轴大行程移动，停位余量对最终几何无意义。
// 默认值 = 分级前的行为 ⇒ 旧调用点一字不改也保持原样（加性接口，不是新语义）。
// ⚠ 它只决定"多快报到位"，不放松任何安全判据：软限位、ψ-guard、失联、无进展、
//   停止未确认（active || pending ⇒ busy）全部照旧（判据代码一字未改）。
bool ctrl_lower_to_mm(float lower_mm, arm_settle_t settle = ARM_SETTLE_CONTACT);
bool ctrl_retract_to_mm(float retract_mm, arm_settle_t settle = ARM_SETTLE_CONTACT);
// 位置模式（0xFD）单轴到绝对 mm：**仅阶段 0 A/B 测量用**，不是生产接口。
// 准入与几何/软限位判据、故障锁存、恢复网与 ctrl_lower_to_mm 完全相同。
bool ctrl_lower_to_mm_pos(float lower_mm, uint16_t rpm,
                          arm_settle_t settle = ARM_SETTLE_CONTACT);
bool ctrl_retract_to_mm_pos(float retract_mm, uint16_t rpm,
                            arm_settle_t settle = ARM_SETTLE_CONTACT);
bool ctrl_rotate_to_deg(float rotate_cmd_deg);

// ── 相对动作（语义即机构动作，正数就是该方向）────────────────────
// 基准取【实测位置】：连续相对动作必须逐步累积真实位移，
// 否则一次失败会让后续动作叠在错误基准上。
bool ctrl_lower_by_mm(float delta_mm);     // 下降
bool ctrl_raise_by_mm(float delta_mm);     // 上升
bool ctrl_retract_by_mm(float delta_mm);   // 回缩
bool ctrl_extend_by_mm(float delta_mm);    // 伸出

// ── 连续速度（视觉闭环专用；对齐/扫描的逐拍修正）────────────────
// 没有目标位置：速度由调用方每拍按误差重算，器件层用命令新鲜度 TTL 兜底。
// 退出必须调 release_*，不要指望 TTL。
bool ctrl_lower_velocity(float mm_s);
bool ctrl_retract_velocity(float mm_s);
bool ctrl_velocity_active(uint8_t axis);   // 该轴当前是否在连续速度模式
void ctrl_release_lower_velocity(void);
void ctrl_release_retract_velocity(void);
void ctrl_release_velocities(void);        // 两轴一起退出（收尾/中止统一走它）

// ── 末端与物料盘：不属于本层（已迁至 manip/arm/task/effector.h）────────
// ctrl 只管轴位姿（mm/度）；夹爪开合与物料盘选槽是任务动作，语义层级更高。
// 本层仍持有舵机直控入口 ctrl_servo_set_deg（见下），那是调试通道而非任务动作。

// 舵机到位查询：无位置反馈，按"命令已下发 + 斜坡走完预估"给出；id 越界返回 false。
bool ctrl_servo_busy(uint8_t servo_id);
// 舵机直控（调试通道 0x21）：id 0 是转臂，必须走校准闸门与软件上限；
// 夹爪/物料盘走各自的受控入口。其余 id 一律拒绝。
bool ctrl_servo_set_deg(uint8_t servo_id, float deg);

// ── 转臂只读（命令角语义：该路无位置反馈）────────────────────────
float ctrl_rotate_command_deg(void);
float ctrl_rotate_quantized_deg(float deg);
bool  ctrl_rotate_busy(void);

// ── 轴只读（0x27/0x28 协议与日志；不参与目标位姿计算）─────────────
int32_t ctrl_axis_counts(uint8_t axis);
float   ctrl_axis_mm(uint8_t axis);
bool    ctrl_axis_present(uint8_t axis);
bool    ctrl_axis_busy(uint8_t axis);
bool    ctrl_axis_failed(uint8_t axis);

// ── 校准、维护态与总状态 ────────────────────────────────────────
bool ctrl_calibrate(arm_calib_result_t *out);
bool ctrl_set_released(bool released);
bool ctrl_is_released(void);
// 台架实测：软限位全旁路（RAM 开关，复位恢复默认；语义见 device.h）。
bool ctrl_set_soft_limit_bypass(bool on);
bool ctrl_soft_limit_bypassed(void);
bool ctrl_is_calibrated(void);
bool ctrl_is_present(void);      // 两轴都在线
bool ctrl_is_busy(void);         // 任一轴未停（含停止未 ACK）
bool ctrl_is_faulted(void);
// 故障锁存清除（0x3B）：语义与安全兜底见 device.h / device_recovery.cpp。
bool ctrl_fault_clear(bool force);
bool ctrl_get_arm_state(arm_state_t *out);

// 停止：发两轴停止并进入 STOPPING/HOLDING。成功与否如实返回。
bool ctrl_stop(void);

#ifdef __cplusplus
}
#endif

#endif
