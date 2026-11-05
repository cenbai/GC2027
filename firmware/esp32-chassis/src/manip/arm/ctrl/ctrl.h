#ifndef MANIP_ARM_CTRL_H
#define MANIP_ARM_CTRL_H

// ── ctrl：臂域【唯一】运动控制入口 ────────────────────────────────────
// 职责：① 准入判定（器件预检 + 几何安全）→ 下发到 device；② 对外只暴露机构语义
//       （mm / 度 / mm/s），不解释视觉语义（不认像素、bearing、环号）；
//       ③ 提供几何安全查询与器件层只读遥测。
// 单位：位姿 mm / 度（转臂是命令角，无位置反馈）；速度 mm/s；时间 ms。
// 依赖：device（器件边界）与 safe_geometry（几何地图，ctrl 私有）——两者都只允许
//       ctrl/ 内部实现 include，模块外一律经本头。
// 禁止：本层不编排"先动谁再动谁"（那是 align/task/chain 的职责）、不做单位换算
//       （换算唯一落点在 device）、不维护控制状态机。
//
// 安全的两层结构（都不是"各处分散自维护的门"）：
//   ① safe：准入判定——整条位姿一次性判完再下发，杜绝"半条命令"把机构留在未知构型；
//   ② device：器件边界强判——校准/维护态/离线/行程/几何在真正下发前强制生效，
//      任何路径（含未来新增入口）都绕不过去。安全由"所有下发必然经过同一处"保证。
//
// 控制拍：20ms 轴闭环 + 器件巡检由 ctrl_init 创建的独立 FreeRTOS 任务推进
// （ctrl_control_step 即该任务的一拍；命令任务阻塞执行动作期间它照常运行）。

#include <stdbool.h>
#include <stdint.h>
#include "zdt_motor.h"
#include "manip/arm/arm_types.h"
#include "manip/arm/arm_settle.h"   // 零速保持语义档位（arm 公共口径）
// ⚠ 对外只有本头：本层**不** include ctrl/device.h 的有效接口面（只在 .cpp 内使用），
//   以免外部经 ctrl.h 间接拿到器件层；拒绝原因码定义在 arm_types.h（诊断口径）。

#ifdef __cplusplus
extern "C" {
#endif

// 初始化：器件层初始化（心跳保护写入 + 首轮状态回读）+ 创建独立控制拍任务。
// 返回 false = 器件初始化或任务创建失败（日志可见）；臂运动入口随后会被器件层拒绝。
bool ctrl_init(void);
// CAN 事件入口（CAN RX 任务上下文）：转给器件层更新位置/遥测缓存与在线标志。
void ctrl_handle_zdt_event(const zdt_event_t *event);

// ── 控制拍 ──────────────────────────────────────────────────────
// 一拍 = 器件巡检（内部按 ARM_POLL_MS 节流）+ 轴闭环推进（内部按 ARM_SERVO_TICK_MS
// 节流并下发待发帧）。幂等、无副作用（除预期的状态/遥测刷新），可被任务与主机
// 回归驱动重复调用；独立任务每 ARM_CTRL_TASK_PERIOD_MS 调一次。
void ctrl_control_step(void);

// ── 几何安全查询（ctrl 对外唯一的安全判据入口）───────────────────────
// 语义（⚠ 深度按"下降深度"读，数值越大＝越低/越深，禁用"高度/上面"表述）：
//   lower_mm   升降下降深度（零点在上端定位块，增大 = 下降）
//   retract_mm 伸缩收回读数（零点在伸长端限位，增大 = 回缩）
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
// 三轴各自闭环；本层不做阶段编排。任一维预检不通过则三轴都不下发。
bool ctrl_pose_start(const arm_pose_t *pose);
// 同上，但升降/伸缩走**位置模式**（0xFD）；rpm=0 表示用 ARM_MOVE_RPM。
// 只给"生产步表"用（装车/取放编排）：速度闭环每步要多付 190~280ms 的位置无关收尾。
// 视觉闭环（vision_servo）仍用 ctrl_pose_start 的速度模式，二者不得混用。
bool ctrl_pose_start_pos(const arm_pose_t *pose, uint16_t rpm,
                         arm_settle_t settle = ARM_SETTLE_CONTACT);

// ── 单轴绝对目标（只动这一根轴，其余轴不下发）────────────────────
// 供分阶段控制器使用：三轴各自闭环、互不打断；已在下发中的轴不会被"顺手重发"顶掉
// （器件层对进行中的闭环会拒绝新命令）。
//
// settle 参数 = **这一动的终端位姿要不要"停稳证据"**（档位定义见 arm_settle.h）：
//   ARM_SETTLE_CONTACT（默认）= 满拍 ARM_SERVO_HOLD_TICKS：终端位姿参与接触、
//       决定爪指与物料的相对几何，或下一步立刻夹/放；
//   ARM_SETTLE_TRANSIT = 短拍 ARM_SERVO_HOLD_TICKS_TRANSIT：纯过渡步。
// 它只决定"多快报到位"，不放松任何判据（软限位、ψ-guard、几何地图照旧）。
bool ctrl_lower_to_mm(float lower_mm, arm_settle_t settle = ARM_SETTLE_CONTACT);
bool ctrl_retract_to_mm(float retract_mm, arm_settle_t settle = ARM_SETTLE_CONTACT);
// 位置模式（0xFD）单轴到绝对 mm：LIFT 的生产路径（chain 的 LIFT 步走它），
// 与速度模式共用同一份预检与到位判据。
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
// 没有目标位置：速度由调用方每拍按误差重算。退出必须显式 release_*——
// 本层不设"命令停更自动停车"，release 在速度模式生效时必定让该轴收到零速帧。
bool ctrl_lower_velocity(float mm_s);
bool ctrl_retract_velocity(float mm_s);
bool ctrl_velocity_active(uint8_t axis);   // 该轴当前是否在连续速度模式
void ctrl_release_lower_velocity(void);
void ctrl_release_retract_velocity(void);
void ctrl_release_velocities(void);        // 两轴一起退出（收尾/中止统一走它）

// ── 末端与物料盘（任务动作入口；槽位表等器件细节仍在 device）──────────
// 语义：夹爪 0..GRIPPER_SOFT_MAX_DEG（软限位，默认 95°；越限拒绝不钳位）；物料盘槽号 1..ARM_TRAY_SLOT_COUNT。
// 参数合法性由本层判（越界拒绝、不下发）；器件安全由 device 在下发前强制。
bool ctrl_gripper_open(void);
bool ctrl_gripper_close(void);
bool ctrl_gripper_set_deg(float deg);
bool ctrl_tray_select(uint8_t slot);
bool ctrl_tray_set_deg(float deg);          // 直接给槽位角（序列模板里的中间角）
float ctrl_tray_slot_deg(uint8_t slot);     // 槽号→角（越界 -1）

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
// 上一条单轴动作是否异常收尾（动作结果位，不是故障锁存；新动作开始/停止时清零）。
// 编排层用它区分"正常到位"与"异常终止"，不得据此拒绝新命令。
bool    ctrl_axis_failed(uint8_t axis);

// ── 校准、维护态与总状态 ────────────────────────────────────────
// 完整校准（唯一校准入口）：同步阻塞（最长约 90s），完成后两轴停在各自零点；
// 返回 true = 流程已执行（成败看结果结构体），false = 前提不满足（维护态/离线/忙）。
// 校准期间控制拍跳过巡检/闭环；0x02 STOP 经 ctrl_request_abort 在 1 个采样周期内打断。
bool ctrl_calibrate(arm_calib_result_t *out);
bool ctrl_set_released(bool released);
bool ctrl_is_released(void);
// 台架实测：软限位全旁路（RAM 开关，复位恢复默认；语义见 device.h）。
bool ctrl_set_soft_limit_bypass(bool on);
bool ctrl_soft_limit_bypassed(void);
bool ctrl_is_calibrated(void);
bool ctrl_is_present(void);      // 两轴都在线
// 等到所有臂轴回到在线（阻塞，≤timeout_ms，STOP 立即返回 false）。
// 瞬时掉线属"可恢复异常"（规范 §一.0）：动作内先等它回来再下发，不拿一次抖动打死整条动作。
bool ctrl_wait_present(uint32_t timeout_ms);
bool ctrl_is_busy(void);         // 任一轴闭环进行中或转臂在走
bool ctrl_get_arm_state(arm_state_t *out);

// 停止：置两轴停止帧（每轴一帧 FE；不补发、不等待确认），并置校准中止标志。
// 返回 true = 停止意图已接受；真正的下发与失败由控制拍负责并打印。
bool ctrl_stop(void);

// 把控制拍攒下的"轴收尾摘要"立即打印（命令任务上下文调用）。
// 为什么需要：设备层不当场打印（控制拍不许写 USB 出口），只把原因存进 s_report，
// 等命令任务下次进 device 入口再 flush；而动作异常时命令任务紧接着就 fail_sequence
// 退出 ⇒ 原因永远打不出来（2026-11-05 实测故障日志只剩"序列失败"四个字）。
void ctrl_flush_axis_reports(void);

// 中止请求（USB RX 任务上下文可调用，0x02 STOP 用它打断阻塞中的完整校准）。
// 置位后软接触回零在 1 个采样周期（ARM_CAL_POLL_MS）内退出循环 → 校准如实回
// reason=ABORTED 并返回；不发运动帧、不改变任何闭环状态（收尾交给调用方）。
void ctrl_request_abort(void);

// ── 0x02 STOP 请求位（**唯一来源**，只由 arm 门面在 RX 任务上下文置/清）────────
// 为什么要放在 ctrl 而不是门面里：0x20 阻塞动作执行期间，命令任务被占着 ——
// 0x02 的 ACK 发不出去，唯一能打断它的就是"USB RX 任务置的这个标志"。
// 而阻塞动作的等待/重试循环分布在 task（原料看色/回退等）里，task 不能反向依赖门面
// （见 arm AGENTS 的依赖树）⇒ 标志必须落在**两侧都能引用的最底层**（ctrl）。
// 语义：置位 = 用户按下 0x02；**任何等待/重试循环都必须查它**，收到即冻结、不报 0x29。
void ctrl_request_stop(void);
bool ctrl_stop_requested(void);
void ctrl_clear_stop_request(void);

#ifdef __cplusplus
}
#endif

#endif
