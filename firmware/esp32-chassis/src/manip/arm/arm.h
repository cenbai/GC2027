#ifndef MANIP_ARM_H
#define MANIP_ARM_H

// ── arm：机械臂子系统的唯一对外门面 ───────────────────────────────────
// 职责：生命周期、上电启动动作、CAN 事件路由、状态汇总、急停分发，
//       以及把协议命令映射成**阻塞动作**（一次调用 = 一个动作，执行期间命令任务阻塞）。
// 单位：对外只用 mm / 度 / ms；不出现编码器计数、命令脉冲、脉宽、CAN 地址。
// 依赖：ctrl（唯一运动入口）/ getring（定位）/ task（取放编排）。
// 禁止：模块外 include ctrl/ getring/ task/ 的内部头，或直接调 device / 舵机 / CAN。
//
// 阻塞动作的两段式：协议要求在阻塞前先回 ACK，所以"启动"（返回 false = 被拒）与
// "等待"（阻塞到该死循环收尾）分开；两者合起来才是这条命令的完整执行，
// 中间不插入其它命令（命令任务串行）。

#include <stdbool.h>
#include <stdint.h>

#include "zdt_motor.h"                 // zdt_event_t（事件路由入口）
#include "manip/arm/arm_types.h"       // arm_pose_t / arm_state_t / arm_calib_result_t
// 只读遥测类型直接复用子模块的公开类型（不复制字段，避免第二套口径）：
//   模块外只能当遥测读，不得据此参与控制计算。
#include "manip/arm/getring/align/align.h"
#include "manip/arm/getring/scan/scan.h"

#ifdef __cplusplus
extern "C" {
#endif

// ── 生命周期 ──────────────────────────────────────────────────────
// 内部完成器件层初始化（心跳保护时间写入 + 状态自检）与各子模块初始化。
// 返回 false = 心跳写入失败（CAN 异常）；不阻塞启动，日志可见。
bool arm_init(void);

// 上电启动动作：到点后执行一次完整校准（仅一次，不重试）。
// 这不是控制拍：控制拍（器件巡检 + 轴闭环）在 ctrl 的独立任务里跑。
void arm_boot_service(void);

// CAN 事件路由入口（main 的 app_zdt_event 转发到这里）。
void arm_handle_zdt_event(const zdt_event_t *event);

// ── 校准与状态 ────────────────────────────────────────────────────
// 完整校准（唯一校准入口）：升降软接触回零 → 转臂回校准角 → 伸缩软接触回零
// → 两轴编码器归零。同步阻塞（最长约 90s）。
bool arm_calibrate(arm_calib_result_t *out);

// 校准完成回调（0x30 上报用）：0x25 手动校准与上电自动校准都必须上报一次。
typedef void (*arm_calib_cb_t)(bool executed, const arm_calib_result_t *res);
void arm_set_calib_cb(arm_calib_cb_t cb);

// ── 停止（唯一打断阻塞动作的通道）───────────────────────────────────
// arm_request_stop 由 USB RX 任务在收到 0x02 STOP 时立即置位（≤2ms 打断阻塞动作），
// 阻塞等待循环在下一拍看到它即收尾并如实返回 false。
void arm_request_stop(void);
bool arm_stop_requested(void);
void arm_clear_stop_request(void);
// 停两轴电机（命令任务处理 0x02 时调用）。
bool arm_stop(void);

bool arm_is_busy(void);        // 轴在动 / 定位流程在跑 / 取放序列在跑
bool arm_is_calibrated(void);  // 本次上电零点是否可信

// ── 本站三环位姿（getring 子系统）─────────────────────────────────
// 唯一入口 = Chassis_Correct 的"位置纠正 + 三环"（0x1B 到站段 / 0x20 action=8）。
// 环2 实测（入口=0x16 观测构型，就地起对中）→ 环3 实测（入口=环2 + 环心距 + 环线参考角）
// → 环1 实测（入口 = P2+150·û 递推种子；测不到退回递推）。本接口不接位姿参数：示教位姿入口不存在。
// 结果写入 getring 环表，供 0x20 action=7/11 与航向量测消费。阻塞；
// false = 如实失败（未校准/离线/轴忙/扫描或对中真实故障/被 STOP），不回退成重复定位。
// line_ref_psi_deg = 环线参考方向（臂系，车按站点摆正时"环3→环1"的方位，度）。
// allow_material：暂存区=1（允许物料框替代环检出），其余站=0。
// material_only：1 = 本站环位姿**只认物料框**（暂存区码垛批次：环被上一批物料压住，环框不参与
//   选框）；0 = 环优先、物料框仅在"本帧无环类候选"时兜底。
bool arm_station_rings_establish(float line_ref_psi_deg, uint8_t allow_material, uint8_t material_only);
// 环号 1..3 → 臂系平面坐标（mm；原点=升降轴、x=转臂命令角 0° 方向）。
// 半径换算在 getring 内（唯一口径）；false = 该环还没有位姿。
bool arm_station_ring_xy(uint8_t ring_no, float *x_mm, float *y_mm);
// 本站环表的**实测位**掩码：bit0=环1、bit1=环2、bit2=环3（置位 = 视觉实测；未置位 = 递推占位）。
// 用途：到站事务判断"哪一端没有稳定环检出"（三环同形 + 相邻只 150mm ⇒ 车沿环线偏移够大时
// 0x16 会锁到环1/环3，环列末端那一环始终测不到），据此做一次站内环线平移补偿。
uint8_t arm_station_rings_verified_mask(void);
// 三环**诊断**（三环没建起来时的"事实"，供底盘做站内环线补偿）：
//   kind: 0=无 1=该环位置连续新帧零候选（空白视野，无稳定环检出） 2=视觉环号≠目标环号（锁错环）
//   step_ring: 出问题的环槽 1..3；seen_ring: 视觉报告的环号（kind=1 时为 0）
// 只在最近一轮三环获取以"观测诊断"收尾时有意义；任何一次成功/新启动都会清掉。
bool arm_station_rings_diag(uint8_t *kind, uint8_t *step_ring, uint8_t *seen_ring);

// 三环点集（0x17/0x18 调试与标定链路）：idx 0..2（0=环3 1=环2 2=环1），
// 原点=升降轴、x=转臂命令角 0° 方向；ring_no 只作核对。环1 是递推点（verified=false）。
// 返回 false = 越界 / 该条没有位姿。
bool    arm_locate_ring_get(uint8_t idx, float *x_mm, float *y_mm, uint8_t *ring_no);
uint8_t arm_locate_ring_count(void);
bool    arm_locate_busy(void);
void    arm_locate_abort(void);

// ── 抓取/放置任务（task 子系统，0x20 协议路径）─────────────────────
// 启动（非阻塞）。false = 动作/参数非法 / 正忙。启动成功后必须调 arm_action_wait()，
// 否则命令任务会提前返回、动作处于无人推进的孤立状态。
bool arm_action_start(uint8_t action, uint8_t param);
void arm_action_wait(void);                    // 阻塞到任务收尾（含 0x29 上报）
void arm_action_abort_freeze(void);            // 0x02 STOP：冻结任务，不发结果
bool arm_action_busy(void);

// ── 单轴运动（0x26 / 0x3C）──────────────────────────────────────────
// 启动（非阻塞）；方向按机构动作命名，正数就是该方向，单位 mm。
// 启动成功后必须调 arm_wait_axes_idle()。
bool arm_move_mm(uint8_t dir, uint16_t mm);
// 位置模式到绝对 mm（0x3C）：axis 0=升降 1=伸缩。
// 准入判据与 arm_move_mm 完全相同，差别只在"如何逼近目标"（电机内部梯形规划
// vs 本层每拍重算速度 + 零速保持）。
bool arm_move_mm_pos(uint8_t axis, float mm, uint16_t rpm);
void arm_wait_axes_idle(void);                 // 阻塞到闭环结束（STOP 则提前返回）

// ── 视觉对中 / 扫描（0x2E / 0x38 调试入口）─────────────────────────
// psi_target_deg < 0 = 用宏里的示教目标角；retract_mm <= 0 = 保持当前半径。
bool arm_align_start(float psi_target_deg, float retract_mm);
void arm_align_wait(void);                     // 阻塞到对中收尾（含 0x31 上报）
void arm_align_abort(void);
bool arm_align_active(void);
const align_status_t *arm_align_status(void);  // 只读遥测，不参与控制计算
const char *arm_align_state_name(uint8_t state);

// 连续扫描：只发现、只给粗略方位，扫描过程中不启动精确对齐。
bool arm_scan_run(float rotate_lo_deg, float rotate_hi_deg, float step_deg);
void arm_scan_wait(void);                      // 阻塞到扫描收尾（含 0x39 上报）
void arm_scan_stop(void);
const scan_status_t *arm_scan_status(void);

// ── 链式取放的环→槽映射（0x3A CHAIN_MAP）─────────────────────────
// 环号↔物料槽不是固定对应（物料按任务码摆放、转盘停位随机），必须是运行时量。
// map[i] = 环 i+1 使用的槽位，必须是 1..3 的排列；默认占位 1→1 / 2→2 / 3→3。
bool arm_chain_set_map(const uint8_t map[3]);
bool arm_chain_set_plan(const uint8_t map[3], const uint8_t order[3]);

// 原料本批三色 palette（0x3F ARM_RAW_PALETTE）：相机用它做 LAB 排列配对。
// **同时是"一条指令抓完一批"（0x20 action=12）的批次规格**：颜色顺序 = 配方顺序，
// 件数 = palette 条数（task 侧不再写死 3）。n 超出 ARM_RAW_PALETTE_MAX 或颜色非法 ⇒ false。
bool arm_set_raw_palette(const uint8_t *colors, uint8_t n);

bool arm_chain_get_map(uint8_t out[3]);
const char *arm_action_name(uint8_t action);
const char *arm_action_result_name(uint8_t result);
typedef void (*arm_action_result_cb_t)(uint8_t action, uint8_t result);
void arm_set_action_result_cb(arm_action_result_cb_t cb);

// ── 调试直控（0x21 / 0x23 / 0x37 / 0x2B）────────────────────────────
bool arm_servo_set_deg(uint8_t id, float deg);   // id 0=转臂（校准闸门 + 软件上限）
bool arm_tray_select(uint8_t slot);              // 车载物料盘槽位 1..3
bool arm_set_released(bool released);            // 维护态失能/恢复（人工摆位）
// 台架实测：软限位全旁路（RAM 开关，复位恢复默认）。仅台架、需授权。
bool arm_set_soft_limit_bypass(bool on);
bool arm_soft_limit_bypassed(void);

// ── 只读回读（0x27/0x28 协议）────────────────────────────────────
// 轴: 0=升降 1=伸缩；越界返回 0/false，不越界访问。
int32_t arm_axis_counts(uint8_t axis);
float   arm_axis_mm(uint8_t axis);
bool    arm_axis_present(uint8_t axis);
bool    arm_axis_busy(uint8_t axis);
// 上一条单轴动作是否异常收尾（TX 失败/电机保护位/回读失联/越软限位/位置模式停住未到目标）。
// 这是**动作结果位**，不是锁存：下一条动作开始时清零，且任何入口都不因它拒绝新命令。
// 0x28 的 flags bit2 回读的就是它（"最近一次动作有没有异常"）。
bool    arm_axis_failed(uint8_t axis);
// 转臂只读（0x27 轴 2）：该路无位置反馈，返回**最后命令角**（度）；
// 从未命令过返回 -1。busy 是舵机驱动的斜坡估算，不代表机械已到位。
float   arm_rotate_command_deg(void);
bool    arm_rotate_busy(void);

// 抓取/放置**正确性**计数（命题：显示装置显示"抓取正确次数/放置正确次数"）。
// 判据在任务域（抓取后/放置后的稳定检出窗口），这里只做门面转发。
void arm_grasp_counts(uint16_t *grasp_ok, uint16_t *grasp_all,
                      uint16_t *place_ok, uint16_t *place_all);
// 计数是否变化（*gen 与内部代号比较并同步）；true = 需要刷新显示。
bool arm_grasp_counts_changed(uint16_t *gen);

#ifdef __cplusplus
}
#endif

#endif