#ifndef MANIP_ARM_H
#define MANIP_ARM_H

#include <stdbool.h>
#include <stdint.h>

#include "zdt_motor.h"  // zdt_event_t（事件路由入口）

#ifdef __cplusplus
extern "C" {
#endif

// ── 臂机构：ZDT #5 抬臂（升降）+ #6 伸缩 + 臂端转臂舵机 ──────────────
// 设计全文见 docs/操纵子系统设计.md §五、docs/机械臂模块设计.md。
// 与轮电机策略差异：**两轴走速度模式闭环**（用户 2026-10-09 定案，位置模式
// 一条命令一个有限目标、到位前不能再动 ⇒ 视觉闭环的控制周期被锁死在秒级）。
// 目标位置由本模块维护，每 20ms 用 0x36 回读做闭环（arm_servo_tick）；
// 另有面向视觉闭环的连续速度接口 arm_servo_velocity()（无目标位置）。
// 心跳 500ms（ARM_HEARTBEAT_MS，速度模式下固件卡死时电机不会自己停 ⇒ 这是
// 最外层兜底）+ 本模块 200ms 周期位置/状态回读喂狗；软限位（config/manip.h
// 行程宏，速度模式下**每拍**判而非只预判）+ 堵转/过流故障锁存。
// 心跳写入与回读由本模块自管。
//
// 零点语义（唯一口径：docs/机械臂模块设计.md §9.5）：
//   零点＝机械硬端（升降＝收拢端定位块、伸缩＝伸长端硬限位），由 arm_calibrate()
//   的软接触回零就地建立，**并把电机编码器一并归零**（0x0A 0x6D）⇒ 读数直接是
//   "离零点多少"，升降上下 / 伸缩伸收双向一致，不需要任何软件偏置层。
// ⛔ 不要用 0x06 0x45（编码器线性化校准）代替置零：那条命令会让电机正转一圈再
//    反转一圈，属于"会动的校准"，与"置零语义干净、不触碰任何其它东西"冲突。
//
// 对外只有三块：① arm_calibrate() 完整校准；② arm_move_mm() 四个 mm 动作；
// ③ 只读状态。标定期间开过的原始通道（点数点动 / 软接触参数 / 实时遥测 /
// CAN 直发 / 校准中止）一律不对外，实现全部下沉到 arm.cpp。
//
// 离线判定：连续 ARM_OFFLINE_MS 无任何应答 → 判离线，运动命令立即失败
// （桌面空跑/总线断线时快速失败，不傻等超时）。判据是"无应答"（响应级），
// 不是"TX 失败"（发送级）——总线在、电机不在时 TX 照样成功。

typedef enum {
    ARM_AXIS_LIFT = 0,   // 抬臂（ZDT 地址 ARM_ZDT_ADDR_LIFT=5）
    ARM_AXIS_EXTEND = 1, // 伸缩（ZDT 地址 ARM_ZDT_ADDR_EXTEND=6）
    ARM_AXIS_COUNT = 2
} arm_axis_t;

// 初始化：向 5/6 写入心跳保护时间（存储）+ 回读核对 + 状态自检。
// 返回 false = 心跳写入失败（CAN 异常）。不阻塞。
bool arm_init(void);

// 主循环周期入口：内部按 ARM_POLL_MS 节流——位置/状态回读（喂狗 + 到位
// 跟踪 + 离线计数）、反馈/进展/限位保护、心跳周期回读。
void arm_tick(void);

// ZDT 事件路由入口：main 的事件回调（app_zdt_event）转发给本函数。
void arm_handle_zdt_event(const zdt_event_t *event);

// ── ① 完整校准（唯一校准入口；用户 2026-10-09 定案）──────────────────
// 顺序：① 升降软接触回零（向上顶收拢端定位块）
//      ② 臂端转臂舵机回 ARM_CAL_ROT_DEG
//      ③ 伸缩软接触回零（伸长顶硬限位）
//      ④ 命中轴的电机编码器归零（0x0A 0x6D）
// 完成后【两轴都停在各自零点】，不回待机位；两轴读数以零点为基准，双向一致。
// 第 ① 步失败即中止：升降高度是后续动作的前提。
// ⚠ 同步阻塞（最长 ~90s，期间 loop 不转、0x02 等命令要等它返回）；
//   运行中的兜底是各轴行程硬上限 ARM_CAL_*_MAX_TRAVEL + 超时，不靠外部中止。
// 返回 false ＝未执行（离线 / 有轴在动）；执行结果一律看 out。
typedef struct {
    uint8_t  lift_hit;     // 1＝升降命中硬端并置零
    uint8_t  lift_reason;  // 0=OK 1=超时 2=离线 3=参数非法 4=TX失败 5=正忙 6=被中止 7=超程
    uint8_t  rot_ok;       // 1＝转臂舵机已回 ARM_CAL_ROT_DEG
    uint8_t  ext_hit;      // 1＝伸缩命中硬端并置零
    uint8_t  ext_reason;   // 同上
    uint8_t  zeroed;       // bit0＝升降编码器已归零 bit1＝伸缩编码器已归零
    uint32_t elapsed_ms;
} arm_calib_result_t;

bool arm_calibrate(arm_calib_result_t *out);

// 校准完成回调（0x30 上报用）。**无论调用方是谁**（0x25 手动 / 上电自动），
// 校准一结束就必须上报一次，否则上位机看不到臂的校准状态（桥 arm_calib 恒 None）。
// 与 manip_set_result_cb 同款：arm 不直接碰链路层，由 main 注册发送函数。
typedef void (*arm_calib_cb_t)(bool executed, const arm_calib_result_t *res);
void arm_set_calib_cb(arm_calib_cb_t cb);

// ── 臂端转臂舵机（SERVO_ARM_ROTATE）的唯一入口：归属臂模块 ──────────────
// 上电时【不驱动】该路舵机（config/manip.h：SERVO_BOOT_EN_ARM_ROT=0）；
// 上电后到完整校准之前，本函数一律拒绝——**臂端舵机的第一个信号只能是
// arm_calibrate() 的回 0 信号**（用户 2026-10-09 定案：上电直写 0° 会在臂
// 不在 0 位时撞机）。manip 序列、上位机调试都不得绕过本函数直接写该路舵机。
bool arm_rot_set_deg(float deg);

// 转臂舵机是否还在走（按 SERVO_SPEED_DPS 推算的到位时刻）。
// 【为什么必须有】舵机内部自带斜坡：**在斜坡中途改目标 = 打断重启 = 一次抖动**，
// 反复改就抖成持续晃动（2026-10-09 用户实测：单条 180° 平滑，拆成小步反而剧烈晃）。
// 所以 ψ 的规则是"一步到位下发 → 等它走完 → 再量下一步"。
bool arm_rot_busy(void);
// 只读最近命令角（不是机械实测角）；视觉状态机不能假定每次都从0°开始。
float arm_rot_command_deg(void);
float arm_rot_quantized_deg(float deg);

// ── 维护态失能/恢复（人工摆位用）────────────────────────────────────
// 语义：两轴 ZDT 由 CAN 广播失能（0 地址 = 全部节点，含四轮）；四路舵机脉宽归 0。
// 失能期间位置与零点全部不可信 ⇒ 恢复后必须重新 arm_calibrate() 才能再动臂。
bool arm_release(bool released);
bool arm_is_released(void);

// ── ② 唯一的运动入口：四个语义动作，单位 mm ─────────────────────────
// 底层自己完成：mm→编码器计数（ARM_*_COUNTS_PER_MM）、软限位预判（越限
// 【拒绝】并打印，不钳位）、限速（min(ARM_MOVE_RPM, 按 ARM_SERVO_VMAX_MM_S
// 折算的上限)），然后交给速度闭环执行。
// ⚠ mm 是整数：靠"从当前位置走 N mm"去逼近一个绝对位置时，四舍五入可能冲过
//   软限位被拒（实测 58.52mm→59mm 就越界）。要精确落到某个位置请用
//   arm_move(axis, 绝对计数, rpm)。
// 计数增大＝离开零点 ⇒ 升降＝下降、伸缩＝收回（口径表见上）。
// 非阻塞：提交后看 arm_axis_busy() 转 false。
typedef enum {
    ARM_MOVE_UP = 0,    // 升降上升（朝零点）
    ARM_MOVE_DOWN,      // 升降下降（离开零点）
    ARM_MOVE_OUT,       // 伸缩伸长（朝零点）
    ARM_MOVE_IN,        // 伸缩收回（离开零点）
} arm_move_dir_t;

const char *arm_move_dir_name(arm_move_dir_t dir);
bool arm_move_mm(arm_move_dir_t dir, uint16_t mm);

// ── ③ 只读状态 ───────────────────────────────────────────────────
bool arm_is_calibrated(void);            // 本次上电是否已完整校准（零点是否可信）
int32_t arm_get_pos(arm_axis_t axis);    // 编码器计数（零点为基准）
float arm_get_pos_mm(arm_axis_t axis);   // 折算位移 mm（按标定比）
bool arm_axis_busy(arm_axis_t axis);     // 运动未完成，或停止ACK尚未确认
bool arm_axis_failed(arm_axis_t axis);   // 故障锁存（失联/无进展/限位/电机故障/TX）
bool arm_axis_present(arm_axis_t axis);  // 单轴在线（响应级判据）
bool arm_is_busy(void);
bool arm_is_present(void);
int32_t arm_get_target(arm_axis_t axis);
const char *arm_axis_name(arm_axis_t axis);

// ── 生产序列（manip）用的轴级原语：目标仍是编码器计数 ────────────────
// ⚠ manip.h 里的 ARM_*_PULSES 目标值尚未按新口径重标（占位），且会被行程宏钳住。
bool arm_move(arm_axis_t axis, int32_t target_counts, uint16_t rpm);
bool arm_home(arm_axis_t axis);          // 把当前位置写成电机零点（不产生运动）
// 返回值仅表示停止帧入队；busy持续到停止ACK，ACK不代表机械静止。
bool arm_stop_axis(arm_axis_t axis);
void arm_stop_all(void);

// ── ④ 视觉伺服对中（抓取前置动作；三器件实时联动）─────────────────────
// 设计全文 docs/机械臂视觉伺服对中设计.md（控制律 §五 / 判据 §六 / 状态机 §七）。
// 语义全部收敛在本模块内：外部只能"启动/中止/只读状态"，不传任何参数、
// 不参与任何一步计算（与 arm_calibrate 同款收口）。
//
// 器件分工（都由本状态机驱动，外部不得同时动这三路）：
//   转臂舵机 ψ（arm_rot_set_deg）＝画面水平定位
//   伸缩 d（ARM_MOVE_IN/OUT）    ＝画面垂直定位
//   升降 z（ARM_MOVE_UP/DOWN）   ＝目标框大小（测距）＋ 视野收缩（排他）
//
// 前提：必须先 arm_calibrate()（未校准一律拒绝启动）；整个过程**非阻塞**，
// 由 arm_tick() 推进；相机按需接入（公理 A5）：进入时切 PERIODIC，
// 结束/中止一律切回 STANDBY。

typedef enum {
    ARM_VIS_IDLE = 0,    // 未运行
    ARM_VIS_PRESET,      // 预置位：先z卸载高度→ψ外侧角→d行程中点
    ARM_VIS_ACQUIRE,     // 等视觉帧 + 等到有效环
    ARM_VIS_SELECT,      // 选目标（外接框面积最大＝最近）
    ARM_VIS_COARSE,      // 粗定心（大步长）
    ARM_VIS_FINE,        // 精定心（死区 + 连续 N 帧）
    ARM_VIS_RANGE,       // 下降：用z达到最小测量尺度，不反向拉回固定框宽
    ARM_VIS_EXCLUSIVE,   // 排他：继续下降直到画面内只剩目标环
    ARM_VIS_SETTLE,      // 终态稳定观察窗
    ARM_VIS_DONE,        // 成功（终态，可通过 arm_vis_status 读）
    ARM_VIS_FAIL         // 失败（终态，reason 见下）
} arm_vis_state_t;

// 失败原因（ARM_VIS_FAIL 时有效）
typedef enum {
    ARM_VIS_R_OK = 0,
    ARM_VIS_R_NOT_CALIBRATED,  // 未校准
    ARM_VIS_R_BUSY,            // 轴忙 / 已在运行
    ARM_VIS_R_OFFLINE,         // 臂电机离线
    ARM_VIS_R_NO_FRAME,        // 到不了视觉帧（链路/模式）
    ARM_VIS_R_NO_RING,         // 没有有效环
    ARM_VIS_R_MULTI_RING,      // 排不掉：降到 z 上限仍有多环
    ARM_VIS_R_MOVE_FAIL,       // 动作被拒（软限位/轴故障）
    ARM_VIS_R_TIMEOUT,         // 历史数值保留兼容；现行对中不按累计时间发此原因
    ARM_VIS_R_ABORTED          // 被 arm_vis_abort() 中止
} arm_vis_reason_t;

typedef struct {
    uint8_t  state;        // arm_vis_state_t
    uint8_t  reason;       // arm_vis_reason_t
    uint8_t  n_rings;      // 最近一帧有效环数
    uint8_t  iters;        // 已迭代次数
    uint8_t  psi_deg;      // 当前转臂角（整度，仅显示）
    int16_t  u_err;        // 最近水平误差 px（目标中心 − 画面中心）
    int16_t  v_err;        // 最近垂直误差 px
    uint16_t w_px;         // 目标外接框宽
    uint16_t h_px;
    uint8_t  ring_no;      // 目标环号（读不出=0）
    uint8_t  hold;         // 死区内连续帧计数
    int32_t  d_counts;     // 伸缩计数
    int32_t  z_counts;     // 升降计数
    uint32_t elapsed_ms;
} arm_vis_status_t;

// ── 连续速度接口（臂端两轴；视觉闭环的执行层，见 arm.cpp「连续速度模式」）
// 与 arm_move_mm 的区别：没有目标位置，速度由调用方按误差每帧重算 ⇒ 闭环
// 周期不再被"走完一段"锁住。本层自带四重保护（命令新鲜度 TTL / 软限位每拍判
// +停止余量 / 位置回读失联 / 无进展），调用方卡死也不会一直冲。
// ⚠ 退出时必须调 arm_servo_release()，不要指望 TTL 兜。
bool arm_servo_velocity(arm_axis_t axis, float mm_s);
void arm_servo_release(arm_axis_t axis);
bool arm_servo_velocity_active(arm_axis_t axis);

// 启动（非阻塞）。false ＝当场拒绝（未校准/离线/轴忙/已在运行/目标角越界）。
// psi_target_deg：本次对中的**目标转臂命令角**（度）。连续扫描要“对中我刚看见的那一个环”，
//   必须能在启动时指定目标角，否则固件每次都先拉回示教角（会抓错环）。
//   传 ARM_VIS_PSI_USE_TARGET（-1）＝用宏 ARM_VIS_PSI_TARGET_DEG（原行为）。
//   高侧预置角 = 目标角 + (ARM_VIS_PSI_PRESET_DEG − ARM_VIS_PSI_TARGET_DEG)（那 3° 同向偏置）。
#define ARM_VIS_PSI_USE_TARGET (-1.0f)
bool arm_vis_start(float psi_target_deg);
// 交接启动（含伸出距离）：对中“刚发现的那个环”时，扫描是在某个半径上看见它的，
// 必须把那个半径一起带过来 —— 只带角、半径被拉回示教 d，环可能直接不在视野里。
//   d_counts > 0 = 预置先走到该 d；d_counts <= 0 = **保持当前 d** 就地起对中。
// 见 docs/机械臂连续扫描设计.md §七（实机 ψ210° 在示教 d 下 ACQUIRE 环=0）。
bool arm_vis_start_at(float psi_target_deg, int32_t d_counts);
// 中止：停轴 + 相机回 STANDBY + 置 FAIL(ABORTED)。未运行时无副作用。
void arm_vis_abort(void);
// 由 arm_tick() 调用（50Hz 节流在内部）。
void arm_vis_tick(void);
bool arm_vis_active(void);
// 状态名（日志/上报用）。
const char *arm_vis_state_name(uint8_t st);
// 只读状态快照（NULL 安全）。
const arm_vis_status_t *arm_vis_status(void);

#ifdef __cplusplus
}
#endif

#endif // MANIP_ARM_H
