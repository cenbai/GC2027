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
// 与轮电机策略差异：位置模式 + REACHED 应答；心跳 2000ms（ARM_HEARTBEAT_MS）
// + 本模块 200ms 周期位置/状态回读喂狗；软限位（config/manip.h 行程宏）
// + 堵转/过流故障锁存。心跳写入与回读由本模块自管。
//
// 零点语义（唯一口径：docs/机械臂零点获取调研.md §五点七）：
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
// 跟踪 + 离线计数）、单轴命令超时判失败、心跳周期回读。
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

// ── 臂端转臂舵机（SERVO_ARM_ROTATE）的唯一入口：归属臂模块 ──────────────
// 上电时【不驱动】该路舵机（config/manip.h：SERVO_BOOT_EN_ARM_ROT=0）；
// 上电后到完整校准之前，本函数一律拒绝——**臂端舵机的第一个信号只能是
// arm_calibrate() 的回 0 信号**（用户 2026-10-09 定案：上电直写 0° 会在臂
// 不在 0 位时撞机）。manip 序列、上位机调试都不得绕过本函数直接写该路舵机。
bool arm_rot_set_deg(float deg);

// ── ② 唯一的运动入口：四个语义动作，单位 mm ─────────────────────────
// 底层自己完成：mm→编码器计数（ARM_*_COUNTS_PER_MM）、相对位置模式、软限位预判
// （越限【拒绝】并打印，不钳位）、转速（ARM_MOVE_RPM）。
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
bool arm_axis_busy(arm_axis_t axis);     // 命令已提交未到位
bool arm_axis_failed(arm_axis_t axis);   // 故障锁存（超时/堵转保护/过流/离线）
bool arm_axis_present(arm_axis_t axis);  // 单轴在线（响应级判据）
bool arm_is_busy(void);
bool arm_is_present(void);
int32_t arm_get_target(arm_axis_t axis);
const char *arm_axis_name(arm_axis_t axis);

// ── 生产序列（manip）用的轴级原语：目标仍是编码器计数 ────────────────
// ⚠ manip.h 里的 ARM_*_PULSES 目标值尚未按新口径重标（占位），且会被行程宏钳住。
bool arm_move(arm_axis_t axis, int32_t target_counts, uint16_t rpm);
bool arm_home(arm_axis_t axis);          // 把当前位置写成电机零点（不产生运动）
bool arm_stop_axis(arm_axis_t axis);
void arm_stop_all(void);

#ifdef __cplusplus
}
#endif

#endif // MANIP_ARM_H
