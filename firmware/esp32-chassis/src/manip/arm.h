#ifndef MANIP_ARM_H
#define MANIP_ARM_H

#include <stdbool.h>
#include <stdint.h>

#include "zdt_motor.h"  // zdt_event_t（事件路由入口）

#ifdef __cplusplus
extern "C" {
#endif

// ── 臂机构：ZDT #5 抬臂（升降）+ #6 伸缩，位置模式 ──────────────
// 设计全文见 docs/操纵子系统设计.md §五。
// 与轮电机策略差异：位置模式 + REACHED 应答；心跳 2000ms（ARM_HEARTBEAT_MS）
// + 本模块 200ms 周期位置/状态回读喂狗；软限位（config/manip.h 行程宏）
// + 堵转/过流故障锁存。
//
// 心跳写入与回读由本模块自管（§五：main 巡检只覆盖轮 1-4，臂 5/6 在此补齐）。
//
// 零点语义（待机械限位方案升级）：arm_home() 以当前位置重定编码器零点——
// 上电流程由操作员预摆臂到收拢位后执行 HOME 动作，之后全部走绝对位置。
//
// 离线判定：连续 ARM_OFFLINE_MS 无任何应答 → 判离线，运动命令
// 立即失败（桌面空跑/总线断线时快速失败，不傻等超时）。
//
// 注意：离线判据是"无应答"（响应级），不是"TX 失败"（发送级）——
// 总线在、电机不在（如臂未上总线）时 TX 照样成功，只有响应计数能说真话。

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
// 只处理地址 5/6 的事件（REACHED / 位置回读 / 状态标志），其余忽略。
void arm_handle_zdt_event(const zdt_event_t *event);

// 单轴移到绝对脉冲目标（软限位限幅，越过限位钳到边界并打印告警）。
// 返回 false = 参数/总线/离线失败。命令已提交不代表已到位——到位看
// arm_axis_busy() 转 false，失败看 arm_axis_failed()。
bool arm_move(arm_axis_t axis, int32_t target_pulses, uint16_t rpm);

// 回零：以当前位置重定编码器零点（预摆位语义，见头注）。
bool arm_home(arm_axis_t axis);

// 单轴立即停止（zdt_stop），清除 moving 状态（不判失败）。
bool arm_stop_axis(arm_axis_t axis);
// 双轴急停（0x02 STOP 全机急停用）。
void arm_stop_all(void);

// 相对点动（标定/调试通道）：以"相对当前位置"模式下发，不依赖软件侧绝对坐标已知。
// 【为什么必须用相对模式】绝对模式（arm_move）要求先知道电机内部坐标：若软件侧 pos
// 尚未回读（或过期），用它算出的绝对目标会让轴反向猛冲（实测风险，见 docs/机械臂标定清单.md）。
// 软限位按"回读位置 + delta"预判，越限【拒绝】而不是钳位（钳位会真往端点走）。
// delta 正负由调用方决定（方向符号待 B01/B02 标定）。
bool arm_jog(arm_axis_t axis, int32_t delta, uint16_t rpm);

bool arm_axis_busy(arm_axis_t axis);   // 命令已提交未到位
bool arm_axis_failed(arm_axis_t axis); // 故障锁存（超时/堵转保护/过流/离线）
bool arm_axis_present(arm_axis_t axis);// 单轴在线（响应级判据）
bool arm_is_busy(void);                // 任一轴 busy
bool arm_is_present(void);             // 双轴均在线（任一离线即 false）
int32_t arm_get_pos(arm_axis_t axis);  // 最近回读位置（脉冲）
int32_t arm_get_target(arm_axis_t axis); // 最近一次命令目标（脉冲；未命令过=0）
const char *arm_axis_name(arm_axis_t axis);

#ifdef __cplusplus
}
#endif

#endif // MANIP_ARM_H
