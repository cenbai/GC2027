#ifndef MANIP_ARM_TASK_H
#define MANIP_ARM_TASK_H

// ── task：原子动作编排（0x20 路径）与逐槽取料参数唯一来源 ─────────────────
// 职责：把"取到料—搬过去—放下来"展开成固定步表并逐步下发/核对；维护三环批量
//       定位的交付结果；给出逐槽取料参数（槽号 → 转臂命令角 / 伸缩收回读数）。
// 单位：对外只用 mm 与度（arm_pose_t 口径）；config/manip.h 的计数宏只在展开步表时
//       一次性换算成 mm，公共接口不再出现计数/脉冲。
// 依赖：ctrl（唯一运动入口）、getring（定位结果）、effector（夹爪/物料盘）、
//       chain（链式取放状态机）。
// 禁止：直接调 device / 舵机 / CAN；不得用像素或 bearing 重算位姿；不得做安全判定。
//
// 动作模型：task_start() 建步表并置运行态（非阻塞）；task_tick() 由 arm 门面的
//   阻塞等待循环逐拍调用。命令任务串行执行 ⇒ 同一时刻只有一个动作，不需要互锁。

#include <stdbool.h>
#include <stdint.h>

#include "manip/arm/arm_types.h"

#ifdef __cplusplus
extern "C" {
#endif

// 0x20 MANIP_ACTION 的 action 值（协议码，不得改号）。
typedef enum {
    TASK_ACTION_PICK_TURNTABLE = 1,  // 车载物料盘取料（param = 槽位 1..3），不是场上原料转盘
    TASK_ACTION_PLACE_RING     = 2,  // 向圆环放置（param 忽略）
    TASK_ACTION_STACK          = 3,  // 码垛（param = 层 1..3）
    TASK_ACTION_STOW           = 4,  // 收拢
    TASK_ACTION_HOME           = 5,  // 回零 + 收拢（机械序列同 STOW；零点不在此建立）
    TASK_ACTION_PICK_ONBOARD   = 6,  // 车载物料取放：param=0 任一环，1..3 指定环
    TASK_ACTION_CHAIN_PICK     = 7,  // 三环批量车载槽→环：param=码垛层0..3，环序由0x3A下发
    TASK_ACTION_LOCATE_RINGS   = 8,  // 三环批量定位：纯定位不取放
    TASK_ACTION_PICK_RAW       = 9,  // 原料按颜色取一件装车：高4位颜色1..6/低4位槽1..3，bit7=末尾收臂
    TASK_ACTION_LOCATE_RAW     = 10, // 原料纯定位调试：param 高4位色0..6/低4位0；不抓取
    TASK_ACTION_CHAIN_PICKBACK = 11, // 三环回取：环→车载槽，任务环序由 0x3A 下发
    TASK_ACTION_PICK_RAW_BATCH = 12, // 原料整批（一条指令抓完）：颜色顺序取 0x3F palette，
                                     // 第 i 件装车载槽 i+1，末件动作内收臂。param 未用。
} task_action_t;

// 0x29 ACTION_RESULT 的 result 码（如实上报，上位机按码处置；码值沿用协议）。
typedef enum {
    TASK_RES_OK        = 0,
    TASK_RES_TIMEOUT   = 1,  // 协议保留码位；现行序列不按累计时间发此结果
    TASK_RES_ARM_ERR   = 2,  // 臂真实故障（反馈失联/限位/电机故障/离线/命令拒绝）
    TASK_RES_BAD_PARAM = 3,  // 协议保留码位；参数非法在启动时返回 false（不下发）
    TASK_RES_INTERNAL  = 4,  // 内部编排不一致（模板/映射/轴状态不可用）
    // 原料的**环境前提被打破**（不是取料失败，码值 5 沿用协议）：①命题"底盘停位误差 ⇒ 三槽
    // 相对臂系整体平移"；当**在当前车位下、对任何示教位都够不到料**（三槽未夹紧需求量全部
    // 出可达带，或全部判盲）**且转盘已转满一圈复核仍如此**时，才上报本码 —— 缺的是"车相对
    // 转盘的位置"，属**底盘域**问题，当前无底盘纠位路径，需人工摆位后重发；日志明写"这不是取料失败"。
    // 臂自身能做的（换位 / 等停窗 / 重看色 / 重发 palette）都做完了才走到这里。
    TASK_RES_RAW_UNREACH = 5,
    // **不存在"缺色/取不到"这一档**（设计公理 A0-1/A0-4：原料抓取没有失败，也不可能有失败；
    // 出口码会把策略缺陷伪装成任务失败）。"看不见目标色"只有三种策略情形，各有各的继续做法：
    // 位姿盲 ⇒ 回退可用示教位；判色失效 ⇒ 重发 palette；转盘没推进 ⇒ 继续等。永不终止。
} task_result_t;

// 结果上报回调（app 层据此发 0x29）：动作完成/失败各回调一次。
// 0x02 STOP 冻结的任务不回调（冻结不上报）。
typedef void (*task_result_cb_t)(uint8_t action, uint8_t result);
void task_set_result_cb(task_result_cb_t cb);

// 初始化运行态（只清本模块状态）。false = 初始化失败（当前无失败路径，恒 true）。
bool task_init(void);
// 推进一拍：由 arm 门面的阻塞等待循环调用；对外只暴露"启动 + 等待"的阻塞语义。
void task_tick(void);
// 启动动作（非阻塞）。false = 动作/参数非法 / 正忙 / 前置不满足（未校准、轴离线、
// 定位链未清干净）。启动成功后由 arm_action_wait() 阻塞到收尾。
bool task_start(uint8_t action, uint8_t param);
// 0x02 STOP：冻结当前任务（不再推进、不上报 0x29）；冻结后可重新启动。
void task_abort_freeze(void);
// 是否有动作在跑（含链式取放）。
bool task_busy(void);
const char *task_action_name(uint8_t action);
const char *task_result_name(uint8_t result);

// ── 逐槽取料参数（唯一定义在 task.cpp）─────────────────────────────────
// 槽号 → 转臂命令角（度）/ 伸缩收回读数（mm）。chain 复用同一份现场示教值，
// 避免出现两套取料位姿口径；返回物理量，调用方不接触编码器计数。false = 槽号越界。
bool task_pick_slot_params(uint8_t slot, float *rotate_deg, float *retract_mm);
// 槽号 → 物料盘槽位角（度）；唯一来源是 effector 的槽位表。false = 槽号越界。
bool task_pick_slot_tray_deg(uint8_t slot, float *tray_deg);

#ifdef __cplusplus
}
#endif

#endif
