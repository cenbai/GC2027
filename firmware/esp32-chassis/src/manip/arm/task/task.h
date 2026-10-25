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
    TASK_ACTION_PICK_TURNTABLE = 1,  // 车载物料盘取料（param = 槽位 1..3）；不是场上原料区电动转盘
    TASK_ACTION_PLACE_RING     = 2,  // 向圆环放置（param 忽略）
    TASK_ACTION_STACK          = 3,  // 码垛（param = 层 1..3）
    TASK_ACTION_STOW           = 4,  // 收拢
    TASK_ACTION_HOME           = 5,  // 回零 + 收拢（机械序列同 STOW；零点不在此建立）
    TASK_ACTION_PICK_ONBOARD   = 6,  // 车载物料取放：param=0 任一环，1..3 指定环
    TASK_ACTION_CHAIN_PICK     = 7,  // 三环链式取放：定位一环→取料→放料→下一环
    TASK_ACTION_LOCATE_RINGS   = 8,  // 三环批量定位：纯定位不取放
    // ── 原料区电动转盘取料（与上面 1..8 的环/车载盘作业不是一回事）──────────
    // 目标面是"场上转盘面（命题：总高度 80-100mm 区间，须实测）"，不是场地地面，
    // 也不是车载物料盘。见 docs/原料区取料与环取放口径分界.md。
    // 标定前这两个动作一律拒绝启动（模板参数是哨兵值，编译期断言会先拦住）。
    TASK_ACTION_PICK_RAW_TURN  = 9,  // 从场上原料区转盘取 1 件（param = 工位 1..3）
    TASK_ACTION_PLACE_ON_TRAY  = 10, // 把手上这 1 件放到车载物料盘（param = 槽位 1..3）
} task_action_t;

// 0x29 ACTION_RESULT 的 result 码（如实上报，上位机按码处置；码值沿用协议）。
typedef enum {
    TASK_RES_OK        = 0,
    TASK_RES_TIMEOUT   = 1,  // 协议保留码位；现行序列不按累计时间发此结果
    TASK_RES_ARM_ERR   = 2,  // 臂真实故障（反馈失联/限位/电机故障/离线/命令拒绝）
    TASK_RES_BAD_PARAM = 3,  // 协议保留码位；参数非法在启动时返回 false（不下发）
    TASK_RES_INTERNAL  = 4,  // 内部编排不一致（模板/映射/轴状态不可用）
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

// 三环批量定位（0x20 action=8）交付的已验证位姿：按定位顺序 idx 0=环3、1=环2、2=环1。
// 只读；由 arm 门面 arm_locate_ring_get() 换算成臂系平面坐标。false = 越界/该条未验证。
uint8_t task_locate_ring_count(void);
bool task_locate_ring_get(uint8_t idx, arm_pose_t *pose, uint8_t *ring_no);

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
