#ifndef MANIP_ARM_TASK_H
#define MANIP_ARM_TASK_H

// ── task：抓取 / 放置 / 车载物料盘（动作编排层）─────────────────────
// 职责：把"取到料—搬过去—放下来"编排成动作序列，并管理车载物料盘的槽位使用。
//
// 依赖方向：task → getring（要位姿）、task → ctrl（要动作）。
// task 不得直接调 device / 舵机 / CAN，也不得再用像素或 bearing 重算位姿：
//    位姿只在 align 里算一次，task 只消费 arm_ring_pose_result_t。
//
// 位姿口径：序列里的绝对目标用 arm_pose_t（lower_mm / retract_mm / rotate_cmd_deg）；
//    运行期需要的"本轮环位姿"来自 getring 的结果或视觉对中完成时的回读，
//    在**进入 ctrl 之前**换算成 mm，之后不再出现 counts。

#include <stdbool.h>
#include <stdint.h>

#include "manip/arm/arm_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    ARM_TASK_PICK_TURNTABLE = 1,  // 转盘取料（param = 槽位 1..3）
    ARM_TASK_PLACE_RING     = 2,  // 向圆环放置（param 忽略）
    ARM_TASK_STACK          = 3,  // 码垛（param = 层 1..3）
    ARM_TASK_STOW           = 4,  // 收拢
    ARM_TASK_HOME           = 5,  // 回零 + 收拢
    ARM_TASK_PICK_ONBOARD   = 6,  // 车载物料取放：param=0任一环，1..3指定环；扫描→对中→搬运放料
    ARM_TASK_CHAIN_PICK     = 7,  // 三环链式取放：定位一环→取料→放料→下一环（按定位顺序）
    ARM_TASK_LOCATE_RINGS   = 8,  // 三环批量定位：纯定位不取放（环位姿入 getring 环表）
    ARM_TASK_COUNT          = 9,
} arm_task_type_t;

// 0x29 ACTION_RESULT 的 result 码（如实上报，上位机按码处置）
typedef enum {
    ARM_TASK_RES_OK        = 0,
    ARM_TASK_RES_TIMEOUT   = 1,  // 历史协议码保留；现行序列不按累计时间发此结果
    ARM_TASK_RES_ARM_ERR   = 2,  // 臂真实故障（反馈失联/越软限位/电机故障位/离线/TX 失败）
    ARM_TASK_RES_BAD_PARAM = 3,
    ARM_TASK_RES_INTERNAL  = 4,
} arm_task_result_t;

// 结果上报回调（main 注册 app 层 0x29 打包发送）
typedef void (*arm_task_result_cb_t)(uint8_t action, uint8_t result);
void arm_task_set_result_cb(arm_task_result_cb_t cb);

bool arm_task_init(void);
void arm_task_tick(void);

// 启动任务。false = 动作/参数非法 / 正忙。
bool arm_task_start(uint8_t action, uint8_t param);

// 0x02 STOP：冻结任务，不发结果。
void arm_task_abort_freeze(void);

bool arm_task_busy(void);
const char *arm_task_action_name(uint8_t action);
const char *arm_task_result_name(uint8_t result);

// 三环批量定位（0x20 action=8）收到的已验证位姿（取走顺序：环3→环2→环1）。
// 只读；供 arm 门面 arm_locate_ring_get() 换算成臂系平面坐标。
uint8_t arm_task_locate_ring_count(void);
bool arm_task_locate_ring_get(uint8_t idx, arm_pose_t *pose, uint8_t *ring_no);

// 逐槽取料参数（**唯一定义**在 task.cpp：槽号 → 转臂命令角 / 伸缩编码器计数）。
// 链式取放（chain.cpp）复用同一份现场示教值，避免出现两套取料位姿口径。
// false = 槽号越界。
bool arm_task_pick_slot_params(uint8_t slot, float *rot_deg, int32_t *ext_pulses);
// 槽号 → 物料盘角度（唯一来源是 effector 的槽位表）。
bool arm_task_pick_slot_tray_deg(uint8_t slot, float *tray_deg);

#ifdef __cplusplus
}
#endif

#endif
