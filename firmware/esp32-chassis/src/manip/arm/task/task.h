#ifndef MANIP_ARM_NEXT_TASK_H
#define MANIP_ARM_NEXT_TASK_H

// ── task：抓取 / 放置 / 车载物料盘（动作编排层）─────────────────────
// 职责：把"取到料—搬过去—放下来"编排成动作序列，并管理车载物料盘的槽位使用。
// 它是旧 manip.cpp 的新归宿（当前为迁移骨架，尚未搬完）。
//
// 依赖方向：task → getring（要位姿）、task → ctrl（要动作）。
// task 不得直接调 device / 舵机 / CAN，也不得再用像素或 bearing 重算位姿：
//    位姿只在 align 里算一次，task 只消费 arm_ring_pose_result_t。
// 位姿"已经到位"由 align 的 verified 保证；task 不做二次几何解算。

#include <stdbool.h>
#include <stdint.h>
#include "manip/arm/arm_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    ARM_TASK_PICK_RING = 1,     // 从圆环取料（需要已验证的环位姿）
    ARM_TASK_PICK_ONBOARD,      // 车载物料取放（旧 PICK_ONBOARD 语义）
    ARM_TASK_PLACE_RING,        // 向圆环放置
    ARM_TASK_STORE_TRAY,        // 收入车载物料盘槽位
    ARM_TASK_TAKE_TRAY,         // 从车载物料盘槽位取出
    ARM_TASK_STOW,              // 收拢
    ARM_TASK_HOME,              // 回零 + 收拢
} arm_task_type_t;

typedef struct {
    arm_task_type_t type;
    uint8_t ring_no;                    // 目标环号（0 = 不指定）
    uint8_t tray_slot;                  // 车载物料盘槽位 1..3（0 = 不使用）
    // 取/放环时由 getring 产出并带过来：只有 verified=true 才允许进入抓取。
    arm_ring_pose_result_t ring_result;
} arm_task_request_t;

typedef enum {
    TASK_IDLE = 0,
    TASK_LOCATING,        // 请求 getring 定位（迁移期未接线）
    TASK_APPROACHING,     // 正在移动到目标位姿
    TASK_GRIPPING,        // 夹爪动作中
    TASK_TRANSFERRING,    // 带料转移
    TASK_TRAY_SELECTING,  // 物料盘换槽
    TASK_RELEASING,       // 释放
    TASK_CLEARING,        // 释放后抬离
    TASK_DONE,
    TASK_FAILED,
    TASK_FROZEN,          // 0x02 STOP 冻结（不发结果）
} arm_next_task_state_t;

typedef struct {
    arm_next_task_state_t state;
    uint8_t reason;
    uint8_t tray_slot;
    bool gripper_closed;
    bool payload_expected;   // 本轮是否预期持料（失败时决定要不要保夹爪目标）
    uint32_t elapsed_ms;
} arm_next_task_status_t;

bool arm_next_task_init(void);
void arm_next_task_tick(void);

// 启动任务。false = 参数非法 / 已在运行 /
// 取环类任务未拿到已验证位姿（该情形必须拒绝，不允许"先动再找"）。
bool arm_next_task_start(const arm_task_request_t *request);

// 0x02 STOP：冻结任务、停轴，且不发完成/失败事件（由上层统一上报急停）。
void arm_next_task_abort_freeze(void);

bool arm_next_task_busy(void);
bool arm_next_task_get_status(arm_next_task_status_t *out);

#ifdef __cplusplus
}
#endif

#endif
