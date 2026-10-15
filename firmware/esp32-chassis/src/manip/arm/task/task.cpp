// ── task 实现：迁移骨架（只有"走到目标位姿"这一段）───────────────────
// ⚠ 迁移状态（如实记录，不要当成已完成）：
//   抓取/转移/放置/物料盘编排尚未搬迁；当前只实现：
//     启动 → 校验"取环类必须带已验证位姿" → 下发目标位姿 → 到位后报 DONE。
//   因此它还不能承担实机取放：实机取放仍由旧 manip.cpp 执行链完成。
//   待搬：夹爪时序、横移安全高度、车载盘换槽、失败时的保夹爪策略。

#include "manip/arm/task/task.h"

#include "manip/arm/ctrl/ctrl.h"
#include <string.h>

static arm_next_task_status_t s;
static arm_task_request_t req;
static bool active;

bool arm_next_task_init(void) {
    memset(&s, 0, sizeof(s));
    s.state = TASK_IDLE;
    active = false;
    return true;
}

void arm_next_task_tick(void) {
    if (!active) return;
    // 迁移骨架：目标位姿到位即视为完成（没有夹爪/物料盘阶段）。
    if (s.state == TASK_APPROACHING && !arm_next_ctrl_pose_busy()) {
        s.state = TASK_DONE;
        active = false;
    }
}

bool arm_next_task_start(const arm_task_request_t *r) {
    if (active || !r) return false;

    // 取环必须有"已验证"的位姿：未验证就动，等于凭预测去抓，
    // 失败代价是撞环/夹空（且赛时不可逆），所以这里直接拒绝。
    if (r->type == ARM_TASK_PICK_RING && !r->ring_result.verified) return false;

    req = *r;
    s.tray_slot = r->tray_slot;
    s.payload_expected = true;
    s.state = TASK_APPROACHING;
    s.elapsed_ms = 0;
    active = true;

    // 带位姿的任务：立刻下发该位姿；下发被拒（安全校验/下发失败）即置 FAILED。
    if (r->ring_result.verified &&
        !arm_next_ctrl_pose_start(&r->ring_result.pose)) {
        s.state = TASK_FAILED;
        active = false;
        return false;
    }
    return true;
}

// 冻结语义：停轴 + 置 FROZEN，并保持 busy（active=true）——
// 冻结期间不允许新任务启动，直到上层显式处理（与 STOP 的"冻结但不报结果"一致）。
void arm_next_task_abort_freeze(void) {
    arm_next_ctrl_stop();
    s.state = TASK_FROZEN;
    active = true;
}

bool arm_next_task_busy(void) {
    return active;
}

bool arm_next_task_get_status(arm_next_task_status_t *out) {
    if (out) *out = s;
    return true;
}
