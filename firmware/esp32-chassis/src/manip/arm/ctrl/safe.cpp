// ── safe 实现：先判基础条件，再判各自的范围 ─────────────────────────
// 顺序即优先级：先"机构现在可不可信/可不可动"，再"这个目标值合不合法"。
// 基础条件不过时，任何目标值都不该被放行——所以 base() 串在每条校验前面。

#include "manip/arm/ctrl/safe.h"

#include <math.h>

#include "chassis_config.h"   // ARM_LIFT/EXTEND_MAX_PULSES、ARM_ROT_* 等行程与量程宏

static bool fail(arm_safe_error_t *e, arm_safe_error_t v) {
    if (e) *e = v;
    return false;
}

// 公共基础条件：
//   未校准 → 零点不可信，任何行程判据都没有意义；
//   维护态 → 人手可能正扳着机构；
//   停止未确认 → 轴还没真正停下，不许叠加新目标；
//   故障锁存 → 失联/无进展/限位/电机故障/TX，必须先处理；
//   离线 → 命令发给不存在的节点。
static bool base(const arm_state_t *s, arm_safe_error_t *e) {
    if (!s) return fail(e, ARM_SAFE_BUSY);
    if (!s->calibrated) return fail(e, ARM_SAFE_NOT_CALIBRATED);
    if (s->released) return fail(e, ARM_SAFE_RELEASED);
    if (s->stop_pending) return fail(e, ARM_SAFE_STOP_PENDING);
    if (s->lower_fault || s->retract_fault) return fail(e, ARM_SAFE_AXIS_FAULT);
    if (!s->lower_present || !s->retract_present) return fail(e, ARM_SAFE_AXIS_OFFLINE);
    return true;
}

// ── 单轴范围 ────────────────────────────────────────────────────
// 单位统一为 mm，上界由"软限位计数 ÷ 标定比"换算得到，避免公共层出现 counts。
// 判据含 isfinite 检查：NaN 的比较全为假，会一路穿过程校验（历史踩过）。
bool safe_validate_lower(float mm, const arm_state_t *s, arm_safe_error_t *e) {
    if (!base(s, e)) return false;
    if (!isfinite(mm) || mm < 0.0f || mm > ARM_LIFT_MAX_PULSES / ARM_LIFT_COUNTS_PER_MM) {
        return fail(e, ARM_SAFE_LOWER_RANGE);
    }
    return true;
}

bool safe_validate_retract(float mm, const arm_state_t *s, arm_safe_error_t *e) {
    if (!base(s, e)) return false;
    if (!isfinite(mm) || mm < 0.0f || mm > ARM_EXTEND_MAX_PULSES / ARM_EXTEND_COUNTS_PER_MM) {
        return fail(e, ARM_SAFE_RETRACT_RANGE);
    }
    return true;
}

bool safe_validate_rotate(float deg, const arm_state_t *s, arm_safe_error_t *e) {
    if (!base(s, e)) return false;
    // 上端用"软件上限"而不是映射量程：量程是 deg_to_duty 的脉宽标度，改它等于改标度。
    // !(deg <= cap) 的写法顺带把 NaN 挡掉。
    if (!isfinite(deg) || deg < ARM_ROT_MIN_DEG || deg > ARM_ROT_SOFT_MAX_DEG) {
        return fail(e, ARM_SAFE_ROTATE_RANGE);
    }
    return true;
}

// ── 组合位姿 ────────────────────────────────────────────────────
bool safe_validate_pose(const arm_pose_t *p, const arm_state_t *s, arm_safe_error_t *e) {
    if (!p) return false;
    if (!safe_validate_lower(p->lower_mm, s, e)) return false;
    if (!safe_validate_retract(p->retract_mm, s, e)) return false;
    if (!safe_validate_rotate(p->rotate_cmd_deg, s, e)) return false;
    // 组合目标不代表安全的执行路径：转臂没到安全角之前不能深下降。
    if (p->lower_mm > ARM_LIFT_PSI_GUARD_COUNTS / ARM_LIFT_COUNTS_PER_MM &&
        (p->rotate_cmd_deg < ARM_LIFT_PSI_GUARD_DEG || s->rotate_busy ||
         !s->rotate_command_valid ||
         s->commanded_pose.rotate_cmd_deg < ARM_LIFT_PSI_GUARD_DEG))
        return fail(e, ARM_SAFE_MECHANICAL_GUARD);
    return true;
}

// ── 末端与物料盘 ────────────────────────────────────────────────
// 夹爪开合的机械条件目前与方向无关（只查基础条件）；参数保留是为了将来
// 需要"闭合前检查是否已夹到料/是否在安全高度"时不必改接口。
bool safe_validate_end_effector(bool close, const arm_state_t *s, arm_safe_error_t *e) {
    (void)close;
    return base(s, e);
}

bool safe_validate_tray(uint8_t slot, const arm_state_t *s, arm_safe_error_t *e) {
    if (slot < 1 || slot > ARM_TRAY_SLOT_COUNT) return fail(e, ARM_SAFE_BAD_SLOT);
    return base(s, e);
}
