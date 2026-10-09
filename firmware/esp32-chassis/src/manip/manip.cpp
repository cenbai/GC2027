// ── 取放序列状态机实现（P3，docs/操纵子系统设计.md §二/§四）────────
//
// 非阻塞 tick 驱动：每步 = 下发命令（一次）→ 等到位/延时 → 推进。
// 每步带超时；失败 → best-effort 回安全态 + 0x29 如实上报，禁止
// 原地死循环。舵机步等到斜坡完成（servo_busy 转 false），臂步等
// REACHED（arm_axis_busy 转 false），故障经 arm_axis_failed 上报。
//
// 步表在动作启动时展开到 RAM（STACK 的层数、PICK 的槽位是运行时
// 参数，需要代入计算目标脉冲/角度），模板本身是静态占位值——
// 所有角度/脉冲待实机标定（config/manip.h）。

#include "manip.h"

#include <Arduino.h>
#include <string.h>

#include "chassis_config.h"        // 全部 MANIP_*/ARM_*/SERVO_* 宏
#include "arm.h"
#include "tray.h"
#include "devices/servo/servo.h"

// ── 步定义 ─────────────────────────────────────────────────
typedef enum {
    MANIP_STEP_SERVO  = 0,  // 舵机到位等待（斜坡完成后才算到位）
    MANIP_STEP_LIFT   = 1,  // 抬臂到绝对脉冲
    MANIP_STEP_EXTEND = 2,  // 伸缩到绝对脉冲
    MANIP_STEP_WAIT   = 3,  // 纯延时（夹爪稳定等）
} manip_step_type_t;

typedef struct {
    uint8_t  type;
    uint8_t  servo;       // SERVO 步的舵机 id（servo_id_t）
    float    angle_deg;   // SERVO 步目标角
    int32_t  pulses;      // LIFT/EXTEND 目标（绝对脉冲）
    uint16_t timeout_ms;  // 步超时
} manip_step_t;

#define ST_SERVO(id, deg, to)  { MANIP_STEP_SERVO,  (id), (deg), 0, (to) }
#define ST_LIFT(p, to)         { MANIP_STEP_LIFT,   0, 0.0f, (p), (to) }
#define ST_EXTEND(p, to)       { MANIP_STEP_EXTEND, 0, 0.0f, (p), (to) }
#define ST_WAIT(to)            { MANIP_STEP_WAIT,   0, 0.0f, 0, (to) }

// 步超时起步值：舵机 180°/s 斜坡 1s 内必完成，4s 裕量充足；
// 臂单轴由 ARM_AXIS_TIMEOUT_MS 在 arm 层把关，步超时取同量级裕量。
#define SERVO_STEP_TIMEOUT_ROT_MS  4000
#define SERVO_STEP_TIMEOUT_GRIP_MS 3000
#define SERVO_STEP_TIMEOUT_TRAY_MS 3000
#define ARM_STEP_TIMEOUT_MS        (ARM_AXIS_TIMEOUT_MS + 5000)

// ── 动作模板（占位值，待实机标定；语义见 docs/操纵子系统设计.md）────
// STOW/HOME：收拢 = 松爪 → 缩回 → 转回 → 升顶。
// ⛔ HOME 与 STOW 的机械序列一致：零点重定**不在这里做**。
//    原因（2026-10-08 用户红线）：校准语义必须完整收敛在 arm 内、且只能影响自己那根轴，
//    绝不允许"构建一个步骤表"这种副作用去悄悄重置零点。零点的建立只有一条入口——
//    arm_soft_home（软接触顶到收拢极限后就地置零），单独下发、单独上报。
static const manip_step_t s_tmpl_stow[] = {
    ST_SERVO(SERVO_GRIPPER,    SERVO_GRIPPER_OPEN_DEG, SERVO_STEP_TIMEOUT_GRIP_MS),
    ST_EXTEND(ARM_EXTEND_HOME_PULSES,                    ARM_STEP_TIMEOUT_MS),
    ST_SERVO(SERVO_ARM_ROTATE, ARM_ROT_HOME_DEG,         SERVO_STEP_TIMEOUT_ROT_MS),
    ST_LIFT(ARM_LIFT_STOW_PULSES,                        ARM_STEP_TIMEOUT_MS),
};

// PICK_TURNTABLE(slot)：盘转槽位 → 转臂对准 → 预降 → 伸出 → 下探
// → 闭爪 → 稳定 → 提起 → 缩回 → 转回（持料运输姿态）。
static const manip_step_t s_tmpl_pick[] = {
    ST_SERVO(SERVO_TRAY, 0.0f /*槽位角运行时代入*/,     SERVO_STEP_TIMEOUT_TRAY_MS),
    ST_SERVO(SERVO_ARM_ROTATE, ARM_ROT_TURNTABLE_DEG,   SERVO_STEP_TIMEOUT_ROT_MS),
    ST_LIFT(ARM_LIFT_PREPICK_PULSES,                    ARM_STEP_TIMEOUT_MS),
    ST_EXTEND(ARM_EXTEND_PICK_PULSES,                   ARM_STEP_TIMEOUT_MS),
    ST_LIFT(ARM_LIFT_PICK_PULSES,                       ARM_STEP_TIMEOUT_MS),
    ST_SERVO(SERVO_GRIPPER, SERVO_GRIPPER_CLOSE_DEG,    SERVO_STEP_TIMEOUT_GRIP_MS),
    ST_WAIT(GRIP_SETTLE_MS),
    ST_LIFT(ARM_LIFT_CARRY_PULSES,                      ARM_STEP_TIMEOUT_MS),
    ST_EXTEND(ARM_EXTEND_HOME_PULSES,                   ARM_STEP_TIMEOUT_MS),
    ST_SERVO(SERVO_ARM_ROTATE, ARM_ROT_HOME_DEG,        SERVO_STEP_TIMEOUT_ROT_MS),
};

// PLACE_RING / STACK(level)：转臂对准 → 伸出 → 降到放料高 → 松爪 →
// 稳定 → 升顶 → 缩回 → 转回（空臂收拢姿态）。
static const manip_step_t s_tmpl_place[] = {
    ST_SERVO(SERVO_ARM_ROTATE, ARM_ROT_RING_DEG,        SERVO_STEP_TIMEOUT_ROT_MS),
    ST_EXTEND(ARM_EXTEND_PLACE_PULSES,                  ARM_STEP_TIMEOUT_MS),
    ST_LIFT(0 /*放料高运行时代入*/,                       ARM_STEP_TIMEOUT_MS),
    ST_SERVO(SERVO_GRIPPER, SERVO_GRIPPER_OPEN_DEG,     SERVO_STEP_TIMEOUT_GRIP_MS),
    ST_WAIT(GRIP_SETTLE_MS),
    ST_LIFT(ARM_LIFT_STOW_PULSES,                       ARM_STEP_TIMEOUT_MS),
    ST_EXTEND(ARM_EXTEND_HOME_PULSES,                   ARM_STEP_TIMEOUT_MS),
    ST_SERVO(SERVO_ARM_ROTATE, ARM_ROT_HOME_DEG,        SERVO_STEP_TIMEOUT_ROT_MS),
};

#define PICK_STEP_TRAY_ANGLE 0   // s_tmpl_pick 中槽位角的步索引
#define PLACE_STEP_LIFT      2   // s_tmpl_place 中放料高的步索引

// ── 状态机 ─────────────────────────────────────────────────
static manip_step_t s_steps[MANIP_MAX_STEPS];
static uint8_t  s_count = 0;
static uint8_t  s_idx = 0;
static uint8_t  s_action = 0;
static bool     s_running = false;
static bool     s_issued = false;      // 当前步命令是否已下发
static uint8_t  s_step_fail = MANIP_RES_OK;  // 步下发即失败（臂离线等）
static uint32_t s_step_start_ms = 0;
static uint32_t s_deadline_ms = 0;
static manip_result_cb_t s_cb = NULL;

void manip_set_result_cb(manip_result_cb_t cb) { s_cb = cb; }

bool manip_is_busy(void)   { return s_running; }

// 展开动作模板到 s_steps。返回步数；0 = 动作/参数非法。
// 本函数**只构建步骤表，不产生任何副作用**（尤其不得置零，见上注）。
static uint8_t build_steps(uint8_t action, uint8_t param) {
    switch ((manip_action_t)action) {
    case MANIP_ACT_STOW:
        memcpy(s_steps, s_tmpl_stow, sizeof s_tmpl_stow);
        return sizeof s_tmpl_stow / sizeof s_tmpl_stow[0];

    case MANIP_ACT_HOME:
        // 与 STOW 同序列：零点由 arm_soft_home 单独建立（见上注）。
        memcpy(s_steps, s_tmpl_stow, sizeof s_tmpl_stow);
        return sizeof s_tmpl_stow / sizeof s_tmpl_stow[0];

    case MANIP_ACT_PICK_TURNTABLE: {
        if (param < 1 || param > TRAY_SLOT_COUNT) return 0;
        const float slot_deg = tray_slot_deg(param);
        if (slot_deg < 0.0f) return 0;
        memcpy(s_steps, s_tmpl_pick, sizeof s_tmpl_pick);
        s_steps[PICK_STEP_TRAY_ANGLE].angle_deg = slot_deg;
        return sizeof s_tmpl_pick / sizeof s_tmpl_pick[0];
    }

    case MANIP_ACT_PLACE_RING:
        memcpy(s_steps, s_tmpl_place, sizeof s_tmpl_place);
        s_steps[PLACE_STEP_LIFT].pulses = ARM_LIFT_RING_BASE_PULSES;
        return sizeof s_tmpl_place / sizeof s_tmpl_place[0];

    case MANIP_ACT_STACK: {
        if (param < 1 || param > 3) return 0;
        // 放料高 = 基础高 + (层-1)×层增量（两宏均可为负，方向待实机标定）
        int32_t lift = ARM_LIFT_RING_BASE_PULSES
                     + (int32_t)(param - 1) * ARM_LIFT_STACK_STEP_PULSES;
        if (lift < ARM_LIFT_MIN_PULSES) lift = ARM_LIFT_MIN_PULSES;
        if (lift > ARM_LIFT_MAX_PULSES) lift = ARM_LIFT_MAX_PULSES;
        memcpy(s_steps, s_tmpl_place, sizeof s_tmpl_place);
        s_steps[PLACE_STEP_LIFT].pulses = lift;
        return sizeof s_tmpl_place / sizeof s_tmpl_place[0];
    }

    default:
        return 0;
    }
}

bool manip_start(uint8_t action, uint8_t param) {
    if (s_running) return false;
    const uint8_t n = build_steps(action, param);
    if (n == 0) return false;
    s_count = n;
    s_idx = 0;
    s_action = action;
    s_issued = false;
    s_step_fail = MANIP_RES_OK;
    s_running = true;
    Serial.printf("[P] %s(param=%u) 启动，%u 步\n",
                  manip_action_name(action), (unsigned)param, (unsigned)n);
    return true;
}

// 失败回安全态：best-effort 火控即发（不等到位），随后由上层决定重试。
// 臂离线时跳过臂动作（arm_move 自身也会拒绝并打印）。
static void recover_safe(void) {
    servo_set_deg(SERVO_GRIPPER, SERVO_GRIPPER_OPEN_DEG);   // 松爪防夹料硬拽
    arm_rot_set_deg(ARM_ROT_HOME_DEG);                      // 转回安全角（未校准则被拒）
    if (arm_is_present()) {
        arm_move(ARM_AXIS_EXTEND, ARM_EXTEND_HOME_PULSES, ARM_HOME_RPM);
        arm_move(ARM_AXIS_LIFT, ARM_LIFT_STOW_PULSES, ARM_HOME_RPM);
    }
    Serial.println("[P!] 序列失败，已发回安全态命令（best-effort）");
}

static void finish(uint8_t result) {
    s_running = false;
    Serial.printf("[P] %s → %s\n",
                  manip_action_name(s_action), manip_result_name(result));
    if (s_cb) s_cb(s_action, result);
}

static void fail_sequence(uint8_t result) {
    recover_safe();
    finish(result);
}

// 下发当前步命令。下发即失败（臂离线/TX 失败）记到 s_step_fail。
static void issue_step(const manip_step_t *st) {
    switch ((manip_step_type_t)st->type) {
    case MANIP_STEP_SERVO:
        // 臂端转臂舵机归属臂模块：必须走 arm_rot_set_deg（未校准一律拒绝，
        // 保证上电后该路舵机的第一个信号只能是 0x25 校准的回 0 信号）。
        if (!(st->servo == SERVO_ARM_ROTATE
              ? arm_rot_set_deg(st->angle_deg)
              : servo_set_deg((servo_id_t)st->servo, st->angle_deg))) {
            s_step_fail = MANIP_RES_INTERNAL;
        }
        break;
    case MANIP_STEP_LIFT:
    case MANIP_STEP_EXTEND: {
        const arm_axis_t ax = (st->type == MANIP_STEP_LIFT)
                              ? ARM_AXIS_LIFT : ARM_AXIS_EXTEND;
        if (!arm_is_present() || !arm_move(ax, st->pulses, ARM_MOVE_RPM)) {
            s_step_fail = MANIP_RES_ARM_ERR;
            Serial.printf("[P!] %s 第 %u 步臂命令失败（offline/TX）\n",
                          manip_action_name(s_action), (unsigned)s_idx + 1);
        }
        break;
    }
    case MANIP_STEP_WAIT:
        break;   // 纯延时，无命令
    }
}

void manip_tick(void) {
    if (!s_running || s_idx >= s_count) return;
    manip_step_t *st = &s_steps[s_idx];

    if (!s_issued) {
        s_issued = true;
        s_step_fail = MANIP_RES_OK;
        s_step_start_ms = millis();
        s_deadline_ms = s_step_start_ms + st->timeout_ms;
        issue_step(st);
    }

    if (s_step_fail != MANIP_RES_OK) {
        fail_sequence(s_step_fail);
        return;
    }

    bool done = false;
    switch ((manip_step_type_t)st->type) {
    case MANIP_STEP_SERVO:
        done = !servo_busy((servo_id_t)st->servo);
        break;
    case MANIP_STEP_LIFT:
        if (arm_axis_failed(ARM_AXIS_LIFT)) { fail_sequence(MANIP_RES_ARM_ERR); return; }
        done = !arm_axis_busy(ARM_AXIS_LIFT);
        break;
    case MANIP_STEP_EXTEND:
        if (arm_axis_failed(ARM_AXIS_EXTEND)) { fail_sequence(MANIP_RES_ARM_ERR); return; }
        done = !arm_axis_busy(ARM_AXIS_EXTEND);
        break;
    case MANIP_STEP_WAIT:
        done = (int32_t)(millis() - s_step_start_ms) >= (int32_t)st->timeout_ms;
        break;
    }

    if (done) {
        s_idx++;
        s_issued = false;
        if (s_idx >= s_count) finish(MANIP_RES_OK);
        return;
    }

    if ((int32_t)(millis() - s_deadline_ms) >= 0) {
        Serial.printf("[P!] %s 第 %u 步超时（>%ums 未到位）\n",
                      manip_action_name(s_action), (unsigned)s_idx + 1,
                      (unsigned)st->timeout_ms);
        fail_sequence(MANIP_RES_TIMEOUT);
    }
}

void manip_abort_freeze(void) {
    if (!s_running) return;
    s_running = false;   // 冻结：不再推进、不回报（设计 §三 0x02 STOP 语义）
    Serial.printf("[P] %s 被 STOP 冻结（无 0x29 回报）\n",
                  manip_action_name(s_action));
}

const char *manip_action_name(uint8_t action) {
    switch ((manip_action_t)action) {
    case MANIP_ACT_PICK_TURNTABLE: return "PICK_TURNTABLE";
    case MANIP_ACT_PLACE_RING:     return "PLACE_RING";
    case MANIP_ACT_STACK:          return "STACK";
    case MANIP_ACT_STOW:           return "STOW";
    case MANIP_ACT_HOME:           return "HOME";
    default:                       return "?";
    }
}

const char *manip_result_name(uint8_t result) {
    switch ((manip_result_t)result) {
    case MANIP_RES_OK:        return "OK";
    case MANIP_RES_TIMEOUT:   return "TIMEOUT";
    case MANIP_RES_ARM_ERR:   return "ARM_ERR";
    case MANIP_RES_BAD_PARAM: return "BAD_PARAM";
    case MANIP_RES_INTERNAL:  return "INTERNAL";
    default:                  return "?";
    }
}
