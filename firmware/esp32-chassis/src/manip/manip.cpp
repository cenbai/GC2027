// ── 取放序列状态机实现（P3，docs/操纵子系统设计.md §二/§四）────────
//
// 非阻塞 tick 驱动：每步 = 下发命令（一次）→ 等到位/延时 → 推进。
// 等待完成/真实故障，不按累计时长中断；视觉暂停保留本步，STOP冻结。
// 舵机完整目标一次直写，等待估算到位；轴闭环完成由arm_axis_busy供给，
// 真实故障经arm_axis_failed报告。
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
    MANIP_STEP_SERVO  = 0,  // 舵机一次直写目标后等待估算到位
    MANIP_STEP_LIFT   = 1,  // 抬臂到绝对脉冲
    MANIP_STEP_EXTEND = 2,  // 伸缩到绝对脉冲
    MANIP_STEP_WAIT   = 3,  // 纯延时（夹爪稳定等）
    // 视觉对中并**记录**结果位姿（圆环位姿）。臂模块内部完成，本模块只
    // 读 arm_vis_status()，不参与任何一步计算（与 arm_vis_start 同款收口）。
    MANIP_STEP_VIS_CENTER = 4,
} manip_step_type_t;

// 视觉对中步的记录结果：对中 DONE 时抓下这一组位姿，供后续"原路返回"用。
// 为什么必须运行时记录、不能在宏里写死：环位姿是**每次对中算出来的**，
// 随物料/场地/初位姿变化，写死就没有意义。这也正是"返回圆环"不能用
// 固定常量的原因。
static float s_ring_psi_deg = 0.0f; // 保存完整命令角，不能读整度遥测用于回程
static int32_t s_ring_z_counts = 0;
static int32_t s_ring_d_counts = 0;
static bool    s_ring_pose_valid = false;


typedef struct {
    uint8_t  type;
    uint8_t  servo;       // SERVO 步的舵机 id（servo_id_t）
    float    angle_deg;   // SERVO 步目标角
    int32_t  pulses;      // LIFT/EXTEND 目标（绝对脉冲）
    uint16_t wait_ms;     // 仅WAIT步延时；其他步为0，不设截止时间
} manip_step_t;

#define ST_SERVO(id, deg)      { MANIP_STEP_SERVO,  (id), (deg), 0, 0 }
#define ST_LIFT(p)            { MANIP_STEP_LIFT,   0, 0.0f, (p), 0 }
#define ST_EXTEND(p)          { MANIP_STEP_EXTEND, 0, 0.0f, (p), 0 }
#define ST_WAIT(to)            { MANIP_STEP_WAIT,   0, 0.0f, 0, (to) }

// ── 动作模板（占位值，待实机标定；语义见 docs/操纵子系统设计.md）────
// STOW/HOME：收拢 = 松爪 → 缩回 → 转回 → 升顶。
// ⛔ HOME 与 STOW 的机械序列一致：零点重定**不在这里做**。
//    原因（2026-10-08 用户红线）：校准语义必须完整收敛在 arm 内、且只能影响自己那根轴，
//    绝不允许"构建一个步骤表"这种副作用去悄悄重置零点。零点的建立只有一条入口——
//    arm_soft_home（软接触顶到收拢极限后就地置零），单独下发、单独上报。
static const manip_step_t s_tmpl_stow[] = {
    ST_SERVO(SERVO_GRIPPER,    SERVO_GRIPPER_OPEN_DEG),
    ST_EXTEND(ARM_EXTEND_HOME_PULSES),
    ST_SERVO(SERVO_ARM_ROTATE, ARM_ROT_HOME_DEG),
    ST_LIFT(ARM_LIFT_STOW_PULSES),
};

// PICK_TURNTABLE(slot)：盘转槽位 → 转臂对准 → 预降 → 伸出 → 下探
// → 闭爪 → 稳定 → 提起 → 缩回 → 转回（持料运输姿态）。
static const manip_step_t s_tmpl_pick[] = {
    ST_SERVO(SERVO_TRAY, 0.0f /*槽位角运行时代入*/),
    ST_SERVO(SERVO_ARM_ROTATE, ARM_ROT_TURNTABLE_DEG),
    ST_LIFT(ARM_LIFT_PREPICK_PULSES),
    ST_EXTEND(ARM_EXTEND_PICK_PULSES),
    ST_LIFT(ARM_LIFT_PICK_PULSES),
    ST_SERVO(SERVO_GRIPPER, SERVO_GRIPPER_CLOSE_DEG),
    ST_WAIT(GRIP_SETTLE_MS),
    ST_LIFT(ARM_LIFT_CARRY_PULSES),
    ST_EXTEND(ARM_EXTEND_HOME_PULSES),
    ST_SERVO(SERVO_ARM_ROTATE, ARM_ROT_HOME_DEG),
};

// PLACE_RING / STACK(level)：转臂对准 → 伸出 → 降到放料高 → 松爪 →
// 稳定 → 升顶 → 缩回 → 转回（空臂收拢姿态）。
static const manip_step_t s_tmpl_place[] = {
    ST_SERVO(SERVO_ARM_ROTATE, ARM_ROT_RING_DEG),
    ST_EXTEND(ARM_EXTEND_PLACE_PULSES),
    ST_LIFT(0 /*放料高运行时代入*/),
    ST_SERVO(SERVO_GRIPPER, SERVO_GRIPPER_OPEN_DEG),
    ST_WAIT(GRIP_SETTLE_MS),
    ST_LIFT(ARM_LIFT_STOW_PULSES),
    ST_EXTEND(ARM_EXTEND_HOME_PULSES),
    ST_SERVO(SERVO_ARM_ROTATE, ARM_ROT_HOME_DEG),
};

#define PICK_STEP_TRAY_ANGLE 0   // s_tmpl_pick 中槽位角的步索引
#define PLACE_STEP_LIFT      2   // s_tmpl_place 中放料高的步索引

// PICK_ONBOARD：张爪→车载夹取位上方50mm→对中记录→抬回横移安全高度
// →恢复车载伸缩/转臂→下降夹取→闭爪稳定→抬回安全高度
// →恢复本轮环伸缩/完整命令角→下降放料→张爪稳定→在落点上升50mm。
// 横向转移先抬升完成；抓取后不再对中，避免带料遮挡相机重算落点。
static const manip_step_t s_tmpl_onboard[] = {
    ST_SERVO(SERVO_GRIPPER, SERVO_GRIPPER_OPEN_DEG), // 0
    ST_LIFT(ARM_ONBOARD_TRANSFER_PULSES),                // 1
    { MANIP_STEP_VIS_CENTER, 0, 0.0f, 0, 0 },           // 2
    ST_LIFT(ARM_ONBOARD_TRANSFER_PULSES),                // 3
    ST_EXTEND(ARM_ONBOARD_EXTEND_PULSES),                // 4
    ST_SERVO(SERVO_ARM_ROTATE, ARM_ONBOARD_PSI_DEG), // 5
    ST_LIFT(ARM_ONBOARD_LIFT_PULSES),                    // 6
    ST_SERVO(SERVO_GRIPPER, SERVO_GRIPPER_CLOSE_DEG),// 7
    ST_WAIT(GRIP_SETTLE_MS),                                                 // 8
    ST_LIFT(ARM_ONBOARD_TRANSFER_PULSES),                // 9
    ST_EXTEND(0 /*本轮环位*/),                           // 10
    ST_SERVO(SERVO_ARM_ROTATE, 0.0f /*本轮环角+高侧余量*/),// 11
    ST_SERVO(SERVO_ARM_ROTATE, 0.0f /*本轮完整环角*/),// 12
    ST_LIFT(0 /*本轮环位*/),                             // 13
    ST_SERVO(SERVO_GRIPPER, SERVO_GRIPPER_OPEN_DEG), // 14
    ST_WAIT(GRIP_SETTLE_MS),                                                 // 15
    ST_LIFT(0 /*本轮环位上方50mm*/),                      // 16
};
#define ONBOARD_STEP_REST_EXT 10
#define ONBOARD_STEP_PRELOAD_PSI 11
#define ONBOARD_STEP_REST_PSI 12
#define ONBOARD_STEP_REST_LIFT 13
#define ONBOARD_STEP_CLEAR_LIFT 16
static_assert(sizeof s_tmpl_onboard / sizeof s_tmpl_onboard[0] <= MANIP_MAX_STEPS,
              "PICK_ONBOARD exceeds step capacity");
static_assert(ARM_ONBOARD_TRANSFER_PULSES > ARM_LIFT_MIN_PULSES &&
              ARM_ONBOARD_TRANSFER_PULSES <= ARM_LIFT_PSI_GUARD_COUNTS,
              "PICK_ONBOARD transfer height violates lift limits");
// 站位角一旦被抬到软上限之上，模板第一步就会被 arm_rot_set_deg 拒绝 ⇒ 届时整个
// PLACE_RING/STACK 静默失败。放在编译期挡，不给运行时才发现的机会。
static_assert(ARM_ROT_RING_DEG <= ARM_ROT_SOFT_MAX_DEG,
              "ARM_ROT_RING_DEG exceeds ARM_ROT_SOFT_MAX_DEG");
static_assert(ARM_ROT_TURNTABLE_DEG <= ARM_ROT_SOFT_MAX_DEG &&
              ARM_ROT_HOME_DEG <= ARM_ROT_SOFT_MAX_DEG,
              "arm station angle exceeds ARM_ROT_SOFT_MAX_DEG");

// ── 状态机 ─────────────────────────────────────────────────
static manip_step_t s_steps[MANIP_MAX_STEPS];
static uint8_t  s_count = 0;
static uint8_t  s_idx = 0;
static uint8_t  s_action = 0;
static bool     s_running = false;
static bool     s_issued = false;      // 当前步命令是否已下发
static uint8_t  s_step_fail = MANIP_RES_OK;  // 步下发即失败（臂离线等）
static uint32_t s_step_start_ms = 0;
static bool     s_step_settled = false;   // 本步到位后是否已进入稳定窗
static uint32_t s_settle_ms = 0;          // 稳定窗起点

// 步与步之间的稳定间隔。取 150ms：远大于 arm_servo_tick 周期（ARM_SERVO_TICK_MS）
// 与主循环周期，足以让 arm 层的 servo_finish 清掉 active 标志。
#define MANIP_STEP_SETTLE_MS 150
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

    case MANIP_ACT_PICK_ONBOARD:
        // 每次启动都清记录：上一次的环位姿不能复用（物料/场地会变），
        // 且必须在第 1 步对中 DONE 时被重新写入，否则回程步拿到脏值。
        s_ring_pose_valid = false;
        memcpy(s_steps, s_tmpl_onboard, sizeof s_tmpl_onboard);
        return sizeof s_tmpl_onboard / sizeof s_tmpl_onboard[0];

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
    s_step_settled = false;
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
    if (s_action == MANIP_ACT_PICK_ONBOARD) {
        // 带料/低位失败不盲目松爪或横摆：保留夹爪目标，只停轴和视觉。
        arm_vis_abort();
        arm_stop_all();
        Serial.println("[P!] PICK_ONBOARD 失败：停止，保留夹爪与转臂目标，等待人工处理");
    } else {
        recover_safe();
    }
    finish(result);
}

// 下发当前步命令。下发即失败（臂离线/TX 失败）记到 s_step_fail。
static void issue_step(const manip_step_t *st) {
    if (s_action == MANIP_ACT_PICK_ONBOARD && s_idx > 2 && !s_ring_pose_valid) {
        s_step_fail = MANIP_RES_INTERNAL; return;
    }
    Serial.printf("[P] %s 步%u/%u type=%u psi=%.3f pos=%ld\n",
                  manip_action_name(s_action), (unsigned)s_idx + 1, (unsigned)s_count,
                  (unsigned)st->type, (double)st->angle_deg, (long)st->pulses);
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
    case MANIP_STEP_VIS_CENTER:
        // 对中由 arm 模块的视觉状态机跑，本模块只启动 + 轮询状态。
        if (!arm_vis_start(ARM_VIS_PSI_USE_TARGET)) {
            s_step_fail = MANIP_RES_ARM_ERR;
            Serial.println("[P!] PICK_ONBOARD 第 1 步：视觉对中启动被拒（未校准/离线/轴忙）");
        }
        break;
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
        issue_step(st);
    }

    if (s_step_fail != MANIP_RES_OK) {
        fail_sequence(s_step_fail);
        return;
    }

    bool done = false;
    switch ((manip_step_type_t)st->type) {
    case MANIP_STEP_VIS_CENTER: {
        const arm_vis_status_t *vs = arm_vis_status();
        const uint8_t stt = vs ? vs->state : ARM_VIS_IDLE;
        if (stt == ARM_VIS_FAIL) {
            Serial.printf("[P!] PICK_ONBOARD 视觉对中失败 reason=%u\n",
                          vs ? (unsigned)vs->reason : 0);
            fail_sequence(MANIP_RES_ARM_ERR);
            return;
        }
        if (stt == ARM_VIS_DONE && !s_ring_pose_valid) {
            // 仅首次DONE锁存；150ms步间等待期间不重复记录/打印，避免日志风暴。
            // 两轴为编码器回读，转臂为完整精度命令角（不是机械实测角）。
            s_ring_psi_deg  = arm_rot_command_deg();
            s_ring_z_counts = vs->z_counts;
            s_ring_d_counts = vs->d_counts;
            const int32_t clear_z = s_ring_z_counts - ARM_ONBOARD_CLEARANCE_COUNTS;
            const float preload_psi = s_ring_psi_deg +
                (ARM_VIS_PSI_PRESET_DEG - ARM_VIS_PSI_TARGET_DEG);
            if (s_ring_psi_deg < ARM_LIFT_PSI_GUARD_DEG || s_ring_psi_deg > ARM_ROT_SOFT_MAX_DEG || preload_psi > ARM_ROT_SOFT_MAX_DEG ||
                s_ring_z_counts < ARM_ONBOARD_TRANSFER_PULSES || s_ring_z_counts > ARM_LIFT_MAX_PULSES ||
                s_ring_d_counts < ARM_EXTEND_MIN_PULSES || s_ring_d_counts > ARM_EXTEND_MAX_PULSES ||
                clear_z < ARM_ONBOARD_TRANSFER_PULSES ||
                arm_axis_busy(ARM_AXIS_LIFT) || arm_axis_busy(ARM_AXIS_EXTEND) ||
                arm_axis_failed(ARM_AXIS_LIFT) || arm_axis_failed(ARM_AXIS_EXTEND)) {
                Serial.println("[P!] PICK_ONBOARD 落点无效，拒绝继续夹取");
                fail_sequence(MANIP_RES_ARM_ERR); return;
            }
            s_ring_pose_valid = true;
            s_steps[ONBOARD_STEP_CLEAR_LIFT].pulses = clear_z;
            s_steps[ONBOARD_STEP_PRELOAD_PSI].angle_deg = preload_psi;
            s_steps[ONBOARD_STEP_REST_PSI].angle_deg = (float)s_ring_psi_deg;
            s_steps[ONBOARD_STEP_REST_EXT].pulses    = s_ring_d_counts;
            s_steps[ONBOARD_STEP_REST_LIFT].pulses   = s_ring_z_counts;
            Serial.printf("[P] 记录环位姿 psi=%.2f z=%ld d=%ld\n",
                          (double)s_ring_psi_deg, (long)s_ring_z_counts,
                          (long)s_ring_d_counts);
        }
        done = stt == ARM_VIS_DONE && s_ring_pose_valid;
        break;
    }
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
        done = (uint32_t)(millis() - s_step_start_ms) >= st->wait_ms;
        break;
    }

    // 到位后先过一道稳定窗再推进下一步。
    // ⚠ 为什么必须要有：arm_move 的 "在动" 与 manip 判到的 "到位" 不是同一拍看
    //   到的（manip_tick 与 arm_servo_tick 同在主循环，先后顺序决定可见性）。
    //   当相邻两步目标非常接近时（实测第 3 步 55893 → 第 4 步回程 55504，只差
    //   389 counts ≈ 0.7mm），第 3 步几乎不产生位移就判到位，第 4 步立刻下发就
    //   撞上 "EXT 速度闭环进行中，新命令拒绝" ⇒ 序列假失败。
    //   有了这个窗口，arm 层的 servo_finish 一定已经跑完、active 已清。
    if (done) {
        if (!s_step_settled) {
            s_step_settled = true;
            s_settle_ms = millis();
            return;
        }
        if ((int32_t)(millis() - s_settle_ms) < MANIP_STEP_SETTLE_MS) return;
        s_step_settled = false;
        s_idx++;
        s_issued = false;
        if (s_idx >= s_count) finish(MANIP_RES_OK);
        return;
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
    case MANIP_ACT_PICK_ONBOARD:   return "PICK_ONBOARD";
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
