// ── task：原子动作编排（0x20 路径）＋ 逐槽取料参数唯一来源 ─────────────────
// 职责：把"取到料—搬过去—放下来"编排成固定步表并逐步下发/核对；维护三环批量定位的
//       交付结果；提供逐槽取料参数（槽号 → 转臂命令角 / 伸缩收回读数）。
// 单位：对外只用 mm 与度（arm_pose_t 口径）；config/manip.h 的计数宏在展开步表时
//       一次性换算成 mm，之后全程物理量。
// 依赖：ctrl（唯一运动入口）、getring（定位结果）、effector（夹爪/物料盘任务动作）、
//       chain（链式取放）。
// 禁止：直接调 device / 舵机 / CAN；不得用像素或 bearing 重算位姿；不得做安全判定。
//
// 推进模型：task_start() 只建步表并置运行态；task_tick() 由 arm 门面的阻塞等待循环
//   逐拍调用（一个动作 = 一次启动 + 一次阻塞等待；命令任务串行 ⇒ 天然互斥）。

#include "manip/arm/task/task.h"

#include <Arduino.h>
#include "link/usb_tx.h"
#include <string.h>

#include "chassis_config.h"             // 全部 ARM_* / SERVO_* 宏
#include "manip/arm/ctrl/ctrl.h"        // 唯一运动入口
#include "manip/arm/task/effector.h"    // 夹爪与物料盘任务动作
#include "manip/arm/getring/getring.h"  // 定位结果（环位姿的唯一来源）
#include "manip/arm/task/chain.h"       // 链式取放（三环：定位→取料→放料）

// ── 步定义 ─────────────────────────────────────────────────────────
typedef enum {
    TASK_STEP_SERVO  = 0,  // 舵机直写目标角
    TASK_STEP_LIFT   = 1,  // 升降到绝对下降深度（mm）
    TASK_STEP_EXTEND = 2,  // 伸缩到绝对收回读数（mm）
    TASK_STEP_WAIT   = 3,  // 纯等待（ms）；只用于夹爪动作后的料落稳
    TASK_STEP_ALIGN  = 4,  // 启动定位/对中，并把交付的已验证位姿记成本轮环位姿
} task_step_type_t;

// 对中步记录的本轮环位姿：回程步按它原路返回。
// 必须运行时记录：环位姿由视觉定位算出，随摆位/物料变化，不能写成常量；
// 用完整命令角（不是整度回读），回程才能回到同一个命令角。
static float s_ring_psi_deg = 0.0f;
static float s_ring_lower_mm = 0.0f;
static float s_ring_retract_mm = 0.0f;
static bool  s_ring_pose_valid = false;

typedef struct {
    uint8_t  type;       // task_step_type_t
    uint8_t  servo;      // SERVO 步的舵机 id（arm_servo_id_t）
    float    angle_deg;  // SERVO 步目标角（度）
    float    pos_mm;     // LIFT/EXTEND 目标绝对位置（mm；零点语义同 arm_pose_t）
    uint16_t wait_ms;    // WAIT 步等待时长（ms）；其它步忽略
} task_step_t;

// 模板目标值全部来自 config/manip.h（计数宏是标定真值），进模板时一次性换算成 mm。
#define ST_SERVO(id, angle)  { TASK_STEP_SERVO,  (id), (angle), 0.0f, 0 }
#define ST_LIFT(pulses)      { TASK_STEP_LIFT,   0, 0.0f, (float)(pulses) / ARM_LIFT_COUNTS_PER_MM, 0 }
#define ST_EXTEND(pulses)    { TASK_STEP_EXTEND, 0, 0.0f, (float)(pulses) / ARM_EXTEND_COUNTS_PER_MM, 0 }
#define ST_WAIT(wait_ms)     { TASK_STEP_WAIT,   0, 0.0f, 0.0f, (wait_ms) }
#define ST_ALIGN             { TASK_STEP_ALIGN,  0, 0.0f, 0.0f, 0 }

// STOW / HOME：松爪 → 缩回 → 转回 → 升顶。HOME 与 STOW 的机械序列一致。
// 零点重定不在这里做：建步表不得有副作用，零点只能由 device 的软接触回零单独建立。
static const task_step_t s_tmpl_stow[] = {
    ST_SERVO(ARM_SERVO_GRIPPER,    SERVO_GRIPPER_OPEN_DEG),
    ST_EXTEND(ARM_EXTEND_HOME_PULSES),
    ST_SERVO(ARM_SERVO_ROTATE, ARM_ROT_HOME_DEG),
    ST_LIFT(ARM_LIFT_STOW_PULSES),
};

// PICK_TURNTABLE(slot)：物料盘转槽角 → 降到转臂安全高度 → 转臂对准 → 伸出
// → 夹爪收到 50° → 降到抓取高度 → 闭爪 → 落稳 → 提到收拢高度（持料运输姿态）。
// 机械前提：45mm 让夹爪在物料上方、转臂扫过打不到料；50° 开度避免 90° 伸进
// 物料盘打倒相邻物料；2mm 收拢让持料运输不碰壁、不碰其它料。
static const task_step_t s_tmpl_pick[] = {
    ST_SERVO(ARM_SERVO_TRAY, 0.0f /*槽位角运行时代入*/),
    ST_LIFT(ARM_LIFT_TURNTABLE_SAFE_PULSES),
    ST_SERVO(ARM_SERVO_ROTATE, ARM_ROT_TURNTABLE_DEG),
    ST_EXTEND(ARM_EXTEND_PICK_PULSES),
    ST_SERVO(ARM_SERVO_GRIPPER, SERVO_GRIPPER_APPROACH_DEG),
    ST_LIFT(ARM_LIFT_PICK_PULSES),
    ST_SERVO(ARM_SERVO_GRIPPER, SERVO_GRIPPER_CLOSE_DEG),
    ST_WAIT(GRIP_SETTLE_MS),
    ST_LIFT(ARM_LIFT_CARRY_PULSES),
};

// PLACE_RING / STACK(level)：转臂对准 → 伸出 → 降到放料深（PLACE 用环基深，
// STACK 按层加）→ 张爪 → 落稳 → 升顶 → 缩回 → 转回（空臂收拢姿态）。
static const task_step_t s_tmpl_place[] = {
    ST_SERVO(ARM_SERVO_ROTATE, ARM_ROT_RING_DEG),
    ST_EXTEND(ARM_EXTEND_PLACE_PULSES),
    ST_LIFT(0 /*放料深运行时代入*/),
    ST_SERVO(ARM_SERVO_GRIPPER, SERVO_GRIPPER_OPEN_DEG),
    ST_WAIT(GRIP_SETTLE_MS),
    ST_LIFT(ARM_LIFT_STOW_PULSES),
    ST_EXTEND(ARM_EXTEND_HOME_PULSES),
    ST_SERVO(ARM_SERVO_ROTATE, ARM_ROT_HOME_DEG),
};

// PICK_ONBOARD：张爪 → 车载夹取位上方 50mm → 对中并记录环位姿 → 抬回横移安全深度
// → 车载伸缩/转臂 → 降到车载夹取深 → 闭爪 → 落稳 → 抬回安全深度
// → 本轮环伸缩/完整命令角 → 降到环落点 → 张爪 → 落稳 → 在落点上方抬离。
// 横向转移先抬升完成；抓取后不再对中（带料会遮挡相机，重算落点会漂）。
static const task_step_t s_tmpl_onboard[] = {
    ST_SERVO(ARM_SERVO_GRIPPER, SERVO_GRIPPER_OPEN_DEG), // 0
    ST_LIFT(ARM_ONBOARD_TRANSFER_PULSES),                // 1
    ST_ALIGN,                                            // 2
    ST_LIFT(ARM_ONBOARD_TRANSFER_PULSES),                // 3
    ST_EXTEND(ARM_ONBOARD_EXTEND_PULSES),                // 4
    ST_SERVO(ARM_SERVO_ROTATE, ARM_ONBOARD_PSI_DEG),     // 5
    ST_LIFT(ARM_ONBOARD_LIFT_PULSES),                    // 6
    ST_SERVO(ARM_SERVO_GRIPPER, SERVO_GRIPPER_CLOSE_DEG),// 7
    ST_WAIT(GRIP_SETTLE_MS),                             // 8
    ST_LIFT(ARM_ONBOARD_TRANSFER_PULSES),                // 9
    ST_EXTEND(0 /*本轮环伸缩*/),                         // 10
    ST_SERVO(ARM_SERVO_ROTATE, 0.0f /*本轮环角+高侧余量*/),// 11
    ST_SERVO(ARM_SERVO_ROTATE, 0.0f /*本轮完整环角*/),   // 12
    ST_LIFT(0 /*本轮环落点*/),                           // 13
    ST_SERVO(ARM_SERVO_GRIPPER, SERVO_GRIPPER_OPEN_DEG), // 14
    ST_WAIT(GRIP_SETTLE_MS),                             // 15
    ST_LIFT(0 /*本轮落点上方抬离*/),                     // 16
};

// ── 原料区电动转盘取料（action=9）：与环/车载盘作业不同的一套位姿 ──────────
// 目标面 = 场上转盘面（命题只给"总高度 80-100mm"区间），抓取深度必须实机实测。
// 步序：抬到转盘上位（避免转臂扫到盘沿）→ 转到抓取角 → 伸到抓取读数 → 张爪
//      → 降到抓取深度 → 闭爪 → 落稳 → 抬到持料高度。
// 与 s_tmpl_pick 的区别：不转车载料盘（第 0 步那个 ST_SERVO(TRAY) 是车载盘专属），
// 抓取深度也不同。参数全部来自 ARM_RAW_*（未标定时为哨兵值，见下方 static_assert）。
static const task_step_t s_tmpl_raw_turn[] = {
    ST_LIFT(ARM_RAW_LIFT_SAFE_PULSES),    // 0 抬到转盘上方安全深度
    ST_SERVO(ARM_SERVO_ROTATE, ARM_RAW_ROT_PICK_DEG),  // 1 转到抓取角
    ST_EXTEND(ARM_RAW_EXTEND_PICK_PULSES),             // 2 伸到抓取读数
    ST_SERVO(ARM_SERVO_GRIPPER, SERVO_GRIPPER_APPROACH_DEG), // 3 张爪到位
    ST_LIFT(ARM_RAW_LIFT_PICK_PULSES),    // 4 降到转盘面上的抓取深度
    ST_SERVO(ARM_SERVO_GRIPPER, SERVO_GRIPPER_CLOSE_DEG),    // 5 闭爪
    ST_WAIT(GRIP_SETTLE_MS),              // 6 料落稳
    ST_LIFT(ARM_LIFT_CARRY_PULSES),       // 7 抬到持料高度（不夹着料跑，只是离面）
};

// ── 把手上这 1 件放到车载物料盘槽位（action=10）──────────────────────────
// 步序：抬到横移安全深度 → 转到放料角 → 伸到放料读数 → 降到放料深度
//      → 张爪 → 落稳 → 抬离 → 缩回 → 转回收拢角。
// 与 s_tmpl_place 的区别：落点是车载料盘（有槽位角）而不是场地环；深度/读数来自
// ARM_RAW_*（未标定时为哨兵值）。槽位角由 build_steps 运行时代入第 0 步以外不使用——
// 料盘槽位角在 PICK 侧才转，放料这一侧直接转到放料角。
static const task_step_t s_tmpl_place_tray[] = {
    ST_LIFT(ARM_RAW_LIFT_SAFE_PULSES),    // 0 抬到横移安全深度
    ST_SERVO(ARM_SERVO_ROTATE, ARM_RAW_ROT_PLACE_DEG), // 1 转到放料角
    ST_EXTEND(ARM_RAW_EXTEND_PLACE_PULSES),            // 2 伸到放料读数
    ST_LIFT(ARM_RAW_LIFT_PLACE_PULSES),   // 3 降到放料深度
    ST_SERVO(ARM_SERVO_GRIPPER, SERVO_GRIPPER_OPEN_DEG), // 4 张爪放料
    ST_WAIT(GRIP_SETTLE_MS),              // 5 料落稳
    ST_LIFT(ARM_RAW_LIFT_SAFE_PULSES),    // 6 抬离
    ST_EXTEND(ARM_EXTEND_HOME_PULSES),    // 7 缩回
    ST_SERVO(ARM_SERVO_ROTATE, ARM_ROT_HOME_DEG), // 8 转回收拢角
};

// 步索引必须与模板下标一一对应；下面的静态断言锁定"索引 < 模板行数"，
// 改模板时编译期就能发现错位（错一位就是静默改错参数）。
#define PICK_STEP_TRAY_ANGLE     0
#define PICK_STEP_ROTATE         2
#define PICK_STEP_EXTEND         3
#define PLACE_STEP_LIFT          2
#define ONBOARD_STEP_ALIGN       2
#define ONBOARD_STEP_REST_EXT    10
#define ONBOARD_STEP_PRELOAD_PSI 11
#define ONBOARD_STEP_REST_PSI    12
#define ONBOARD_STEP_REST_LIFT   13
#define ONBOARD_STEP_CLEAR_LIFT  16

static_assert(PICK_STEP_TRAY_ANGLE < (sizeof s_tmpl_pick / sizeof s_tmpl_pick[0]),
              "PICK_STEP 索引超出 s_tmpl_pick");
static_assert(PICK_STEP_ROTATE < (sizeof s_tmpl_pick / sizeof s_tmpl_pick[0]),
              "PICK_STEP 索引超出 s_tmpl_pick");
static_assert(PICK_STEP_EXTEND < (sizeof s_tmpl_pick / sizeof s_tmpl_pick[0]),
              "PICK_STEP 索引超出 s_tmpl_pick");
static_assert(PLACE_STEP_LIFT < (sizeof s_tmpl_place / sizeof s_tmpl_place[0]),
              "PLACE_STEP_LIFT 索引超出 s_tmpl_place");
static_assert(ONBOARD_STEP_ALIGN < (sizeof s_tmpl_onboard / sizeof s_tmpl_onboard[0]),
              "ONBOARD_STEP 索引超出 s_tmpl_onboard");
static_assert(ONBOARD_STEP_REST_EXT < (sizeof s_tmpl_onboard / sizeof s_tmpl_onboard[0]),
              "ONBOARD_STEP 索引超出 s_tmpl_onboard");
static_assert(ONBOARD_STEP_PRELOAD_PSI < (sizeof s_tmpl_onboard / sizeof s_tmpl_onboard[0]),
              "ONBOARD_STEP 索引超出 s_tmpl_onboard");
static_assert(ONBOARD_STEP_REST_PSI < (sizeof s_tmpl_onboard / sizeof s_tmpl_onboard[0]),
              "ONBOARD_STEP 索引超出 s_tmpl_onboard");
static_assert(ONBOARD_STEP_REST_LIFT < (sizeof s_tmpl_onboard / sizeof s_tmpl_onboard[0]),
              "ONBOARD_STEP 索引超出 s_tmpl_onboard");
static_assert(ONBOARD_STEP_CLEAR_LIFT < (sizeof s_tmpl_onboard / sizeof s_tmpl_onboard[0]),
              "ONBOARD_STEP 索引超出 s_tmpl_onboard");

static_assert(sizeof s_tmpl_stow / sizeof s_tmpl_stow[0] <= MANIP_MAX_STEPS,
              "STOW 步数超出 MANIP_MAX_STEPS");
static_assert(sizeof s_tmpl_pick / sizeof s_tmpl_pick[0] <= MANIP_MAX_STEPS,
              "PICK_TURNTABLE 步数超出 MANIP_MAX_STEPS");
static_assert(sizeof s_tmpl_place / sizeof s_tmpl_place[0] <= MANIP_MAX_STEPS,
              "PLACE_RING/STACK 步数超出 MANIP_MAX_STEPS");
static_assert(sizeof s_tmpl_onboard / sizeof s_tmpl_onboard[0] <= MANIP_MAX_STEPS,
              "PICK_ONBOARD 步数超出 MANIP_MAX_STEPS");
// PICK_ONBOARD 的横向转移深度必须高于 ψ-guard 的深下降门，否则第一步抬升就被 device 拒绝。
static_assert(ARM_ONBOARD_TRANSFER_PULSES > ARM_LIFT_MIN_PULSES &&
              ARM_ONBOARD_TRANSFER_PULSES <= ARM_LIFT_PSI_GUARD_COUNTS,
              "PICK_ONBOARD transfer depth violates lift limits");
// ── 原料区转盘取料：未标定就不许编译进可用动作 ─────────────────────────
// 断言只在总开关 ARM_RAW_PICK_ENABLE=1（准备启用该动作）时参与编译：
// 默认 0 ⇒ 动作 9/10 在 task_start 处直接拒绝启动，构建保持绿色；
// 置 1 后若参数还是哨兵值，编译期立刻报错 ⇒ 不可能"带着猜的数上电乱动"。
#if ARM_RAW_PICK_ENABLE
static_assert(ARM_RAW_LIFT_PICK_PULSES   != ARM_RAW_POSE_UNCALIBRATED,
              "ARM_RAW_LIFT_PICK_PULSES 未标定：转盘面抓取深度必须实机实测后填入 config/manip.h");
static_assert(ARM_RAW_EXTEND_PICK_PULSES != ARM_RAW_POSE_UNCALIBRATED,
              "ARM_RAW_EXTEND_PICK_PULSES 未标定：转盘抓取伸缩读数必须实机实测后填入");
static_assert(ARM_RAW_LIFT_PLACE_PULSES  != ARM_RAW_POSE_UNCALIBRATED,
              "ARM_RAW_LIFT_PLACE_PULSES 未标定：装车盘放料深度必须实机实测后填入");
static_assert(ARM_RAW_EXTEND_PLACE_PULSES!= ARM_RAW_POSE_UNCALIBRATED,
              "ARM_RAW_EXTEND_PLACE_PULSES 未标定：装车盘放料伸缩读数必须实机实测后填入");
static_assert(ARM_RAW_LIFT_SAFE_PULSES   != ARM_RAW_POSE_UNCALIBRATED,
              "ARM_RAW_LIFT_SAFE_PULSES 未标定：转盘上方安全深度必须实机实测后填入");
#endif // ARM_RAW_PICK_ENABLE

// 模板里的站位角必须在转臂软件上限内，否则整个动作在第一步就被 ctrl 拒绝。
static_assert(ARM_ROT_RING_DEG <= ARM_ROT_SOFT_MAX_DEG,
              "ARM_ROT_RING_DEG exceeds ARM_ROT_SOFT_MAX_DEG");
static_assert(ARM_ROT_TURNTABLE_DEG <= ARM_ROT_SOFT_MAX_DEG &&
              ARM_ROT_HOME_DEG <= ARM_ROT_SOFT_MAX_DEG,
              "arm station angle exceeds ARM_ROT_SOFT_MAX_DEG");

// ── 逐槽取料参数（唯一来源）─────────────────────────────────────────
// 三槽运动序列相同，只有转臂角与伸缩读数不同（现场示教值，宏在 config/manip.h）。
// 输出物理量（度 / mm）：chain 与 task 共用同一份取料位姿，且调用方不接触编码器计数。
static bool pick_slot_params(uint8_t slot, float *rotate_deg, float *retract_mm) {
    int32_t retract_pulses = 0;
    switch (slot) {
    case 1: *rotate_deg = ARM_ROT_TURNTABLE_SLOT1_DEG; retract_pulses = ARM_EXTEND_PICK_SLOT1_PULSES; break;
    case 2: *rotate_deg = ARM_ROT_TURNTABLE_SLOT2_DEG; retract_pulses = ARM_EXTEND_PICK_SLOT2_PULSES; break;
    case 3: *rotate_deg = ARM_ROT_TURNTABLE_SLOT3_DEG; retract_pulses = ARM_EXTEND_PICK_SLOT3_PULSES; break;
    default: return false;
    }
    *retract_mm = (float)retract_pulses / ARM_EXTEND_COUNTS_PER_MM;
    return true;
}

bool task_pick_slot_params(uint8_t slot, float *rotate_deg, float *retract_mm) {
    if (!rotate_deg || !retract_mm) return false;
    return pick_slot_params(slot, rotate_deg, retract_mm);
}

// 槽号 → 物料盘槽位角：唯一来源是 effector 的槽位表（槽位角在 device 内部）。
bool task_pick_slot_tray_deg(uint8_t slot, float *tray_deg) {
    if (slot < 1 || slot > ARM_TRAY_SLOT_COUNT || !tray_deg) return false;
    const float deg = effector_tray_slot_deg(slot);
    if (deg < 0.0f) return false;
    *tray_deg = deg;
    return true;
}

// ── 运行时状态 ────────────────────────────────────────────────────
static task_step_t s_steps[MANIP_MAX_STEPS];
static uint8_t  s_count = 0;
static uint8_t  s_idx = 0;
static uint8_t  s_action = 0;
static uint8_t  s_locate_count = 0;                  // action=8：已交付环数
static arm_ring_pose_result_t s_locate_results[3];   // 按交付顺序（环3/环2/环1）
static uint8_t  s_requested_ring_no = 0;
static bool     s_running = false;
static bool     s_issued = false;                    // 当前步命令是否已下发
static uint8_t  s_step_fail = TASK_RES_OK;           // 步下发即失败（离线/被拒）
static uint32_t s_step_start_ms = 0;                 // 当前步下发时刻（WAIT 用）
static task_result_cb_t s_cb = NULL;

void task_set_result_cb(task_result_cb_t cb) { s_cb = cb; }

bool task_init(void) {
    s_running = false;
    s_idx = 0;
    s_count = 0;
    s_issued = false;
    s_step_fail = TASK_RES_OK;
    s_ring_pose_valid = false;
    return true;
}

bool task_busy(void) { return s_running || chain_busy(); }

uint8_t task_locate_ring_count(void) { return s_locate_count; }

bool task_locate_ring_get(uint8_t idx, arm_pose_t *pose, uint8_t *ring_no) {
    if (idx >= s_locate_count) return false;
    const arm_ring_pose_result_t &r = s_locate_results[idx];
    if (!r.pose_valid || !r.verified) return false;
    if (pose) *pose = r.pose;
    if (ring_no) *ring_no = r.ring_no;
    return true;
}

// 展开动作模板到 s_steps。返回步数；0 = 动作/参数非法。
// 只构建步骤表，不产生任何副作用（尤其不得置零：零点只由 device 软接触回零建立）。
static uint8_t build_steps(uint8_t action, uint8_t param) {
    switch ((task_action_t)action) {
    case TASK_ACTION_STOW:
    case TASK_ACTION_HOME:
        memcpy(s_steps, s_tmpl_stow, sizeof s_tmpl_stow);
        return sizeof s_tmpl_stow / sizeof s_tmpl_stow[0];

    case TASK_ACTION_PICK_TURNTABLE: {
        if (param < 1 || param > ARM_TRAY_SLOT_COUNT) return 0;
        const float slot_deg = effector_tray_slot_deg(param);
        if (slot_deg < 0.0f) return 0;
        float rotate_deg = 0.0f;
        float retract_mm = 0.0f;
        if (!pick_slot_params(param, &rotate_deg, &retract_mm)) return 0;
        memcpy(s_steps, s_tmpl_pick, sizeof s_tmpl_pick);
        s_steps[PICK_STEP_TRAY_ANGLE].angle_deg = slot_deg;
        s_steps[PICK_STEP_ROTATE].angle_deg = rotate_deg;
        s_steps[PICK_STEP_EXTEND].pos_mm = retract_mm;
        return sizeof s_tmpl_pick / sizeof s_tmpl_pick[0];
    }

    case TASK_ACTION_PICK_ONBOARD:
        if (param > 3) return 0;  // 0=任一环，1..3=指定编号
        // 每次启动都清记录：上一次的环位姿不能复用（物料/场地会变），
        // 且必须在对中步完成时被重新写入，否则回程步拿到脏值。
        s_ring_pose_valid = false;
        memcpy(s_steps, s_tmpl_onboard, sizeof s_tmpl_onboard);
        return sizeof s_tmpl_onboard / sizeof s_tmpl_onboard[0];

    case TASK_ACTION_PLACE_RING:
        memcpy(s_steps, s_tmpl_place, sizeof s_tmpl_place);
        s_steps[PLACE_STEP_LIFT].pos_mm = ARM_LIFT_RING_BASE_PULSES / ARM_LIFT_COUNTS_PER_MM;
        return sizeof s_tmpl_place / sizeof s_tmpl_place[0];

    case TASK_ACTION_STACK: {
        if (param < 1 || param > 3) return 0;
        // 放料深 = 环基深 + (层-1)×层增量（两宏都可为负，方向由标定决定）。
        int32_t lift_pulses = ARM_LIFT_RING_BASE_PULSES
                            + (int32_t)(param - 1) * ARM_LIFT_STACK_STEP_PULSES;
        if (lift_pulses < ARM_LIFT_MIN_PULSES) lift_pulses = ARM_LIFT_MIN_PULSES;
        if (lift_pulses > ARM_LIFT_MAX_PULSES) lift_pulses = ARM_LIFT_MAX_PULSES;
        memcpy(s_steps, s_tmpl_place, sizeof s_tmpl_place);
        s_steps[PLACE_STEP_LIFT].pos_mm = (float)lift_pulses / ARM_LIFT_COUNTS_PER_MM;
        return sizeof s_tmpl_place / sizeof s_tmpl_place[0];
    }

    case TASK_ACTION_PICK_RAW_TURN: {
        // 场上原料区转盘取 1 件。param = 工位 1..3（三工位的转臂角不同，
        // 抓取深度同为转盘面高度 ⇒ 逐工位只差转臂角与伸缩读数）。
        if (param < 1 || param > 3) return 0;
        if (!ARM_RAW_PICK_ENABLE) return 0;   // 未标定：拒绝启动（不是错误码，直接不建表）
        memcpy(s_steps, s_tmpl_raw_turn, sizeof s_tmpl_raw_turn);
        return sizeof s_tmpl_raw_turn / sizeof s_tmpl_raw_turn[0];
    }

    case TASK_ACTION_PLACE_ON_TRAY: {
        // 把手上这件料放到车载物料盘槽位 param=1..3。
        if (param < 1 || param > ARM_TRAY_SLOT_COUNT) return 0;
        if (!ARM_RAW_PICK_ENABLE) return 0;
        memcpy(s_steps, s_tmpl_place_tray, sizeof s_tmpl_place_tray);
        return sizeof s_tmpl_place_tray / sizeof s_tmpl_place_tray[0];
    }

    default:
        return 0;
    }
}

bool task_start(uint8_t action, uint8_t param) {
    // 拒绝原因逐条打印：静默 false 会让上层无法区分"正忙 / 定位链没清 / 参数非法"。
    if (s_running) {
        LOG.printf("[P!] %s 启动被拒：上一序列还在跑\n", task_action_name(action));
        return false;
    }
    if (getring_busy()) {
        LOG.printf("[P!] %s 启动被拒：定位链仍在跑（未清干净）\n",
                   task_action_name(action));
        return false;
    }
    // 三环批量定位（action=8）：纯定位、不取放；结果供底盘 0x17 航向订正读取。
    if (action == TASK_ACTION_LOCATE_RINGS) {
        if (!ctrl_is_calibrated() || !ctrl_is_present()) {
            LOG.println("[P!] LOCATE_RINGS 启动被拒：臂未校准/离线");
            return false;
        }
        getring_request_t req;
        if (!getring_make_pick_request(0, &req)) return false;
        // 链式模式：逐环交付、几何递推（环3→环2→环1）；本动作只取走三环位姿。
        req.chain_mode = 1;
        if (!getring_start(&req)) {
            LOG.println("[P!] LOCATE_RINGS 定位启动被拒（定位链忙/构型非法）");
            return false;
        }
        s_locate_count = 0;
        memset(s_locate_results, 0, sizeof(s_locate_results));
        s_action = action;
        s_running = true;
        s_count = 0;
        s_idx = 0;
        s_issued = false;
        s_step_fail = TASK_RES_OK;
        LOG.println("[P] LOCATE_RINGS 启动（三环批量定位，纯定位不取放）");
        return true;
    }

    // 链式取放由自己的状态机推进（步表按每环位姿运行时构建），不走静态步表。
    if (action == TASK_ACTION_CHAIN_PICK) {
        if (!chain_start()) return false;
        s_action = action;
        return true;
    }
    const uint8_t n = build_steps(action, param);
    if (n == 0) return false;
    s_count = n;
    s_idx = 0;
    s_action = action;
    s_requested_ring_no = (action == TASK_ACTION_PICK_ONBOARD) ? param : 0;
    s_issued = false;
    s_step_fail = TASK_RES_OK;
    s_running = true;
    LOG.printf("[P] %s(param=%u) 启动，%u 步\n",
               task_action_name(action), (unsigned)param, (unsigned)n);
    return true;
}

static void finish(uint8_t result) {
    s_running = false;
    LOG.printf("[P] %s → %s\n", task_action_name(s_action), task_result_name(result));
    if (s_cb) s_cb(s_action, result);
}

// 失败：停定位链 + 停轴 + 保留现场 + 如实上报。
// 不松爪、不横摆、不回安全位：臂可能正夹着料或停在深处，任何"自救"都会把料扫倒/
// 带走或撞底盘；恢复动作由操作者按现场决定。
static void fail_sequence(uint8_t result) {
    getring_abort();   // 定位链与取放序列共用轴：先停链，再停轴
    ctrl_stop();
    LOG.println("[P!] 序列失败：已停轴并保留现场，等待人工处理");
    finish(result);
}

// 下发当前步命令。下发即失败（臂离线/TX 失败/被器件边界拒绝）记到 s_step_fail。
static void issue_step(const task_step_t *st) {
    if (s_action == TASK_ACTION_PICK_ONBOARD && s_idx > ONBOARD_STEP_ALIGN &&
        !s_ring_pose_valid) {
        s_step_fail = TASK_RES_INTERNAL;
        return;
    }
    LOG.printf("[P] %s 步%u/%u type=%u psi=%.3f pos=%.2fmm\n",
               task_action_name(s_action), (unsigned)s_idx + 1, (unsigned)s_count,
               (unsigned)st->type, (double)st->angle_deg, (double)st->pos_mm);
    switch ((task_step_type_t)st->type) {
    case TASK_STEP_SERVO: {
        // 转臂走 ctrl 的校准闸门与软件上限；夹爪/物料盘走 effector 的任务动作入口。
        // 两者都不许绕过 ctrl 直写器件。
        bool ok = false;
        if (st->servo == ARM_SERVO_ROTATE)       ok = ctrl_rotate_to_deg(st->angle_deg);
        else if (st->servo == ARM_SERVO_GRIPPER) ok = effector_gripper_set_deg(st->angle_deg);
        else if (st->servo == ARM_SERVO_TRAY)    ok = effector_tray_set_deg(st->angle_deg);
        if (!ok) s_step_fail = TASK_RES_INTERNAL;
        break;
    }
    case TASK_STEP_LIFT:
    case TASK_STEP_EXTEND: {
        const bool ok = (st->type == TASK_STEP_LIFT)
                      ? ctrl_lower_to_mm(st->pos_mm)
                      : ctrl_retract_to_mm(st->pos_mm);
        if (!ctrl_is_present() || !ok) {
            s_step_fail = TASK_RES_ARM_ERR;
            LOG.printf("[P!] %s 第 %u 步臂命令失败（offline/被拒）\n",
                       task_action_name(s_action), (unsigned)s_idx + 1);
        }
        break;
    }
    case TASK_STEP_ALIGN: {
        // 生产链由 ESP32 自己扫描、选环、对齐；task 只消费最终可执行位姿。
        getring_request_t request = {};
        if (!getring_make_pick_request(s_requested_ring_no, &request) ||
            !getring_start(&request)) {
            s_step_fail = TASK_RES_ARM_ERR;
            LOG.println("[P!] PICK_ONBOARD 扫描定位启动被拒（未校准/离线/构型非法）");
        }
        break;
    }
    case TASK_STEP_WAIT:
        break;   // 纯等待，无命令
    }
}

void task_tick(void) {
    // 链式取放走自己的状态机（步表运行时构建）；与静态步表互斥，不会同时跑。
    chain_tick();
    // 链式结果与静态步表同一出口转 0x29；被 0x02 STOP 冻结的不上报。
    {
        uint8_t chain_result = TASK_RES_OK;
        if (chain_take_result(&chain_result)) {
            LOG.printf("[P] %s → %s\n", task_action_name(TASK_ACTION_CHAIN_PICK),
                       task_result_name(chain_result));
            if (s_cb) s_cb(TASK_ACTION_CHAIN_PICK, chain_result);
        }
    }
    // 三环批量定位：逐环取走结果 → getring_next() 推进下一环；取满 3 个已验证位姿算成功。
    if (s_running && s_action == TASK_ACTION_LOCATE_RINGS) {
        if (getring_result_available()) {
            arm_ring_pose_result_t res;
            if (!getring_take_result(&res) || !res.pose_valid || !res.verified) {
                LOG.println("[P!] LOCATE_RINGS 定位结果不可用（未通过最终确认）");
                getring_abort();
                finish(TASK_RES_ARM_ERR);
                return;
            }
            s_locate_results[s_locate_count] = res;
            ++s_locate_count;
            LOG.printf("[P] LOCATE_RINGS 收到 %u/3（ψ=%.2f d=%.2f z=%.2f）\n",
                       (unsigned)s_locate_count, (double)res.pose.rotate_cmd_deg,
                       (double)res.pose.retract_mm, (double)res.pose.lower_mm);
            if (s_locate_count >= 3) { finish(TASK_RES_OK); return; }
            (void)getring_next();       // 轴还在收尾时返回 false，下一拍再试
            return;
        }
        getring_status_t gs;
        getring_get_status(&gs);
        if (gs.state == GETRING_FAILED) {
            LOG.printf("[P!] LOCATE_RINGS 失败 reason=%u（已收到 %u/3）\n",
                       (unsigned)gs.reason, (unsigned)s_locate_count);
            finish(TASK_RES_ARM_ERR);
            return;
        }
        if (gs.state == GETRING_DONE) {
            finish(s_locate_count >= 3 ? TASK_RES_OK : TASK_RES_ARM_ERR);
            return;
        }
        if (gs.state == GETRING_PAUSED && s_locate_count < 3) {
            (void)getring_next();
            return;
        }
        return;   // 定位链推进中
    }

    if (!s_running || s_idx >= s_count) return;
    task_step_t *st = &s_steps[s_idx];

    if (!s_issued) {
        s_issued = true;
        s_step_fail = TASK_RES_OK;
        s_step_start_ms = millis();
        issue_step(st);
    }

    if (s_step_fail != TASK_RES_OK) {
        fail_sequence(s_step_fail);
        return;
    }

    bool done = false;
    switch ((task_step_type_t)st->type) {
    case TASK_STEP_ALIGN: {
        // 定位结果由 getring 交付（本模块不认识 align 内部状态）：
        //   · 有已验证结果 ⇒ 锁成本轮环位姿，并按它把回程步参数写进步表；
        //   · 定位链因真实故障停下且没有结果 ⇒ 如实上报（不带着错落点去夹）。
        if (!s_ring_pose_valid) {
            if (getring_result_available()) {
                arm_ring_pose_result_t res;
                if (getring_take_result(&res) && res.pose_valid && res.verified &&
                    (!s_requested_ring_no || res.ring_no == s_requested_ring_no)) {
                    s_ring_psi_deg    = res.pose.rotate_cmd_deg;
                    s_ring_lower_mm   = res.pose.lower_mm;
                    s_ring_retract_mm = res.pose.retract_mm;
                    const float clear_mm = s_ring_lower_mm - ARM_ONBOARD_CLEARANCE_MM;
                    const float preload_psi = s_ring_psi_deg +
                        (ARM_VIS_PSI_PRESET_DEG - ARM_VIS_PSI_TARGET_DEG);
                    // 落点合法性（公共口径 mm）：越界/未到位/轴故障一律拒绝继续夹取。
                    if (s_ring_psi_deg < ARM_LIFT_PSI_GUARD_DEG ||
                        s_ring_psi_deg > ARM_ROT_SOFT_MAX_DEG ||
                        preload_psi > ARM_ROT_SOFT_MAX_DEG ||
                        s_ring_lower_mm < ARM_ONBOARD_TRANSFER_PULSES / ARM_LIFT_COUNTS_PER_MM ||
                        s_ring_lower_mm > ARM_LIFT_MAX_PULSES / ARM_LIFT_COUNTS_PER_MM ||
                        s_ring_retract_mm < ARM_EXTEND_MIN_PULSES / ARM_EXTEND_COUNTS_PER_MM ||
                        s_ring_retract_mm > ARM_EXTEND_MAX_PULSES / ARM_EXTEND_COUNTS_PER_MM ||
                        clear_mm < ARM_ONBOARD_TRANSFER_PULSES / ARM_LIFT_COUNTS_PER_MM ||
                        ctrl_axis_busy(ARM_AXIS_LIFT) || ctrl_axis_busy(ARM_AXIS_EXTEND) ||
                        ctrl_axis_failed(ARM_AXIS_LIFT) || ctrl_axis_failed(ARM_AXIS_EXTEND)) {
                        LOG.println("[P!] PICK_ONBOARD 落点无效，拒绝继续夹取");
                        fail_sequence(TASK_RES_ARM_ERR);
                        return;
                    }
                    s_ring_pose_valid = true;
                    s_steps[ONBOARD_STEP_CLEAR_LIFT].pos_mm = clear_mm;
                    s_steps[ONBOARD_STEP_PRELOAD_PSI].angle_deg = preload_psi;
                    s_steps[ONBOARD_STEP_REST_PSI].angle_deg = s_ring_psi_deg;
                    s_steps[ONBOARD_STEP_REST_EXT].pos_mm = s_ring_retract_mm;
                    s_steps[ONBOARD_STEP_REST_LIFT].pos_mm = s_ring_lower_mm;
                    LOG.printf("[P] 记录环位姿 psi=%.2f lower=%.2fmm retract=%.2fmm\n",
                               (double)s_ring_psi_deg, (double)s_ring_lower_mm,
                               (double)s_ring_retract_mm);
                } else {
                    LOG.println("[P!] PICK_ONBOARD 定位结果不可用（未通过最终确认）");
                    fail_sequence(TASK_RES_ARM_ERR);
                    return;
                }
            } else if (!getring_busy()) {
                LOG.println("[P!] PICK_ONBOARD 定位中止或运动故障，无可执行位姿");
                fail_sequence(TASK_RES_ARM_ERR);
                return;
            }
        }
        done = s_ring_pose_valid;
        break;
    }
    case TASK_STEP_SERVO:
        // 舵机无位置反馈：到位是"命令已下发 + 斜坡走完预估"，由 ctrl 统一给出。
        done = !ctrl_servo_busy(st->servo);
        break;
    case TASK_STEP_LIFT:
        if (ctrl_axis_failed(ARM_AXIS_LIFT)) { fail_sequence(TASK_RES_ARM_ERR); return; }
        done = !ctrl_axis_busy(ARM_AXIS_LIFT);
        break;
    case TASK_STEP_EXTEND:
        if (ctrl_axis_failed(ARM_AXIS_EXTEND)) { fail_sequence(TASK_RES_ARM_ERR); return; }
        done = !ctrl_axis_busy(ARM_AXIS_EXTEND);
        break;
    case TASK_STEP_WAIT:
        done = (uint32_t)(millis() - s_step_start_ms) >= st->wait_ms;
        break;
    }

    // 到位即推进下一步：本步的"到位"读的就是器件忙标志（轴 = 闭环 active，
    // 舵机 = 斜坡走完估算），而器件只对"active 中的轴"拒绝新命令 ⇒ 两者同源，
    // 不需要额外的固定让拍。真实故障由 ctrl_axis_failed 报告并终止本条动作。
    if (done) {
        ++s_idx;
        s_issued = false;
        if (s_idx >= s_count) finish(TASK_RES_OK);
    }
}

void task_abort_freeze(void) {
    if (s_running && s_action == TASK_ACTION_LOCATE_RINGS) {
        getring_abort();
        s_running = false;   // 冻结：不回报 0x29
        s_locate_count = 0;
        LOG.println("[P] LOCATE_RINGS 被 STOP 冻结（无 0x29 回报）");
        return;
    }
    if (chain_busy()) {
        chain_freeze();   // 冻结：臂停轴、不再推进、不回报（0x02 STOP 语义）
        return;
    }
    if (!s_running) return;
    s_running = false;   // 冻结：不再推进、不回报（0x02 STOP 语义）
    LOG.printf("[P] %s 被 STOP 冻结（无 0x29 回报）\n", task_action_name(s_action));
}

const char *task_action_name(uint8_t action) {
    switch ((task_action_t)action) {
    case TASK_ACTION_PICK_TURNTABLE: return "PICK_TURNTABLE";
    case TASK_ACTION_PLACE_RING:     return "PLACE_RING";
    case TASK_ACTION_STACK:          return "STACK";
    case TASK_ACTION_STOW:           return "STOW";
    case TASK_ACTION_HOME:           return "HOME";
    case TASK_ACTION_PICK_ONBOARD:   return "PICK_ONBOARD";
    case TASK_ACTION_CHAIN_PICK:     return "CHAIN_PICK";
    case TASK_ACTION_LOCATE_RINGS:   return "LOCATE_RINGS";
    case TASK_ACTION_PICK_RAW_TURN:  return "PICK_RAW_TURN";   // 场上原料区转盘（不是车载盘）
    case TASK_ACTION_PLACE_ON_TRAY:  return "PLACE_ON_TRAY";   // 放到车载物料盘槽位
    default:                         return "?";
    }
}

const char *task_result_name(uint8_t result) {
    switch ((task_result_t)result) {
    case TASK_RES_OK:        return "OK";
    case TASK_RES_TIMEOUT:   return "TIMEOUT";
    case TASK_RES_ARM_ERR:   return "ARM_ERR";
    case TASK_RES_BAD_PARAM: return "BAD_PARAM";
    case TASK_RES_INTERNAL:  return "INTERNAL";
    default:                 return "?";
    }
}
