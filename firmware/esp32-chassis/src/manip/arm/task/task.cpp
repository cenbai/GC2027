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
#include "manip/arm/getring/getring.h"  // 环定位结果（不服务原料转盘）
#include "manip/arm/getRaws/getRaws.h"  // 原料任意停位观测 → 停稳 → 目标位姿
#include "manip/arm/task/chain.h"       // 链式取放（三环：定位→取料→放料）

// ── 步定义 ─────────────────────────────────────────────────────────
typedef enum {
    TASK_STEP_SERVO  = 0,  // 舵机直写目标角
    TASK_STEP_LIFT   = 1,  // 升降到绝对下降深度（mm）
    TASK_STEP_EXTEND = 2,  // 伸缩到绝对收回读数（mm）
    TASK_STEP_WAIT   = 3,  // 纯等待（ms）；只用于夹爪动作后的料落稳
    TASK_STEP_ALIGN  = 4,  // 启动定位/对中，并把交付的已验证位姿记成本轮环位姿
    TASK_STEP_RAW_LOCATE = 5,  // 获取原料目标位姿，并写入后续接近步
    TASK_STEP_POSE   = 6,  // 三轴协同位姿：升降+伸缩+转臂同拍启动，全部到位才算完成
} task_step_type_t;

// 对中步记录的本轮环位姿：回程步按它原路返回。
// 必须运行时记录：环位姿由视觉定位算出，随摆位/物料变化，不能写成常量；
// 用完整命令角（不是整度回读），回程才能回到同一个命令角。
static float s_ring_psi_deg = 0.0f;
static float s_ring_lower_mm = 0.0f;
static float s_ring_retract_mm = 0.0f;
static bool  s_ring_pose_valid = false;
static uint8_t s_raw_color = 0;   // 原料任务目标颜色 1..6；0=调试不限
static bool s_raw_stow_after = false; // 本动作末尾内置收臂（批次最后一件）

typedef struct {
    uint8_t  type;       // task_step_type_t
    uint8_t  servo;      // SERVO 步的舵机 id（arm_servo_id_t）
    uint8_t  settle;     // LIFT/EXTEND 步的到位档位（arm_settle_t）；其它步型忽略
    float    angle_deg;  // SERVO/POSE 步目标角（度）
    float    pos_mm;     // LIFT/EXTEND 目标绝对位置；POSE 步的升降目标（mm）
    float    retract_mm; // POSE 步的伸缩目标（mm）；其它步型忽略
    uint16_t wait_ms;    // WAIT 步等待时长（ms）；其它步忽略
} task_step_t;

// 模板目标值全部来自 config/manip.h（计数宏是标定真值），进模板时一次性换算成 mm。
// settle 档位见 arm_settle.h：只有"纯过渡、下一步动另一根轴"的步才用 TRANSIT。
#define ST_SERVO(id, angle)  { TASK_STEP_SERVO,  (id), ARM_SETTLE_CONTACT, (angle), 0.0f, 0.0f, 0 }
#define ST_LIFT(pulses)      { TASK_STEP_LIFT,   0, ARM_SETTLE_CONTACT, 0.0f, (float)(pulses) / ARM_LIFT_COUNTS_PER_MM, 0.0f, 0 }
#define ST_LIFT_T(pulses)    { TASK_STEP_LIFT,   0, ARM_SETTLE_TRANSIT, 0.0f, (float)(pulses) / ARM_LIFT_COUNTS_PER_MM, 0.0f, 0 }
#define ST_EXTEND(pulses)    { TASK_STEP_EXTEND, 0, ARM_SETTLE_CONTACT, 0.0f, (float)(pulses) / ARM_EXTEND_COUNTS_PER_MM, 0.0f, 0 }
#define ST_LIFT_MM(mm)       { TASK_STEP_LIFT,   0, ARM_SETTLE_CONTACT, 0.0f, (mm), 0.0f, 0 }
#define ST_LIFT_MM_T(mm)     { TASK_STEP_LIFT,   0, ARM_SETTLE_TRANSIT, 0.0f, (mm), 0.0f, 0 }
#define ST_EXTEND_MM(mm)     { TASK_STEP_EXTEND, 0, ARM_SETTLE_CONTACT, 0.0f, (mm), 0.0f, 0 }
#define ST_WAIT(wait_ms)     { TASK_STEP_WAIT,   0, ARM_SETTLE_CONTACT, 0.0f, 0.0f, 0.0f, (wait_ms) }
#define ST_ALIGN             { TASK_STEP_ALIGN,  0, ARM_SETTLE_CONTACT, 0.0f, 0.0f, 0.0f, 0 }
#define ST_RAW_LOCATE          { TASK_STEP_RAW_LOCATE, 0, ARM_SETTLE_CONTACT, 0.0f, 0.0f, 0.0f, 0 }
// 三轴协同步：升降/伸缩/转臂同一拍下发，判据是三者都收尾。只允许用在两端下降深度都
// ≤72mm（包络适用带之外）、且深度单调变浅的段（依据见 chain.cpp 的 CHAIN_STEP_MOVE3）。
#define ST_POSE(lift_mm, retract_mm, angle) \
    { TASK_STEP_POSE, 0, ARM_SETTLE_CONTACT, (angle), (lift_mm), (retract_mm), 0 }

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
    ST_WAIT(ARM_GRIP_SETTLE_MS),
    ST_LIFT(ARM_LIFT_CARRY_PULSES),
};

// PLACE_RING / STACK(level)：转臂对准 → 伸出 → 降到放料深（PLACE 用环基深，
// STACK 按层加）→ 张爪 → 落稳 → 升顶 → 缩回 → 转回（空臂收拢姿态）。
static const task_step_t s_tmpl_place[] = {
    ST_SERVO(ARM_SERVO_ROTATE, ARM_ROT_RING_DEG),
    ST_EXTEND(ARM_EXTEND_PLACE_PULSES),
    ST_LIFT(0 /*放料深运行时代入*/),
    ST_SERVO(ARM_SERVO_GRIPPER, SERVO_GRIPPER_OPEN_DEG),
    ST_WAIT(ARM_GRIP_SETTLE_MS),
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
    ST_WAIT(ARM_GRIP_SETTLE_MS),                             // 8
    ST_LIFT(ARM_ONBOARD_TRANSFER_PULSES),                // 9
    ST_EXTEND(0 /*本轮环伸缩*/),                         // 10
    ST_SERVO(ARM_SERVO_ROTATE, 0.0f /*本轮环角+高侧余量*/),// 11
    ST_SERVO(ARM_SERVO_ROTATE, 0.0f /*本轮完整环角*/),   // 12
    ST_LIFT(0 /*本轮环落点*/),                           // 13
    ST_SERVO(ARM_SERVO_GRIPPER, SERVO_GRIPPER_OPEN_DEG), // 14
    ST_WAIT(ARM_GRIP_SETTLE_MS),                             // 15
    ST_LIFT(0 /*本轮落点上方抬离*/),                     // 16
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
static uint8_t  s_requested_ring_no = 0;   // PICK_ONBOARD：要取哪个环（0 = 默认环3）
static bool     s_running = false;
static bool     s_issued = false;                    // 当前步命令是否已下发
static bool     s_step_frozen = false;               // 公共视觉会话被 STOP 冻结
static uint8_t  s_step_fail = TASK_RES_OK;           // 步下发即失败（离线/被拒）
static uint32_t s_step_start_ms = 0;                 // 当前步下发时刻（WAIT 用）
static uint8_t  s_lift_hold = 0;                     // LIFT 步到位后的连续稳定拍数
static task_result_cb_t s_cb = NULL;

void task_set_result_cb(task_result_cb_t cb) { s_cb = cb; }

bool task_init(void) {
    s_running = false;
    s_idx = 0;
    s_count = 0;
    s_issued = false;
    s_step_frozen = false;
    s_step_fail = TASK_RES_OK;
    s_lift_hold = 0;
    s_ring_pose_valid = false;
    return true;
}

bool task_busy(void) { return s_running || chain_busy(); }

// 原料停位随机：getRaws 只交付目标位姿，task 不接触像素。
// action=9 继续下降抓取；action=10 在位姿接近后停止，不含任何抓取/放料步。
//
// 位姿编排的三处合并（2026-11-01 实测，原 22 步 → 18 步）：
//   ① 观测构型前缀不再先"抬到 2.00mm 持料高度"再回 0.81mm —— 上一条动作的收尾步
//      （或收臂步）已经把臂放在 0.81mm 或更深处，0.81 比 2.00 更浅，转臂/伸缩在 0.81
//      上做更安全；原"2.00→0.81"实测 823ms 换 1.19mm 净位移 0（日志 14:02:35.1/.9）。
//   ② 车载槽放料：转臂与伸缩同拍（ST_POSE），两者都在 2.00mm 持料高度完成，深度不变；
//      抬到 2.00mm 仍单独一步——它负责把料从物料盘里提出，不能与转臂并行（带料横扫）。
//   ③ 回观测构型：升降 2.00→0.81 + 转臂→180 + 伸缩→65.50 三轴同拍（ST_POSE），
//      全程深度 ≤2.00mm、单调变浅，远在 72mm 包络适用带之外。
// 不做"料落稳"以外的任何等待；夹爪开合后的落稳时长与 chain 同值（ARM_GRIP_SETTLE_MS）。
static uint8_t build_raw_steps(uint8_t param, bool locate_only, bool stow_after) {
    if (!locate_only && (param < 1 || param > ARM_TRAY_SLOT_COUNT)) return 0;
    const float tray_deg = locate_only ? 0.0f : effector_tray_slot_deg(param);
    float tray_psi_deg = 0.0f;
    float tray_retract_mm = 0.0f;
    if (!locate_only &&
        (tray_deg < 0.0f || !pick_slot_params(param, &tray_psi_deg, &tray_retract_mm))) return 0;
    const float tray_lower_mm = ARM_LIFT_PICK_PULSES / ARM_LIFT_COUNTS_PER_MM;
    uint8_t n = 0;
    if (!locate_only) s_steps[n++] = (task_step_t)ST_SERVO(ARM_SERVO_TRAY, tray_deg);
    s_steps[n++] = (task_step_t)ST_LIFT_MM_T(ARM_RAW_OBSERVE_LOWER_MM);
    s_steps[n++] = (task_step_t)ST_SERVO(ARM_SERVO_ROTATE, ARM_RAW_OBSERVE_PSI_DEG);
    s_steps[n++] = (task_step_t)ST_EXTEND_MM(ARM_RAW_OBSERVE_RETRACT_MM);
    s_steps[n++] = (task_step_t)ST_SERVO(ARM_SERVO_GRIPPER, SERVO_GRIPPER_OPEN_DEG);
    s_steps[n++] = (task_step_t)ST_RAW_LOCATE;
    // 抓取接近 = 一条三轴协同步（一次移动）：转臂角与伸缩读数由定位结果运行时写入，
    // 升降直接给抓取深（纯定位给观测深度）。原"转臂 → 伸缩 → 下降"三条串行改为同拍：
    // 转臂 375°/s（一个 ±10° 修正 ≈27ms）、伸缩 140mm/s 都在横向段几十 ms 完成，
    // 下降 0.81→48.5 的 47.7mm（≈0.27s）才是耗时主导 ⇒ 机构次序仍是"先横向、后下压"，
    // 联合路径与串行 L 形路径在物理上一致，省的是两条命令的固定开销（每条 0.36~0.44s）。
    s_steps[n++] = locate_only
        ? (task_step_t)ST_POSE(ARM_RAW_OBSERVE_LOWER_MM, ARM_RAW_OBSERVE_RETRACT_MM, ARM_RAW_OBSERVE_PSI_DEG)
        : (task_step_t)ST_POSE(ARM_RAW_GRAB_LOWER_MM, ARM_RAW_OBSERVE_RETRACT_MM, ARM_RAW_OBSERVE_PSI_DEG);
    if (locate_only) return n;  // 纯定位：无下降、闭爪、提料、放料
    s_steps[n++] = (task_step_t)ST_SERVO(ARM_SERVO_GRIPPER, SERVO_GRIPPER_CLOSE_DEG);
    s_steps[n++] = (task_step_t)ST_WAIT(ARM_GRIP_SETTLE_MS);
    s_steps[n++] = (task_step_t)ST_LIFT_MM(ARM_LIFT_CARRY_MM);   // 先把料提出物料盘
    s_steps[n++] = (task_step_t)ST_POSE(ARM_LIFT_CARRY_MM, tray_retract_mm, tray_psi_deg);
    s_steps[n++] = (task_step_t)ST_LIFT_MM(tray_lower_mm);
    s_steps[n++] = (task_step_t)ST_SERVO(ARM_SERVO_GRIPPER, SERVO_GRIPPER_OPEN_DEG);
    s_steps[n++] = (task_step_t)ST_WAIT(ARM_GRIP_SETTLE_MS);
    s_steps[n++] = (task_step_t)ST_LIFT_MM(ARM_LIFT_CARRY_MM);   // 抬离物料盘后再横扫
    if (stow_after) {
        // 批次最后一件：不再回观测构型，直接在动作内收臂，随后桥可发下一站。
        s_steps[n++] = (task_step_t)ST_EXTEND(ARM_EXTEND_HOME_PULSES);
        s_steps[n++] = (task_step_t)ST_SERVO(ARM_SERVO_ROTATE, ARM_ROT_HOME_DEG);
        s_steps[n++] = (task_step_t)ST_LIFT(ARM_LIFT_STOW_PULSES);
    } else {
        s_steps[n++] = (task_step_t)ST_POSE(ARM_RAW_OBSERVE_LOWER_MM,
                                            ARM_RAW_OBSERVE_RETRACT_MM,
                                            ARM_RAW_OBSERVE_PSI_DEG);
    }
    return n;
}

// 原料参数：高4位=颜色(1..6)，低4位=车载槽(1..3)。
// action=9 必须两者齐全；action=10 调试纯定位要求槽=0、颜色可0（不限）。
static bool decode_raw_param(uint8_t action, uint8_t param, uint8_t *slot, uint8_t *color,
                             bool *stow_after) {
    const uint8_t s = param & 0x0F;
    const uint8_t c = (param >> 4) & 0x07; // bit7 是动作内收臂标志，不参与颜色
    if (action == TASK_ACTION_PICK_RAW) {
        *stow_after = (param & 0x80) != 0;
        return s >= 1 && s <= ARM_TRAY_SLOT_COUNT && c >= 1 && c <= 6;
    }
    if (action == TASK_ACTION_LOCATE_RAW) return s == 0 && c <= 6;
    return false;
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

    case TASK_ACTION_PICK_RAW:
        return build_raw_steps(param & 0x0F, false, s_raw_stow_after);
    case TASK_ACTION_LOCATE_RAW:
        return build_raw_steps(0, true, false);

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
    // 三环批量定位（action=8）：纯定位、不取放；结果留在 getring 环表，供底盘 0x17 航向
    // 量测与标定链路读取。定位顺序与到站事务一致（环2 → 环3 → 环1 递推）。
    if (action == TASK_ACTION_LOCATE_RINGS) {
        if (!ctrl_is_calibrated() || !ctrl_is_present()) {
            LOG.println("[P!] LOCATE_RINGS 启动被拒：臂未校准/离线");
            return false;
        }
        getring_station_request_t req;
        memset(&req, 0, sizeof(req));
        req.have_ring2_entry = 0u;     // 用累计平均；没有样本则默认扫描入口
        req.have_ring3_entry = 0u;
        req.line_ref_psi_deg = NAN;    // 无站点参考线角 ⇒ 由环2 实测方位推环3 入口
        if (!getring_station_start(&req)) {
            LOG.println("[P!] LOCATE_RINGS 定位启动被拒（定位链忙/构型非法）");
            return false;
        }
        s_action = action;
        s_running = true;
        s_count = 0;
        s_idx = 0;
        s_issued = false;
        s_step_frozen = false;
        s_step_fail = TASK_RES_OK;
        LOG.println("[P] LOCATE_RINGS 启动（本站三环位姿：环2/环3 实测 + 环1 递推）");
        return true;
    }

    // 原料带颜色/槽位参数：入口先解码，构建步表时不再猜默认颜色。
    if (action == TASK_ACTION_PICK_RAW || action == TASK_ACTION_LOCATE_RAW) {
        uint8_t slot = 0, color = 0;
        bool stow_after = false;
        if (!decode_raw_param(action, param, &slot, &color, &stow_after)) {
            LOG.printf("[P!] %s 参数非法：0x%02X（高4位颜色1..6/低4位槽）\n",
                       task_action_name(action), (unsigned)param);
            return false;
        }
        s_raw_color = color;
        s_raw_stow_after = stow_after;
    } else {
        s_raw_color = 0; s_raw_stow_after = false;
    }

    // 三环批量作业由自己的状态机推进（步表按每环位姿运行时构建），不走静态步表。
    // action=7 的 param：低 2 位=码垛层 0..3，bit7=动作内收臂（与 action=9 同一口径），
    // 其余位非法。收臂只在"本批之后要离开本站"时才需要——放料批次后面紧跟同站回取时
    // 收臂是空走（臂先回 HOME 再立刻伸回环上），由桥按下一段是不是移动来给这一位。
    // action=11 的 param 未使用：回取批次总是本站最后一个臂动作，一律收臂。
    if (action == TASK_ACTION_CHAIN_PICK || action == TASK_ACTION_CHAIN_PICKBACK) {
        const uint8_t mode = (action == TASK_ACTION_CHAIN_PICKBACK) ? 1 : 0;
        uint8_t level = 0;
        bool stow_after = true;
        if (mode == 0) {
            if ((param & 0x7Cu) != 0) {
                LOG.printf("[P!] CHAIN_PICK 参数非法：0x%02X（低2位=层0..3，bit7=收臂）\n",
                           (unsigned)param);
                return false;
            }
            level = (uint8_t)(param & 0x03u);
            stow_after = (param & 0x80u) != 0;
        }
        if (!chain_start(mode, level, stow_after)) return false;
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
    s_step_frozen = false;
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

// 升降“真正停在目标”的判据：不只信 busy=false，还要看实际位置在死区内。
// 位置模式 busy 变 false 与实际停稳之间若有一拍错位，张爪会落在还在下降的臂上；
// 放料步必须用这个判据，而不是只等忙标志。
static float lift_target_tol_mm(void) {
    return (float)(ARM_SERVO_DEAD_COUNTS + ARM_SERVO_STOP_MARGIN_C2) /
           ARM_LIFT_COUNTS_PER_MM;
}
static bool lift_settled_at(float target_mm) {
    return !ctrl_axis_busy(ARM_AXIS_LIFT) &&
           fabsf(ctrl_axis_mm(ARM_AXIS_LIFT) - target_mm) <= lift_target_tol_mm();
}

// 下发当前步命令。下发即失败（臂离线/TX 失败/被器件边界拒绝）记到 s_step_fail。
static void issue_step(const task_step_t *st) {
    s_lift_hold = 0;
    if (s_action == TASK_ACTION_PICK_ONBOARD && s_idx > ONBOARD_STEP_ALIGN &&
        !s_ring_pose_valid) {
        s_step_fail = TASK_RES_INTERNAL;
        return;
    }
    LOG.printf("[P] %s 步%u/%u type=%u psi=%.3f pos=%.2fmm t=%lums\n",
               task_action_name(s_action), (unsigned)s_idx + 1, (unsigned)s_count,
               (unsigned)st->type, (double)st->angle_deg, (double)st->pos_mm,
               (unsigned long)millis());
    switch ((task_step_type_t)st->type) {
    case TASK_STEP_SERVO: {
        // 原料张爪前必须已经真正停在上一升降目标上：下降到放料高度时若只等
        // busy=false，臂可能还在下行，张爪会落在运动中的机构上。
        if (s_action == TASK_ACTION_PICK_RAW && st->servo == ARM_SERVO_GRIPPER && s_idx > 0) {
            const task_step_t &prev = s_steps[s_idx - 1];
            // POSE 步也带升降目标（pos_mm 即下降深度）：三轴步收尾同样要被这条"张爪前必须停稳"覆盖。
            if ((prev.type == TASK_STEP_LIFT || prev.type == TASK_STEP_POSE) &&
                !lift_settled_at(prev.pos_mm)) {
                s_step_fail = TASK_RES_ARM_ERR;
                LOG.printf("[P!] 原料张爪前升降未停稳：目标 %.2fmm 当前 %.2fmm busy=%d\n",
                           (double)prev.pos_mm, (double)ctrl_axis_mm(ARM_AXIS_LIFT),
                           (int)ctrl_axis_busy(ARM_AXIS_LIFT));
                return;
            }
        }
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
        const arm_settle_t settle = (arm_settle_t)st->settle;
        const bool ok = (st->type == TASK_STEP_LIFT)
                      ? ctrl_lower_to_mm(st->pos_mm, settle)
                      : ctrl_retract_to_mm(st->pos_mm, settle);
        if (!ctrl_is_present() || !ok) {
            s_step_fail = TASK_RES_ARM_ERR;
            LOG.printf("[P!] %s 第 %u 步臂命令失败（offline/被拒）\n",
                       task_action_name(s_action), (unsigned)s_idx + 1);
        }
        break;
    }
    case TASK_STEP_POSE: {
        // 三轴一次提交（全有或全无）：准入在 ctrl 里整条位姿一次判完，半条命令不落地。
        const arm_pose_t pose = { st->pos_mm, st->retract_mm, st->angle_deg };
        if (!ctrl_is_present() || !ctrl_pose_start(&pose)) {
            s_step_fail = TASK_RES_ARM_ERR;
            LOG.printf("[P!] %s 第 %u 步三轴位姿被拒（越限/杆件干涉/离线）\n",
                       task_action_name(s_action), (unsigned)s_idx + 1);
        }
        break;
    }
    case TASK_STEP_RAW_LOCATE: {
        arm_pose_t pose;
        const vision_servo_result_t result = arm_raws_locate_target(&pose, s_raw_color);
        if (result == VISION_SERVO_STOPPED) {
            s_step_frozen = true;       // 冻结本步；task_abort_freeze 收尾，不产生 0x29
            break;
        }
        if (result != VISION_SERVO_POSE_READY) {
            s_step_fail = TASK_RES_ARM_ERR;
            LOG.printf("[P!] 原料位姿获取失败 result=%u：真实故障/不可达\n", (unsigned)result);
            break;
        }
        const float d_lo = (float)ARM_EXTEND_MIN_PULSES / ARM_EXTEND_COUNTS_PER_MM;
        const float d_hi = (float)ARM_EXTEND_MAX_PULSES / ARM_EXTEND_COUNTS_PER_MM;
        if (s_idx + 1 >= s_count || s_steps[s_idx + 1].type != TASK_STEP_POSE ||
            pose.rotate_cmd_deg < ARM_ROT_MIN_DEG || pose.rotate_cmd_deg > ARM_ROT_SOFT_MAX_DEG ||
            pose.retract_mm < d_lo || pose.retract_mm > d_hi) {
            s_step_fail = TASK_RES_ARM_ERR;
            LOG.println("[P!] 原料估计位姿不可执行，拒绝下降抓取");
            break;
        }
        // 与链式取放消费环位姿相同：定位只交付目标，后续任务步负责实际接近。
        s_steps[s_idx + 1].angle_deg = pose.rotate_cmd_deg;
        s_steps[s_idx + 1].retract_mm = pose.retract_mm;
        if (s_action == TASK_ACTION_LOCATE_RAW) {
            LOG.printf("[P] 原料目标位姿已获取：psi=%.2f d=%.2f；只执行位姿接近，不下降/抓取\n",
                       (double)pose.rotate_cmd_deg, (double)pose.retract_mm);
        } else {
            LOG.printf("[P] 原料目标位姿已获取：psi=%.2f d=%.2f；按位姿接近后下降到 %.2f\n",
                       (double)pose.rotate_cmd_deg, (double)pose.retract_mm,
                       (double)ARM_RAW_GRAB_LOWER_MM);
        }
        break;
    }
    case TASK_STEP_ALIGN: {
        // 环位姿来自到站事务建立的本站环表（本动作不发起定位），写进后续回程步。
        getring_ring_t ring;
        const uint8_t want = s_requested_ring_no ? s_requested_ring_no : 3u;
        if (!getring_ring_by_no(want, &ring)) {
            s_step_fail = TASK_RES_ARM_ERR;
            LOG.printf("[P!] PICK_ONBOARD 环%u 没有本站位姿（到站事务未建立/已换站）\n",
                       (unsigned)want);
            break;
        }
        s_ring_psi_deg    = ring.pose.rotate_cmd_deg;
        s_ring_lower_mm   = ring.pose.lower_mm;
        s_ring_retract_mm = ring.pose.retract_mm;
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
            s_step_fail = TASK_RES_ARM_ERR;
            LOG.println("[P!] PICK_ONBOARD 环位姿不可执行，拒绝继续夹取");
            break;
        }
        s_ring_pose_valid = true;
        s_steps[ONBOARD_STEP_CLEAR_LIFT].pos_mm = clear_mm;
        s_steps[ONBOARD_STEP_PRELOAD_PSI].angle_deg = preload_psi;
        s_steps[ONBOARD_STEP_REST_PSI].angle_deg = s_ring_psi_deg;
        s_steps[ONBOARD_STEP_REST_EXT].pos_mm = s_ring_retract_mm;
        s_steps[ONBOARD_STEP_REST_LIFT].pos_mm = s_ring_lower_mm;
        LOG.printf("[P] 记录环位姿 psi=%.2f lower=%.2fmm retract=%.2fmm\n",
                   (double)s_ring_psi_deg, (double)s_ring_lower_mm, (double)s_ring_retract_mm);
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
            const uint8_t chain_action = s_action;
            LOG.printf("[P] %s → %s\n", task_action_name(chain_action),
                       task_result_name(chain_result));
            if (s_cb) s_cb(chain_action, chain_result);
        }
    }
    // 三环批量定位：定位链自己推进，本动作只等它收尾并核对环表 3/3。
    if (s_running && s_action == TASK_ACTION_LOCATE_RINGS) {
        getring_status_t gs = {};
        getring_get_status(&gs);
        if (gs.state == GETRING_DONE) {
            const uint8_t n = getring_ring_count();
            LOG.printf("[P] LOCATE_RINGS 完成：环表 %u/3\n", (unsigned)n);
            finish(n >= 3u ? TASK_RES_OK : TASK_RES_ARM_ERR);
            return;
        }
        if (gs.state == GETRING_FAILED) {
            LOG.printf("[P!] LOCATE_RINGS 失败 reason=%u（环表 %u/3）\n",
                       (unsigned)gs.reason, (unsigned)getring_ring_count());
            finish(TASK_RES_ARM_ERR);
            return;
        }
        return;   // 定位链推进中
    }

    if (!s_running || s_idx >= s_count) return;
    task_step_t *st = &s_steps[s_idx];

    if (!s_issued) {
        s_issued = true;
        s_step_fail = TASK_RES_OK;
        s_step_frozen = false;
        s_step_start_ms = millis();
        issue_step(st);
    }

    if (s_step_frozen) return;
    if (s_step_fail != TASK_RES_OK) {
        fail_sequence(s_step_fail);
        return;
    }

    bool done = false;
    switch ((task_step_type_t)st->type) {
    case TASK_STEP_ALIGN:
        // 环位姿在 issue_step 里已从本站环表取到并写进回程步；取不到时 s_step_fail 已置位。
        done = s_ring_pose_valid;
        break;
    case TASK_STEP_SERVO:
        // 舵机无位置反馈：到位是"命令已下发 + 斜坡走完预估"，由 ctrl 统一给出。
        done = !ctrl_servo_busy(st->servo);
        break;
    case TASK_STEP_LIFT:
        if (ctrl_axis_failed(ARM_AXIS_LIFT)) { fail_sequence(TASK_RES_ARM_ERR); return; }
        if (ctrl_axis_busy(ARM_AXIS_LIFT)) { s_lift_hold = 0; break; }
        if (fabsf(ctrl_axis_mm(ARM_AXIS_LIFT) - st->pos_mm) <= lift_target_tol_mm()) {
            // 到位后多等 3 个任务拍再推进：防止 busy=false 与实际停稳错位时
            // 下一步（尤其张爪）落在仍在回弹/下行的臂上。
            if (++s_lift_hold < 3) break;
            done = true;
        } else {
            s_lift_hold = 0;
            // 命令刚下发时允许控制拍启动；超过 300ms 仍不在目标带内，说明这一步
            // 没有真正到位，停在原地报 ARM_ERR，不把故障带到张爪/抬升步。
            if ((uint32_t)(millis() - s_step_start_ms) > 300U) {
                LOG.printf("[P!] 升降未到位：目标 %.2fmm 当前 %.2fmm（步 %u/%u）\n",
                           (double)st->pos_mm, (double)ctrl_axis_mm(ARM_AXIS_LIFT),
                           (unsigned)s_idx + 1, (unsigned)s_count);
                fail_sequence(TASK_RES_ARM_ERR);
                return;
            }
        }
        break;
    case TASK_STEP_EXTEND:
        if (ctrl_axis_failed(ARM_AXIS_EXTEND)) { fail_sequence(TASK_RES_ARM_ERR); return; }
        done = !ctrl_axis_busy(ARM_AXIS_EXTEND);
        break;
    case TASK_STEP_POSE:
        // 三轴各自闭环；三条都收尾、且升降确实停在目标带内（3 拍确认）才算这一步完成。
        // 与 TASK_STEP_LIFT 同一套到位判据：只信 busy 会漏掉"报完到位还在滑行"的那一拍。
        if (ctrl_axis_failed(ARM_AXIS_LIFT) || ctrl_axis_failed(ARM_AXIS_EXTEND)) {
            fail_sequence(TASK_RES_ARM_ERR); return;
        }
        if (ctrl_axis_busy(ARM_AXIS_LIFT) || ctrl_axis_busy(ARM_AXIS_EXTEND) ||
            ctrl_rotate_busy()) {
            s_lift_hold = 0; break;
        }
        if (fabsf(ctrl_axis_mm(ARM_AXIS_LIFT) - st->pos_mm) <= lift_target_tol_mm()) {
            if (++s_lift_hold < 3) break;
            done = true;
        } else {
            s_lift_hold = 0;
            if ((uint32_t)(millis() - s_step_start_ms) > 300U) {
                LOG.printf("[P!] 三轴步升降未到位：目标 %.2fmm 当前 %.2fmm（步 %u/%u）\n",
                           (double)st->pos_mm, (double)ctrl_axis_mm(ARM_AXIS_LIFT),
                           (unsigned)s_idx + 1, (unsigned)s_count);
                fail_sequence(TASK_RES_ARM_ERR);
                return;
            }
        }
        break;
    case TASK_STEP_RAW_LOCATE:
        done = true;  // 目标位姿已在 issue_step 内写入后续两个接近步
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
    case TASK_ACTION_PICK_RAW:       return "PICK_RAW";
    case TASK_ACTION_LOCATE_RAW:     return "LOCATE_RAW";
    case TASK_ACTION_CHAIN_PICKBACK: return "CHAIN_PICKBACK";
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
