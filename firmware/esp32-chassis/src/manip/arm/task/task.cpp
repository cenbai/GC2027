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
#include "manip/arm/getRaws/presence.h"

#include <Arduino.h>
#include "link/usb_tx.h"
#include <string.h>

#include "chassis_config.h"             // 全部 ARM_* / SERVO_* 宏
#include "manip/arm/ctrl/ctrl.h"        // 唯一运动入口
#include "manip/arm/task/effector.h"    // 夹爪与物料盘任务动作
#include "manip/arm/getring/getring.h"  // 环定位结果（不服务原料转盘）
#include "manip/arm/arm_reach.h"        // 可达带唯一口径（入口可达性/瞄准位姿核对）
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
    TASK_STEP_SERVO_NOWAIT = 7,  // 舵机命令"只下发不等待"：用于与后续臂动作天然并行的舵机
                                 // （物料盘转槽角），收尾由真正需要它的那一步去保证。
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
// WAIT 的语义（2026-11-01 改）：**从上一指令下发时刻起算**，不是"上一步完成起算"。
// 舵机步的"完成"本身就是按 375°/s 外推的斜坡估算（40° = 107ms），落稳窗再从那一刻起算
// 等于把斜坡时间算了两次：闭爪→提料、张爪→抬离各多付 107ms。物理要的是"命令发出后
// 料有 140ms 落稳"，与舵机估算何时结束无关。
#define ST_WAIT(wait_ms)     { TASK_STEP_WAIT,   0, ARM_SETTLE_CONTACT, 0.0f, 0.0f, 0.0f, (wait_ms) }
#define ST_SERVO_NOWAIT(id, angle) { TASK_STEP_SERVO_NOWAIT, (id), ARM_SETTLE_CONTACT, (angle), 0.0f, 0.0f, 0 }
#define ST_ALIGN             { TASK_STEP_ALIGN,  0, ARM_SETTLE_CONTACT, 0.0f, 0.0f, 0.0f, 0 }
#define ST_RAW_LOCATE          { TASK_STEP_RAW_LOCATE, 0, ARM_SETTLE_CONTACT, 0.0f, 0.0f, 0.0f, 0 }
// 三轴协同步：升降/伸缩/转臂同一拍下发，判据是三者都收尾。只允许用在两端下降深度都
// ≤72mm（包络适用带之外）、且深度单调变浅的段（依据见 chain.cpp 的 CHAIN_STEP_MOVE3）。
#define ST_POSE(lift_mm, retract_mm, angle) \
    { TASK_STEP_POSE, 0, ARM_SETTLE_CONTACT, (angle), (lift_mm), (retract_mm), 0 }

// HOME（action=5）：松爪 → 缩回 → 转回 → 升顶（两轴回零点余量位）。
// 零点重定不在这里做：建步表不得有副作用，零点只能由 device 的软接触回零单独建立。
static const task_step_t s_tmpl_stow[] = {
    ST_SERVO(ARM_SERVO_GRIPPER,    SERVO_GRIPPER_OPEN_DEG),
    ST_EXTEND(ARM_EXTEND_HOME_PULSES),
    ST_SERVO(ARM_SERVO_ROTATE, ARM_ROT_HOME_DEG),
    ST_LIFT(ARM_LIFT_STOW_PULSES),
};

// TRANSIT / STOW（action=4）：运输/停靠姿态（config/manip.h 的 ARM_TRANSIT_*）。
// 松爪 → 抬到横移安全高度 45mm → 伸缩到 100mm → 转臂到 40° → 落到 35mm。
// 为什么不再沿用 HOME 的"缩回+升顶"：那套的伸缩值是 15000 counts 占位（28.23mm），
// 换算后末端在车外 R≈251.8mm；停靠位必须在车体投影区内（见 ARM_TRANSIT_* 注释）。
static const task_step_t s_tmpl_transit[] = {
    ST_SERVO(ARM_SERVO_GRIPPER,    SERVO_GRIPPER_OPEN_DEG),
    ST_LIFT(ARM_LIFT_TURNTABLE_SAFE_PULSES),
    ST_EXTEND(ARM_TRANSIT_RETRACT_PULSES),
    ST_SERVO(ARM_SERVO_ROTATE, ARM_TRANSIT_PSI_DEG),
    ST_LIFT(ARM_TRANSIT_LOWER_PULSES),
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
static_assert(sizeof s_tmpl_transit / sizeof s_tmpl_transit[0] <= MANIP_MAX_STEPS,
              "TRANSIT 步数超出 MANIP_MAX_STEPS");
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
static uint32_t s_step_start_ms = 0;                 // 当前步下发时刻
static uint32_t s_prev_issue_ms = 0;                 // 上一步下发时刻（WAIT 的起算点）
static uint8_t  s_lift_hold = 0;                     // LIFT 步到位后的连续稳定拍数
static task_result_cb_t s_cb = NULL;
// 抓取正确性窗口（原料域）：提料完成 → 转去物料盘 这一段既有行程里采"稳定检出"。
// 判据本体在 getRaws/presence；这里只负责开窗/采帧/结算，不新增行程。
static uint8_t  s_grasp_win_idx = 0xFF;   // 窗口起始步（转盘 POSE 步）
static uint8_t  s_grasp_win_end = 0xFF;   // 窗口结束步（放料进盘的那一步）
static bool     s_grasp_win_open = false;
static uint8_t  s_start_param = 0;        // 本次动作原始 param（重抓要原样重来）
static bool     s_regrab_req = false;     // 抓空 ⇒ 重新抓（仅原料域）

void task_set_result_cb(task_result_cb_t cb) { s_cb = cb; }

// 原料域动作：位姿"够不着/被拒"按 arm AGENTS 的口径是**回看色重来**，不是 ARM_ERR。
// 规范 §五.2 只允许"真实失败（入参非法/传感器无数据）"上报 ARM_ERR；器件离线/轴故障才是真实失败。
static bool raw_action(uint8_t a) {
    return a == TASK_ACTION_PICK_RAW || a == TASK_ACTION_PICK_RAW_BATCH ||
           a == TASK_ACTION_LOCATE_RAW;
}

// 跳回本步表里的 RAW_LOCATE（重新看色定位）。步表里没有定位步 ⇒ 无从重来，如实 ARM_ERR。
static void raw_restart_from_locate(const char *why) {
    for (int i = (int)s_idx; i >= 0; --i) {
        if (s_steps[i].type == TASK_STEP_RAW_LOCATE) {
            LOG.printf("[P] 原料位姿被拒(%s) ⇒ 回看色重来（回到第 %d 步）\n", why, i + 1);
            s_idx = (uint8_t)i;
            s_issued = false;
            s_step_start_ms = millis();
            return;
        }
    }
    LOG.println("[P!] 原料位姿被拒但步表无定位步 ⇒ ARM_ERR");
    s_step_fail = TASK_RES_ARM_ERR;
}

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

// ── 原料（action 9/10/12）────────────────────────────────────────
// getRaws 只交付目标位姿，task 不接触像素：action=9 继续下降抓取，action=10 到位姿接近为止。
// 三个示教位只回答"去哪儿等"（转臂命令角 / 伸缩收回读数），**不参与抓取位姿**：
// 抓取位姿一律由本次在位观测反算。示教值也不能当"能到"——伸缩读数先夹进可达带
// （arm_reach.h，含伺服速度余量），去得成就去，去不成退到带边，不硬顶软限位。
#define RAW_SLOT_COUNT 3
static const float k_raw_slot_psi_deg[RAW_SLOT_COUNT]     = { 180.0f, 200.0f, 160.0f };
// 示教位1 的伸缩读数 125mm→70mm：料在 φ200 圆上，原来伸得太短，观测位姿常常看不到料
// （2026-11-06 现场）。70mm 让相机覆盖到转盘停位上的物料。
static const float k_raw_slot_retract_mm[RAW_SLOT_COUNT]  = { 70.0f,   5.0f,   5.0f };
static uint8_t s_raw_slot = 1;   // 本件入口示教位（1..3）

// 示教位入口位姿（伸缩读数夹进可达带）。false = 带非法（行程配置错误，不是"够不着"）。
static bool raw_slot_pose(uint8_t slot, float *psi_deg, float *retract_mm) {
    if (slot < 1 || slot > RAW_SLOT_COUNT) return false;
    arm_reach_band_t band;
    arm_raws_reach_band(&band);
    if (band.d_lo_mm >= band.d_hi_mm) return false;
    *psi_deg = k_raw_slot_psi_deg[slot - 1];
    *retract_mm = arm_raws_reach_clamp_d(k_raw_slot_retract_mm[slot - 1]);
    return true;
}


static uint8_t build_raw_steps(uint8_t param, bool locate_only, bool stow_after) {
    if (!locate_only && (param < 1 || param > ARM_TRAY_SLOT_COUNT)) return 0;
    const float tray_deg = locate_only ? 0.0f : effector_tray_slot_deg(param);
    float tray_psi_deg = 0.0f;
    float tray_retract_mm = 0.0f;
    if (!locate_only &&
        (tray_deg < 0.0f || !pick_slot_params(param, &tray_psi_deg, &tray_retract_mm))) return 0;
    const float tray_lower_mm = ARM_LIFT_PICK_PULSES / ARM_LIFT_COUNTS_PER_MM;
    uint8_t n = 0;
    // 物料盘转槽角只下发不等待：后面紧跟入口位姿 + 视觉定位（≥1.5s），盘早就到位。
    if (!locate_only) s_steps[n++] = (task_step_t)ST_SERVO_NOWAIT(ARM_SERVO_TRAY, tray_deg);
    float entry_psi = ARM_RAW_OBSERVE_PSI_DEG, entry_d = ARM_RAW_OBSERVE_RETRACT_MM;
    if (!raw_slot_pose(s_raw_slot, &entry_psi, &entry_d)) return 0;
    s_steps[n++] = (task_step_t)ST_LIFT_MM_T(ARM_RAW_OBSERVE_LOWER_MM);
    s_steps[n++] = (task_step_t)ST_SERVO(ARM_SERVO_ROTATE, entry_psi);
    s_steps[n++] = (task_step_t)ST_EXTEND_MM(entry_d);
    s_steps[n++] = (task_step_t)ST_SERVO(ARM_SERVO_GRIPPER, SERVO_GRIPPER_OPEN_DEG);
    s_steps[n++] = (task_step_t)ST_RAW_LOCATE;
    // 抓取接近 = 一条三轴协同步：转臂角与伸缩读数由**本次在位观测**写入，升降给抓取深
    // （纯定位给观测深度）。横向几十 ms 就完，下降 20.00→72.00 才是耗时主导。
    s_steps[n++] = locate_only
        ? (task_step_t)ST_POSE(ARM_RAW_OBSERVE_LOWER_MM, entry_d, entry_psi)
        : (task_step_t)ST_POSE(ARM_RAW_GRAB_LOWER_MM, entry_d, entry_psi);
    if (locate_only) return n;  // 纯定位：无下降、闭爪、提料、放料
    s_steps[n++] = (task_step_t)ST_SERVO(ARM_SERVO_GRIPPER, SERVO_GRIPPER_CLOSE_DEG);
    s_steps[n++] = (task_step_t)ST_WAIT(ARM_GRIP_SETTLE_MS);
    s_steps[n++] = (task_step_t)ST_LIFT_MM(ARM_LIFT_CARRY_MM);   // 先把料提出物料盘
    // 抓取正确性窗口 = 这一步（转去物料盘的横摆）里采帧：件在爪里就稳定检出。
    s_grasp_win_idx = n;
    if (param == 3) {
        // 槽3 = 串行（阻塞）摆入，用户 2026-11-05 需求：槽3 与槽1 同位姿
        // （manip.h 里 ARM_ROT_TURNTABLE_SLOT3/ARM_EXTEND_PICK_SLOT3 只引用槽1 不复制），
        // 送到槽3 时槽1/槽2 **已经装了料**；若仍用三轴同拍（升降+伸缩+转臂一起动），
        // 抓取深 72.00mm 起步的爪会在低深度横摆掠过盘内已有物料 ⇒ 实测碰料。
        // 改成阻塞分步：先把升降抬到提料收拢高度 2.00mm（高于盘内物料顶），再转臂、再伸缩。
        // 顺序与 PICK_TURNTABLE 模板一致（抬 → 转 → 伸），只是逐个等它到位。
        s_steps[n++] = (task_step_t)ST_LIFT_MM(ARM_LIFT_CARRY_MM);
        s_steps[n++] = (task_step_t)ST_SERVO(ARM_SERVO_ROTATE, tray_psi_deg);
        s_steps[n++] = (task_step_t)ST_EXTEND_MM(tray_retract_mm);
    } else {
        s_steps[n++] = (task_step_t)ST_POSE(ARM_LIFT_CARRY_MM, tray_retract_mm, tray_psi_deg);
    }
    s_grasp_win_end = n;
    s_steps[n++] = (task_step_t)ST_LIFT_MM(tray_lower_mm);
    s_steps[n++] = (task_step_t)ST_SERVO(ARM_SERVO_GRIPPER, SERVO_GRIPPER_OPEN_DEG);
    s_steps[n++] = (task_step_t)ST_WAIT(ARM_GRIP_SETTLE_MS);
    s_steps[n++] = (task_step_t)ST_LIFT_MM(ARM_LIFT_CARRY_MM);   // 抬离物料盘后再横扫
    if (stow_after) {
        // 末件：动作内直接收到运输/停靠姿态（ARM_TRANSIT_*），随后桥可发下一站。
        // 起点是上一步的提料收拢高度（2.00mm，比横移安全高度 45mm 还浅）⇒ 不必再抬，
        // 直接伸缩/转臂都在安全带内；顺序与 chain 尾步一致：伸缩 → 转臂 → 落回运输深度。
        s_steps[n++] = (task_step_t)ST_EXTEND(ARM_TRANSIT_RETRACT_PULSES);
        s_steps[n++] = (task_step_t)ST_SERVO(ARM_SERVO_ROTATE, ARM_TRANSIT_PSI_DEG);
        s_steps[n++] = (task_step_t)ST_LIFT(ARM_TRANSIT_LOWER_PULSES);
    } else {
        s_steps[n++] = (task_step_t)ST_POSE(ARM_RAW_OBSERVE_LOWER_MM, entry_d, entry_psi);
    }
    return n;
}

// ── 原料整批（action=12）：一条指令抓完一批 ─────────────────────────
// 批次规格 = 0x3F palette：颜色顺序即配方顺序（第 i 件 → 车载槽 i+1），件数 = palette 条数。
// 每件走同一套步表（末件含收臂），件与件之间不回上位机：上一件收尾后重建下一件步表。
static uint8_t s_batch_total;          // 0 = 当前不是批次动作
static uint8_t s_batch_idx;            // 正在做第几件（0-based）
static uint8_t s_batch_colors[ARM_RAW_PALETTE_MAX];

// 批次件行（首件与后续件同一个打印点）。
// 批次件行（首件与后续件同一个打印点）。
static void raw_log_batch_item(void) {
    LOG.printf("[P] 原料批 %u/%u：色%u→车载槽%u%s（%u 步）\n",
               (unsigned)(s_batch_idx + 1u), (unsigned)s_batch_total,
               (unsigned)s_raw_color, (unsigned)(s_batch_idx + 1u),
               s_raw_stow_after ? "（末件动作内收臂）" : "", (unsigned)s_count);
}

// 批次里"下一件"的重建：颜色取 palette 顺序，车载槽 i+1，末件内置收臂。只重建步表。
static bool raw_batch_begin_item(void) {
    s_raw_color = s_batch_colors[s_batch_idx];
    s_raw_stow_after = (uint8_t)(s_batch_idx + 1u) >= s_batch_total;
    (void)arm_raws_palette_ensure();   // 相机重启会丢 palette：开工前校验回执，缺了重发
    raw_log_batch_item();
    s_count = build_raw_steps((uint8_t)(s_batch_idx + 1u), false, s_raw_stow_after);
    s_idx = 0;
    s_issued = false;
    s_lift_hold = 0;
    s_step_fail = TASK_RES_OK;
    s_step_frozen = false;
    return true;
}

// 原料参数：高4位=颜色(1..6)，低4位=车载槽(1..3)。
// action=9 必须两者齐全；action=10 调试纯定位要求槽=0、颜色可0（不限）。
static bool decode_raw_param(uint8_t action, uint8_t param, uint8_t *slot, uint8_t *color,
                             bool *stow_after) {
    const uint8_t s = param & 0x0F;
    const uint8_t c = (param >> 4) & 0x07; // bit7 是动作内收臂标志，不参与颜色
    // 颜色必须真的写出去：只校验不写会让 s_raw_color 恒 0（不限色），抓到的就不是任务码要求的那颗。
    if (action == TASK_ACTION_PICK_RAW) {
        *stow_after = (param & 0x80) != 0;
        if (!(s >= 1 && s <= ARM_TRAY_SLOT_COUNT && c >= 1 && c <= 6)) return false;
        *color = c;
        return true;
    }
    if (action == TASK_ACTION_LOCATE_RAW) {
        // 纯定位调试：低4位 = 示教位槽号 1..3（0 视为 1），用来逐槽标定三个入口位姿。
        *color = c;   // 0 = 调试不限色
        if (s > RAW_SLOT_COUNT) return false;
        *slot = (s == 0) ? 1 : s;
        return c <= 6;
    }
    return false;
}

// 展开动作模板到 s_steps。返回步数；0 = 动作/参数非法。
// 只构建步骤表，不产生任何副作用（尤其不得置零：零点只由 device 软接触回零建立）。
static uint8_t build_steps(uint8_t action, uint8_t param) {
    switch ((task_action_t)action) {
    // STOW = 运输/停靠姿态（站间行车用）；HOME = 两轴回零点余量位。两者不再共用同一序列。
    case TASK_ACTION_STOW:
        memcpy(s_steps, s_tmpl_transit, sizeof s_tmpl_transit);
        return sizeof s_tmpl_transit / sizeof s_tmpl_transit[0];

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
    case TASK_ACTION_PICK_RAW_BATCH:
        return build_raw_steps((uint8_t)(s_batch_idx + 1u), false,
                               (uint8_t)(s_batch_idx + 1u) >= s_batch_total);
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
    // 三环位姿建立（action=8）不属于本层：入口 = 位置纠正 + 三环，由 Chassis_Correct 的
    // 同一个函数（Chassis_Correct_RingsEntry）在 main 的命令分发里完成。这里如实拒绝，
    // 保证"arm 侧没有独立定位入口"这条边界不被绕开。
    if (action == TASK_ACTION_LOCATE_RINGS) {
        LOG.println("[P!] LOCATE_RINGS 不经 task：三环入口 = 位置纠正（Chassis_Correct_RingsEntry）");
        return false;
    }

    s_start_param = param;
    s_grasp_win_idx = 0xFF;
    s_grasp_win_end = 0xFF;
    s_grasp_win_open = false;

    // 原料参数：入口先解码，构建步表时直接用。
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
        // 定位动作按参数选示教位（逐槽标定用）；取料动作进示教位1。
        s_raw_slot = (action == TASK_ACTION_LOCATE_RAW)
                         ? ((slot >= 1 && slot <= RAW_SLOT_COUNT) ? slot : 1u) : 1u;
    } else {
        s_raw_color = 0; s_raw_stow_after = false;
    }

    // 三环批量作业走自己的状态机（步表按每环位姿运行时构建）。
    // action=7 param：低 2 位=码垛层 0..3，bit7=动作内收臂；action=11 param 未用（一律收臂）。
    if (action == TASK_ACTION_PICK_RAW_BATCH) {
        if (!ctrl_is_calibrated()) {
            LOG.println("[P!] PICK_RAW_BATCH 启动被拒：臂未校准");
            return false;
        }
        if (!ctrl_is_present()) {
            LOG.println("[P!] PICK_RAW_BATCH 启动被拒：臂轴离线");
            return false;
        }
        uint8_t pal[ARM_RAW_PALETTE_MAX];
        uint8_t pal_n = 0;
        if (!arm_raws_get_palette(pal, &pal_n) || pal_n == 0u) {
            LOG.println("[P!] PICK_RAW_BATCH 启动被拒：本批 palette 未下发（先发 0x3F）");
            return false;
        }
        for (uint8_t i = 0; i < pal_n; ++i) s_batch_colors[i] = pal[i];
        s_batch_total = pal_n;      // 件数 = palette 条数（批次规格本身），不写死 3
        s_batch_idx = 0u;
        s_raw_color = s_batch_colors[0];
        s_raw_stow_after = false;
        s_raw_slot = 1u;            // 入口 = 示教位1（与后续件同一个入口）
        const uint8_t n = build_steps(action, 0);
        if (n == 0) return false;
        s_count = n;
        s_idx = 0;
        s_action = action;
        s_requested_ring_no = 0;
        s_issued = false;
        s_step_frozen = false;
        s_step_fail = TASK_RES_OK;
        s_running = true;
        LOG.printf("[P] PICK_RAW_BATCH 启动：palette 色%u/%u/%u（%u 件 → 车载槽1..%u，每件 %u 步）\n",
                   (unsigned)pal[0], (unsigned)pal[1], (unsigned)pal[2], (unsigned)pal_n,
                   (unsigned)pal_n, (unsigned)n);
        raw_log_batch_item();       // 首件也打一行（与后续件同一个打印点）
        return true;
    }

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
    s_batch_total = 0u;   // 批次状态不跨动作残留
    LOG.printf("[P] %s → %s\n", task_action_name(s_action), task_result_name(result));
    if (s_cb) s_cb(s_action, result);
}

// 失败：停定位链 + 停轴 + 保留现场 + 如实上报。
// 不松爪、不横摆、不回安全位：臂可能正夹着料或停在深处，任何"自救"都会把料扫倒/
// 带走或撞底盘；恢复动作由操作者按现场决定。
static void fail_sequence(uint8_t result) {
    // 先把控制拍攒下的轴收尾摘要打出来再停轴：设备层不当场打印，若先停轴再退出，
    // 原因行永远不会 flush（2026-11-05 实测故障日志只剩"序列失败"）。
    ctrl_flush_axis_reports();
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
        if ((s_action == TASK_ACTION_PICK_RAW || s_action == TASK_ACTION_PICK_RAW_BATCH) &&
            st->servo == ARM_SERVO_GRIPPER && s_idx > 0) {
            const task_step_t &prev = s_steps[s_idx - 1];
            // POSE 步也带升降目标（pos_mm 即下降深度）：三轴步收尾同样要被这条"张爪前必须停稳"覆盖。
            // 瞬时掉线属可恢复异常（规范 §一.0）：先等轴回在线再判一次，只有真的等不到才收尾。
            const bool recovered = !lift_settled_at(prev.pos_mm) && !ctrl_is_present()
                                   && ctrl_wait_present(ARM_PRESENCE_WAIT_MS)
                                   && lift_settled_at(prev.pos_mm);
            if ((prev.type == TASK_STEP_LIFT || prev.type == TASK_STEP_POSE) &&
                !lift_settled_at(prev.pos_mm) && !recovered) {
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
    case TASK_STEP_SERVO_NOWAIT: {
        // 只下发不等待：物料盘转槽角与后续"升降/转臂/伸缩/视觉定位"天然并行，
        // 盘转到位由真正需要它的下降入槽那一步之前保证（这里至少还有 1.5s 的定位时间）。
        // 舵机无位置反馈，"等待"本来就只是 375°/s 的斜坡估算，串行等它等于白扔 453ms。
        bool ok = false;
        if (st->servo == ARM_SERVO_TRAY)   ok = effector_tray_set_deg(st->angle_deg);
        else if (st->servo == ARM_SERVO_ROTATE)  ok = ctrl_rotate_to_deg(st->angle_deg);
        else if (st->servo == ARM_SERVO_GRIPPER) ok = effector_gripper_set_deg(st->angle_deg);
        if (!ok) s_step_fail = TASK_RES_INTERNAL;
        break;
    }
    case TASK_STEP_LIFT:
    case TASK_STEP_EXTEND: {
        // 位置模式（0xFD）：速度闭环每步要多付"位置无关收尾"（同工况实测升降 460ms、
        // 伸缩 371ms 固定，而位置模式 176ms / 251ms），装车段 4 条 LIFT + 3 条 POSE
        // 合计能省 1.4~2.0s/件；落点也更准（残差 0.36/1.28mm vs 0.82/2.33mm）。
        // 采信依据：链式取放早就在走位置模式（n=10 轮 result=0）。
        // 下发前先确保在线：掉线先等它回来（≤ARM_PRESENCE_WAIT_MS=30s），等不到才算真实故障。
        if (!ctrl_is_present() && !ctrl_wait_present(ARM_PRESENCE_WAIT_MS)) {
            s_step_fail = TASK_RES_ARM_ERR;
            LOG.printf("[P!] %s 第 %u 步臂离线（%ums 未恢复）⇒ ARM_ERR\n",
                       task_action_name(s_action), (unsigned)s_idx + 1,
                       (unsigned)ARM_PRESENCE_WAIT_MS);
            break;
        }
        const arm_settle_t settle = (arm_settle_t)st->settle;
        bool ok;
        if (ARM_TASK_AXIS_POS_MODE) {
            ok = (st->type == TASK_STEP_LIFT)
               ? ctrl_lower_to_mm_pos(st->pos_mm, 0, settle)
               : ctrl_retract_to_mm_pos(st->pos_mm, 0, settle);
        } else {
            ok = (st->type == TASK_STEP_LIFT)
               ? ctrl_lower_to_mm(st->pos_mm, settle)
               : ctrl_retract_to_mm(st->pos_mm, settle);
        }
        if (!ctrl_is_present()) {                 // 真实故障：器件离线
            s_step_fail = TASK_RES_ARM_ERR;
            LOG.printf("[P!] %s 第 %u 步臂离线 ⇒ ARM_ERR\n",
                       task_action_name(s_action), (unsigned)s_idx + 1);
        } else if (!ok) {                        // 命令被拒（越限等）
            if (raw_action(s_action)) {
                raw_restart_from_locate("lift/ext");   // 原料域：回看色重来
            } else {
                s_step_fail = TASK_RES_ARM_ERR;
                LOG.printf("[P!] %s 第 %u 步臂命令被拒 ⇒ ARM_ERR\n",
                           task_action_name(s_action), (unsigned)s_idx + 1);
            }
        }
        break;
    }
    case TASK_STEP_POSE: {
        // 三轴一次提交（全有或全无）：准入在 ctrl 里整条位姿一次判完，半条命令不落地。
        if (!ctrl_is_present() && !ctrl_wait_present(ARM_PRESENCE_WAIT_MS)) {
            s_step_fail = TASK_RES_ARM_ERR;
            LOG.printf("[P!] %s 第 %u 步臂离线（%ums 未恢复）⇒ ARM_ERR\n",
                       task_action_name(s_action), (unsigned)s_idx + 1,
                       (unsigned)ARM_PRESENCE_WAIT_MS);
            break;
        }
        const arm_pose_t pose = { st->pos_mm, st->retract_mm, st->angle_deg };
        const bool ok = ARM_TASK_AXIS_POS_MODE
                      ? ctrl_pose_start_pos(&pose, 0, (arm_settle_t)st->settle)
                      : ctrl_pose_start(&pose);
        if (!ctrl_is_present()) {                 // 真实故障：器件离线
            s_step_fail = TASK_RES_ARM_ERR;
            LOG.printf("[P!] %s 第 %u 步臂离线 ⇒ ARM_ERR\n",
                       task_action_name(s_action), (unsigned)s_idx + 1);
        } else if (!ok) {                        // 位姿不可执行（越限/杆间干涉）
            if (raw_action(s_action)) {
                raw_restart_from_locate("pose");       // 原料域：回看色重来
            } else {
                s_step_fail = TASK_RES_ARM_ERR;
                LOG.printf("[P!] %s 第 %u 步三轴位姿被拒 ⇒ ARM_ERR\n",
                           task_action_name(s_action), (unsigned)s_idx + 1);
            }
        }
        break;
    }
    case TASK_STEP_RAW_LOCATE: {
        arm_pose_t pose;
        vision_servo_result_t result = VISION_SERVO_RUNNING;
        // 把臂挪回示教位入口（观测深度）；等轴停也可被 0x02 打断。
        auto go_entry = [](uint8_t slot) -> bool {
            float psi = 0.0f, d = 0.0f;
            if (!raw_slot_pose(slot, &psi, &d)) return false;
            const arm_pose_t go = { ARM_RAW_OBSERVE_LOWER_MM, d, psi };
            if (!ctrl_pose_start_pos(&go, 0, ARM_SETTLE_TRANSIT)) return false;
            while ((ctrl_rotate_busy() || ctrl_axis_busy(ARM_AXIS_LIFT) ||
                    ctrl_axis_busy(ARM_AXIS_EXTEND)) && !ctrl_stop_requested()) delay(5);
            return !ctrl_stop_requested();
        };
        // 命令位姿是否仍在入口（容差见 config，远大于到位残差）。
        auto at_entry = [](uint8_t slot) -> bool {
            float psi = 0.0f, d = 0.0f;
            if (!raw_slot_pose(slot, &psi, &d)) return false;
            return fabsf(ctrl_rotate_command_deg() - psi) <= ARM_RAW_ENTRY_TOL_PSI_DEG &&
                   fabsf(ctrl_axis_mm(ARM_AXIS_EXTEND) - d) <= ARM_RAW_ENTRY_TOL_D_MM;
        };
        for (;;) {
            if (ctrl_stop_requested()) {        // 0x02 = 唯一的人为收尾：冻结、不报 0x29
                s_step_frozen = true;
                LOG.println("[P] 原料取料被 STOP 冻结（无 0x29 回报）");
                break;
            }
            // 定位会话会把臂带到目标的实测位姿且不会自己回入口 ⇒ 回看色前先回入口
            if (!at_entry(s_raw_slot)) {
                if (!ctrl_is_present()) { s_step_fail = TASK_RES_ARM_ERR; break; }
                if (!go_entry(s_raw_slot)) continue;
                LOG.printf("[P] 原料示教位%u 回入口后再看色\n", (unsigned)s_raw_slot);
                continue;
            }
            // ① 只看不动：把眼前这颗料看到停稳，拿它的颜色
            uint8_t face = 0;
            result = arm_raws_peek_stable(&face);
            if (result == VISION_SERVO_STOPPED) { s_step_frozen = true; break; }
            if (result != VISION_SERVO_POSE_READY) continue;      // 本拍没有观测：继续看
            if (s_raw_color != 0u && face != s_raw_color) {
                // 这一停不抓（给不抓的料定位是浪费）：原地等转盘把目标色送来
                LOG.printf("[P] 示教位%u 颜色%u≠目标%u ⇒ 原地继续看\n",
                           (unsigned)s_raw_slot, (unsigned)face, (unsigned)s_raw_color);
                continue;
            }
            // ② 颜色对：一次轻量定位拿本次观测位姿（不复用上一件的位姿：物料摆放有误差）
            result = arm_raws_locate_target(&pose, s_raw_color);
            if (result == VISION_SERVO_STOPPED) { s_step_frozen = true; break; }
            if (result != VISION_SERVO_POSE_READY) {
                // 真实硬件故障才收尾；未交付/够不着都不是失败——回看色，转盘会把料送过来
                if (!ctrl_is_present() || ctrl_axis_failed(ARM_AXIS_LIFT) ||
                    ctrl_axis_failed(ARM_AXIS_EXTEND)) { s_step_fail = TASK_RES_ARM_ERR; break; }
                LOG.printf("[P] 原料定位未交付（result=%u）⇒ 回看色重来\n", (unsigned)result);
                continue;
            }
            const uint8_t seen = arm_raws_last_observed_color();
            if (s_raw_color != 0u && seen != s_raw_color) {
                // 定位期间转盘又转走了（看到的已是下一颗）⇒ 不拿错色去抓
                LOG.printf("[P] 定位期间颜色变成%u（目标%u）⇒ 回看色\n",
                           (unsigned)seen, (unsigned)s_raw_color);
                continue;
            }
            if (!arm_raws_reach_ok_pose(pose.rotate_cmd_deg, pose.retract_mm)) {
                LOG.printf("[P] 估计位姿不可执行（psi=%.2f d=%.2f）⇒ 回看色再定位\n",
                           (double)pose.rotate_cmd_deg, (double)pose.retract_mm);
                continue;
            }
            LOG.printf("[P] 原料示教位%u 色%u=目标 ⇒ 用本次观测位姿抓 psi=%.2f d=%.2f\n",
                       (unsigned)s_raw_slot, (unsigned)seen,
                       (double)pose.rotate_cmd_deg, (double)pose.retract_mm);
            break;
        }
        arm_raws_cam_idle();   // 本步退出：臂端相机回 STANDBY
        if (s_step_frozen || s_step_fail != TASK_RES_OK) break;
        s_steps[s_idx + 1].angle_deg = pose.rotate_cmd_deg;
        s_steps[s_idx + 1].retract_mm = pose.retract_mm;
        if (s_action == TASK_ACTION_LOCATE_RAW) {
            LOG.printf("[P] 原料目标位姿已获取：psi=%.2f d=%.2f；只执行位姿接近\n",
                       (double)pose.rotate_cmd_deg, (double)pose.retract_mm);
        } else {
            LOG.printf("[P] 原料目标位姿已获取：psi=%.2f d=%.2f；接近后下降到 %.2f\n",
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
    // 抓空 ⇒ 序列结束后原样重来一轮（仅原料域；不在动作中途打断，避免命令叠发）。
    if (s_regrab_req && (!s_running || s_idx >= s_count)) {
        s_regrab_req = false;
        const uint8_t act = s_action, pm = s_start_param;
        LOG.println("[P] 抓空复核：序列已结束 ⇒ 重新抓一轮");
        if (!task_start(act, pm)) LOG.println("[P!] 重新抓启动被拒");
        return;
    }
    if (!s_running || s_idx >= s_count) return;
    task_step_t *st = &s_steps[s_idx];

    // 抓取正确性窗口（原料域）：提料完成 → 转去物料盘 的既有行程里采"稳定检出"。
    if (s_grasp_win_idx != 0xFF) {
        if (!s_grasp_win_open && s_idx == s_grasp_win_idx) {
            s_grasp_win_open = true;
            arm_presence_grasp_begin(s_raw_color);
        } else if (s_grasp_win_open) {
            if (s_idx >= s_grasp_win_end) {
                s_grasp_win_open = false;
                uint8_t seen = 0;
                const arm_grasp_result_t gr = arm_presence_grasp_end(&seen);
                LOG.printf("[P] 抓取判据：%s（目标色 %u、检出色 %u）\n",
                           (gr == ARM_GRASP_RESULT_OK) ? "正确" :
                           (gr == ARM_GRASP_RESULT_WRONG) ? "颜色不符" : "抓空",
                           (unsigned)s_raw_color, (unsigned)seen);
                if (gr == ARM_GRASP_RESULT_EMPTY && s_raw_color != 0) {
                    s_regrab_req = true;
                }
            } else {
                arm_presence_tick();
            }
        }
    }

    if (!s_issued) {
        s_issued = true;
        s_step_fail = TASK_RES_OK;
        s_step_frozen = false;
        s_prev_issue_ms = s_step_start_ms;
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
        // 从**上一指令下发**时刻起算（见 ST_WAIT 注释）：舵机斜坡估算时间已经算在落稳窗之内。
        done = (uint32_t)(millis() - s_prev_issue_ms) >= st->wait_ms;
        break;

    case TASK_STEP_SERVO_NOWAIT:
        done = true;   // 下发即完成，收尾交给后续步骤
        break;
    }

    // 到位即推进下一步：本步的"到位"读的就是器件忙标志（轴 = 闭环 active，
    // 舵机 = 斜坡走完估算），而器件只对"active 中的轴"拒绝新命令 ⇒ 两者同源，
    // 不需要额外的固定让拍。真实故障由 ctrl_axis_failed 报告并终止本条动作。
    if (done) {
        ++s_idx;
        s_issued = false;
        if (s_idx >= s_count) {
            // 整批动作：本件收尾后直接接下一件（回第 1 步，不回上位机）；末件才真正结束。
            if (s_action == TASK_ACTION_PICK_RAW_BATCH && s_batch_total != 0u &&
                (uint8_t)(s_batch_idx + 1u) < s_batch_total) {
                ++s_batch_idx;
                // 件间不回上位机：上一件收尾后直接重建下一件步表（入口固定示教位1）。
                (void)raw_batch_begin_item();
                return;
            }
            finish(TASK_RES_OK);
        }
    }
}

void task_abort_freeze(void) {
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
    case TASK_ACTION_PICK_RAW_BATCH: return "PICK_RAW_BATCH";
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
