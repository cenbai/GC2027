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
static uint32_t s_step_start_ms = 0;                 // 当前步下发时刻
static uint32_t s_prev_issue_ms = 0;                 // 上一步下发时刻（WAIT 的起算点）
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
// ── 原料盘三个示教位（**入口**，不是抓取位姿）──────────────────────────
// 示教值（用户示教，单位：转臂命令角 / 伸缩收回读数）：
//   示教位1 = 转臂 180° / 伸缩 125mm
//   示教位2 = 转臂 200° / 伸缩   5mm
//   示教位3 = 转臂 160° / 伸缩   5mm
// 三条硬规则：
//   ① 示教值只回答"去哪儿等"，**绝不参与抓取位姿**（抓取位姿 = 本次在位观测反算出来的）；
//   ② 示教值不能当"能到"：能否到达由唯一口径 arm_raws_reach_band() 判（含伺服速度余量），
//      所以这里只把示教读数夹进带内（"去得成就去，去不成退到带边"），不硬顶软限位；
//   ③ 示教位是三个**资源**，不是"槽1 专用等待位"：模型未知时才回示教位1。
#define RAW_SLOT_COUNT 3
static const float k_raw_slot_psi_deg[RAW_SLOT_COUNT]     = { 180.0f, 200.0f, 160.0f };
static const float k_raw_slot_retract_mm[RAW_SLOT_COUNT]  = { 125.0f,   5.0f,   5.0f };
static uint8_t s_raw_slot = 1;   // 当前等待/观测的示教位（1..3）；定位会话按它取入口位姿

// 示教位入口位姿（夹进唯一可达带）。返回 false = 带非法（行程配置错误，不是"够不着"）。
static bool raw_slot_pose(uint8_t slot, float *psi_deg, float *retract_mm) {
    if (slot < 1 || slot > RAW_SLOT_COUNT) return false;
    arm_reach_band_t band;
    arm_raws_reach_band(&band);
    if (band.d_lo_mm >= band.d_hi_mm) return false;
    const float d_raw = k_raw_slot_retract_mm[slot - 1];
    const float d = arm_raws_reach_clamp_d(d_raw);
    if (fabsf(d - d_raw) > 0.01f) {
        // 示教读数在可达带外 ⇒ 只说明"按这个读数站不到"，所以退到带边等；
        // 这不等于该示教位够不着料（够不着由在位观测的需求量判，见 RAW_LOCATE 步）。
        LOG.printf("[P] 原料示教位%u 示教伸缩 %.2fmm 在可达带[%.2f,%.2f]外 ⇒ 退到 %.2fmm 等（不硬顶）\n",
                   (unsigned)slot, (double)d_raw, (double)band.d_lo_mm, (double)band.d_hi_mm,
                   (double)d);
    }
    *psi_deg = k_raw_slot_psi_deg[slot - 1];
    *retract_mm = d;
    return true;
}

// ── "示教位可用性"在任务侧的唯一入口（R2-D1/D2/D3 的共同根因判据）────────────
// 根因一句话：**"摆得到"不等于"看得见"**。
//   · 入口位姿能摆到（真值在轴行程内）≠ 那个位子看得见料（第二轮实测：示教位2 摆得到，
//     但相机画面被转盘白面填满，10s 零可用观测）≠ 够得着料（同槽需求量还差 45.17mm）。
// 所以任务侧任何"选位子"的地方（批次入口 / 挪位目标 / 出口判定）都只准问
// `arm_raws_slot_usable()` —— 那是唯一判据，落在 getRaws（本批内看得见料：
// 有在位事实且 over ≤ 0；无事实 ⇒ 允许试一次；over>0 或判盲 ⇒ 本批内永久不可用）。
// 禁止在这里再写"over ≤ 0 就算能用"之类的第二套判断。
static bool raw_slot_usable(uint8_t slot) { return arm_raws_slot_usable(slot); }
// 任一可用示教位（优先当前位之外；返回 0 = 一个可用的都没有 ⇒ 走 result=5）。
// 这是任务侧**唯一的去处选择器**：批次入口 / 回退目标 / 够不着换位都用它 —— 去处只由
// 可达性事实决定（命题"转向每次随机" ⇒ 跨抓取盲区的推进方向不可知，预测不成立）。
static uint8_t raw_any_usable_slot(uint8_t cur_slot) {
    for (uint8_t s = 1; s <= RAW_SLOT_COUNT; ++s) {
        if (s != cur_slot && raw_slot_usable(s)) return s;
    }
    for (uint8_t s = 1; s <= RAW_SLOT_COUNT; ++s) {
        if (raw_slot_usable(s)) return s;
    }
    return 0u;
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
    // 物料盘转槽角只下发不等待：槽3 是 170°（按 375°/s 估算 453ms），而后面紧跟着
    // 观测构型 + 视觉定位（≥1.5s），盘早就转到位；串行等它纯属白扔（2026-11-01 实测）。
    if (!locate_only) s_steps[n++] = (task_step_t)ST_SERVO_NOWAIT(ARM_SERVO_TRAY, tray_deg);
    float entry_psi = ARM_RAW_OBSERVE_PSI_DEG, entry_d = ARM_RAW_OBSERVE_RETRACT_MM;
    if (!raw_slot_pose(s_raw_slot, &entry_psi, &entry_d)) return 0;
    s_steps[n++] = (task_step_t)ST_LIFT_MM_T(ARM_RAW_OBSERVE_LOWER_MM);
    s_steps[n++] = (task_step_t)ST_SERVO(ARM_SERVO_ROTATE, entry_psi);
    s_steps[n++] = (task_step_t)ST_EXTEND_MM(entry_d);
    s_steps[n++] = (task_step_t)ST_SERVO(ARM_SERVO_GRIPPER, SERVO_GRIPPER_OPEN_DEG);
    s_steps[n++] = (task_step_t)ST_RAW_LOCATE;
    // 抓取接近 = 一条三轴协同步（一次移动）：转臂角与伸缩读数由**本次在位观测**写入，
    // 升降直接给抓取深（纯定位给观测深度）。机构次序仍是"先横向、后下压"：转臂 375°/s
    // （一个 ±10° 修正 ≈27ms）、伸缩 140mm/s 都在横向段几十 ms 完成，下降
    // 20.00→65.00 的 45.0mm（≈0.3s）才是耗时主导 ⇒ 三轴同拍与串行 L 形路径物理一致，
    // 省的是两条命令的固定开销（每条 0.36~0.44s）。
    s_steps[n++] = locate_only
        ? (task_step_t)ST_POSE(ARM_RAW_OBSERVE_LOWER_MM, entry_d, entry_psi)
        : (task_step_t)ST_POSE(ARM_RAW_GRAB_LOWER_MM, entry_d, entry_psi);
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
        s_steps[n++] = (task_step_t)ST_POSE(ARM_RAW_OBSERVE_LOWER_MM, entry_d, entry_psi);
    }
    return n;
}

// ── 原料整批（action=12）：一条指令抓完一批 ─────────────────────────
// 批次规格 = 0x3F palette：颜色顺序即配方顺序（第 i 件 → 车载槽 i+1），**件数 = palette
// 条数**（arm_raws_palette_count），不在本文件写死。每件走同一套步表（末件含收臂），
// 件与件之间不回上位机：上一件收尾后直接重建下一件的步表、从第 1 步继续跑。
// 臂端相机与转盘节拍状态（物理停窗序号、停-转-停周期）跨件保留 —— 同一批的料在同一块
// 转盘上，这些是同一批内的连续事实；底盘一动则由 arm_raws_slot_clear() 统一作废。
// ── M1：批次统计（纯埋点，不改任何行为）────────────────────────────────
// 三项验收指标的口径（日志锚定，不用轮询口径）：
//   批耗时  = task_start(action=12) → finish() 的墙钟差
//   挪位 N  = 真正换了示教位的 go_entry 次数；命中 M = 挪到新位后**第一次可采信观测**
//             看到的颜色就是目标色；白走 K = N − M（看到的是别的颜色）
//   纯等    = peek_stable 等到"颜色≠目标"的累计时长（这段时间没有推进，只是在等转盘）
//   定位合计 = arm_raws_locate_target 会话的累计时长
static uint32_t s_batch_t0_ms;
static uint32_t s_hop_n, s_hop_hit, s_hop_waste;
static bool     s_hop_pending;      // 刚挪到新位、还没看到第一次可采信观测
static uint32_t s_wait_ms;
static uint32_t s_locate_ms;
static uint8_t s_batch_total;          // 0 = 当前不是批次动作
static uint8_t s_batch_idx;            // 正在做第几件（0-based）
static uint8_t s_batch_colors[ARM_RAW_PALETTE_MAX];

// 批次件行（唯一打印点，D-C）：首件走 task_start、后续件走 raw_batch_begin_item，
// 两处都调这里 ⇒ 不会再出现"只有 2/3、3/3 没有 1/3"。
static void raw_log_batch_item(void) {
    LOG.printf("[P] 原料批 %u/%u：色%u→车载槽%u%s（%u 步）\n",
               (unsigned)(s_batch_idx + 1u), (unsigned)s_batch_total,
               (unsigned)s_raw_color, (unsigned)(s_batch_idx + 1u),
               s_raw_stow_after ? "（末件动作内收臂）" : "", (unsigned)s_count);
}

// 批次里"下一件"的重建：颜色取 palette 顺序，车载槽 i+1，末件内置收臂。
// 只重建步表，不动任何器件状态；转盘节拍与示教位事实跨件保留（同一批、同一块转盘）。
// 返回 false = **一个可用示教位都没有**（入口/挪位/等待位都不成立）⇒ 调用方走 result=5。
static bool raw_batch_begin_item(void) {
    s_raw_color = s_batch_colors[s_batch_idx];
    s_raw_stow_after = (uint8_t)(s_batch_idx + 1u) >= s_batch_total;
    // D7：每件开工前校验 palette 回执（相机重启会丢），丢失即重发并打印，不静默退化。
    if (!arm_raws_palette_ensure()) {
        LOG.println("[P!] 本件开工前 palette 回执仍缺失（已重发并打印；相机侧三色配对未生效）");
    }
    // 入口示教位：按可用性选（R2-D1）—— 任一可用示教位（可用 = 本批内看得见料）。
    // **判据只有这一条**：不许再把"摆得到但看不见/够不着"的位子当入口。
    const uint8_t entry = raw_any_usable_slot(0u);
    if (entry == 0u) {
        // A0-2：这里**还不能收尾**——上一件刚刚把这些位子测成不可用，转盘还没复核满一圈。
        // S6：三槽全不可用 = 环境前提被打破（几何属性，等不回来）——但这一步还不收尾：
        // 先进本件看色循环，由循环顶部按同一判据上报（那里能说清当前位子为什么不可用）。
        LOG.printf("[P] 原料批 %u/%u：当前无可用示教位（%u 位全部出带或判盲）"
                   "⇒ 不换入口，由看色循环按三槽全不可用上报环境前提（**不判失败**）\n",
                   (unsigned)(s_batch_idx + 1u), (unsigned)s_batch_total, (unsigned)RAW_SLOT_COUNT);
    } else {
        s_raw_slot = entry;
    }
    s_count = build_raw_steps((uint8_t)(s_batch_idx + 1u), false, s_raw_stow_after);
    s_idx = 0;
    s_issued = false;
    s_lift_hold = 0;
    s_step_fail = TASK_RES_OK;
    s_step_frozen = false;
    raw_log_batch_item();
    return true;
}

// 原料参数：高4位=颜色(1..6)，低4位=车载槽(1..3)。
// action=9 必须两者齐全；action=10 调试纯定位要求槽=0、颜色可0（不限）。
static bool decode_raw_param(uint8_t action, uint8_t param, uint8_t *slot, uint8_t *color,
                             bool *stow_after) {
    const uint8_t s = param & 0x0F;
    const uint8_t c = (param >> 4) & 0x07; // bit7 是动作内收臂标志，不参与颜色
    // 颜色必须真的写出去：只校验不写会让 s_raw_color 恒 0（"不限色"），实际抓的是离工具轴
    // 最近的一颗，与任务码要求的颜色顺序无关（2026-11-01 6/6 次日志都是"目标颜色：0"）。
    if (action == TASK_ACTION_PICK_RAW) {
        *stow_after = (param & 0x80) != 0;
        if (!(s >= 1 && s <= ARM_TRAY_SLOT_COUNT && c >= 1 && c <= 6)) return false;
        *color = c;
        return true;
    }
    if (action == TASK_ACTION_LOCATE_RAW) {
        // 纯定位调试：低4位 = 示教位槽号 1..3（0 视为 1），正好用来逐槽标定三个入口位姿。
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
        // 示教位槽号：定位动作按参数选槽（逐槽标定用）；取料动作按可用示教位进，
        // 一个可用都没有才回示教位1（进本件看色循环后由循环顶部按同一判据上报）。
        if (action == TASK_ACTION_LOCATE_RAW) {
            s_raw_slot = (slot >= 1 && slot <= RAW_SLOT_COUNT) ? slot : 1u;
        } else {
            const uint8_t entry = raw_any_usable_slot(0u);
            s_raw_slot = (entry >= 1u && entry <= RAW_SLOT_COUNT) ? entry : 1u;
        }
    } else {
        s_raw_color = 0; s_raw_stow_after = false;
    }

    // 三环批量作业由自己的状态机推进（步表按每环位姿运行时构建），不走静态步表。
    // action=7 的 param：低 2 位=码垛层 0..3，bit7=动作内收臂（与 action=9 同一口径），
    // 其余位非法。收臂只在"本批之后要离开本站"时才需要——放料批次后面紧跟同站回取时
    // 收臂是空走（臂先回 HOME 再立刻伸回环上），由桥按下一段是不是移动来给这一位。
    // action=11 的 param 未使用：回取批次总是本站最后一个臂动作，一律收臂。
    // 原料整批（action=12）：批次规格 = 0x3F palette。一条指令抓完整批，
    // 件与件之间不回上位机（省掉每件一次命令往返 + 桥的等待节拍）。
    if (action == TASK_ACTION_PICK_RAW_BATCH) {
        uint8_t pal[ARM_RAW_PALETTE_MAX];
        uint8_t pal_n = 0;
        if (!arm_raws_get_palette(pal, &pal_n) || pal_n == 0u) {
            LOG.println("[P!] PICK_RAW_BATCH 启动被拒：本批 palette 未下发（先发 0x3F）");
            return false;
        }
        for (uint8_t i = 0; i < pal_n; ++i) s_batch_colors[i] = pal[i];
        // 件数 = palette 条数（批次规格本身），不写死 3：换批次规模只改 0x3F 的长度。
        s_batch_total = pal_n;
        s_batch_idx = 0u;
        // M1：批统计起点与清零（纯埋点）
        s_batch_t0_ms = millis();
        s_hop_n = s_hop_hit = s_hop_waste = 0u;
        s_hop_pending = false;
        s_wait_ms = s_locate_ms = 0u;
        s_raw_color = s_batch_colors[0];
        s_raw_stow_after = false;
        // 入口示教位 = 与后续件同一个选择器（可用性判据，R2-D1）。此刻刚清完事实表 ⇒
        // 三个示教位都"无事实"⇒ 都允许试一次 ⇒ 实际落在"任一可用（无则槽1）"。
        s_raw_slot = 1u;
        // D2：新批次开始 ⇒ 上一批/上一停靠的原料事实作废（底盘可能已换位）。
        // 事实表的失效口只有一个（getRaws 的 arm_raws_slot_clear），这里直接调它，
        // 不经 arm.h 门面（task 不反向依赖门面）。
        LOG.println("[P] 原料事实表作废（action=12 批次启动）：在位位姿/示教位可用性回到未知");
        arm_raws_slot_clear();
        s_raw_slot = raw_any_usable_slot(0u);   // 与 raw_batch_begin_item 同一选择器
        if (s_raw_slot == 0u) {                            // 事实已清 ⇒ 理论不可达，防御性处理
            LOG.println("[P!] PICK_RAW_BATCH 启动被拒：没有可用示教位（事实表刚清空，属内部不一致）");
            return false;
        }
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
        // D-C：首件也打"原料批 1/N"（与后续件同一个打印点 raw_log_batch_item）——
        // 验收口径要按这一行核对"件序号 / 目标色 / 车载槽"。
        raw_log_batch_item();
        LOG.printf("[P] 原料抓取深 %.2fmm = **标定量**（来源：用户口径 + 实机有效；成立前提：盘面高"
                   "按命题 %.0f~%.0f mm、当前臂座安装高度。换场地/换盘高必须重标，方法与判据见"
                   " config/manip.h 的 ARM_RAW_GRAB_LOWER_MM 注释）\n",
                   (double)ARM_RAW_GRAB_LOWER_MM, (double)ARM_RAW_TABLE_HEIGHT_MIN_MM,
                   (double)ARM_RAW_TABLE_HEIGHT_MAX_MM);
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
    // M1：批次统计（日志锚定口径）。纯埋点，不参与任何判据。
    // 验收三项 = 批耗时 / 白走率(=白走/(命中+白走)) / 纯等；定位合计供归因。
    if (s_action == TASK_ACTION_PICK_RAW_BATCH && s_batch_t0_ms != 0u) {
        LOG.printf("[P] 原料批统计（日志锚定）：批耗时 %lums｜挪位 %lu 次（命中 %lu，白走 %lu）"
                   "｜纯等 %lums｜定位合计 %lums\n",
                   (unsigned long)(uint32_t)(millis() - s_batch_t0_ms),
                   (unsigned long)s_hop_n, (unsigned long)s_hop_hit,
                   (unsigned long)s_hop_waste, (unsigned long)s_wait_ms,
                   (unsigned long)s_locate_ms);
        s_batch_t0_ms = 0u;
    }
    s_batch_total = 0u;   // 批次状态不跨动作残留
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
        if ((s_action == TASK_ACTION_PICK_RAW || s_action == TASK_ACTION_PICK_RAW_BATCH) &&
            st->servo == ARM_SERVO_GRIPPER && s_idx > 0) {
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
        const bool ok = ARM_TASK_AXIS_POS_MODE
                      ? ctrl_pose_start_pos(&pose, 0, (arm_settle_t)st->settle)
                      : ctrl_pose_start(&pose);
        if (!ctrl_is_present() || !ok) {
            s_step_fail = TASK_RES_ARM_ERR;
            LOG.printf("[P!] %s 第 %u 步三轴位姿被拒（越限/杆件干涉/离线）\n",
                       task_action_name(s_action), (unsigned)s_idx + 1);
        }
        break;
    }
    case TASK_STEP_RAW_LOCATE: {
        arm_pose_t pose;
        vision_servo_result_t result = VISION_SERVO_RUNNING;
        // ── 够不着不是故障，是常态（①命题：底盘停位误差 ⇒ 三槽相对臂系整体平移）──
        // 处置顺序（全部由在位事实驱动，不用次数/时长配额）：
        //   · 本示教位这一停不抓（颜色不对）⇒ **原地继续看**，等转盘把目标色送来；
        //   · 本示教位够不着（实测需求量出带）⇒ 把该示教位的需求量记成事实，先去量别的示教位；
        //   · **三个示教位的需求量都已知且都出带** ⇒ 整组示教位都够不着（物理事实）⇒ 走
        //     任一示教位统一的出口 TASK_RES_RAW_UNREACH（result=5，日志带槽号+未夹紧需求量）。
        // 退让等待间隔 = **运行时实测的停-转-停周期**（getRaws 每次放行时测，夹进命题区间
        // 6~10s/圈 ÷ 3 停 = 2~3.5s；没有合格样本用区间中点兜底）。
        const uint32_t k_hop_wait_ms = arm_raws_stop_period_eff_ms();
        // ── S0（安全红线）：唯一的等待封装，**任何等待/重试都必须经它** ────────────
        // 为什么必须：0x02 的 ACK 由命令任务发，而命令任务此刻正被 0x20 阻塞动作占着
        // ⇒ "ESP32 无应答"是必然；真正起作用的是 USB RX 任务置的停止标志
        // （arm_stop_requested）。第三轮两次 POST /stop 都没能停下"回退重试"循环，
        // 就是因为它用了裸 delay。STOP 是唯一的人为安全出口 ⇒ 任何路径都不得让它失效。
        // 做法：等待期间每 5ms 查一次标志；循环顶部再兜一次（收到即冻结、不报 0x29）。
        // 不引入看门狗/次数配额（等待时长本身不是判据，只是节拍）。
        auto raw_wait_ms = [](uint32_t ms) {
            const uint32_t t0 = millis();
            while (!ctrl_stop_requested() && (uint32_t)(millis() - t0) < ms) delay(5);
        };
        // 示教位入口位姿（唯一来源）：在位实测位姿优先，没有就用示教值并夹进可达带。
        // 目标伸缩读数一律夹进唯一可达带：示教读数只回答"去哪儿"，不回答"能不能到"。
        auto entry_pose = [](uint8_t slot, float *psi, float *d) -> bool {
            if (!arm_raws_slot_pose(slot, psi, d) && !raw_slot_pose(slot, psi, d)) return false;
            *d = arm_raws_reach_clamp_d(*d);
            return true;
        };
        // 把臂挪到某个示教位的入口（观测深度）。挪位的同时转盘还在转，不占停窗。
        auto go_entry = [&entry_pose](uint8_t slot) -> bool {
            float psi = 0.0f, d = 0.0f;
            if (!entry_pose(slot, &psi, &d)) return false;
            const arm_pose_t go = { ARM_RAW_OBSERVE_LOWER_MM, d, psi };
            if (!ctrl_pose_start_pos(&go, 0, ARM_SETTLE_TRANSIT)) return false;
            // S0：等轴停也必须能被 STOP 打断（轮询标志，不裸循环）
            while ((ctrl_rotate_busy() || ctrl_axis_busy(ARM_AXIS_LIFT) ||
                    ctrl_axis_busy(ARM_AXIS_EXTEND)) && !ctrl_stop_requested()) delay(5);
            if (ctrl_stop_requested()) return false;
            return true;
        };
        // ── S1：命令位姿是否仍在入口（"进得去也要回得来"的判据）──────────────
        // 视觉定位会话会把臂从入口带到目标的实测位姿（第三轮实测 ψ180/d125 → ψ142/d7.9），
        // 会话结束后**臂不会自己回入口**。回看色前必须先回入口，否则：peek 在错误的位姿里
        // 看色（记录的事实属于示教位、画面却已不是示教位的画面）、停窗号冻结、判盲也不触发。
        // 判据来源：②机械量（定位会话的位姿改动量级 = 十几度/上百 mm，远大于下面两条容差）
        // + ③运行时事实（命令位姿可直接读）。容差取"示教位间距的十分之一"量级：
        //   ψ 2.0°（示教位间最小 20°）、d 5.0mm（示教位间最小 120mm），且远大于实测到位残差
        //   （0.34°/0.36mm）⇒ 不会把正常抖动当成偏离，也不会把明显离开当成在位。
        auto at_entry = [&entry_pose](uint8_t slot) -> bool {
            float psi = 0.0f, d = 0.0f;
            if (!entry_pose(slot, &psi, &d)) return false;
            return fabsf(ctrl_rotate_command_deg() - psi) <= ARM_RAW_ENTRY_TOL_PSI_DEG &&
                   fabsf(ctrl_axis_mm(ARM_AXIS_EXTEND) - d) <= ARM_RAW_ENTRY_TOL_D_MM;
        };
        // 示教位可用性：**只认 getRaws 的唯一判据**（本批内看得见料 = 有在位事实且 over≤0；
        // 无事实 ⇒ 允许试一次；over>0 或判盲 ⇒ 本批内永久弃用）。见 task 顶部 raw_slot_usable。
        auto entry_reachable = [](uint8_t slot) -> bool { return raw_slot_usable(slot); };
        // ── S6：环境前提被打破 = "三槽全部实测不可用"，这本身就是**充分判据** ─────────
        // 为什么不需要（也不可能）等"转满一圈"：可用性是**几何属性** —— 三个槽相对臂系的位置
        // 固定，转盘只换料、不换槽位；位姿停在错处时停窗号还会冻住 ⇒ 那个前置永远不满足
        // （第三轮就卡在这里：可用示教位=0、回退无去处、无限重试、既不出 result 也不收尾）。
        // 判据：可用示教位数 == 0（每槽都有事实且 over>0，或已判盲）⇒ **立即**上报环境前提
        // result=5（措辞保持"这不是取料失败，是车相对转盘的位置问题"）。单槽不可用仍走换位。
        auto env_premise_broken = []() -> bool { return arm_raws_usable_slot_count() == 0u; };
        for (;;) {
            // ── S0：STOP 优先于一切（红线）──────────────────────────────────────
            // 冻结 = 不再推进 + 不报 0x29（task_abort_freeze 的语义），由 task_tick 的
            // s_step_frozen 分支收尾。任何等待/重试路径都在 5ms 内回到这里。
            if (ctrl_stop_requested()) {
                s_step_frozen = true;
                LOG.println("[P] 原料取料被 STOP 冻结（无 0x29 回报）");
                break;
            }
            // ── R2-D4 回退的触发条件是【事实】，不是【失败】（用户裁决，最高优先）──────
            // 只要"当前所在示教位已被判不可用"（需求量出带 or 判盲）——**包括刚刚才测出来那一拍**——
            // 就立刻回退到最近可用示教位：不进看色等待、不等定位失败、不等 P1 超时。
            // 为什么必须这样：盲位姿上"没有可用候选框 ⇒ 追踪起不来 ⇒ 没有位姿矫正会话 ⇒
            // 定位失败分支永远进不去"⇒ 旧代码的"定位失败才回退"根本触发不了，只能干等被打死。
            // 回退不是失败，也不进缺色判定（缺色判据已改为物理停窗推进量，与等待时长无关）。
            if (!entry_reachable(s_raw_slot)) {
                char why[48];
                if (arm_raws_slot_is_blind(s_raw_slot)) {
                    snprintf(why, sizeof why, "已判盲（看不见料）");
                } else {
                    float over = 0.0f;
                    (void)arm_raws_slot_over_mm(s_raw_slot, &over);
                    snprintf(why, sizeof why, "超带 %.2fmm", (double)over);
                }
                if (env_premise_broken()) {
                    // S6: three slots all unusable = environment premise broken (geometric, sufficient, time-free).
                    LOG.printf("[P!] 原料示教位%u 已测不可用（%s），且**三槽全部不可用** ⇒ 上报环境前提："
                               "当前车位下臂够不到三槽任何料（result=%u）。这不是取料失败，"
                               "是车相对转盘的位置问题，当前无底盘纠位路径，需人工摆位后重发\n",
                               (unsigned)s_raw_slot, why, (unsigned)TASK_RES_RAW_UNREACH);
                    s_step_fail = TASK_RES_RAW_UNREACH;
                    break;
                }
                // 回退目标 = 任一可用示教位，与批次入口用同一个选择器
                // （避免"入口一套、回退另一套"）。
                uint8_t back = raw_any_usable_slot(0u);
                if (back == s_raw_slot || back == 0u) back = raw_any_usable_slot(s_raw_slot);
                if (back >= 1u && back <= RAW_SLOT_COUNT && go_entry(back)) {
                    LOG.printf("[P] 示教位%u 已测不可用（%s）⇒ 立刻回退到示教位%u（不在这里等）\n",
                               (unsigned)s_raw_slot, why, (unsigned)back);
                    s_raw_slot = back;
                    ++s_hop_n; s_hop_pending = true;   // M1：一次换位（等第一次观测判命中/白走）
                    continue;
                }
                // 有可用位子但这一拍没挪过去：只可能是运动被拒/轴忙（瞬时），或臂离线（真实故障）。
                // 瞬时 ⇒ 等一个停窗周期再试回退（不设次数配额）；离线 ⇒ 如实上报真实故障。
                if (!ctrl_is_present()) {
                    LOG.printf("[P!] 原料示教位%u 已测不可用（%s），且臂离线 ⇒ 无法回退：真实故障\n",
                               (unsigned)s_raw_slot, why);
                    s_step_fail = TASK_RES_ARM_ERR;
                    break;
                }
                LOG.printf("[P] 示教位%u 已测不可用（%s），可用示教位%u 本拍未挪成（运动被拒/轴忙）"
                           "⇒ %lums 后重试回退\n",
                           (unsigned)s_raw_slot, why, (unsigned)back,
                           (unsigned long)k_hop_wait_ms);
                raw_wait_ms(k_hop_wait_ms);
                continue;
            }
            // ── S1：定位会话把臂带走之后，回看色前必须**先回入口**（进 peek 前重跑判据）──
            // 覆盖所有"locate 结束"的路径：成功但颜色守卫作废、失败、不可达、被 STOP 中断后恢复。
            // 不做这一步的后果（第三轮实测）：臂停在 ψ142/d7.9，peek 在错误位姿里连续 189 次
            // 记录"示教位1 眼前色0"，停窗号冻结、判盲不触发、整批死锁。
            if (!at_entry(s_raw_slot)) {
                const float psi_now = ctrl_rotate_command_deg();
                const float d_now = ctrl_axis_mm(ARM_AXIS_EXTEND);
                if (go_entry(s_raw_slot)) {
                    LOG.printf("[P] 原料示教位%u 命令位姿偏离入口（ψ %.1f→%.1f / d %.1f→%.1f）"
                               "⇒ 先回入口再进看色（定位会话把臂带走过）\n",
                               (unsigned)s_raw_slot, (double)psi_now,
                               (double)ctrl_rotate_command_deg(), (double)d_now,
                               (double)ctrl_axis_mm(ARM_AXIS_EXTEND));
                    continue;   // 下一拍再按"在位判据"进 peek
                }
                if (!ctrl_is_present()) {
                    LOG.printf("[P!] 原料示教位%u 回入口失败且臂离线：真实硬件故障\n",
                               (unsigned)s_raw_slot);
                    s_step_fail = TASK_RES_ARM_ERR;
                    break;
                }
                LOG.printf("[P] 原料示教位%u 这一拍没回成入口（运动被拒/轴忙）⇒ %lums 后重试"
                           "（不判失败）\n",
                           (unsigned)s_raw_slot, (unsigned long)k_hop_wait_ms);
                raw_wait_ms(k_hop_wait_ms);
                continue;
            }
            arm_raws_slot_set(s_raw_slot);
            // ── ① 只看不动：把眼前这颗料看到"停稳"，拿它的颜色 ───────────────
            // 一次视觉伺服要 1.4~8s，而停窗只有 2~3.5s；用伺服去"看颜色"必然错过
            // 目标色出现的那个停窗（三停之间槽位上的颜色会换，追着测必然测到上一颗）。
            uint8_t face = 0;
            // step_start_ms = 等色诊断的锚点；target_color 非 0 时 peek 内会打印诊断（不终止）。
            const uint32_t t_peek = millis();   // M1：纯等/命中判定用
            result = arm_raws_peek_stable(&face, s_raw_color, s_step_start_ms);
            // M1（纯埋点，不参与任何判据）：等到"颜色≠目标"的这段时间 = 纯等；
            // 若刚挪过位，这第一次可采信观测就是"命中 / 白走"的判定点。
            if (result == VISION_SERVO_POSE_READY) {
                const bool is_target = (s_raw_color == 0u || face == s_raw_color);
                if (!is_target) s_wait_ms += (uint32_t)(millis() - t_peek);
                if (s_hop_pending) {
                    s_hop_pending = false;
                    if (is_target) ++s_hop_hit; else ++s_hop_waste;
                }
            }
            if (result == VISION_SERVO_BLIND_SLOT) {
                // R2-D3：该示教位判盲（有帧但 3s 零可用观测）——事实已在 getRaws 记下并弃用，
                // 这里只需回到循环顶部：**统一的"事实驱动回退"**会把我们挪到可用示教位
                // （不在盲位姿空等，也不在这里再写一套换位逻辑）。
                continue;
            }
            if (result == VISION_SERVO_STOPPED) {
                s_step_frozen = true;       // 0x02 STOP：唯一的"人为收尾"入口
                break;
            }
            if (result != VISION_SERVO_POSE_READY) {
                // A0-3：原料域一切中途异常都改"继续"——重新看色/回退可用位/重发抓帧，不判失败。
                // （peek 内部已自助：抓帧模式重发、palette 校验；这里只把状态打印出来。）
                LOG.printf("[P] 看色未拿到稳定观测（result=%u）⇒ 重新看色（不判失败）\n",
                           (unsigned)result);
                raw_wait_ms(ARM_RAW_PEEK_MS);
                continue;
            }
            const bool color_ok = (s_raw_color == 0u || face == s_raw_color);
            if (!color_ok) {
                // ── 止损（2026-11-02，用户裁决）：**颜色不对就原地继续看，不再挪位**───────────
                // 依据（①命题 + ③实测）：命题规定"转向每次随机"，而抓一件 3.3~5s 里臂在动、
                // 看不见转盘 ⇒ **抓完之后根本不可能知道它往哪边转过**（实测按"预测位"挪位
                // 6 次白走 4 次，命中 33% < 瞎猜的 50%）。于是：
                //   · 颜色≠目标 ⇒ 这一停不抓（给不抓的料定位是纯浪费），**原地继续看**；
                //   · "够不着/判盲 ⇒ 回退到可用位"照旧（那是可达性事实，不是预测）。
                LOG.printf("[P] 原料示教位%u 颜色%u≠目标%u ⇒ 原地继续看（不挪位）\n",
                           (unsigned)s_raw_slot, (unsigned)face, (unsigned)s_raw_color);
                if (env_premise_broken()) {
                    LOG.printf("[P!] 原料示教位%u 颜色%u≠目标%u，且**三槽全部不可用** ⇒ 上报环境前提："
                               "当前车位下够不到三槽任何料（result=%u）。这不是取料失败\n",
                               (unsigned)s_raw_slot, (unsigned)face, (unsigned)s_raw_color,
                               (unsigned)TASK_RES_RAW_UNREACH);
                    s_step_fail = TASK_RES_RAW_UNREACH;
                    break;
                }
                raw_wait_ms(ARM_RAW_PEEK_MS);
                continue;
            }
            // ── ② 颜色对：做**一次轻量定位**拿本次观测位姿 ────────────────────
            // **不复用上一件/上一停的位姿**：物料在槽里怎么摆本身有误差，槽位示教值只是
            // 入口。拿缓存位姿去抓，误差会按物料摆放误差累积；每件必须按本次观测修正
            // 一次（一次会话 1s 量级），比抓空重来便宜得多。
            // S2：把**peek 刚确认的那个目标色**交给定位会话 ⇒ 它按该色过滤（c=0 一律不算料）
            // 并在像素邻域里连续关联同一颗。以前这里传 0（不限色），定位于是锁到了画面里
            // 70px 的 c=0 大块（三环）把臂拉走。
            const uint32_t t_locate = millis();   // M1：定位合计
            result = arm_raws_locate_target(&pose, s_raw_color);
            s_locate_ms += (uint32_t)(millis() - t_locate);   // M1（纯埋点）
            if (result == VISION_SERVO_POSE_READY) {
                const uint8_t seen = arm_raws_last_observed_color();
                if (s_raw_color == 0u || seen == s_raw_color) {
                    // 交付位姿核对（唯一口径 arm_reach.h：转臂量程 + 伸缩可执行带）。
                    // A0-3：不可执行**不判失败**——不下降，重新看色再来（位姿由下一次观测重建）。
                    if (s_idx + 1 >= s_count || s_steps[s_idx + 1].type != TASK_STEP_POSE ||
                        !arm_raws_reach_ok_pose(pose.rotate_cmd_deg, pose.retract_mm)) {
                        LOG.printf("[P] 原料估计位姿不可执行（psi=%.2f d=%.2f）⇒ 不下降，重新看色再定位"
                                   "（不判失败）\n",
                                   (double)pose.rotate_cmd_deg, (double)pose.retract_mm);
                        raw_wait_ms(ARM_RAW_PEEK_MS);
                        continue;
                    }
                    LOG.printf("[P] 原料槽%u 颜色%u=目标 ⇒ 用本次观测位姿抓（每件一次轻量修正）\n",
                               (unsigned)s_raw_slot, (unsigned)seen);
                    break;
                }
                // 定位期间转盘又转走了（看到的已是下一颗）⇒ 回到看色，不拿错色去抓。
                LOG.printf("[P] 原料槽%u 定位期间颜色变成%u（目标%u）⇒ 回到看色\n",
                           (unsigned)s_raw_slot, (unsigned)seen, (unsigned)s_raw_color);
                continue;
            }
            if (result != VISION_SERVO_UNREACHABLE) {
                // A0-3：定位没交付（离线/运动失败/被拒）也**不判失败**——重新看色再来。
                // 只有真实硬件故障（轴 failed / 臂离线）才收尾（A0-4：能说清哪类前提被打破）。
                if (ctrl_axis_failed(ARM_AXIS_LIFT) || ctrl_axis_failed(ARM_AXIS_EXTEND) ||
                    !ctrl_is_present()) {
                    s_step_fail = TASK_RES_ARM_ERR;
                    LOG.printf("[P!] 原料定位失败且轴故障/臂离线（result=%u）：真实硬件故障\n",
                               (unsigned)result);
                    break;
                }
                if (result == VISION_SERVO_STOPPED) { s_step_frozen = true; break; }
                LOG.printf("[P] 原料定位未交付（result=%u）⇒ 重新看色/换可用位再来（不判失败）\n",
                           (unsigned)result);
                raw_wait_ms(ARM_RAW_PEEK_MS);
                continue;
            }
            // ── 够不着 = 常态（①命题：底盘停位误差 ⇒ 三槽整体平移）───────────────
            // 需求量已由 getRaws 存成**该示教位的在位事实**（未夹紧需求量，含超带量）。
            // 判据链：单槽出带 ⇒ 换示教位继续等；三个示教位都已知且都出带 ⇒ 整组够不着。
            // 注意：这里判的是"示教位集够不着"，与"哪个槽号"无关 —— 底盘误差是三槽共有的
            // 物理问题，出口也只有一个（result=5），日志里带槽号与未夹紧需求量。
            float over_here = 0.0f;
            const bool has_here = arm_raws_slot_over_mm(s_raw_slot, &over_here);
            if (env_premise_broken()) {
                // S6: all three unusable => environment premise (chassis-domain).
                LOG.printf("[P!] 原料示教位1..%u 全部出带或判盲（当前示教位%u 超带 %.2fmm）"
                           "⇒ 上报环境前提：当前车位下够不到三槽任何料（result=%u）。"
                           "这不是取料失败，当前无底盘纠位路径，需人工摆位后重发\n",
                           (unsigned)RAW_SLOT_COUNT, (unsigned)s_raw_slot,
                           (double)over_here, (unsigned)TASK_RES_RAW_UNREACH);
                s_step_fail = TASK_RES_RAW_UNREACH;
                break;
            }
            LOG.printf("[P] 原料示教位%u 本轮够不着：%s（超带 %.2fmm）⇒ 先量其它示教位/等转盘把料送进来"
                       "（停窗周期 %lums，%s）\n",
                       (unsigned)s_raw_slot,
                       has_here ? (over_here > 0.0f ? "实测需求量出可达带" : "需求量在带内但本轮未交付")
                                : "尚无在位事实",
                       (double)over_here, (unsigned long)k_hop_wait_ms,
                       (arm_raws_stop_period_ms() >= ARM_RAW_STOP_PERIOD_MIN_MS &&
                        arm_raws_stop_period_ms() <= ARM_RAW_STOP_PERIOD_MAX_MS)
                           ? "实测" : "命题区间中点兜底");
            // 够不着 ⇒ 换到可用示教位（可达性事实驱动）：
            uint8_t to = raw_any_usable_slot(s_raw_slot);
            if (to >= 1u && to <= RAW_SLOT_COUNT && to != s_raw_slot && go_entry(to)) {
                LOG.printf("[P] 原料示教位%u 够不着 ⇒ 挪到示教位%u 继续等目标色\n",
                           (unsigned)s_raw_slot, (unsigned)to);
                s_raw_slot = to;
                ++s_hop_n; s_hop_pending = true;   // M1
                continue;
            }
            raw_wait_ms(k_hop_wait_ms);
        }
        arm_raws_cam_idle();   // 本步退出：臂端相机回 STANDBY（A5 按需接入）
        // S0：STOP 冻结（冻结行已在循环里打印过）——不再推进、不报 0x29、不改成任何失败码。
        if (s_step_frozen) break;
        if (result == VISION_SERVO_STOPPED) {
            s_step_frozen = true;       // 冻结本步；task_abort_freeze 收尾，不产生 0x29
            break;
        }
        // 已按"环境前提被打破"上报的（result=5），别在下面的兜底里改成 ARM_ERR。
        if (s_step_fail == TASK_RES_RAW_UNREACH) break;
        if (result != VISION_SERVO_POSE_READY) {
            // A0-3：走到这里说明已经过循环里的继续分支 ⇒ 只可能是轴故障/离线（真实硬件）。
            s_step_fail = TASK_RES_ARM_ERR;
            LOG.printf("[P!] 原料位姿获取失败 result=%u 且无可用继续路径：核对轴/链路\n",
                       (unsigned)result);
            break;
        }
        // 交付位姿核对在循环内（见"颜色==目标"分支）：不可执行时重新看色，不在这里收尾。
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
                // 入口不可用时本函数不会收尾（A0-2）：它保持原位子继续走看色循环，
                // 由循环里的"环境前提被打破"门槛决定是否上报（result=5）。
                (void)raw_batch_begin_item();
                return;
            }
            finish(TASK_RES_OK);
        }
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
    case TASK_RES_RAW_UNREACH: return "RAW_UNREACH";
    default:                 return "?";
    }
}
