// ── 取放任务状态机：抓取 / 放置 / 车载物料盘（从旧 manip.cpp 迁入）──────
// 设计全文 docs/机械臂模块设计.md §5.8/§7。
//
// 非阻塞 tick 驱动：每步 = 下发命令（一次）→ 等到位/延时 → 推进。
// 等待完成/真实故障，不按累计时长中断；视觉暂停保留本步，STOP 冻结。
// 舵机完整目标一次直写，等待估算到位；轴闭环完成由 ctrl_axis_busy 供给，
// 真实故障经 ctrl_axis_failed 报告。
//
// 步表在动作启动时展开到 RAM（STACK 层数、PICK 槽位和 ONBOARD 环号是运行时参数，
// 需要代入计算目标位置/角度），模板本身是静态占位值——所有角度/位置待实机标定。
//
// 单位口径：模板里的 LIFT/EXTEND 值是**编码器计数**（与 config/manip.h 的宏同口径，
// 待标定占位）。它们在下发前经下方 lift_mm/ext_mm 换成 mm 交给 ctrl；
// 本文件不再直接持有任何器件句柄，"计数"只作为模板数据存在。

#include "manip/arm/task/task.h"

#include <Arduino.h>
#include <string.h>

#include "chassis_config.h"        // 全部 MANIP_*/ARM_*/SERVO_* 宏
#include "manip/arm/ctrl/ctrl.h"     // 唯一运动入口
#include "manip/arm/task/effector.h"    // 末端与物料盘（2026-10-15 从 ctrl 迁入本层）
#include "manip/arm/getring/getring.h"  // 定位结果（取环路径的唯一来源）
#include "manip/arm/task/chain.h"       // 链式取放（三环：定位→取料→放料，轨迹连续）

// ── 步定义 ─────────────────────────────────────────────────
typedef enum {
    ARM_TASK_STEP_SERVO  = 0,  // 舵机一次直写目标后等待估算到位
    ARM_TASK_STEP_LIFT   = 1,  // 抬臂到绝对脉冲
    ARM_TASK_STEP_EXTEND = 2,  // 伸缩到绝对脉冲
    ARM_TASK_STEP_WAIT   = 3,  // 纯延时（夹爪稳定等）
    // 扫描并对中指定环，**记录**结果位姿。臂模块内部完成，本模块只
    // 经 getring 取结果，不参与任何一步几何计算（与定位同款收口）。
    ARM_TASK_STEP_ALIGN = 4,
} arm_task_step_type_t;

// 视觉对中步的记录结果：对中完成时抓下这一组位姿，供后续"原路返回"用。
// 为什么必须运行时记录、不能在宏里写死：环位姿是**每次对中算出来的**，
// 随物料/场地/初位姿变化，写死就没有意义。这也正是"返回圆环"不能用
// 固定常量的原因。
// 单位口径：本文件只用 mm 与度（见 arm_pose_t），不再出现编码器计数。
static float s_ring_psi_deg = 0.0f;  // 保存完整命令角，不能读整度遥测用于回程
static float s_ring_lower_mm = 0.0f;
static float s_ring_retract_mm = 0.0f;
static bool  s_ring_pose_valid = false;

typedef struct {
    uint8_t  type;
    uint8_t  servo;       // SERVO 步的舵机 id（arm_servo_id_t）
    float    angle_deg;   // SERVO 步目标角
    float    mm;          // LIFT/RETRACT 目标的绝对位置（mm；零点语义同 arm_pose_t）
    uint16_t wait_ms;     // 仅WAIT步延时；其他步为0，不设截止时间
} arm_task_step_t;

// 模板取值仍是 config/manip.h 的**编码器计数**宏（标定真值在那里），
// 进模板时一次性换算成 mm —— 之后本文件全程只有 mm。
#define ST_SERVO(id, deg)      { ARM_TASK_STEP_SERVO,  (id), (deg), 0.0f, 0 }
#define ST_LIFT(p)            { ARM_TASK_STEP_LIFT,   0, 0.0f, (float)(p) / ARM_LIFT_COUNTS_PER_MM, 0 }
#define ST_EXTEND(p)          { ARM_TASK_STEP_EXTEND, 0, 0.0f, (float)(p) / ARM_EXTEND_COUNTS_PER_MM, 0 }
#define ST_WAIT(to)            { ARM_TASK_STEP_WAIT,   0, 0.0f, 0.0f, (to) }

// ── 动作模板（占位值，待实机标定；语义见 docs/机械臂模块设计.md）────
// STOW/HOME：收拢 = 松爪 → 缩回 → 转回 → 升顶。
// HOME 与 STOW 的机械序列一致：零点重定**不在这里做**。
//    原因（2026-10-08 用户红线）：校准语义必须完整收敛在 arm 内、且只能影响自己那根轴，
//    绝不允许"构建一个步骤表"这种副作用去悄悄重置零点。零点的建立只有一条入口——
//    device 的软接触回零（顶到收拢极限后就地置零），单独下发、单独上报。
static const arm_task_step_t s_tmpl_stow[] = {
    ST_SERVO(ARM_SERVO_GRIPPER,    SERVO_GRIPPER_OPEN_DEG),
    ST_EXTEND(ARM_EXTEND_HOME_PULSES),
    ST_SERVO(ARM_SERVO_ROTATE, ARM_ROT_HOME_DEG),
    ST_LIFT(ARM_LIFT_STOW_PULSES),
};

// PICK_TURNTABLE(slot)：盘转槽位 → 降到转臂安全高度 → 转臂对准 → 伸出
// → 收到 50° 开度 → 降到抓取高度 → 闭爪 → 稳定 → 提到收拢高度（持料运输姿态）。
// 每一步都是安全前提，不是多余动作：
//   ① 先降到 45mm 再转臂：夹爪在物料上方、转臂扫过时打不到物料；
//   ② 伸到位后把夹爪收到 50°：90° 张开伸进物料盘会打倒相邻物料；
//   ③ 提起后停 2mm（收拢位）：撞壁/转身不会打倒其它物料。
static const arm_task_step_t s_tmpl_pick[] = {
    ST_SERVO(ARM_SERVO_TRAY, 0.0f /*槽位角运行时代入*/),
    ST_LIFT(ARM_LIFT_TURNTABLE_SAFE_PULSES),
    ST_SERVO(ARM_SERVO_ROTATE, ARM_ROT_TURNTABLE_DEG),
    ST_EXTEND(ARM_EXTEND_PICK_PULSES),
    ST_SERVO(ARM_SERVO_GRIPPER, SERVO_GRIPPER_APPROACH_DEG), // 伸到位后收到 50°：90° 会打倒相邻物料
    ST_LIFT(ARM_LIFT_PICK_PULSES),
    ST_SERVO(ARM_SERVO_GRIPPER, SERVO_GRIPPER_CLOSE_DEG),
    ST_WAIT(GRIP_SETTLE_MS),
    ST_LIFT(ARM_LIFT_CARRY_PULSES),
};

// PLACE_RING / STACK(level)：转臂对准 → 伸出 → 降到放料高 → 松爪 →
// 稳定 → 升顶 → 缩回 → 转回（空臂收拢姿态）。
static const arm_task_step_t s_tmpl_place[] = {
    ST_SERVO(ARM_SERVO_ROTATE, ARM_ROT_RING_DEG),
    ST_EXTEND(ARM_EXTEND_PLACE_PULSES),
    ST_LIFT(0 /*放料高运行时代入*/),
    ST_SERVO(ARM_SERVO_GRIPPER, SERVO_GRIPPER_OPEN_DEG),
    ST_WAIT(GRIP_SETTLE_MS),
    ST_LIFT(ARM_LIFT_STOW_PULSES),
    ST_EXTEND(ARM_EXTEND_HOME_PULSES),
    ST_SERVO(ARM_SERVO_ROTATE, ARM_ROT_HOME_DEG),
};

// 步索引必须与 s_tmpl_pick[] 的下标严格对应（差一位就会改错参数：
// 2026-10-19 实测槽2 伸缩没生效的根因就是 EXTEND 写成 4，实际是下标 3）。
//   [0]槽位角 [1]降45mm [2]转臂 [3]伸缩 [4]夹爪50° [5]降抓取高 [6]闭爪 [7]稳定 [8]提料
#define PICK_STEP_TRAY_ANGLE 0
#define PICK_STEP_ROTATE     2
#define PICK_STEP_EXTEND     3

// 逐槽取料参数：三槽运动序列相同，只有转臂角与伸缩读数不同（2026-10-18 现场示教）。
static void pick_slot_params(uint8_t slot, float *rot_deg, int32_t *ext_pulses) {
    switch (slot) {
    case 1:  *rot_deg = ARM_ROT_TURNTABLE_SLOT1_DEG; *ext_pulses = ARM_EXTEND_PICK_SLOT1_PULSES; break;
    case 2:  *rot_deg = ARM_ROT_TURNTABLE_SLOT2_DEG; *ext_pulses = ARM_EXTEND_PICK_SLOT2_PULSES; break;
    default: *rot_deg = ARM_ROT_TURNTABLE_SLOT3_DEG; *ext_pulses = ARM_EXTEND_PICK_SLOT3_PULSES; break;
    }
}

// 对外复用入口（chain.cpp 用它，保证"取料位姿只有一份口径"）。
bool arm_task_pick_slot_params(uint8_t slot, float *rot_deg, int32_t *ext_pulses) {
    if (slot < 1 || slot > ARM_TRAY_SLOT_COUNT || !rot_deg || !ext_pulses) return false;
    pick_slot_params(slot, rot_deg, ext_pulses);
    return true;
}
bool arm_task_pick_slot_tray_deg(uint8_t slot, float *tray_deg) {
    if (slot < 1 || slot > ARM_TRAY_SLOT_COUNT || !tray_deg) return false;
    const float deg = effector_tray_slot_deg(slot);
    if (deg < 0.0f) return false;
    *tray_deg = deg;
    return true;
}
#define PLACE_STEP_LIFT      2   // s_tmpl_place 中放料高的步索引

// PICK_ONBOARD：张爪→车载夹取位上方50mm→扫描并对中记录→抬回横移安全高度
// →恢复车载伸缩/转臂→下降夹取→闭爪稳定→抬回安全高度
// →恢复本轮环伸缩/完整命令角→下降放料→张爪稳定→在落点上升50mm。
// 横向转移先抬升完成；抓取后不再对中，避免带料遮挡相机重算落点。
static const arm_task_step_t s_tmpl_onboard[] = {
    ST_SERVO(ARM_SERVO_GRIPPER, SERVO_GRIPPER_OPEN_DEG), // 0
    ST_LIFT(ARM_ONBOARD_TRANSFER_PULSES),                // 1
    { ARM_TASK_STEP_ALIGN, 0, 0.0f, 0.0f, 0 },           // 2
    ST_LIFT(ARM_ONBOARD_TRANSFER_PULSES),                // 3
    ST_EXTEND(ARM_ONBOARD_EXTEND_PULSES),                // 4
    ST_SERVO(ARM_SERVO_ROTATE, ARM_ONBOARD_PSI_DEG), // 5
    ST_LIFT(ARM_ONBOARD_LIFT_PULSES),                    // 6
    ST_SERVO(ARM_SERVO_GRIPPER, SERVO_GRIPPER_CLOSE_DEG),// 7
    ST_WAIT(GRIP_SETTLE_MS),                                                 // 8
    ST_LIFT(ARM_ONBOARD_TRANSFER_PULSES),                // 9
    ST_EXTEND(0 /*本轮环位*/),                           // 10
    ST_SERVO(ARM_SERVO_ROTATE, 0.0f /*本轮环角+高侧余量*/),// 11
    ST_SERVO(ARM_SERVO_ROTATE, 0.0f /*本轮完整环角*/),// 12
    ST_LIFT(0 /*本轮环位*/),                             // 13
    ST_SERVO(ARM_SERVO_GRIPPER, SERVO_GRIPPER_OPEN_DEG), // 14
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
// 站位角一旦被抬到软上限之上，模板第一步就会被 ctrl_rotate_to_deg 拒绝 ⇒ 届时整个
// PLACE_RING/STACK 静默失败。放在编译期挡，不给运行时才发现的机会。
static_assert(ARM_ROT_RING_DEG <= ARM_ROT_SOFT_MAX_DEG,
              "ARM_ROT_RING_DEG exceeds ARM_ROT_SOFT_MAX_DEG");
static_assert(ARM_ROT_TURNTABLE_DEG <= ARM_ROT_SOFT_MAX_DEG &&
              ARM_ROT_HOME_DEG <= ARM_ROT_SOFT_MAX_DEG,
              "arm station angle exceeds ARM_ROT_SOFT_MAX_DEG");

// ── 状态机 ─────────────────────────────────────────────────
static arm_task_step_t s_steps[MANIP_MAX_STEPS];
static uint8_t  s_count = 0;
static uint8_t  s_idx = 0;
static uint8_t  s_action = 0;
static uint8_t  s_locate_count = 0;   // 0x20 action=8 三环批量定位：已交付环数
static arm_ring_pose_result_t s_locate_results[3];  // 已交付位姿（环3/环2/环1 顺序）
static uint8_t  s_requested_ring_no = 0;
static bool     s_running = false;
static bool     s_issued = false;      // 当前步命令是否已下发
static uint8_t  s_step_fail = ARM_TASK_RES_OK;  // 步下发即失败（臂离线等）
static uint32_t s_step_start_ms = 0;
static bool     s_step_settled = false;   // 本步到位后是否已进入稳定窗
static uint32_t s_settle_ms = 0;          // 稳定窗起点

// 步与步之间的稳定间隔。取 150ms：远大于 device 的 20ms 闭环周期
// 与主循环周期，足以让闭环收尾清掉 active 标志。
#define TASK_STEP_SETTLE_MS 150
static arm_task_result_cb_t s_cb = NULL;

void arm_task_set_result_cb(arm_task_result_cb_t cb) { s_cb = cb; }

bool arm_task_init(void) {
    s_running = false;
    s_idx = 0;
    s_count = 0;
    s_issued = false;
    s_step_settled = false;
    s_step_fail = ARM_TASK_RES_OK;
    s_ring_pose_valid = false;
    return true;
}

bool arm_task_busy(void)   { return s_running || chain_busy(); }

uint8_t arm_task_locate_ring_count(void) { return s_locate_count; }

bool arm_task_locate_ring_get(uint8_t idx, arm_pose_t *pose, uint8_t *ring_no) {
    if (idx >= s_locate_count) return false;
    const arm_ring_pose_result_t &r = s_locate_results[idx];
    if (!r.pose_valid || !r.verified) return false;
    if (pose) *pose = r.pose;
    if (ring_no) *ring_no = r.ring_no;
    return true;
}

// 展开动作模板到 s_steps。返回步数；0 = 动作/参数非法。
// 本函数**只构建步骤表，不产生任何副作用**（尤其不得置零，见上注）。
static uint8_t build_steps(uint8_t action, uint8_t param) {
    switch ((arm_task_type_t)action) {
    case ARM_TASK_STOW:
        memcpy(s_steps, s_tmpl_stow, sizeof s_tmpl_stow);
        return sizeof s_tmpl_stow / sizeof s_tmpl_stow[0];

    case ARM_TASK_HOME:
        // 与 STOW 同序列：零点由完整校准（软接触回零）单独建立（见上注）。
        memcpy(s_steps, s_tmpl_stow, sizeof s_tmpl_stow);
        return sizeof s_tmpl_stow / sizeof s_tmpl_stow[0];

    case ARM_TASK_PICK_TURNTABLE: {
        if (param < 1 || param > ARM_TRAY_SLOT_COUNT) return 0;
        const float slot_deg = effector_tray_slot_deg(param);
        if (slot_deg < 0.0f) return 0;
        memcpy(s_steps, s_tmpl_pick, sizeof s_tmpl_pick);
        s_steps[PICK_STEP_TRAY_ANGLE].angle_deg = slot_deg;
        float rot_deg = ARM_ROT_TURNTABLE_SLOT1_DEG;
        int32_t ext_pulses = ARM_EXTEND_PICK_SLOT1_PULSES;
        pick_slot_params(param, &rot_deg, &ext_pulses);
        s_steps[PICK_STEP_ROTATE].angle_deg = rot_deg;
        s_steps[PICK_STEP_EXTEND].mm = (float)ext_pulses / ARM_EXTEND_COUNTS_PER_MM;
        return sizeof s_tmpl_pick / sizeof s_tmpl_pick[0];
    }

    case ARM_TASK_PICK_ONBOARD:
        if (param > 3) return 0; // 0=任一环，1..3=指定编号
        // 每次启动都清记录：上一次的环位姿不能复用（物料/场地会变），
        // 且必须在第 1 步对中 DONE 时被重新写入，否则回程步拿到脏值。
        s_ring_pose_valid = false;
        memcpy(s_steps, s_tmpl_onboard, sizeof s_tmpl_onboard);
        return sizeof s_tmpl_onboard / sizeof s_tmpl_onboard[0];

    case ARM_TASK_PLACE_RING:
        memcpy(s_steps, s_tmpl_place, sizeof s_tmpl_place);
        s_steps[PLACE_STEP_LIFT].mm = ARM_LIFT_RING_BASE_PULSES / ARM_LIFT_COUNTS_PER_MM;
        return sizeof s_tmpl_place / sizeof s_tmpl_place[0];

    case ARM_TASK_STACK: {
        if (param < 1 || param > 3) return 0;
        // 放料高 = 基础高 + (层-1)×层增量（两宏均可为负，方向待实机标定）
        int32_t lift = ARM_LIFT_RING_BASE_PULSES
                     + (int32_t)(param - 1) * ARM_LIFT_STACK_STEP_PULSES;
        if (lift < ARM_LIFT_MIN_PULSES) lift = ARM_LIFT_MIN_PULSES;
        if (lift > ARM_LIFT_MAX_PULSES) lift = ARM_LIFT_MAX_PULSES;
        memcpy(s_steps, s_tmpl_place, sizeof s_tmpl_place);
        s_steps[PLACE_STEP_LIFT].mm = (float)lift / ARM_LIFT_COUNTS_PER_MM;
        return sizeof s_tmpl_place / sizeof s_tmpl_place[0];
    }

    default:
        return 0;
    }
}

bool arm_task_start(uint8_t action, uint8_t param) {
    // 拒绝原因必须可见：静默 false 只会让上层看到"启动失败"，无法区分
    // "序列在跑 / 定位链没清干净 / 参数非法"。
    if (s_running) {
        Serial.printf("[P!] %s 启动被拒：上一序列还在跑\n", arm_task_action_name(action));
        return false;
    }
    if (getring_busy()) {
        Serial.printf("[P!] %s 启动被拒：定位链仍在跑（未清干净）\n",
                      arm_task_action_name(action));
        return false;
    }
    // 三环批量定位（0x20 action=8）：纯定位、不取放；三环位姿写进 getring 环表，
    // 由底盘域（0x17 航向订正）经 arm_locate_ring_get() 读取。不走静态步表/链式状态机。
    if (action == ARM_TASK_LOCATE_RINGS) {
        if (!ctrl_is_calibrated() || !ctrl_is_present() || ctrl_is_faulted()) {
            Serial.println("[P!] LOCATE_RINGS 启动被拒：臂未校准/离线/故障");
            return false;
        }
        getring_request_t req;
        if (!getring_make_pick_request(0, &req)) return false;
        // 链式模式：沿用实机验证过的环3→环2→环1 定位链（逐环交付、几何递推，
        // 不依赖视觉环号），本动作只取走三环位姿、不做取放。
        req.chain_mode = 1;
        if (!getring_start(&req)) {
            Serial.println("[P!] LOCATE_RINGS 定位启动被拒（定位链忙/构型非法）");
            return false;
        }
        s_locate_count = 0;
        memset(s_locate_results, 0, sizeof(s_locate_results));
        s_action = action;
        s_running = true;
        s_count = 0;
        s_idx = 0;
        s_issued = false;
        s_step_settled = false;
        s_step_fail = ARM_TASK_RES_OK;
        Serial.println("[P] LOCATE_RINGS 启动（三环批量定位，纯定位不取放）");
        return true;
    }

    // 链式取放由自己的状态机推进（步表在运行时按每环的位姿构建），不走静态步表。
    if (action == ARM_TASK_CHAIN_PICK) {
        if (!chain_start()) return false;
        s_action = action;
        return true;
    }
    const uint8_t n = build_steps(action, param);
    if (n == 0) return false;
    s_count = n;
    s_idx = 0;
    s_action = action;
    s_requested_ring_no = (action == ARM_TASK_PICK_ONBOARD) ? param : 0;
    s_issued = false;
    s_step_settled = false;
    s_step_fail = ARM_TASK_RES_OK;
    s_running = true;
    Serial.printf("[P] %s(param=%u) 启动，%u 步\n",
                  arm_task_action_name(action), (unsigned)param, (unsigned)n);
    return true;
}

// 失败回安全态：best-effort 火控即发（不等到位），随后由上层决定重试。
// 臂离线时跳过臂动作（ctrl 自身也会拒绝并打印）。
static void recover_safe(void) {
    effector_gripper_open();   // 松爪防夹料硬拽
    ctrl_rotate_to_deg(ARM_ROT_HOME_DEG);                      // 转回安全角（未校准则被拒）
    if (ctrl_is_present()) {
        ctrl_retract_to_mm(ARM_EXTEND_HOME_PULSES / ARM_EXTEND_COUNTS_PER_MM);
        ctrl_lower_to_mm(ARM_LIFT_STOW_PULSES / ARM_LIFT_COUNTS_PER_MM);
    }
    Serial.println("[P!] 序列失败，已发回安全态命令（best-effort）");
}

static void finish(uint8_t result) {
    s_running = false;
    Serial.printf("[P] %s → %s\n",
                  arm_task_action_name(s_action), arm_task_result_name(result));
    if (s_cb) s_cb(s_action, result);
}

static void fail_sequence(uint8_t result) {
    if (s_action == ARM_TASK_PICK_ONBOARD) {
        // 带料/低位失败不盲目松爪或横摆：保留夹爪目标，只停轴和定位流程。
        getring_abort();
        ctrl_stop();
        Serial.println("[P!] PICK_ONBOARD 失败：停止，保留夹爪与转臂目标，等待人工处理");
    } else {
        recover_safe();
    }
    finish(result);
}

// 下发当前步命令。下发即失败（臂离线/TX 失败）记到 s_step_fail。
static void issue_step(const arm_task_step_t *st) {
    if (s_action == ARM_TASK_PICK_ONBOARD && s_idx > 2 && !s_ring_pose_valid) {
        s_step_fail = ARM_TASK_RES_INTERNAL; return;
    }
    Serial.printf("[P] %s 步%u/%u type=%u psi=%.3f pos=%ld\n",
                  arm_task_action_name(s_action), (unsigned)s_idx + 1, (unsigned)s_count,
                  (unsigned)st->type, (double)st->angle_deg, (double)st->mm);
    switch ((arm_task_step_type_t)st->type) {
    case ARM_TASK_STEP_SERVO: {
        // 转臂与其他舵机分开走：转臂必须过 ctrl 的校准闸门与软件上限
        // （保证上电后该路舵机的第一个信号只能是完整校准的回 0 信号），
        // 夹爪/物料盘走通用的受控入口。两者都不许绕过 ctrl 直写器件。
        const bool ok = (st->servo == ARM_SERVO_ROTATE)
                      ? ctrl_rotate_to_deg(st->angle_deg)
                      : ((st->servo == ARM_SERVO_GRIPPER)
                         ? effector_gripper_set_deg(st->angle_deg)
                         : (st->servo == ARM_SERVO_TRAY
                            ? effector_tray_set_deg(st->angle_deg)
                            : false));
        if (!ok) s_step_fail = ARM_TASK_RES_INTERNAL;
        break;
    }
    case ARM_TASK_STEP_LIFT:
    case ARM_TASK_STEP_EXTEND: {
        const bool ok = (st->type == ARM_TASK_STEP_LIFT)
                      ? ctrl_lower_to_mm(st->mm)
                      : ctrl_retract_to_mm(st->mm);
        if (!ctrl_is_present() || !ok) {
            s_step_fail = ARM_TASK_RES_ARM_ERR;
            Serial.printf("[P!] %s 第 %u 步臂命令失败（offline/TX）\n",
                          arm_task_action_name(s_action), (unsigned)s_idx + 1);
        }
        break;
    }
    case ARM_TASK_STEP_ALIGN:
        // 生产链由 ESP32 自己扫描、选环、对齐；task 只消费最终可执行位姿。
        {
            getring_request_t request = {};
            if (!getring_make_pick_request(s_requested_ring_no, &request) ||
                !getring_start(&request)) {
                s_step_fail = ARM_TASK_RES_ARM_ERR;
                Serial.println("[P!] PICK_ONBOARD 扫描定位启动被拒（未校准/离线/轴忙/构型非法）");
            }
        }
        break;
    case ARM_TASK_STEP_WAIT:
        break;   // 纯延时，无命令
    }
}

void arm_task_tick(void) {
    // 链式取放走自己的状态机（步表运行时构建）；与静态步表互斥，不会同时跑。
    chain_tick();
    // 链式结束（完成/失败）由这里转成 0x29 上报 —— 与静态步表同一出口，
    // 上位机不需要区分两条链的结果口径。被 0x02 STOP 冻结的不上报。
    {
        uint8_t cres = ARM_TASK_RES_OK;
        if (chain_take_result(&cres)) {
            Serial.printf("[P] %s → %s\n",
                          arm_task_action_name(ARM_TASK_CHAIN_PICK),
                          arm_task_result_name(cres));
            if (s_cb) s_cb(ARM_TASK_CHAIN_PICK, cres);
        }
    }
    // 三环批量定位（chain_mode=1）：逐环取走定位结果 → getring_next() 推进下一环。
    // 取满 3 个已验证位姿才算成功；环位姿留在 getring 环表里供底盘 0x17 读取。
    if (s_running && s_action == ARM_TASK_LOCATE_RINGS) {
        if (getring_result_available()) {
            arm_ring_pose_result_t res;
            if (!getring_take_result(&res) || !res.pose_valid || !res.verified) {
                Serial.println("[P!] LOCATE_RINGS 定位结果不可用（未通过最终确认）");
                getring_abort();
                finish(ARM_TASK_RES_ARM_ERR);
                return;
            }
            s_locate_results[s_locate_count] = res;
            ++s_locate_count;
            Serial.printf("[P] LOCATE_RINGS 收到 %u/3（ψ=%.2f d=%.2f z=%.2f）\n",
                          (unsigned)s_locate_count, (double)res.pose.rotate_cmd_deg,
                          (double)res.pose.retract_mm, (double)res.pose.lower_mm);
            if (s_locate_count >= 3) { finish(ARM_TASK_RES_OK); return; }
            (void)getring_next();       // 轴还在收尾时返回 false，下一拍再试
            return;
        }
        getring_status_t st;
        getring_get_status(&st);
        if (st.state == GETRING_FAILED) {
            Serial.printf("[P!] LOCATE_RINGS 失败 reason=%u（已收到 %u/3）\n",
                          (unsigned)st.reason, (unsigned)s_locate_count);
            finish(ARM_TASK_RES_ARM_ERR);
            return;
        }
        if (st.state == GETRING_DONE) {
            finish(s_locate_count >= 3 ? ARM_TASK_RES_OK : ARM_TASK_RES_ARM_ERR);
            return;
        }
        if (st.state == GETRING_PAUSED && s_locate_count < 3) {
            (void)getring_next();
            return;
        }
        return;   // 定位链推进中
    }

    if (!s_running || s_idx >= s_count) return;
    arm_task_step_t *st = &s_steps[s_idx];

    if (!s_issued) {
        s_issued = true;
        s_step_fail = ARM_TASK_RES_OK;
        s_step_start_ms = millis();
        issue_step(st);
    }

    if (s_step_fail != ARM_TASK_RES_OK) {
        fail_sequence(s_step_fail);
        return;
    }

    bool done = false;
    switch ((arm_task_step_type_t)st->type) {
    case ARM_TASK_STEP_ALIGN: {
        // 定位结果由 getring 交付（本模块不认识 align 的内部状态）：
        //   · 有结果 ⇒ 拿到一个 **已验证** 的可执行位姿，锁成本轮环位姿；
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
                    // 落点合法性（公共口径是 mm）：越界/未到位/轴故障一律拒绝继续夹取。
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
                        Serial.println("[P!] PICK_ONBOARD 落点无效，拒绝继续夹取");
                        fail_sequence(ARM_TASK_RES_ARM_ERR); return;
                    }
                    s_ring_pose_valid = true;
                    s_steps[ONBOARD_STEP_CLEAR_LIFT].mm = clear_mm;
                    s_steps[ONBOARD_STEP_PRELOAD_PSI].angle_deg = preload_psi;
                    s_steps[ONBOARD_STEP_REST_PSI].angle_deg = s_ring_psi_deg;
                    s_steps[ONBOARD_STEP_REST_EXT].mm = s_ring_retract_mm;
                    s_steps[ONBOARD_STEP_REST_LIFT].mm = s_ring_lower_mm;
                    Serial.printf("[P] 记录环位姿 psi=%.2f lower=%.2fmm retract=%.2fmm\n",
                                  (double)s_ring_psi_deg, (double)s_ring_lower_mm,
                                  (double)s_ring_retract_mm);
                } else {
                    Serial.println("[P!] PICK_ONBOARD 定位结果不可用（未通过最终确认）");
                    fail_sequence(ARM_TASK_RES_ARM_ERR); return;
                }
            } else if (!getring_busy()) {
                Serial.println("[P!] PICK_ONBOARD 定位中止或运动故障，无可执行位姿");
                fail_sequence(ARM_TASK_RES_ARM_ERR); return;
            }
        }
        done = s_ring_pose_valid;
        break;
    }
    case ARM_TASK_STEP_SERVO:
        // 舵机无位置反馈：到位是"命令已下发 + 斜坡走完预估"，由 ctrl 统一给出。
        done = !ctrl_servo_busy(st->servo);
        break;
    case ARM_TASK_STEP_LIFT:
        if (ctrl_axis_failed(ARM_AXIS_LIFT)) { fail_sequence(ARM_TASK_RES_ARM_ERR); return; }
        done = !ctrl_axis_busy(ARM_AXIS_LIFT);
        break;
    case ARM_TASK_STEP_EXTEND:
        if (ctrl_axis_failed(ARM_AXIS_EXTEND)) { fail_sequence(ARM_TASK_RES_ARM_ERR); return; }
        done = !ctrl_axis_busy(ARM_AXIS_EXTEND);
        break;
    case ARM_TASK_STEP_WAIT:
        done = (uint32_t)(millis() - s_step_start_ms) >= st->wait_ms;
        break;
    }

    // 到位后先过一道稳定窗再推进下一步。
    // ⚠ 为什么必须要有：ctrl 的 "在动" 与本模块判到的 "到位" 不是同一拍看到的
    //   （task_tick 的推进与 ctrl_tick 的闭环收尾在同一主循环，先后顺序决定可见性）。
    //   当相邻两步目标非常接近时（实测第 3 步 55893 → 第 4 步回程 55504，只差
    //   389 counts ≈ 0.7mm），第 3 步几乎不产生位移就判到位，第 4 步立刻下发就
    //   撞上 "EXT 速度闭环进行中，新命令拒绝" ⇒ 序列假失败。
    //   有了这个窗口，闭环收尾一定已经跑完、active 已清。
    if (done) {
        if (!s_step_settled) {
            s_step_settled = true;
            s_settle_ms = millis();
            return;
        }
        if ((int32_t)(millis() - s_settle_ms) < TASK_STEP_SETTLE_MS) return;
        s_step_settled = false;
        s_idx++;
        s_issued = false;
        if (s_idx >= s_count) finish(ARM_TASK_RES_OK);
        return;
    }
}

void arm_task_abort_freeze(void) {
    if (s_running && s_action == ARM_TASK_LOCATE_RINGS) {
        getring_abort();
        s_running = false;   // 冻结：不回报 0x29
        s_locate_count = 0;
        Serial.println("[P] LOCATE_RINGS 被 STOP 冻结（无 0x29 回报）");
        return;
    }
    if (chain_busy()) {
        chain_freeze();   // 冻结：臂停轴、不再推进、不回报（0x02 STOP 语义）
        return;
    }
    if (!s_running) return;
    s_running = false;   // 冻结：不再推进、不回报（设计 §三 0x02 STOP 语义）
    Serial.printf("[P] %s 被 STOP 冻结（无 0x29 回报）\n",
                  arm_task_action_name(s_action));
}

const char *arm_task_action_name(uint8_t action) {
    switch ((arm_task_type_t)action) {
    case ARM_TASK_PICK_TURNTABLE: return "PICK_TURNTABLE";
    case ARM_TASK_PLACE_RING:     return "PLACE_RING";
    case ARM_TASK_STACK:          return "STACK";
    case ARM_TASK_STOW:           return "STOW";
    case ARM_TASK_HOME:           return "HOME";
    case ARM_TASK_PICK_ONBOARD:   return "PICK_ONBOARD";
    case ARM_TASK_CHAIN_PICK:     return "CHAIN_PICK";
    case ARM_TASK_LOCATE_RINGS:   return "LOCATE_RINGS";
    default:                       return "?";
    }
}

const char *arm_task_result_name(uint8_t result) {
    switch ((arm_task_result_t)result) {
    case ARM_TASK_RES_OK:        return "OK";
    case ARM_TASK_RES_TIMEOUT:   return "TIMEOUT";
    case ARM_TASK_RES_ARM_ERR:   return "ARM_ERR";
    case ARM_TASK_RES_BAD_PARAM: return "BAD_PARAM";
    case ARM_TASK_RES_INTERNAL:  return "INTERNAL";
    default:                  return "?";
    }
}
