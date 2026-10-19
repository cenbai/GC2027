// ── chain：三环链式取放（定位一环 → 取料 → 放料 → 下一环）─────────────
// 为什么独立成文件、不用 task 的静态步表：
//   ① 每一环的目标位姿都是**运行时**从视觉定位拿到的（环位姿随摆位改变），
//      静态步表表达不了；
//   ② 环 ↔ 物料槽的对应关系是**运行时**下发的（命题：物料按任务码颜色/顺序
//      摆放、转盘停位随机），不是常量；
//   ③ 上一版把链路硬塞进 task 的 s_steps 下标（ONBOARD_STEP_*），越界写坏了
//      步表，序列永远等不到 s_ring_pose_valid ⇒ 卡死。本文件用**自己的**步数组。
//
// 分工（红线，与 task 一致）：
//   · 定位全部归 getring（scan/align）：本模块不碰像素、不碰几何换算，
//     只消费 getring 交付的可执行位姿（arm_ring_pose_result_t）；
//   · 运动只经 ctrl（mm/度），夹爪/物料盘只经 effector；
//   · 本模块只做动作编排与"发没发出去 / 到没到位"的核对，不做安全判定
//     （安全在 ctrl/safe 与 device 边界，任何入口都绕不过去）。
//
// 每环 14 步的顺序与用户 2026-10-18 现场定的取料序列一致，见 build_ring_steps。
//
// 轨迹连续性：
//   放料结束时臂正好停在**该环的精确位姿**上（环深度/环半径/环角），
//   下一环的搜索（扫弧/预测）就从这里继续 —— 不回 HOME、不回扫描入口，
//   省掉每环一次"回 135° 再摆回"的往返。

#include "manip/arm/task/chain.h"

#include <Arduino.h>
#include <math.h>
#include <string.h>

#include "chassis_config.h"
#include "manip/arm/ctrl/ctrl.h"
#include "manip/arm/getring/getring.h"
#include "manip/arm/task/effector.h"
#include "manip/arm/task/task.h"   // 逐槽取料参数（唯一定义在 task.cpp）

// ── 步定义 ─────────────────────────────────────────────────────
typedef enum {
    CHAIN_STEP_SERVO  = 0,   // 舵机一次直写（物料盘/夹爪）
    CHAIN_STEP_LIFT   = 1,   // 升降到绝对深度
    CHAIN_STEP_EXTEND = 2,   // 伸缩到绝对收回读数
    CHAIN_STEP_ROTATE = 3,   // 转臂到命令角
    CHAIN_STEP_WAIT   = 4,   // 纯延时（夹爪稳定）
} chain_step_type_t;

typedef struct {
    uint8_t  type;
    uint8_t  servo;      // CHAIN_STEP_SERVO 的舵机 id
    float    angle;      // 舵机目标角（度）
    float    mm;         // LIFT/EXTEND 目标（mm，零点语义同 arm_pose_t）
    uint16_t wait_ms;
} chain_step_t;

#define CHAIN_MAX_STEPS 20

typedef enum {
    CHAIN_ST_IDLE = 0,
    CHAIN_ST_LOCATE,     // 等定位交付一环
    CHAIN_ST_RUN,        // 执行该环的取+放步表
    CHAIN_ST_NEXT,       // 让定位链继续找下一环
    CHAIN_ST_DONE,
    CHAIN_ST_FAILED,
} chain_state_t;

// ── 运行时状态 ─────────────────────────────────────────────────
static chain_state_t s_state = CHAIN_ST_IDLE;
static chain_step_t  s_steps[CHAIN_MAX_STEPS];
static uint8_t  s_count = 0, s_idx = 0;
static bool     s_issued = false;
static uint32_t s_step_ms = 0;
static uint8_t  s_fail = 0;          // arm_task_result_t
static uint32_t s_t0 = 0;
static uint8_t  s_round = 0;         // 已完成的环数 0..3
static uint8_t  s_ring_no = 0;       // 当前环号
static uint8_t  s_slot = 0;          // 当前环使用的物料槽
static bool     s_used[4] = {false, false, false, false};   // 已用掉的环号
static arm_ring_pose_result_t s_ring;
static bool     s_frozen = false;        // 被 STOP 冻结：不回报 0x29（与 task 同语义）
static bool     s_result_pending = false; // 刚结束、结果尚未被 task 层取走上报

// 环→槽映射（map[i] = 环 i+1 使用的物料槽）。默认占位 1→1 / 2→2 / 3→3。
static uint8_t s_map[3] = {
    ARM_CHAIN_SLOT_OF_RING1, ARM_CHAIN_SLOT_OF_RING2, ARM_CHAIN_SLOT_OF_RING3
};

// 链式定位里"本轮是不是第一环"：第一环走 getring_start，之后走 getring_next。
static bool s_locate_first = true;

// ── 映射接口 ───────────────────────────────────────────────────
bool chain_set_map(const uint8_t map[3]) {
    if (!map) return false;
    // 必须是 1..3 的一个排列：重复/越界的映射会把同一槽的料放到两个环上，
    // 或者去取一个不存在的槽 —— 这是任务码语义错误，必须在入口挡住。
    bool seen[4] = {false, false, false, false};
    for (int i = 0; i < 3; ++i) {
        const uint8_t v = map[i];
        if (v < 1 || v > ARM_TRAY_SLOT_COUNT || seen[v]) {
            Serial.printf("[C!] 环→槽映射非法：%u%u%u（须为 1..3 的排列）\n",
                          (unsigned)map[0], (unsigned)map[1], (unsigned)map[2]);
            return false;
        }
        seen[v] = true;
    }
    memcpy(s_map, map, sizeof(s_map));
    Serial.printf("[C] 环→槽映射：环1→槽%u 环2→槽%u 环3→槽%u\n",
                  (unsigned)s_map[0], (unsigned)s_map[1], (unsigned)s_map[2]);
    return true;
}

bool chain_get_map(uint8_t out[3]) {
    if (!out) return false;
    memcpy(out, s_map, sizeof(s_map));
    return true;
}

// ── 步表构建 ───────────────────────────────────────────────────
// 每环 14 步，顺序与用户 2026-10-18 现场定的取料序列一致：
//   [0]  物料盘转到该槽角（舵机瞬时，与后续升降并行）
//   [1]  降到转臂安全高度 45mm（夹爪在物料上方，转臂扫过打不到料）
//   [2]  转臂到该槽取料角（41°/63°）
//   [3]  伸到该槽取料读数（104.62mm / 143.21mm）
//   [4]  夹爪收到 50°（90° 张开伸进盘会打倒相邻物料）
//   [5]  降到抓取高度 65.34mm
//   [6]  闭爪 10°
//   [7]  稳定
//   [8]  提到收拢高度 2mm（撞壁/转身不会打倒其它物料）
//   [9]  伸缩到该环的精确收回读数（先收好半径再转臂：带料伸着转臂会扫到东西）
//   [10] 转臂到该环的精确命令角（此时升降在 2mm，任何角都安全）
//   [11] 降到该环的精确深度（= 环心所在平面，即放料落点）
//   [12] 张爪 90° 放料
//   [13] 稳定
//   [14] 抬离已放下的物料（不抬就横摆会把刚放好的料扫倒/挤走）
static uint8_t build_ring_steps(uint8_t slot, const arm_ring_pose_result_t *ring,
                                chain_step_t *out) {
    float pick_psi = 0.0f;
    int32_t pick_ext = 0;
    if (!arm_task_pick_slot_params(slot, &pick_psi, &pick_ext)) return 0;
    float tray_deg = 0.0f;
    if (!arm_task_pick_slot_tray_deg(slot, &tray_deg)) return 0;

    const float pick_d_mm = (float)pick_ext / ARM_EXTEND_COUNTS_PER_MM;
    uint8_t n = 0;
    out[n++] = { CHAIN_STEP_SERVO,  ARM_SERVO_TRAY, tray_deg, 0.0f, 0 };
    out[n++] = { CHAIN_STEP_LIFT,   0, 0.0f,
                 (float)ARM_LIFT_TURNTABLE_SAFE_PULSES / ARM_LIFT_COUNTS_PER_MM, 0 };
    out[n++] = { CHAIN_STEP_ROTATE, 0, pick_psi, 0.0f, 0 };
    out[n++] = { CHAIN_STEP_EXTEND, 0, 0.0f, pick_d_mm, 0 };
    out[n++] = { CHAIN_STEP_SERVO,  ARM_SERVO_GRIPPER, ARM_CHAIN_GRIPPER_APPROACH_DEG, 0.0f, 0 };
    out[n++] = { CHAIN_STEP_LIFT,   0, 0.0f,
                 (float)ARM_LIFT_PICK_PULSES / ARM_LIFT_COUNTS_PER_MM, 0 };
    out[n++] = { CHAIN_STEP_SERVO,  ARM_SERVO_GRIPPER, SERVO_GRIPPER_CLOSE_DEG, 0.0f, 0 };
    out[n++] = { CHAIN_STEP_WAIT,   0, 0.0f, 0.0f, GRIP_SETTLE_MS };
    out[n++] = { CHAIN_STEP_LIFT,   0, 0.0f,
                 (float)ARM_LIFT_CARRY_PULSES / ARM_LIFT_COUNTS_PER_MM, 0 };
    out[n++] = { CHAIN_STEP_EXTEND, 0, 0.0f, ring->pose.retract_mm, 0 };
    out[n++] = { CHAIN_STEP_ROTATE, 0, ring->pose.rotate_cmd_deg, 0.0f, 0 };
    out[n++] = { CHAIN_STEP_LIFT,   0, 0.0f,
                 ring->pose.lower_mm + ARM_CHAIN_PLACE_EXTRA_MM, 0 };
    out[n++] = { CHAIN_STEP_SERVO,  ARM_SERVO_GRIPPER, SERVO_GRIPPER_OPEN_DEG, 0.0f, 0 };
    out[n++] = { CHAIN_STEP_WAIT,   0, 0.0f, 0.0f, GRIP_SETTLE_MS };
    // 抬离已放下的物料：放料落点就是环心平面（物料底部贴着桌面），爪张开后
    // 若不抬就横摆，爪指会从侧面把刚放好的料推走/推倒（这是"放进去又没了"的直接原因）。
    {
        float clear = ring->pose.lower_mm - ARM_CHAIN_LIFT_AFTER_PLACE_MM;
        const float lift_lo = (float)ARM_LIFT_STOW_PULSES / ARM_LIFT_COUNTS_PER_MM;
        if (clear < lift_lo) clear = lift_lo;   // 不能越过上端零点
        out[n++] = { CHAIN_STEP_LIFT, 0, 0.0f, clear, 0 };
    }
    return n;
}

// 落点合法性（只做"能不能执行"的算术核对，安全判定仍在 ctrl/device）：
// 越界/越软件上限/转臂角不足就如实失败，不带着错落点去动机构。
static bool ring_pose_ok(const arm_ring_pose_result_t *r, const char **why) {
    const float d_hi = (float)ARM_EXTEND_MAX_PULSES / ARM_EXTEND_COUNTS_PER_MM;
    const float z_hi = (float)ARM_LIFT_MAX_PULSES / ARM_LIFT_COUNTS_PER_MM;
    if (r->pose.rotate_cmd_deg < ARM_ROT_MIN_DEG ||
        r->pose.rotate_cmd_deg > ARM_ROT_SOFT_MAX_DEG) { *why = "环角越转臂量程"; return false; }
    if (r->pose.retract_mm < 0.0f || r->pose.retract_mm > d_hi) { *why = "环半径越伸缩行程"; return false; }
    if (r->pose.lower_mm < 0.0f || r->pose.lower_mm > z_hi) { *why = "环深度越升降行程"; return false; }
    // 深度超过 105mm 的下降要求先让 ψ 越过 100°（否则夹爪在底盘正上方，会撞底盘）。
    if (r->pose.lower_mm > ARM_LIFT_PSI_GUARD_COUNTS / ARM_LIFT_COUNTS_PER_MM &&
        r->pose.rotate_cmd_deg < ARM_LIFT_PSI_GUARD_DEG) {
        *why = "环深度大但转臂角不足 100°（会撞底盘）"; return false;
    }
    // ⚠ 这里**不判** ctrl_geometry_ok：那张安全地图是"末端降到底盘高度以下"的实测
    // 包络口径（深度分档 72/170mm），而放料是在 144.81mm 工作深度上、末端在底盘投影
    // 区外进行的 —— 把地图套到工作深度会**误拒**所有实测可用的环位姿。
    // 实测证据（2026-10-19）：环3 真实位姿 ψ=139.13°/d=82.72mm/z=144.73mm，
    // 用地图判会报"收回读数超出安全包络"，而该位姿正是 align 刚验证过的可执行位姿。
    // 工作深度的真实护栏是：行程软限位（上面已判）+ ψ-guard（下面这条，已判）。
    return true;
}

// ── 步下发与到位判据 ───────────────────────────────────────────
static bool axis_of(uint8_t type, uint8_t *axis) {
    if (type == CHAIN_STEP_LIFT)   { *axis = ARM_AXIS_LIFT;   return true; }
    if (type == CHAIN_STEP_EXTEND) { *axis = ARM_AXIS_EXTEND; return true; }
    return false;
}

// 该步"现在能不能下发"：器件在动就先等（不是失败——上一动作的闭环还没收尾）。
// 升降额外要求转臂已停稳：psi-guard 判据读的就是转臂命令角，转臂在走时判不出来。
static bool step_ready(const chain_step_t *st) {
    uint8_t axis;
    if (axis_of(st->type, &axis)) {
        if (ctrl_axis_busy(axis)) return false;
        if (st->type == CHAIN_STEP_LIFT && ctrl_rotate_busy()) return false;
        return true;
    }
    if (st->type == CHAIN_STEP_ROTATE) return !ctrl_rotate_busy();
    if (st->type == CHAIN_STEP_SERVO)  return !ctrl_servo_busy(st->servo);
    return true;   // WAIT
}

static void issue_step(const chain_step_t *st) {
    switch ((chain_step_type_t)st->type) {
    case CHAIN_STEP_LIFT:
        if (!ctrl_lower_to_mm(st->mm)) {
            Serial.printf("[C!] 升降 →%.2fmm 命令被拒（越限/护栏/故障）\n", (double)st->mm);
            s_fail = ARM_TASK_RES_ARM_ERR;
        }
        break;
    case CHAIN_STEP_EXTEND:
        if (!ctrl_retract_to_mm(st->mm)) {
            Serial.printf("[C!] 伸缩 →%.2fmm 命令被拒（越限/故障）\n", (double)st->mm);
            s_fail = ARM_TASK_RES_ARM_ERR;
        }
        break;
    case CHAIN_STEP_ROTATE:
        if (!ctrl_rotate_to_deg(st->angle)) {
            Serial.printf("[C!] 转臂 →%.2f° 命令被拒（量程/未校准）\n", (double)st->angle);
            s_fail = ARM_TASK_RES_ARM_ERR;
        }
        break;
    case CHAIN_STEP_SERVO: {
        bool ok = false;
        if (st->servo == ARM_SERVO_ROTATE)       ok = ctrl_rotate_to_deg(st->angle);
        else if (st->servo == ARM_SERVO_GRIPPER) ok = effector_gripper_set_deg(st->angle);
        else if (st->servo == ARM_SERVO_TRAY)    ok = effector_tray_set_deg(st->angle);
        if (!ok) {
            Serial.printf("[C!] 舵机 %u →%.1f° 命令被拒\n",
                          (unsigned)st->servo, (double)st->angle);
            s_fail = ARM_TASK_RES_INTERNAL;
        }
        break;
    }
    case CHAIN_STEP_WAIT:
        break;
    }
}

// 该步是否完成：一律以"器件真的停住"为准，不用估算时长冒充到位。
static bool step_done(const chain_step_t *st) {
    switch ((chain_step_type_t)st->type) {
    case CHAIN_STEP_LIFT: {
        if (ctrl_axis_failed(ARM_AXIS_LIFT)) { s_fail = ARM_TASK_RES_ARM_ERR; return true; }
        return !ctrl_axis_busy(ARM_AXIS_LIFT);
    }
    case CHAIN_STEP_EXTEND: {
        if (ctrl_axis_failed(ARM_AXIS_EXTEND)) { s_fail = ARM_TASK_RES_ARM_ERR; return true; }
        return !ctrl_axis_busy(ARM_AXIS_EXTEND);
    }
    case CHAIN_STEP_ROTATE: return !ctrl_rotate_busy();
    case CHAIN_STEP_SERVO:  return !ctrl_servo_busy(st->servo);
    case CHAIN_STEP_WAIT:   return (uint32_t)(millis() - s_step_ms) >= st->wait_ms;
    }
    return true;
}

// ── 失败处理：如实上报，不盲目自救 ───────────────────────────────
// 带料/低位失败时**不**松爪、不横摆：臂可能正夹着料或停在深处，
// 盲目回安全态会扫倒相邻物料或撞底盘。这里只停轴并保留夹爪目标。
static void fail(uint8_t reason) {
    if (s_fail == 0) s_fail = reason;
    // 先把定位链中止掉：否则 align/scan 会在臂已判失败之后继续驱动转臂/伸缩，
    // 与"停轴保留现场"的失败语义直接冲突（两条链同时抢轴）。
    getring_abort();
    ctrl_stop();
    s_state = CHAIN_ST_FAILED;
    s_result_pending = true;
    Serial.printf("[C!] 链式取放失败（第 %u 环，reason=%u）：已停轴，保留夹爪与转臂目标，"
                  "等待人工处理\n", (unsigned)(s_round + 1), (unsigned)s_fail);
}

static void finish_ok(void) {
    s_state = CHAIN_ST_DONE;
    s_fail = ARM_TASK_RES_OK;
    s_result_pending = true;
    Serial.printf("[C] 链式取放完成：3 环全部取放到位（%.1fs）\n",
                  (double)((millis() - s_t0) / 1000.0f));
}

// ── 定位交付处理 ───────────────────────────────────────────────
// 环号语义：优先用视觉读到的环号（视觉是唯一知道"这是几号环"的来源）；
// 读不出/重复时按几何定位顺序回退（第一次=环3、第二次=环2、第三次=环1），
// 并大声记录，便于赛后核对是不是视觉误读导致放错槽。
// 环号语义（链式）：**以定位顺序为准**。
//   为什么不是以视觉环号为准：几何链（环3→环2 扫弧→环1 预测）本身就是按
//   "第一环是环3、第二环是环2、第三环是环1"建立的；如果拿视觉环号去改判，
//   一旦某次读数误读（实测有），几何链与环号就会错位，放料会落到错误的环上。
//   视觉环号只做**核对**：不一致就大声打印，供赛后判断是误读还是摆位异常。
static uint8_t resolve_ring_no(const arm_ring_pose_result_t *res) {
    const uint8_t by_order[3] = {3, 2, 1};
    const uint8_t rn = by_order[s_round < 3 ? s_round : 2];
    if (res->ring_no != rn) {
        Serial.printf("[C!] 视觉环号=%u 与定位顺序环%u 不一致（按顺序执行；"
                      "若反复出现需核对视野/环号识别）\n",
                      (unsigned)res->ring_no, (unsigned)rn);
    }
    return rn;
}

// ── 对外接口 ───────────────────────────────────────────────────
bool chain_busy(void) {
    return s_state != CHAIN_ST_IDLE && s_state != CHAIN_ST_DONE &&
           s_state != CHAIN_ST_FAILED;
}

bool chain_frozen(void) { return s_frozen; }

void chain_freeze(void) {
    if (!chain_busy()) return;
    ctrl_stop();
    s_state = CHAIN_ST_FAILED;
    s_fail = ARM_TASK_RES_INTERNAL;
    s_frozen = true;
    Serial.println("[C] 链式取放被 STOP 冻结（不回报 0x29）");
}

bool chain_start(void) {
    // 每条拒绝原因都要打出来：静默 return false 会让上层只看到"启动失败"，
    // 排查时无法区分"未校准"与"上一轮没清干净"（这是实机踩过的坑）。
    if (chain_busy()) {
        Serial.printf("[C!] 链式启动被拒：上一轮还在跑（state=%u）\n", (unsigned)s_state);
        return false;
    }
    if (!ctrl_is_calibrated()) { Serial.println("[C!] 链式启动被拒：臂未校准"); return false; }
    if (!ctrl_is_present())    { Serial.println("[C!] 链式启动被拒：臂轴离线"); return false; }
    if (ctrl_is_faulted())     { Serial.println("[C!] 链式启动被拒：臂轴故障锁存"); return false; }

    // 上一轮若留下未取走的定位结果或没清干净的定位链，先收干净：否则
    // getring_start 会被"already active/pending"拒掉，表现为"启动被拒"却查不出原因。
    getring_abort();

    uint8_t m[3];
    memcpy(m, s_map, sizeof(m));
    if (!chain_set_map(m)) return false;    // 顺带校验默认值

    memset(s_used, 0, sizeof(s_used));
    s_round = 0; s_ring_no = 0; s_slot = 0;
    s_idx = 0; s_count = 0; s_issued = false; s_fail = 0;
    s_frozen = false;
    s_result_pending = false;
    s_locate_first = true;
    s_t0 = millis();
    s_state = CHAIN_ST_LOCATE;

    Serial.printf("[C] 链式取放启动：按定位顺序（环3→环2→环1）逐环取放，"
                  "映射 %u/%u/%u\n",
                  (unsigned)s_map[0], (unsigned)s_map[1], (unsigned)s_map[2]);
    return true;
}

void chain_tick(void) {
    if (s_state == CHAIN_ST_IDLE || s_state == CHAIN_ST_DONE ||
        s_state == CHAIN_ST_FAILED) return;

    if (ctrl_is_faulted()) { fail(ARM_TASK_RES_ARM_ERR); return; }

    switch (s_state) {
    case CHAIN_ST_LOCATE: {
        if (s_locate_first) {
            if (ctrl_is_busy() || ctrl_rotate_busy()) return;   // 轴还在收尾
            getring_request_t req;
            if (!getring_make_pick_request(0, &req)) { fail(ARM_TASK_RES_INTERNAL); return; }
            req.chain_mode = 1;      // 逐环交付：每定位出一环就交一个结果
            if (!getring_start(&req)) {
                Serial.println("[C!] 定位启动被拒（未校准/离线/轴忙/构型非法）");
                fail(ARM_TASK_RES_ARM_ERR);
                return;
            }
            s_locate_first = false;
            Serial.println("[C] 第 1 环（环3）定位启动");
            return;
        }
        if (getring_result_available()) {
            arm_ring_pose_result_t res;
            if (!getring_take_result(&res) || !res.pose_valid || !res.verified) {
                Serial.println("[C!] 定位结果不可用（未通过最终确认）");
                fail(ARM_TASK_RES_ARM_ERR);
                return;
            }
            s_ring_no = resolve_ring_no(&res);
            s_used[s_ring_no] = true;
            s_slot = s_map[s_ring_no - 1];
            s_ring = res;

            const char *why = NULL;
            if (!ring_pose_ok(&res, &why)) {
                Serial.printf("[C!] 环%u 位姿不可执行：%s（ψ=%.2f d=%.2f z=%.2f）\n",
                              (unsigned)s_ring_no, why ? why : "?",
                              (double)res.pose.rotate_cmd_deg,
                              (double)res.pose.retract_mm, (double)res.pose.lower_mm);
                fail(ARM_TASK_RES_ARM_ERR);
                return;
            }
            s_count = build_ring_steps(s_slot, &s_ring, s_steps);
            if (s_count == 0) { fail(ARM_TASK_RES_INTERNAL); return; }
            s_idx = 0; s_issued = false; s_fail = 0;
            s_state = CHAIN_ST_RUN;
            Serial.printf("[C] 环%u 定位完成 ⇒ 用槽%u 取料后放回该环"
                          "（ψ=%.2f° d=%.2fmm z=%.2fmm）\n",
                          (unsigned)s_ring_no, (unsigned)s_slot,
                          (double)res.pose.rotate_cmd_deg,
                          (double)res.pose.retract_mm, (double)res.pose.lower_mm);
            return;
        }
        if (!getring_busy()) {
            Serial.println("[C!] 定位链中止（真实故障），无可执行位姿");
            fail(ARM_TASK_RES_ARM_ERR);
        }
        return;
    }

    case CHAIN_ST_RUN: {
        chain_step_t *st = &s_steps[s_idx];
        if (!s_issued) {
            if (!step_ready(st)) return;      // 器件在动：等，不是失败
            s_issued = true;
            s_step_ms = millis();
            issue_step(st);
            if (s_fail != 0) { fail(s_fail); return; }
        }
        if (!step_done(st)) return;
        if (s_fail != 0) { fail(s_fail); return; }
        ++s_idx;
        s_issued = false;
        if (s_idx >= s_count) {
            ++s_round;
            Serial.printf("[C] 环%u 取放完成（%u/3，%.1fs）\n",
                          (unsigned)s_ring_no, (unsigned)s_round,
                          (double)((millis() - s_t0) / 1000.0f));
            s_state = CHAIN_ST_NEXT;
        }
        return;
    }

    case CHAIN_ST_NEXT: {
        if (s_round >= 3) { finish_ok(); return; }
        // 让定位链从**当前位姿**继续找下一环（放料结束正好停在上一环的位姿上，
        // 扫弧/预测直接从这儿接，不需要回任何入口姿态）。
        if (ctrl_is_busy() || ctrl_rotate_busy()) return;
        if (!getring_next()) {
            // getring_next 返回 false 的两种情形：轴在收尾（下拍再试，不是失败）
            // 或链已真的走不下去（此时 getring 已按真实故障置 FAILED）。
            getring_status_t gs = {};
            getring_get_status(&gs);
            if (gs.state == GETRING_FAILED) {
                Serial.println("[C!] 定位链无法继续下一环（扫弧/预测不可用）");
                fail(ARM_TASK_RES_ARM_ERR);
            }
            return;
        }
        s_state = CHAIN_ST_LOCATE;
        Serial.printf("[C] 第 %u 环定位启动（接着上一环的位姿继续）\n",
                      (unsigned)(s_round + 1));
        return;
    }

    default:
        return;
    }
}

void chain_get_status(chain_status_t *out) {
    if (!out) return;
    out->state = (s_state == CHAIN_ST_IDLE) ? 0
               : (s_state == CHAIN_ST_DONE) ? 2
               : (s_state == CHAIN_ST_FAILED) ? 3 : 1;
    out->round = s_round;
    out->ring_no = s_ring_no;
    out->reason = s_fail;
    out->elapsed_ms = s_t0 ? (millis() - s_t0) : 0;
}

// 结果一次性交付（供 task 层转成 0x29）。只在"刚结束"的那一拍返回 true。
bool chain_take_result(uint8_t *result) {
    if (!s_result_pending) return false;
    s_result_pending = false;
    if (s_frozen) return false;     // 冻结的任务不回报（0x02 STOP 语义）
    if (result) *result = s_fail;
    return true;
}
