// ── chain：三环链式取放（定位一环 → 取料 → 放料 → 下一环）────────────────
// 职责：按定位顺序（环3→环2→环1）逐环取放；每环的取放步表在定位交付后按该环位姿与
//       环→槽映射运行时构建，步序固定、按序下发、逐步核对。
// 单位：只用 mm / 度 / ms（config/manip.h 的计数宏在展开步表时换算一次）。
// 依赖：ctrl（唯一运动入口）、getring（逐环交付的已验证位姿）、effector（夹爪/物料盘）、
//       task（逐槽取料参数唯一来源）。
// 禁止：碰像素或几何换算（定位全归 getring）；做安全判定（安全在 ctrl/device 边界）；
//       直接调 device / 舵机 / CAN。
//
// 为什么不进 task 的静态步表：每环目标位姿来自视觉定位、环↔槽映射来自 0x3A，都是
// 运行时量，静态步表表达不了。
//
// 轨迹连续：每环只在"物料盘取料位 ↔ 该环放料位"之间往返，放料结束停在该环精确位姿；
// 下一环搜索由 getring 从当前位姿继续（扫弧/预测），不回 HOME、不回扫描入口。
//
// 每环 13 步（build_ring_steps）：
//   [0] 物料盘转到该槽角   [1] 降到转臂安全深度 45mm   [2] 转臂到取料角
//   [3] 伸到取料读数       [4] 夹爪收到 50°            [5] 降到抓取深
//   [6] 闭爪 10°           [7] 提到 2mm 收拢           [8] 伸缩到该环收回读数
//   [9] 转臂到该环命令角   [10] 降到该环落点           [11] 张爪 90°
//   [12] 抬离该环落点（带落稳裕量）
// 步间只等 extra_deps 列出的器件收尾；每一步"为什么可以不等别人"写在表注里。

#include "manip/arm/task/chain.h"

#include <Arduino.h>
#include "link/usb_tx.h"
#include <string.h>

#include "chassis_config.h"
#include "manip/arm/arm_settle.h"   // 零速保持档位（CONTACT / TRANSIT）
#include "manip/arm/ctrl/ctrl.h"
#include "manip/arm/getring/getring.h"
#include "manip/arm/task/effector.h"
#include "manip/arm/task/task.h"    // 逐槽取料参数（唯一来源在 task.cpp）

// ── 步定义 ─────────────────────────────────────────────────────────
typedef enum {
    CHAIN_STEP_SERVO  = 0,   // 舵机直写（物料盘/夹爪）
    CHAIN_STEP_LIFT   = 1,   // 升降到绝对下降深度
    CHAIN_STEP_EXTEND = 2,   // 伸缩到绝对收回读数
    CHAIN_STEP_ROTATE = 3,   // 转臂到命令角
} chain_step_type_t;

// ── 器件位 ─────────────────────────────────────────────────────────
// 一套位同时表示"这一步还要等谁"（extra_deps）与"哪个器件还有命令在飞"。
// ctrl 的单轴入口只动自己那根轴，且对进行中的轴拒绝新命令 ⇒ "该轴在动"已足以
// 挡住该轴的新命令，不需要让所有后续步陪等。
#define CHAIN_DEV_LIFT (1u << 0)
#define CHAIN_DEV_EXT  (1u << 1)
#define CHAIN_DEV_ROT  (1u << 2)
#define CHAIN_DEV_TRAY (1u << 3)
#define CHAIN_DEV_GRIP (1u << 4)

// 字段顺序：{ type, servo, angle_deg, pos_mm, extra_deps, settle_ms, settle }
typedef struct {
    uint8_t  type;       // chain_step_type_t
    uint8_t  servo;      // CHAIN_STEP_SERVO 的舵机 id
    float    angle_deg;  // 舵机目标角（度）
    float    pos_mm;     // LIFT/EXTEND 目标斤绝深度/收回读数（mm，零点语义同 arm_pose_t）
    uint8_t  extra_deps; // 除本步自己的器件外，下发前还必须空闲的器件（CHAIN_DEV_*）
    uint16_t settle_ms;  // 依赖全满足后仍需保持的时间（料落稳；0=不要）
    // 零速保持档位（只对 LIFT/EXTEND 生效）：
    // ARM_SETTLE_CONTACT=满拍 / ARM_SETTLE_TRANSIT=短拍。
    // 判据是"本步终端位姿参不参与接触"：取料伸到位、抓取深、放料落点要满拍；
    // 转臂前 45mm、收拢 2mm、放料后抬离之后还要走几十 mm，1~2 counts 的停位余量
    // 对最终几何没有意义，用短拍。
    uint8_t  settle;
} chain_step_t;

// 步表容量（每环 13 步，留余量）。只作数组容量，不是物理参数。
constexpr uint8_t CHAIN_MAX_STEPS = 20;
// extra_deps 的位宽（CHAIN_DEV_LIFT..CHAIN_DEV_GRIP）。
constexpr uint8_t CHAIN_DEV_BITS = 5;

typedef enum {
    CHAIN_ST_IDLE = 0,
    CHAIN_ST_LOCATE,     // 等定位交付一环
    CHAIN_ST_RUN,        // 执行该环的取+放步表
    CHAIN_ST_NEXT,       // 让定位链继续找下一环
    CHAIN_ST_DONE,
    CHAIN_ST_FAILED,
} chain_state_t;

// ── 运行时状态 ─────────────────────────────────────────────────────
static chain_state_t s_state = CHAIN_ST_IDLE;
static chain_step_t  s_steps[CHAIN_MAX_STEPS];
static uint8_t  s_count = 0;
static uint8_t  s_idx = 0;           // 已下发的步数（更早的步可能还在路上）
static uint8_t  s_done_idx = 0;      // 已收尾的步数：按序记账，全部收尾才算这环做完
static uint8_t  s_settle_idx = 0xFF; // 正在跑落稳计时的步（0xFF=无）
static uint32_t s_settle_t0 = 0;     // 该步依赖首次满足的时刻
static uint8_t  s_fail = 0;          // task_result_t
static uint32_t s_t0 = 0;
static uint8_t  s_round = 0;         // 已完成的作业环数 0..3
static uint8_t  s_located = 0;       // 已收集的三环位姿数 0..3
static uint8_t  s_ring_no = 0;       // 当前环号
static uint8_t  s_slot = 0;          // 当前环使用的物料槽
static arm_ring_pose_result_t s_ring;
static arm_ring_pose_result_t s_poses[3]; // 按物理环号1/2/3缓存，供任务环序消费
static bool s_pose_valid[3];
static uint8_t s_mode = 0;           // 0=车载槽→环；1=环→车载槽
static uint8_t s_level = 0;          // 码垛层数
static bool     s_frozen = false;         // 被 STOP 冻结：不回报 0x29（与 task 同语义）
static bool     s_result_pending = false; // 刚结束、结果尚未被 task 层取走上报

// 环→槽映射（map[i] = 环 i+1 使用的物料槽）。默认值来自 config/manip.h。
static uint8_t s_map[3] = {
    ARM_CHAIN_SLOT_OF_RING1, ARM_CHAIN_SLOT_OF_RING2, ARM_CHAIN_SLOT_OF_RING3
};
// 任务环序（物理环号）。默认旧调试序 3→2→1；全流程由 0x3A 6B 包按任务码下发。
static uint8_t s_order[3] = {3, 2, 1};

// 默认映射必须是 1..3 的排列：重复会把同一槽的料放到两个环上，越界会去取不存在的槽。
static_assert(ARM_CHAIN_SLOT_OF_RING1 >= 1 && ARM_CHAIN_SLOT_OF_RING1 <= ARM_TRAY_SLOT_COUNT &&
              ARM_CHAIN_SLOT_OF_RING2 >= 1 && ARM_CHAIN_SLOT_OF_RING2 <= ARM_TRAY_SLOT_COUNT &&
              ARM_CHAIN_SLOT_OF_RING3 >= 1 && ARM_CHAIN_SLOT_OF_RING3 <= ARM_TRAY_SLOT_COUNT &&
              ARM_CHAIN_SLOT_OF_RING1 != ARM_CHAIN_SLOT_OF_RING2 &&
              ARM_CHAIN_SLOT_OF_RING1 != ARM_CHAIN_SLOT_OF_RING3 &&
              ARM_CHAIN_SLOT_OF_RING2 != ARM_CHAIN_SLOT_OF_RING3,
              "默认环→槽映射必须是 1..ARM_TRAY_SLOT_COUNT 的排列");

// 链式定位里"本轮是不是第一环"：第一环走 getring_start，之后走 getring_next。
static bool s_locate_first = true;

// ── 映射接口 ───────────────────────────────────────────────────────
bool chain_set_plan(const uint8_t map[3], const uint8_t order[3]) {
    if (!map || !order) return false;
    // 两项都必须是 1..3 的排列：重复/越界是任务码语义错误，必须在入口挡住。
    bool seen[ARM_TRAY_SLOT_COUNT + 1] = {false};
    bool seen_ring[4] = {false};
    for (int i = 0; i < 3; ++i) {
        const uint8_t v = map[i];
        const uint8_t r = order[i];
        if (v < 1 || v > ARM_TRAY_SLOT_COUNT || seen[v] ||
            r < 1 || r > 3 || seen_ring[r]) {
            LOG.printf("[C!] 链式任务计划非法：映射%u%u%u 环序%u%u%u\n",
                       (unsigned)map[0], (unsigned)map[1], (unsigned)map[2],
                       (unsigned)order[0], (unsigned)order[1], (unsigned)order[2]);
            return false;
        }
        seen[v] = true; seen_ring[r] = true;
    }
    memcpy(s_map, map, sizeof(s_map));
    memcpy(s_order, order, sizeof(s_order));
    LOG.printf("[C] 任务计划：映射 环1→槽%u 环2→槽%u 环3→槽%u；环序 %u→%u→%u\n",
               (unsigned)s_map[0], (unsigned)s_map[1], (unsigned)s_map[2],
               (unsigned)s_order[0], (unsigned)s_order[1], (unsigned)s_order[2]);
    return true;
}

bool chain_set_map(const uint8_t map[3]) {
    return chain_set_plan(map, s_order);
}

bool chain_get_map(uint8_t out[3]) {
    if (!out) return false;
    memcpy(out, s_map, sizeof(s_map));
    return true;
}

// 批次最后一件的收臂尾步：不再让桥额外发 action=4，收臂在该动作内完成。
static uint8_t append_stow_tail(chain_step_t *out, uint8_t n) {
    // 先从环位抬到转臂安全高度，再伸缩/回中，避免在深处横扫。
    out[n++] = { CHAIN_STEP_LIFT, 0, 0.0f,
                 (float)ARM_LIFT_TURNTABLE_SAFE_PULSES / ARM_LIFT_COUNTS_PER_MM,
                 0, 0, ARM_SETTLE_TRANSIT };
    out[n++] = { CHAIN_STEP_EXTEND, 0, 0.0f,
                 (float)ARM_EXTEND_HOME_PULSES / ARM_EXTEND_COUNTS_PER_MM,
                 CHAIN_DEV_LIFT, 0, ARM_SETTLE_TRANSIT };
    out[n++] = { CHAIN_STEP_ROTATE, 0, ARM_ROT_HOME_DEG, 0.0f,
                 CHAIN_DEV_EXT, 0, ARM_SETTLE_CONTACT };
    out[n++] = { CHAIN_STEP_LIFT, 0, 0.0f,
                 (float)ARM_LIFT_STOW_PULSES / ARM_LIFT_COUNTS_PER_MM,
                 CHAIN_DEV_ROT, 0, ARM_SETTLE_TRANSIT };
    return n;
}

// ── 步表构建 ───────────────────────────────────────────────────────
// 每环 13 步（序号见文件头），目标全部来自 config/manip.h 宏、逐槽取料参数（task 唯一
// 来源）或该环定位结果，表内不写字面量。
// extra_deps 只写真正必要的；每条"为什么可以不等"写在对应步注释里，依据是机构坐标
// 语义与既有护栏（ψ-guard 只在"下降深 > 105mm 且转臂命令角 < 100°"时生效；扫掠包络
// 只在深度 > 72mm 时适用），不是经验巧合。
static uint8_t build_ring_steps(uint8_t slot, const arm_ring_pose_result_t *ring,
                                uint8_t stack_level, bool stow_after, chain_step_t *out) {
    float pick_psi_deg = 0.0f;
    float pick_retract_mm = 0.0f;
    if (!task_pick_slot_params(slot, &pick_psi_deg, &pick_retract_mm)) return 0;
    float tray_deg = 0.0f;
    if (!task_pick_slot_tray_deg(slot, &tray_deg)) return 0;

    const float lift_safe_mm = (float)ARM_LIFT_TURNTABLE_SAFE_PULSES / ARM_LIFT_COUNTS_PER_MM;
    const float lift_pick_mm = (float)ARM_LIFT_PICK_PULSES / ARM_LIFT_COUNTS_PER_MM;
    const float lift_carry_mm = (float)ARM_LIFT_CARRY_PULSES / ARM_LIFT_COUNTS_PER_MM;
    const float place_psi_deg = ring->pose.rotate_cmd_deg;
    const float place_lower_mm = ring->pose.lower_mm + ARM_CHAIN_PLACE_EXTRA_MM +
        (float)stack_level * ((float)ARM_LIFT_STACK_STEP_PULSES / ARM_LIFT_COUNTS_PER_MM);
    const float lift_min_mm = (float)ARM_LIFT_MIN_PULSES / ARM_LIFT_COUNTS_PER_MM;
    const float lift_max_mm = (float)ARM_LIFT_MAX_PULSES / ARM_LIFT_COUNTS_PER_MM;
    if (place_lower_mm < lift_min_mm || place_lower_mm > lift_max_mm) {
        LOG.printf("[C!] 码垛层%u 落点 %.2fmm 越升降行程\n",
                   (unsigned)stack_level, (double)place_lower_mm);
        return 0;
    }
    uint8_t n = 0;

    // [0] 物料盘转槽角：只在物料盘自己的轴上，不必等谁。
    out[n++] = { CHAIN_STEP_SERVO, ARM_SERVO_TRAY, tray_deg, 0.0f, 0, 0, ARM_SETTLE_CONTACT };

    // [1] 到 45mm 转臂安全深度：**等转臂停稳，不等物料盘**（可与 [0] 同拍下发）。
    //   · 为什么等转臂：本步终点浅但起点深（定位刚交付时臂停在该环验证位姿上，
    //     实测 z≈144.7mm；上一环抬离后约 95mm）。整段上升要穿过深度 >72mm 那一带，
    //     而扫掠包络只按**目标**深度判，ctrl 判不出"路径从深处出来"，所以这条等待
    //     必须由编排层自己加。
    //   · 为什么不等物料盘：[0] 同拍动作；45mm 是"夹爪在物料上方、转臂扫过打不到料"
    //     的既有定义深度，本步全程不深于它。"盘停稳才能伸进盘"这条真依赖写在 [3]。
    out[n++] = { CHAIN_STEP_LIFT, 0, 0.0f, lift_safe_mm,
                 CHAIN_DEV_ROT, 0, ARM_SETTLE_TRANSIT };

    // [2] 转臂到取料角：**必须等 [1] 到位**。本步起点可能仍在上一步留下的深处
    //   （放料深约 140mm 级），在深处横扫就是往底盘/物料盘上撞；转到 45mm（或更浅）
    //   高度后再扫，才是"任何角都安全"的前提。
    out[n++] = { CHAIN_STEP_ROTATE, 0, pick_psi_deg, 0.0f, CHAIN_DEV_LIFT, 0,
                 ARM_SETTLE_CONTACT };

    // [3] 伸到取料读数：**等转臂到位 + 物料盘停稳**。
    //   转臂没到位就伸出 = 伸到错误方位；盘还在转就伸进盘 = 爪指与槽壁/相邻物料
    //   相对速度不为零。
    out[n++] = { CHAIN_STEP_EXTEND, 0, 0.0f, pick_retract_mm,
                 CHAIN_DEV_ROT | CHAIN_DEV_TRAY, 0, ARM_SETTLE_CONTACT };

    // [4] 夹爪收到 50°：**等伸缩到位**再收，避免伸入过程中收爪扫倒相邻物料。
    out[n++] = { CHAIN_STEP_SERVO, ARM_SERVO_GRIPPER, ARM_CHAIN_GRIPPER_APPROACH_DEG, 0.0f,
                 CHAIN_DEV_EXT, 0, ARM_SETTLE_CONTACT };

    // [5] 降到抓取深：**等伸缩到位 + 夹爪到 50°**，少任何一个都会压到/打倒料。
    //   不等转臂：转臂已由 [3] 的依赖保证停稳；且目标 65.34mm < 105mm，ψ-guard 不拦。
    out[n++] = { CHAIN_STEP_LIFT, 0, 0.0f, lift_pick_mm,
                 CHAIN_DEV_EXT | CHAIN_DEV_GRIP, 0, ARM_SETTLE_CONTACT };

    // [6] 闭爪：**等降到抓取深**（在半空闭爪就抓空/抓偏）。
    out[n++] = { CHAIN_STEP_SERVO, ARM_SERVO_GRIPPER, SERVO_GRIPPER_CLOSE_DEG, 0.0f,
                 CHAIN_DEV_LIFT, 0, ARM_SETTLE_CONTACT };

    // [7] 提到收拢 2mm：**等夹爪闭爪走完，再留料落稳裕量**。
    //   为什么裕量不能归零：夹爪是开环舵机，busy=false 只是按斜坡推算"命令已走完"，
    //   不代表爪指真的压住料；上提瞬间料若是虚夹会打滑，而这一步之后整段搬运都靠这一夹。
    //   为什么不等其它轴：本步上升，ψ-guard 与扫掠包络都只管"下降"，上升永远是安全方向。
    out[n++] = { CHAIN_STEP_LIFT, 0, 0.0f, lift_carry_mm,
                 CHAIN_DEV_GRIP, ARM_CHAIN_GRIP_SETTLE_MS, ARM_SETTLE_TRANSIT };

    // [8] 伸缩到该环精确收回读数：**等 [7] 提到 2mm**。
    //   在 65.34mm 深处收半径，夹着的料会被水平拖过物料盘/台面。
    out[n++] = { CHAIN_STEP_EXTEND, 0, 0.0f, ring->pose.retract_mm, CHAIN_DEV_LIFT, 0,
                 ARM_SETTLE_CONTACT };

    // [9] 转臂到该环精确命令角：**等 [7] 的 2mm 收拢，并且等 [8] 收完半径**。
    //   几何上本步可与 [8] 并行（两者都在 2mm 绝对深度上，包络只在 >72mm 时判），
    //   但两轴并发时 EXT 在 CAN 丢帧下出现过堵转/反向越冲；串行是当前唯一无堵转的
    //   调度，并发收益（每环约 1.4s）与中断风险不对等。
    out[n++] = { CHAIN_STEP_ROTATE, 0, place_psi_deg, 0.0f,
                 CHAIN_DEV_LIFT | CHAIN_DEV_EXT, 0, ARM_SETTLE_CONTACT };

    // [10] 降到该环落点：**等转臂到位 + 伸缩到位**。
    //   · 转臂：放料深实测 144.7mm 级 > 105mm，ψ-guard 恰在这条上生效，它读的是
    //     **命令角**（该路无位置反馈）：命令角没到 100° 以上会被 device 直接拒绝；
    //     "命令角已到但机械还在转"时下落则会让 guard 判成安全。
    //   · 伸缩：落点深度是按该环半径算的，半径没收好就下降，末端落在错的半径上。
    out[n++] = { CHAIN_STEP_LIFT, 0, 0.0f, place_lower_mm,
                 CHAIN_DEV_EXT | CHAIN_DEV_ROT, 0, ARM_SETTLE_CONTACT };

    // [11] 张爪 90° 放料：**等降到落点**（半空张爪=把料丢在错误的深度上）。
    out[n++] = { CHAIN_STEP_SERVO, ARM_SERVO_GRIPPER, SERVO_GRIPPER_OPEN_DEG, 0.0f,
                 CHAIN_DEV_LIFT, 0, ARM_SETTLE_CONTACT };

    // [12] 抬离已放下的物料：**等张爪走完，再留料落稳裕量**。
    //   放料落点就是环心平面（物料底部贴桌面），爪张开后若不抬就横摆，爪指会从侧面
    //   把刚放好的料推走/推倒；裕量同样不能归零（张爪命令走完时爪指可能还搭在料上）。
    //   依赖写 CHAIN_DEV_ROT 与 [1] 同理由：本步从放料深往浅走，整段穿过 >72mm 的
    //   包络适用带，绝不能与转臂同时动（本表里转臂早已收尾，写上只是把约束显式化）。
    {
        float clear_mm = place_lower_mm - ARM_CHAIN_LIFT_AFTER_PLACE_MM;
        const float lift_min_mm = (float)ARM_LIFT_STOW_PULSES / ARM_LIFT_COUNTS_PER_MM;
        if (clear_mm < lift_min_mm) clear_mm = lift_min_mm;   // 不能越过上端零点
        out[n++] = { CHAIN_STEP_LIFT, 0, 0.0f, clear_mm,
                     CHAIN_DEV_GRIP | CHAIN_DEV_ROT, ARM_CHAIN_GRIP_SETTLE_MS,
                     ARM_SETTLE_TRANSIT };
    }
    if (stow_after) n = append_stow_tail(out, n);
    return n;
}

// 环→车载槽回取：先到该环实测位姿夹起，再抬到安全高度，按该槽的
// 物料盘角度/取放姿态送回槽内。反向链不重新定位，位姿来自同一轮三环点集。
static uint8_t build_pickback_steps(uint8_t slot, const arm_ring_pose_result_t *ring,
                                    bool stow_after, chain_step_t *out) {
    float slot_psi_deg = 0.0f;
    float slot_retract_mm = 0.0f;
    if (!task_pick_slot_params(slot, &slot_psi_deg, &slot_retract_mm)) return 0;
    float tray_deg = 0.0f;
    if (!task_pick_slot_tray_deg(slot, &tray_deg)) return 0;
    const float lift_safe_mm = (float)ARM_LIFT_TURNTABLE_SAFE_PULSES / ARM_LIFT_COUNTS_PER_MM;
    const float lift_pick_mm = (float)ARM_ONBOARD_LIFT_PULSES / ARM_LIFT_COUNTS_PER_MM;
    const float lift_carry_mm = (float)ARM_LIFT_CARRY_PULSES / ARM_LIFT_COUNTS_PER_MM;
    uint8_t n = 0;

    // [0] 从上一环/上一槽抬到安全高度；上升永远安全，可与静止舵机并行。
    out[n++] = { CHAIN_STEP_LIFT, 0, 0.0f, lift_safe_mm, 0, 0, ARM_SETTLE_TRANSIT };
    // [1] 转到该环角；[2] 伸到该环半径；[3] 夹爪先收到接近角；[4] 降到环位。
    out[n++] = { CHAIN_STEP_ROTATE, 0, ring->pose.rotate_cmd_deg, 0.0f,
                 CHAIN_DEV_LIFT, 0, ARM_SETTLE_CONTACT };
    out[n++] = { CHAIN_STEP_EXTEND, 0, 0.0f, ring->pose.retract_mm,
                 CHAIN_DEV_ROT, 0, ARM_SETTLE_CONTACT };
    out[n++] = { CHAIN_STEP_SERVO, ARM_SERVO_GRIPPER, ARM_CHAIN_GRIPPER_APPROACH_DEG, 0.0f,
                 CHAIN_DEV_EXT, 0, ARM_SETTLE_CONTACT };
    out[n++] = { CHAIN_STEP_LIFT, 0, 0.0f, ring->pose.lower_mm,
                 CHAIN_DEV_EXT | CHAIN_DEV_GRIP, 0, ARM_SETTLE_CONTACT };
    // [5] 环上闭爪；[6] 带料抬到安全高度后才允许横扫。
    out[n++] = { CHAIN_STEP_SERVO, ARM_SERVO_GRIPPER, SERVO_GRIPPER_CLOSE_DEG, 0.0f,
                 CHAIN_DEV_LIFT, 0, ARM_SETTLE_CONTACT };
    out[n++] = { CHAIN_STEP_LIFT, 0, 0.0f, lift_safe_mm,
                 CHAIN_DEV_GRIP, ARM_CHAIN_GRIP_SETTLE_MS, ARM_SETTLE_TRANSIT };
    // [7] 物料盘转槽角；[8] 转到该槽取放角；[9] 伸到该槽半径。
    out[n++] = { CHAIN_STEP_SERVO, ARM_SERVO_TRAY, tray_deg, 0.0f, 0, 0,
                 ARM_SETTLE_CONTACT };
    out[n++] = { CHAIN_STEP_ROTATE, 0, slot_psi_deg, 0.0f,
                 CHAIN_DEV_LIFT | CHAIN_DEV_TRAY, 0, ARM_SETTLE_CONTACT };
    out[n++] = { CHAIN_STEP_EXTEND, 0, 0.0f, slot_retract_mm,
                 CHAIN_DEV_ROT | CHAIN_DEV_TRAY, 0, ARM_SETTLE_CONTACT };
    // [10] 降到车载槽取放位；[11] 张爪把料放回槽内。
    out[n++] = { CHAIN_STEP_LIFT, 0, 0.0f, lift_pick_mm,
                 CHAIN_DEV_EXT, 0, ARM_SETTLE_CONTACT };
    out[n++] = { CHAIN_STEP_SERVO, ARM_SERVO_GRIPPER, SERVO_GRIPPER_OPEN_DEG, 0.0f,
                 CHAIN_DEV_LIFT, 0, ARM_SETTLE_CONTACT };
    // [12] 落稳；[13] 抬回收拢高度，下一环从安全姿态出发。
    out[n++] = { CHAIN_STEP_LIFT, 0, 0.0f, lift_carry_mm,
                 CHAIN_DEV_GRIP, ARM_CHAIN_GRIP_SETTLE_MS, ARM_SETTLE_TRANSIT };
    if (stow_after) n = append_stow_tail(out, n);
    return n;
}

// 落点合法性（只做"能不能执行"的算术核对，安全判定仍在 ctrl/device 边界）：
// 越界/越软件上限/转臂角不足就如实失败，不带着错落点去动机构。
static bool ring_pose_ok(const arm_ring_pose_result_t *r, const char **why) {
    const float extend_min_mm = (float)ARM_EXTEND_MIN_PULSES / ARM_EXTEND_COUNTS_PER_MM;
    const float extend_max_mm = (float)ARM_EXTEND_MAX_PULSES / ARM_EXTEND_COUNTS_PER_MM;
    const float lift_min_mm = (float)ARM_LIFT_MIN_PULSES / ARM_LIFT_COUNTS_PER_MM;
    const float lift_max_mm = (float)ARM_LIFT_MAX_PULSES / ARM_LIFT_COUNTS_PER_MM;
    const float psi_guard_mm = (float)ARM_LIFT_PSI_GUARD_COUNTS / ARM_LIFT_COUNTS_PER_MM;
    if (r->pose.rotate_cmd_deg < ARM_ROT_MIN_DEG ||
        r->pose.rotate_cmd_deg > ARM_ROT_SOFT_MAX_DEG) { *why = "环角越转臂量程"; return false; }
    if (r->pose.retract_mm < extend_min_mm || r->pose.retract_mm > extend_max_mm) {
        *why = "环半径越伸缩行程"; return false;
    }
    if (r->pose.lower_mm < lift_min_mm || r->pose.lower_mm > lift_max_mm) {
        *why = "环深度越升降行程"; return false;
    }
    // 深度超过 ψ-guard 门限的下降要求先让转臂越过护栏角（否则夹爪在底盘正上方）。
    if (r->pose.lower_mm > psi_guard_mm &&
        r->pose.rotate_cmd_deg < ARM_LIFT_PSI_GUARD_DEG) {
        *why = "环深度大但转臂角不足护栏角（会撞底盘）"; return false;
    }
    // ⚠ 这里**不判** ctrl_geometry_ok：那张安全地图是"末端降到盘下"的实测包络口径
    // （深度分档 72/170mm），而放料是在 144.81mm 工作深度、末端在底盘投影区外进行的；
    // 把地图套到工作深度会误拒实测可用的环位姿。工作深度的真实护栏是行程软限位
    // （上面已判）+ ψ-guard（下面这条），都在 device 下发前强制。
    return true;
}

// ── 步下发与到位判据 ───────────────────────────────────────────────
// 本步自己的器件位（"这一步会让谁动"）。
static uint8_t dev_bit_of(const chain_step_t *st) {
    switch ((chain_step_type_t)st->type) {
    case CHAIN_STEP_LIFT:   return CHAIN_DEV_LIFT;
    case CHAIN_STEP_EXTEND: return CHAIN_DEV_EXT;
    case CHAIN_STEP_ROTATE: return CHAIN_DEV_ROT;
    case CHAIN_STEP_SERVO:
        if (st->servo == ARM_SERVO_GRIPPER) return CHAIN_DEV_GRIP;
        if (st->servo == ARM_SERVO_TRAY)    return CHAIN_DEV_TRAY;
        return 0;
    }
    return 0;
}

// 某器件"现在是否还有命令在飞"。
// ctrl 的 busy 只表示该轴闭环仍在跑 / 舵机命令未走完（停止不设 ACK 等待），
// 所以这里判的是"这条命令已经收尾"，不叠加任何超时或次数判据。
static bool dev_busy(uint8_t bit) {
    switch (bit) {
    case CHAIN_DEV_LIFT: return ctrl_axis_busy(ARM_AXIS_LIFT);
    case CHAIN_DEV_EXT:  return ctrl_axis_busy(ARM_AXIS_EXTEND);
    case CHAIN_DEV_ROT:  return ctrl_rotate_busy();
    case CHAIN_DEV_TRAY: return ctrl_servo_busy(ARM_SERVO_TRAY);
    case CHAIN_DEV_GRIP: return ctrl_servo_busy(ARM_SERVO_GRIPPER);
    default:             return false;
    }
}

// 该步现在能不能下发：本步自己的器件空闲 + extra_deps 列出的器件也空闲。
// 在动不是失败——是还没轮到；失败只由 ctrl_axis_failed（真实故障）报告。
static bool step_ready(const chain_step_t *st) {
    if (dev_busy(dev_bit_of(st))) return false;
    for (uint8_t b = 0; b < CHAIN_DEV_BITS; ++b) {
        if ((st->extra_deps & (1u << b)) && dev_busy(1u << b)) return false;
    }
    return true;
}

// 下发该步。返回 false = 命令被拒（越限/护栏/故障），由调用方走失败路径。
// 注意：单轴 ctrl 入口只动自己那根轴，不会取消其它轴 —— 这是"多轴并行"成立的前提。
static bool issue_step(const chain_step_t *st) {
    switch ((chain_step_type_t)st->type) {
    case CHAIN_STEP_LIFT:
#if ARM_CHAIN_LIFT_POS_MODE
        // 位置模式（命令 0x3C ARM_MOVE_MM_POS 走同一个下发函数 ctrl_lower_to_mm_pos）：
        // 目标交给电机内部梯形规划（LIFT 生产路径）。预检/软限位/ψ-guard 与速度模式
        // （命令 0x26 ARM_MOVE_MM 走 ctrl_lower_to_mm）共用同一份，到位判据同为零速
        // 保持 ⇒ 单变量切换。
        if (!ctrl_lower_to_mm_pos(st->pos_mm, 0, (arm_settle_t)st->settle)) {
            LOG.printf("[C!] 升降 →%.2fmm 位置模式命令被拒（越限/护栏/故障）\n",
                       (double)st->pos_mm);
            s_fail = TASK_RES_ARM_ERR;
            return false;
        }
#else
        if (!ctrl_lower_to_mm(st->pos_mm, (arm_settle_t)st->settle)) {
            LOG.printf("[C!] 升降 →%.2fmm 命令被拒（越限/护栏/故障）\n",
                       (double)st->pos_mm);
            s_fail = TASK_RES_ARM_ERR;
            return false;
        }
#endif
        break;
    case CHAIN_STEP_EXTEND:
#if ARM_CHAIN_EXT_POS_MODE
        if (!ctrl_retract_to_mm_pos(st->pos_mm, 0, (arm_settle_t)st->settle)) {
            LOG.printf("[C!] 伸缩 →%.2fmm 位置模式命令被拒（越限/故障）\n",
                       (double)st->pos_mm);
            s_fail = TASK_RES_ARM_ERR;
            return false;
        }
#else
        if (!ctrl_retract_to_mm(st->pos_mm, (arm_settle_t)st->settle)) {
            LOG.printf("[C!] 伸缩 →%.2fmm 命令被拒（越限/故障）\n", (double)st->pos_mm);
            s_fail = TASK_RES_ARM_ERR;
            return false;
        }
#endif
        break;
    case CHAIN_STEP_ROTATE:
        if (!ctrl_rotate_to_deg(st->angle_deg)) {
            LOG.printf("[C!] 转臂 →%.2f° 命令被拒（量程/未校准）\n", (double)st->angle_deg);
            s_fail = TASK_RES_ARM_ERR;
            return false;
        }
        break;
    case CHAIN_STEP_SERVO: {
        bool ok = false;
        if (st->servo == ARM_SERVO_GRIPPER)   ok = effector_gripper_set_deg(st->angle_deg);
        else if (st->servo == ARM_SERVO_TRAY) ok = effector_tray_set_deg(st->angle_deg);
        if (!ok) {
            LOG.printf("[C!] 舵机 %u →%.1f° 命令被拒\n",
                       (unsigned)st->servo, (double)st->angle_deg);
            s_fail = TASK_RES_INTERNAL;
            return false;
        }
        break;
    }
    }
    return true;
}

// 该步是否完成：一律以"器件真的停住"为准，不用估算时长冒充到位。
// 到位证据来自 device：闭环进死区后还要零速保持若干拍才报"到位"，
// 本函数只是在消费那个结果，判据没有放宽。
static bool step_done(const chain_step_t *st) {
    switch ((chain_step_type_t)st->type) {
    case CHAIN_STEP_LIFT: {
        if (ctrl_axis_failed(ARM_AXIS_LIFT)) { s_fail = TASK_RES_ARM_ERR; return true; }
        return !ctrl_axis_busy(ARM_AXIS_LIFT);
    }
    case CHAIN_STEP_EXTEND: {
        if (ctrl_axis_failed(ARM_AXIS_EXTEND)) { s_fail = TASK_RES_ARM_ERR; return true; }
        return !ctrl_axis_busy(ARM_AXIS_EXTEND);
    }
    case CHAIN_STEP_ROTATE: return !ctrl_rotate_busy();
    case CHAIN_STEP_SERVO:  return !ctrl_servo_busy(st->servo);
    }
    return true;
}

// ── 失败处理：如实上报，不盲目自救 ─────────────────────────────────
// 带料/低位失败时**不**松爪、不横摆：臂可能正夹着料或停在深处，
// 盲目回安全态会扫倒相邻物料或撞底盘。这里只停轴并保留夹爪目标。
static void fail(uint8_t reason) {
    if (s_fail == 0) s_fail = reason;
    // 先中止定位链：否则 align/scan 会在臂已判失败后继续驱动转臂/伸缩，
    // 与"停轴保留现场"的失败语义直接冲突（两条链同时抢轴）。
    getring_abort();
    ctrl_stop();
    s_state = CHAIN_ST_FAILED;
    s_result_pending = true;
    LOG.printf("[C!] 链式取放失败（第 %u 环，reason=%u）：已停轴，保留夹爪与转臂目标，"
               "等待人工处理\n", (unsigned)(s_round + 1), (unsigned)s_fail);
}

static void finish_ok(void) {
    s_state = CHAIN_ST_DONE;
    s_fail = TASK_RES_OK;
    s_result_pending = true;
    LOG.printf("[C] 三环批量作业完成：mode=%u level=%u，3 环全部完成（%.1fs）\n",
               (unsigned)s_mode, (unsigned)s_level,
               (double)((millis() - s_t0) / 1000.0f));
}

// ── 定位交付处理 ───────────────────────────────────────────────────
// 环号语义（链式）：**以定位顺序为准**（第一环=环3、第二=环2、第三=环1）。
//   几何链（环3→环2 扫弧、环2→环1 预测）就是按这个顺序建立的；视觉环号若被采信，
//   一次误读就会让几何链与环号错位、放料落到错误的环上。视觉环号只做核对：
//   不一致大声打印，供赛后判断是误读还是摆位异常。
static uint8_t resolve_ring_no(const arm_ring_pose_result_t *res) {
    const uint8_t by_order[3] = {3, 2, 1};
    const uint8_t rn = by_order[s_located < 3 ? s_located : 2];
    // ring_no==0 = 相机端未做环号分类（无第二级分类的配置），不是误读，不刷警告。
    if (res->ring_no != 0 && res->ring_no != rn) {
        LOG.printf("[C!] 视觉环号=%u 与定位顺序环%u 不一致（按顺序执行；"
                   "若反复出现需核对视野/环号识别）\n",
                   (unsigned)res->ring_no, (unsigned)rn);
    }
    return rn;
}

// ── 对外接口 ───────────────────────────────────────────────────────
bool chain_busy(void) {
    return s_state != CHAIN_ST_IDLE && s_state != CHAIN_ST_DONE &&
           s_state != CHAIN_ST_FAILED;
}

void chain_freeze(void) {
    if (!chain_busy()) return;
    ctrl_stop();
    s_state = CHAIN_ST_FAILED;
    s_fail = TASK_RES_INTERNAL;
    s_frozen = true;
    LOG.println("[C] 链式取放被 STOP 冻结（不回报 0x29）");
}

bool chain_start(uint8_t mode, uint8_t level) {
    if (mode > 1 || level > 3) {
        LOG.printf("[C!] 三环批量作业参数非法：mode=%u level=%u\n",
                   (unsigned)mode, (unsigned)level);
        return false;
    }
    // 每条拒绝原因都要打出来：静默 false 会让上层只看到"启动失败"，
    // 排查时无法区分"未校准"与"上一轮没清干净"。
    if (chain_busy()) {
        LOG.printf("[C!] 链式启动被拒：上一轮还在跑（state=%u）\n", (unsigned)s_state);
        return false;
    }
    if (!ctrl_is_calibrated()) { LOG.println("[C!] 链式启动被拒：臂未校准"); return false; }
    if (!ctrl_is_present())    { LOG.println("[C!] 链式启动被拒：臂轴离线"); return false; }

    // 上一轮若留下未取走的定位结果或没收尾的定位链，先收干净：否则 getring_start
    // 会被"已有结果/已在跑"拒绝，表现为"启动被拒"却查不出原因。
    getring_abort();

    s_round = 0; s_located = 0; s_ring_no = 0; s_slot = 0;
    s_mode = mode; s_level = level;
    memset(s_poses, 0, sizeof(s_poses));
    memset(s_pose_valid, 0, sizeof(s_pose_valid));
    s_idx = 0; s_count = 0; s_done_idx = 0; s_settle_idx = 0xFF; s_fail = 0;
    s_frozen = false;
    s_result_pending = false;
    s_locate_first = true;
    s_t0 = millis();
    s_state = CHAIN_ST_LOCATE;

    LOG.printf("[C] 三环批量作业启动：mode=%u（%s）level=%u；映射 %u/%u/%u 环序 %u→%u→%u\n",
               (unsigned)s_mode, s_mode ? "环→车载槽" : "车载槽→环",
               (unsigned)s_level,
               (unsigned)s_map[0], (unsigned)s_map[1], (unsigned)s_map[2],
               (unsigned)s_order[0], (unsigned)s_order[1], (unsigned)s_order[2]);
    return true;
}

void chain_tick(void) {
    if (s_state == CHAIN_ST_IDLE || s_state == CHAIN_ST_DONE ||
        s_state == CHAIN_ST_FAILED) return;

    switch (s_state) {
    case CHAIN_ST_LOCATE: {
        if (s_locate_first) {
            if (ctrl_is_busy() || ctrl_rotate_busy()) return;   // 轴还在收尾
            getring_request_t req;
            if (!getring_make_pick_request(0, &req)) { fail(TASK_RES_INTERNAL); return; }
            req.chain_mode = 1;      // 逐环交付：每定位出一环就交一个结果
            if (!getring_start(&req)) {
                LOG.println("[C!] 定位启动被拒（未校准/离线/轴忙/构型非法）");
                fail(TASK_RES_ARM_ERR);
                return;
            }
            s_locate_first = false;
            LOG.println("[C] 第 1 环（环3）定位启动");
            return;
        }
        if (getring_result_available()) {
            arm_ring_pose_result_t res;
            if (!getring_take_result(&res) || !res.pose_valid || !res.verified) {
                LOG.println("[C!] 定位结果不可用（未通过最终确认）");
                fail(TASK_RES_ARM_ERR);
                return;
            }
            s_ring_no = resolve_ring_no(&res);
            const char *why = NULL;
            if (!ring_pose_ok(&res, &why)) {
                LOG.printf("[C!] 环%u 位姿不可执行：%s（ψ=%.2f d=%.2f z=%.2f）\n",
                           (unsigned)s_ring_no, why ? why : "?",
                           (double)res.pose.rotate_cmd_deg,
                           (double)res.pose.retract_mm, (double)res.pose.lower_mm);
                fail(TASK_RES_ARM_ERR);
                return;
            }
            s_poses[s_ring_no - 1] = res;
            s_pose_valid[s_ring_no - 1] = true;
            ++s_located;
            LOG.printf("[C] 环%u 位姿已收集（%u/3）ψ=%.2f° d=%.2fmm z=%.2fmm\n",
                       (unsigned)s_ring_no, (unsigned)s_located,
                       (double)res.pose.rotate_cmd_deg,
                       (double)res.pose.retract_mm, (double)res.pose.lower_mm);
            s_state = CHAIN_ST_NEXT;
            return;
        }
        if (!getring_busy()) {
            LOG.println("[C!] 定位链中止（真实故障），无可执行位姿");
            fail(TASK_RES_ARM_ERR);
        }
        return;
    }

    case CHAIN_ST_RUN: {
        // ① 收尾窗口：先按序确认已下发的步真的停稳，遇到第一个还没停的就停在这里。
        //    先收尾后下发，使"到位"与"下一步下发"落在同一拍，并把器件故障发现
        //    在下发新命令之前。
        while (s_done_idx < s_idx) {
            if (!step_done(&s_steps[s_done_idx])) break;
            if (s_fail != 0) { fail(s_fail); return; }
            ++s_done_idx;
        }

        // ② 下发窗口：从"最早还没收尾的步"（s_done_idx）向后按序推进，依赖满足的步
        //    同一拍就发下去（[0]||[1] 靠这一段实现）。只允许顺序下发（不许跳步）：
        //    一旦第 i 步还不能发就停在这里，后面的步不许越过它 —— 步表顺序本身就是
        //    取放动作的因果顺序。
        while (s_idx < s_count) {
            chain_step_t *nx = &s_steps[s_idx];
            if (!step_ready(nx)) break;       // 器件还在动：等，不是失败

            // 料落稳裕量：从"依赖首次满足"起表，够时间才发。保护的是"器件真的停稳
            // 之后再等多久"，与命令什么时候发出去无关。
            if (nx->settle_ms != 0) {
                if (s_settle_idx != s_idx) { s_settle_idx = s_idx; s_settle_t0 = millis(); }
                if ((uint32_t)(millis() - s_settle_t0) < nx->settle_ms) break;
            }

            if (!issue_step(nx)) { fail(s_fail); return; }
            s_settle_idx = 0xFF;
            ++s_idx;
        }

        if (s_done_idx >= s_count) {
            ++s_round;
            LOG.printf("[C] 环%u 取放完成（%u/3，%.1fs）\n",
                       (unsigned)s_ring_no, (unsigned)s_round,
                       (double)((millis() - s_t0) / 1000.0f));
            s_state = CHAIN_ST_NEXT;
        }
        return;
    }

    case CHAIN_ST_NEXT: {
        // 阶段1：先把三环位姿全部收齐（几何链固定 3→2→1），再做任务码要求的环序。
        if (s_located < 3) {
            if (ctrl_is_busy() || ctrl_rotate_busy()) return;
            if (!getring_next()) {
                getring_status_t gs = {};
                getring_get_status(&gs);
                if (gs.state == GETRING_FAILED) {
                    LOG.println("[C!] 定位链无法继续下一环（扫弧/预测不可用）");
                    fail(TASK_RES_ARM_ERR);
                }
                return;
            }
            s_state = CHAIN_ST_LOCATE;
            LOG.printf("[C] 第 %u 环定位启动（继续收齐三环位姿）\n",
                       (unsigned)(s_located + 1));
            return;
        }
        // 阶段2：按任务环序消费已缓存位姿，不再让定位/摆位互相穿插。
        if (s_round >= 3) { finish_ok(); return; }
        s_ring_no = s_order[s_round];
        s_slot = s_map[s_ring_no - 1];
        if (!s_pose_valid[s_ring_no - 1]) {
            LOG.printf("[C!] 任务环序要求的环%u 没有有效位姿\n", (unsigned)s_ring_no);
            fail(TASK_RES_ARM_ERR);
            return;
        }
        s_ring = s_poses[s_ring_no - 1];
        const bool stow_after = (s_round == 2);  // 批次最后一件在动作内收臂
        s_count = (s_mode == 0)
            ? build_ring_steps(s_slot, &s_ring, s_level, stow_after, s_steps)
            : build_pickback_steps(s_slot, &s_ring, stow_after, s_steps);
        if (s_count == 0) { fail(TASK_RES_INTERNAL); return; }
        s_idx = 0; s_done_idx = 0; s_settle_idx = 0xFF; s_fail = 0;
        s_state = CHAIN_ST_RUN;
        LOG.printf("[C] 任务第%u件：环%u↔槽%u（%s，level=%u，%u步）\n",
                   (unsigned)(s_round + 1), (unsigned)s_ring_no, (unsigned)s_slot,
                   s_mode ? "回取到车载槽" : "从车载槽放置", (unsigned)s_level,
                   (unsigned)s_count);
        return;
    }

    default:
        return;
    }
}

// 结果一次性交付（供 task 层转成 0x29）。只在"刚结束"的那一拍返回 true。
bool chain_take_result(uint8_t *result) {
    if (!s_result_pending) return false;
    s_result_pending = false;
    if (s_frozen) return false;     // 冻结的任务不回报（0x02 STOP 语义）
    if (result) *result = s_fail;
    return true;
}
