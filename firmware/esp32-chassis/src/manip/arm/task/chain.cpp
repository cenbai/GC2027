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
// 每环 13 步，顺序与用户 2026-10-18 现场定的取料序列一致，见 build_ring_steps。
// （原表里的两个"接一次盲等 GRIP_SETTLE_MS"的步已并入相邻步的落稳裕量，见 chain_step_t。）
//
// 步间调度（改的是"等谁"，不是"做什么"）：
//   · 每一步只等**自己真正依赖的器件**空闲，不再等上一步整条动作收尾；
//   · 依赖满足的步在**同一拍**下发（伸缩到环半径 ∥ 转臂到环角），不再一拍一步；
//   · 到位判据不变：仍是器件自己报停（device 的"到位 … 残差 … counts"），
//     不新增互斥、不新开竞态——唯一闸门仍是 device_servo_begin 里对进行中轴
//     （sv->active）的拒绝。
// 实测依据（2026-10-20 三环计时账）：单轮 59.56s = 轴忙 33.4s + 空转 26.2s，
// 其中 12.3s 是"轴已到位、下一步还没下发"，几乎全落在"凡下发必先等上一动作
// 整条闭环收尾"这条路径上（LIFT 紧随 EXT/TRAY/ROTATE 到位时留 0.8~0.9s 空档，
// 而 EXT 紧随 LIFT 到位时空档 0.0s）。
// ⚠ 这不是取消顺序：步表仍按取放顺序构造、按序下发（不许跳步），只是**不依赖的
//   器件不再陪等**。每一步为什么可以不等别的器件，逐条写在 build_ring_steps 表注里。
//
// 轨迹连续性：
//   放料结束时臂正好停在**该环的精确位姿**上（环深度/环半径/环角），
//   下一环的搜索（扫弧/预测）就从这里继续 —— 不回 HOME、不回扫描入口，
//   省掉每环一次"回 135° 再摆回"的往返。

#include "manip/arm/task/chain.h"

#include <Arduino.h>
#include "link/usb_tx.h"
#include <math.h>
#include <string.h>

#include "chassis_config.h"
#include "manip/arm/arm_settle.h"   // 零速保持档位（CONTACT/TRANSIT）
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
} chain_step_type_t;

// ── 器件位 ─────────────────────────────────────────────────────
// 一套位同时表示"这一步还要等谁"（extra_deps）与"哪个器件还有命令在飞"。
// 为什么改成器件依赖而不是"上一步停稳才下发"：
//   · ctrl 的三个单轴入口只动自己那一根轴，其余轴一概不下发（单轴命令不互相取消），
//     器件层对进行中的轴会拒绝新命令 —— "该轴在动"已足以挡住该轴的新命令，
//     不必让**所有**后续步陪等。
#define CHAIN_DEV_LIFT (1u << 0)
#define CHAIN_DEV_EXT  (1u << 1)
#define CHAIN_DEV_ROT  (1u << 2)
#define CHAIN_DEV_TRAY (1u << 3)
#define CHAIN_DEV_GRIP (1u << 4)

// 夹爪动作之后的"料落稳"裕量（chain 私有，不进 config/manip.h）。
// 为什么不归零：夹爪是开环舵机，servo_busy 只是按 SERVO_SPEED_DPS 推算的"命令已走完"，
// 不代表爪指真的压住/放开料。放料侧尤其不能省：张爪后立刻抬离，爪指还搭着料时
// 抬升会把刚放好的料横向带走。赛场摆位公差与物料批次都不可控（用户红线：不为速度
// 牺牲真实赛场的 robustness）。
// 与原来的 400ms 盲等的区别：先等爪真到位（busy=false），再保留这一小段落稳裕量；
// 裕量没有被归零，只是不再替爪子的运动时间买单（那段时间已由 busy 判据覆盖）。
#define CHAIN_GRIP_SETTLE_MS 140

// 字段顺序：{ type, servo, angle, mm, extra_deps, settle_ms }
typedef struct {
    uint8_t  type;       // chain_step_type_t
    uint8_t  servo;      // CHAIN_STEP_SERVO 的舵机 id
    float    angle;      // 舵机目标角（度）
    float    mm;         // LIFT/EXTEND 目标（mm，零点语义同 arm_pose_t）
    uint8_t  extra_deps; // 除本步自己的器件外，下发前还必须空闲的器件（CHAIN_DEV_*）
    uint16_t settle_ms;  // 依赖全满足后仍需保持的时间（料落稳；0=不要）
    // 零速保持档位（只对 LIFT/EXTEND 生效）：ARM_SETTLE_CONTACT=满拍 240ms /
    // ARM_SETTLE_TRANSIT=短拍 80ms。判据是"本步终端位姿参不参与接触"：
    // 取料伸到位、抓取高度、放料深度要满拍；转臂前 45mm、收拢 2mm、放料后抬离
    // 后头还要走几十 mm，1~2 counts 停位余量对最终几何没有意义，用短拍。
    // 为什么现在才敢缩短：ARM_SERVO_ACCEL=0 表示驱动无内部减速斜坡，
    // 原先"电机还在按斜坡滑行"的满拍依据已不成立；且零速保持判据本身
    // 没动（仍是死区内连续 N 拍、容差 ARM_SERVO_HOLD_TOL_C2），只是拍数可调。
    uint8_t  settle;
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
static uint8_t  s_count = 0;
static uint8_t  s_idx = 0;           // 已下发的步数（更早的步可能还在路上）
static uint8_t  s_done_idx = 0;      // 已收尾的步数：按序记账，全部收尾才算这环做完
static uint8_t  s_settle_idx = 0xFF; // 正在跑落稳计时的步（0xFF=无）
static uint32_t s_settle_t0 = 0;     // 该步依赖首次满足的时刻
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
            LOG.printf("[C!] 环→槽映射非法：%u%u%u（须为 1..3 的排列）\n",
                          (unsigned)map[0], (unsigned)map[1], (unsigned)map[2]);
            return false;
        }
        seen[v] = true;
    }
    memcpy(s_map, map, sizeof(s_map));
    LOG.printf("[C] 环→槽映射：环1→槽%u 环2→槽%u 环3→槽%u\n",
                  (unsigned)s_map[0], (unsigned)s_map[1], (unsigned)s_map[2]);
    return true;
}

bool chain_get_map(uint8_t out[3]) {
    if (!out) return false;
    memcpy(out, s_map, sizeof(s_map));
    return true;
}

// ── 步表构建 ───────────────────────────────────────────────────
// 每环 13 步，顺序与用户 2026-10-18 现场定的取料序列一致：
//   [0]  物料盘转到该槽角（舵机瞬时）
//   [1]  降到转臂安全高度 45mm（夹爪在物料上方，转臂扫过打不到料）
//   [2]  转臂到该槽取料角（41°/63°）
//   [3]  伸到该槽取料读数（104.62mm / 143.21mm）
//   [4]  夹爪收到 50°（90° 张开伸进盘会打倒相邻物料）
//   [5]  降到抓取高度 65.34mm
//   [6]  闭爪 10°
//   [7]  提到收拢高度 2mm（撞壁/转身不会打倒其它物料；原「稳定」步已并入本步的落稳裕量）
//   [8]  伸缩到该环的精确收回读数
//   [9]  转臂到该环的精确命令角（与 [8] 同拍下发，见下）
//   [10] 降到该环的精确深度（= 环心所在平面，即放料落点）
//   [11] 张爪 90° 放料
//   [12] 抬离已放下的物料（不抬就横摆会把刚放好的料扫倒/挤走；原「稳定」步已并入本步的落稳裕量）
//
// ⚠ 步表仍是**固定顺序、按序下发、不许跳步**（chain_tick 只从当前步往后发）。
//   本表新增的只有两列：
//   · extra_deps —— 除本步自己的器件外，下发前还必须空闲的器件。**只写真正必要的**：
//     每一条省掉的等待都在下面注明"为什么可以不等"，依据是机构坐标语义与既有护栏
//     （ψ-guard 只在"下降深度 > 105mm 且转臂命令角 < 100°"时生效；扫掠包络只在
//      深度 > 72mm 时适用），不是"以前碰巧没撞"。
//   · settle_ms —— 依赖全满足后仍要等的时间（料落稳），只用在两处夹爪动作之后。
//
// ⚠ 本表**刻意不动**零速保持拍数：到位判据仍一律走 ctrl_*_to_mm 的默认档（满拍
//   ARM_SERVO_HOLD_TICKS = 12 拍 / 240ms）。拍数只影响"多久报到位"、不参与任何安全
//   判据，但它同时决定了"停位余量有没有被看见"，属可单独 A/B 的一维；本次只改调度，
//   不把两件事混在一次改动里。
static uint8_t build_ring_steps(uint8_t slot, const arm_ring_pose_result_t *ring,
                                chain_step_t *out) {
    float pick_psi = 0.0f;
    int32_t pick_ext = 0;
    if (!arm_task_pick_slot_params(slot, &pick_psi, &pick_ext)) return 0;
    float tray_deg = 0.0f;
    if (!arm_task_pick_slot_tray_deg(slot, &tray_deg)) return 0;

    const float pick_d_mm = (float)pick_ext / ARM_EXTEND_COUNTS_PER_MM;
    const float lift_safe_mm = (float)ARM_LIFT_TURNTABLE_SAFE_PULSES / ARM_LIFT_COUNTS_PER_MM;
    const float lift_pick_mm = (float)ARM_LIFT_PICK_PULSES / ARM_LIFT_COUNTS_PER_MM;
    const float lift_carry_mm = (float)ARM_LIFT_CARRY_PULSES / ARM_LIFT_COUNTS_PER_MM;
    const float place_psi = ring->pose.rotate_cmd_deg;
    uint8_t n = 0;

    // [0] 物料盘转槽角：与其余各轴无关（转盘在自己的轴上），不必等谁。
    out[n++] = { CHAIN_STEP_SERVO,  ARM_SERVO_TRAY, tray_deg, 0.0f,
                 0, 0 };

    // [1] 到 45mm 转盘安全高度：**等转臂停稳，不等物料盘**（可与 [0] 同拍下发）。
    //   · 为什么仍要等转臂：[1] 与 [5]/[7] 不同 —— 它的**终点浅、但起点深**（定位刚交付
    //     时臂就停在该环验证位姿上，实测 z≈144.7mm；上一环抬离后约 95mm）。本步是整段
    //     上升，途中要穿过深度 > 72mm 那一带，而扫掠包络与"深处不带转臂"这条约束管的
    //     正是那一带。ctrl 只按**目标**深度（45mm）判包络，判不出"路径从深处出来"，
    //     所以这条等待必须由编排层自己加，一条不能省（宁慢不错）。
    //   · 不等物料盘：[0] 的同拍动作，45mm 是"夹爪正好在物料上方、转臂扫过打不到料"的
    //     既有定义高度，本步全程不深于该高度，爪不会进入料槽那一层；"盘停稳才能伸进盘"
    //     这条真依赖写在 [3] 上，一条不少。
    //   · 省掉的只是原来对 LIFT **无条件**等转臂之外的那些场景（[5] 65.34mm、[7] 2mm
    //     这两步的起点与终点都在 72mm 以内，等转臂才是白等，见那两步的注释）。
    out[n++] = { CHAIN_STEP_LIFT,   0, 0.0f, lift_safe_mm,
                 CHAIN_DEV_ROT, 0, ARM_SETTLE_TRANSIT };

    // [2] 转臂到取料角：**必须等 [1] 降到位**。
    //   不能省：本步起点可能仍在上一步留下的深处（放料深度约 140mm 级），
    //   "深度 > 72mm 才适用扫掠包络"这条护栏在转臂运动中不会替我们拦，
    //   在深处横扫就是往底盘/物料盘上撞。等 [1] 到位后转臂在 45mm（或更浅）高度扫，
    //   才是设计里"任何角都安全"的那个前提。
    out[n++] = { CHAIN_STEP_ROTATE, 0, pick_psi, 0.0f,
                 CHAIN_DEV_LIFT, 0 };

    // [3] 伸到取料读数：**等转臂到位 + 物料盘停稳**。
    //   转臂没到位就伸出去 = 伸到一个错误方位（可能伸到盘外撞车体）；
    //   盘还在转就伸进盘 = 爪指与槽壁/相邻物料相对速度不为零。
    out[n++] = { CHAIN_STEP_EXTEND, 0, 0.0f, pick_d_mm,
                 CHAIN_DEV_ROT | CHAIN_DEV_TRAY, 0 };

    // [4] 夹爪收到 50°：**等伸缩到位**再收，避免在伸入过程中收爪扫倒相邻物料。
    out[n++] = { CHAIN_STEP_SERVO,  ARM_SERVO_GRIPPER, ARM_CHAIN_GRIPPER_APPROACH_DEG, 0.0f,
                 CHAIN_DEV_EXT, 0 };

    // [5] 降到抓取高度：**等伸缩到位 + 夹爪到 50°**。少任何一个都会压到/打倒料。
    //   不等转臂：转臂已由 [3] 的依赖保证停稳；且本步目标 65.34mm < 105mm，ψ-guard 不拦。
    out[n++] = { CHAIN_STEP_LIFT,   0, 0.0f, lift_pick_mm,
                 CHAIN_DEV_EXT | CHAIN_DEV_GRIP, 0 };

    // [6] 闭爪：**等降到抓取高度**（在半空闭爪就抓空/抓偏）。
    out[n++] = { CHAIN_STEP_SERVO,  ARM_SERVO_GRIPPER, SERVO_GRIPPER_CLOSE_DEG, 0.0f,
                 CHAIN_DEV_LIFT, 0 };

    // [7] 提到收拢 2mm：**等夹爪闭爪走完，再留一小段落稳裕量**（原「稳定」400ms 盲等并入本步）。
    //   为什么裕量不能归零：夹爪是开环舵机，busy=false 只是按 375°/s 推算的"命令已走完"，
    //   不代表爪指真的压住料。上提瞬间料若是虚夹会打滑——这一步之后整段搬运都靠这一夹。
    //   为什么不用等其它轴：本步上升，ψ-guard 与扫掠包络都只管"下降"，上升永远是安全方向。
    out[n++] = { CHAIN_STEP_LIFT,   0, 0.0f, lift_carry_mm,
                 CHAIN_DEV_GRIP, CHAIN_GRIP_SETTLE_MS, ARM_SETTLE_TRANSIT };

    // [8] 伸缩到该环精确收回读数：**等 [7] 提到 2mm**。
    //   不能省：还在 65.34mm 深处就收半径，夹着的料会被水平拖过物料盘/台面。
    out[n++] = { CHAIN_STEP_EXTEND, 0, 0.0f, ring->pose.retract_mm,
                 CHAIN_DEV_LIFT, 0 };

    // [9] 转臂到该环精确命令角：**等 [7] 的 2mm 收拢，并且等 [8] 收完半径**。
    //   几何上 [9] 可以与 [8] 并行（两者都在 2mm 绝对高度上，夹爪与夹着的料高于
    //   物料盘与扫掠包络的全部适用区；包络只在深度 > 72mm 时判）。但实机把 [8]||[9]
    //   放开后，[8] EXTEND 出现硬堵转 3 次（起点/终点都在目标附近却报长时间无进展，
    //   其中一次目标==起点还出现 -5002 counts 的反向越冲），而此前 26 轮串行固件
    //   0 次。CAN 侧同期有 ERR_PASSIVE 丢帧。并发的收益（一步约 1.4s×3 环）
    //   与"取放中断"的风险不对等，因此在根因查清前保持串行，作为安全侧的默认。
    //   XXX 待查：EXT 在 CAN 丢帧 + 并发负载下的堵转判据（ARM_SERVO_STALL_MS 900）
    //   是否会把"卡在减速爬行段"误判成堵转；查清并通过≥10 轮无堵转后再放开并发。
    out[n++] = { CHAIN_STEP_ROTATE, 0, place_psi, 0.0f,
                 CHAIN_DEV_LIFT | CHAIN_DEV_EXT, 0 };

    // [10] 降到该环精确深度（放料落点）：**等转臂到位 + 伸缩到位**，这两条一条都不能省。
    //   · 转臂：放料深度实测 144.7mm 级，> 105mm ⇒ ψ-guard 恰恰在这条上生效，
    //     它读的是**转臂命令角**（servo_get_deg 返回命令值）。转臂命令角没到 100° 以上
    //     时下发这个深度会被 device 直接拒绝（拒绝是安全行为，但会让链路白跑一趟），
    //     更关键的是"命令角已到但机械还在转"那种半途状态下落会被 guard 判成安全；
    //   · 伸缩：深度是按该环半径算出来的落点，半径没收好就下降，末端落在错的半径上。
    out[n++] = { CHAIN_STEP_LIFT,   0, 0.0f,
                 ring->pose.lower_mm + ARM_CHAIN_PLACE_EXTRA_MM,
                 CHAIN_DEV_EXT | CHAIN_DEV_ROT, 0 };

    // [11] 张爪 90° 放料：**等降到落点**（半空张爪=把料丢在错误的深度上）。
    out[n++] = { CHAIN_STEP_SERVO,  ARM_SERVO_GRIPPER, SERVO_GRIPPER_OPEN_DEG, 0.0f,
                 CHAIN_DEV_LIFT, 0 };

    // [12] 抬离已放下的物料：**等张爪走完，再留一小段落稳裕量**（原「稳定」400ms 盲等并入本步）。
    //   放料落点就是环心平面（物料底部贴着桌面），爪张开后若不抬就横摆，
    //   爪指会从侧面把刚放好的料推走/推倒（这是"放进去又没了"的直接原因）。
    //   裕量同样不能归零：张爪命令走完时爪指可能还搭在料上，立刻抬升会把料带起来。
    //   依赖写 CHAIN_DEV_ROT 与 [1] 同理由：本步从放料深度（144.7mm 级）往浅走，整段
    //   穿过 > 72mm 的包络适用带，绝不能与转臂同时动。这条在本表里本来就是空闲的
    //   （[9] 的转臂早在 [10] 下发前就收尾），写上只是把"深处不横摆"的约束显式化。
    {
        float clear = ring->pose.lower_mm - ARM_CHAIN_LIFT_AFTER_PLACE_MM;
        const float lift_lo = (float)ARM_LIFT_STOW_PULSES / ARM_LIFT_COUNTS_PER_MM;
        if (clear < lift_lo) clear = lift_lo;   // 不能越过上端零点
        out[n++] = { CHAIN_STEP_LIFT, 0, 0.0f, clear,
                     CHAIN_DEV_GRIP | CHAIN_DEV_ROT, CHAIN_GRIP_SETTLE_MS,
                     ARM_SETTLE_TRANSIT };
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
// 本步自己的器件位（"这一步会让谁动"）。
static uint8_t dev_bit_of(const chain_step_t *st) {
    switch ((chain_step_type_t)st->type) {
    case CHAIN_STEP_LIFT:   return CHAIN_DEV_LIFT;
    case CHAIN_STEP_EXTEND: return CHAIN_DEV_EXT;
    case CHAIN_STEP_ROTATE: return CHAIN_DEV_ROT;
    case CHAIN_STEP_SERVO:
        if (st->servo == ARM_SERVO_GRIPPER) return CHAIN_DEV_GRIP;
        if (st->servo == ARM_SERVO_TRAY)    return CHAIN_DEV_TRAY;
        if (st->servo == ARM_SERVO_ROTATE)  return CHAIN_DEV_ROT;
        return 0;
    }
    return 0;
}

// 某器件"现在是否还有命令在飞"。
// 语义与 device 层一致：busy 包含"运动闭环仍在跑"与"停止帧未 ACK"，
// 所以这里判的不是"大致停了"，而是"这条命令已经收尾"。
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

// 该步"现在能不能下发"：只等**真正相关的器件**收尾（在动不是失败——是还没轮到）。
//
// 与旧实现的差别（旧：主轴忙就等，LIFT 再额外无条件等转臂）：
//   · 旧版对 LIFT **无条件**等转臂（理由写的是 psi-guard 读转臂命令角）。这条理由只对
//     "终点或路径落在深区"的步成立：psi-guard 只拦"目标深度 > 105mm"的下降，扫掠包络
//     只在深度 > 72mm 时适用。本表里 [5] 65.34mm 与 [7] 2mm 的起点终点都在 72mm 以内，
//     对这两步 guard 恒不生效，等转臂是白等；而 [1]（起点深处上升）与 [12]（从放料
//     深度往浅走）确实穿过 >72mm 那一带，已在表里显式写了 CHAIN_DEV_ROT；
//     [10]（放料下潜，>105mm，guard 真正生效的那条）写的是 EXT|ROT。一条不少。
//   · 依赖全部来自步表的 extra_deps，本函数不再有"某类型步特殊等待"的隐藏规则，
//     改等待只需改表、可逐条审计。
static bool step_ready(const chain_step_t *st) {
    if (dev_busy(dev_bit_of(st))) return false;
    for (uint8_t b = 0; b < 5; ++b) {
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
        // 位置模式：目标交给电机内部梯形规划器，省掉本层爬行段与每拍重算。
        // 预检/软限位/ψ-guard/恢复网与速度模式**共用同一份**（servo_precheck），
        // 到位判据也同为满拍 ARM_SERVO_HOLD_TICKS，故这是单变量切换。
        if (!ctrl_lower_to_mm_pos(st->mm, 0, (arm_settle_t)st->settle)) {
            LOG.printf("[C!] 升降 →%.2fmm 位置模式命令被拒（越限/护栏/故障）\n", (double)st->mm);
            s_fail = ARM_TASK_RES_ARM_ERR;
            return false;
        }
#else
        if (!ctrl_lower_to_mm(st->mm, (arm_settle_t)st->settle)) {
            LOG.printf("[C!] 升降 →%.2fmm 命令被拒（越限/护栏/故障）\n", (double)st->mm);
            s_fail = ARM_TASK_RES_ARM_ERR;
            return false;
        }
#endif
        break;
    case CHAIN_STEP_EXTEND:
#if ARM_CHAIN_EXT_POS_MODE
        if (!ctrl_retract_to_mm_pos(st->mm, 0, (arm_settle_t)st->settle)) {
            LOG.printf("[C!] 伸缩 →%.2fmm 位置模式命令被拒（越限/故障）\n", (double)st->mm);
            s_fail = ARM_TASK_RES_ARM_ERR;
            return false;
        }
#else
        if (!ctrl_retract_to_mm(st->mm, (arm_settle_t)st->settle)) {
            LOG.printf("[C!] 伸缩 →%.2fmm 命令被拒（越限/故障）\n", (double)st->mm);
            s_fail = ARM_TASK_RES_ARM_ERR;
            return false;
        }
#endif
        break;
    case CHAIN_STEP_ROTATE:
        if (!ctrl_rotate_to_deg(st->angle)) {
            LOG.printf("[C!] 转臂 →%.2f° 命令被拒（量程/未校准）\n", (double)st->angle);
            s_fail = ARM_TASK_RES_ARM_ERR;
            return false;
        }
        break;
    case CHAIN_STEP_SERVO: {
        bool ok = false;
        if (st->servo == ARM_SERVO_ROTATE)       ok = ctrl_rotate_to_deg(st->angle);
        else if (st->servo == ARM_SERVO_GRIPPER) ok = effector_gripper_set_deg(st->angle);
        else if (st->servo == ARM_SERVO_TRAY)    ok = effector_tray_set_deg(st->angle);
        if (!ok) {
            LOG.printf("[C!] 舵机 %u →%.1f° 命令被拒\n",
                          (unsigned)st->servo, (double)st->angle);
            s_fail = ARM_TASK_RES_INTERNAL;
            return false;
        }
        break;
    }
    }
    return true;
}

// 该步是否完成：一律以"器件真的停住"为准，不用估算时长冒充到位。
// 到位证据来自 device 层：闭环进死区后还要零速保持满拍才报"到位 …（残差 N counts）"，
// 本函数只是在消费那个结果，判据没有放宽。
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
    LOG.printf("[C!] 链式取放失败（第 %u 环，reason=%u）：已停轴，保留夹爪与转臂目标，"
                  "等待人工处理\n", (unsigned)(s_round + 1), (unsigned)s_fail);
}

static void finish_ok(void) {
    s_state = CHAIN_ST_DONE;
    s_fail = ARM_TASK_RES_OK;
    s_result_pending = true;
    LOG.printf("[C] 链式取放完成：3 环全部取放到位（%.1fs）\n",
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
        LOG.printf("[C!] 视觉环号=%u 与定位顺序环%u 不一致（按顺序执行；"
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
    LOG.println("[C] 链式取放被 STOP 冻结（不回报 0x29）");
}

bool chain_start(void) {
    // 每条拒绝原因都要打出来：静默 return false 会让上层只看到"启动失败"，
    // 排查时无法区分"未校准"与"上一轮没清干净"（这是实机踩过的坑）。
    if (chain_busy()) {
        LOG.printf("[C!] 链式启动被拒：上一轮还在跑（state=%u）\n", (unsigned)s_state);
        return false;
    }
    if (!ctrl_is_calibrated()) { LOG.println("[C!] 链式启动被拒：臂未校准"); return false; }
    if (!ctrl_is_present())    { LOG.println("[C!] 链式启动被拒：臂轴离线"); return false; }
    if (ctrl_is_faulted())     { LOG.println("[C!] 链式启动被拒：臂轴故障锁存"); return false; }

    // 上一轮若留下未取走的定位结果或没清干净的定位链，先收干净：否则
    // getring_start 会被"already active/pending"拒掉，表现为"启动被拒"却查不出原因。
    getring_abort();

    uint8_t m[3];
    memcpy(m, s_map, sizeof(m));
    if (!chain_set_map(m)) return false;    // 顺带校验默认值

    memset(s_used, 0, sizeof(s_used));
    s_round = 0; s_ring_no = 0; s_slot = 0;
    s_idx = 0; s_count = 0; s_done_idx = s_idx; s_settle_idx = 0xFF; s_fail = 0;
    s_frozen = false;
    s_result_pending = false;
    s_locate_first = true;
    s_t0 = millis();
    s_state = CHAIN_ST_LOCATE;

    LOG.printf("[C] 链式取放启动：按定位顺序（环3→环2→环1）逐环取放，"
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
                LOG.println("[C!] 定位启动被拒（未校准/离线/轴忙/构型非法）");
                fail(ARM_TASK_RES_ARM_ERR);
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
                fail(ARM_TASK_RES_ARM_ERR);
                return;
            }
            s_ring_no = resolve_ring_no(&res);
            s_used[s_ring_no] = true;
            s_slot = s_map[s_ring_no - 1];
            s_ring = res;

            const char *why = NULL;
            if (!ring_pose_ok(&res, &why)) {
                LOG.printf("[C!] 环%u 位姿不可执行：%s（ψ=%.2f d=%.2f z=%.2f）\n",
                              (unsigned)s_ring_no, why ? why : "?",
                              (double)res.pose.rotate_cmd_deg,
                              (double)res.pose.retract_mm, (double)res.pose.lower_mm);
                fail(ARM_TASK_RES_ARM_ERR);
                return;
            }
            s_count = build_ring_steps(s_slot, &s_ring, s_steps);
            if (s_count == 0) { fail(ARM_TASK_RES_INTERNAL); return; }
            s_idx = 0; s_done_idx = 0; s_settle_idx = 0xFF; s_fail = 0;
            s_state = CHAIN_ST_RUN;
            LOG.printf("[C] 环%u 定位完成 ⇒ 用槽%u 取料后放回该环"
                          "（ψ=%.2f° d=%.2fmm z=%.2fmm）\n",
                          (unsigned)s_ring_no, (unsigned)s_slot,
                          (double)res.pose.rotate_cmd_deg,
                          (double)res.pose.retract_mm, (double)res.pose.lower_mm);
            return;
        }
        if (!getring_busy()) {
            LOG.println("[C!] 定位链中止（真实故障），无可执行位姿");
            fail(ARM_TASK_RES_ARM_ERR);
        }
        return;
    }

    case CHAIN_ST_RUN: {
        // ① 收尾窗口：先按序确认已下发的步真的停稳，遇到第一个还没停的就停在这里。
        //    判据仍是器件自己报到位（device 的零速保持满拍 + 残差日志），没有放宽。
        //    放在下发之前，是为了让"到位"与"下一步下发"发生在**同一拍**：
        //    若先下发后收尾，器件本拍已到位也被推到下一拍才发，白白多一个 loop 周期
        //    （主循环还有 1ms delay 与整条 arm_tick 的开销，实测这类空档 0.8~0.9s 里
        //    有一部分就是这么攒出来的）。顺带把"设备故障"发现在下发新命令之前。
        while (s_done_idx < s_idx) {
            if (!step_done(&s_steps[s_done_idx])) break;
            if (s_fail != 0) { fail(s_fail); return; }
            ++s_done_idx;
        }

        // ② 下发窗口：从"最早还没收尾的步"（s_done_idx）到 s_idx 之间按序推进，
        //    依赖满足的步**同一拍**就发下去（[0]||[1]、[8]||[9] 靠这一段实现）。
        //    只允许顺序下发（不许跳步）：i 必须逐个尝试，一旦第 i 步还不能发就停在这里，
        //    后面的步不许越过它 —— 步表顺序本身就是取放动作的因果顺序。
        while (s_idx < s_count) {
            chain_step_t *nx = &s_steps[s_idx];
            if (!step_ready(nx)) break;       // 器件还在动：等，不是失败

            // 落稳裕量：依赖首次满足时起表，够时间才发。起表点选"依赖刚满足"
            // 而不是"上一步刚下发"，是因为这段裕量要保护的是"器件真的停稳之后
            // 再等多久"，跟命令什么时候发出去无关。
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
                LOG.println("[C!] 定位链无法继续下一环（扫弧/预测不可用）");
                fail(ARM_TASK_RES_ARM_ERR);
            }
            return;
        }
        s_state = CHAIN_ST_LOCATE;
        LOG.printf("[C] 第 %u 环定位启动（接着上一环的位姿继续）\n",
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
