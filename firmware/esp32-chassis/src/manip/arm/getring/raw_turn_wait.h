#ifndef MANIP_ARM_GETRING_RAW_TURN_WAIT_H
#define MANIP_ARM_GETRING_RAW_TURN_WAIT_H

#include <stdbool.h>
#include <stdint.h>

// ══ 原料区转盘：停窗判定（纯逻辑，可主机测试）══════════════════════════════
// 职责：由臂端相机连续给出的"物料相对转盘的极角"序列，判定转盘**是否已停稳**，
//       并在停稳时给出该次停窗内可抓的极角；不产生任何运动、不发命令、不判失败。
// 单位：角度一律 deg，时间一律 ms（时间戳由调用方给，本模块不取时钟）。
// 依赖：无（纯函数 + 一个调用方持有的状态结构；不依赖 Arduino/FreeRTOS/相机/Map）。
// 禁止：失败门、重试配额、超时判失败、累计上限；本模块只回答"现在停没停"。
//
// ── 命题依据（docs/2027年…命题.pdf 表 2 与 4.1 初赛）────────────────────
// 原文：「原料区采用圆形电动转盘摆放物料……停止位置为物料进入场地后的中间位置
//       （停止位置会有一定的误差）……转盘匀速的转动速度 6-10 秒/圈，**每转停留次数
//       和时间以现场为准**。」
// ⇒ ① 是**间歇转**（有停窗）⇒ 可以等停稳再抓，不需要对旋转做连续跟踪；
//    ② 转速 6-10 秒/圈指的是"转动段"；**停几次、停多久都不保证**
//       ⇒ 任何"固定等待 Xms 就认为停了"的判据都是错的，只能按"看到它不动了"判断；
//    ③ 停止位置有误差 ⇒ 停稳后仍要以视觉给的实际位姿去抓，不能只用标称工位坐标。
//
// ── 判据（为什么是极角）──────────────────────────────────────────────
// 转盘绕自身圆心转，物料随盘心一起做圆周运动。取"物料相对盘心的极角"作判据：
// 盘心在画面里的位置可能因车体微动而漂，但**物料相对盘心的角度**只随转盘转动变化，
// 所以对车没停稳、车体轻微晃动免疫；直接用物料像素位移则会把车体晃动误判成"还在转"。
// 盘心不可得时（只看到物料）退化为物料像素位移判据，由调用方选择传入哪个通道。

// ── 参数（唯一来源 = config/manip.h 的"原料区电动转盘：停窗判定判据"段）────
// 本文件**不复制数值**：先从唯一来源取，取不到才用兜底（仅为让本模块能脱离
// chassis_config.h 单独编译，例如纯逻辑单测）。改数值只改 config/manip.h。
#ifndef ARM_RAW_TURN_SAMPLE_MIN_MS
#define ARM_RAW_TURN_SAMPLE_MIN_MS   120U   // 兜底；权威值见 config/manip.h
#endif
#ifndef ARM_RAW_TURN_MOVING_DEG
#define ARM_RAW_TURN_MOVING_DEG      2.0f   // 兜底；权威值见 config/manip.h
#endif
#ifndef ARM_RAW_TURN_STILL_DEG
#define ARM_RAW_TURN_STILL_DEG       0.35f  // 兜底；权威值见 config/manip.h
#endif
#ifndef ARM_RAW_TURN_STILL_SAMPLES
#define ARM_RAW_TURN_STILL_SAMPLES   3U     // 兜底；权威值见 config/manip.h
#endif
#ifndef ARM_RAW_TURN_MOVING_SAMPLES
#define ARM_RAW_TURN_MOVING_SAMPLES  2U     // 兜底；权威值见 config/manip.h
#endif
#ifndef ARM_RAW_TURN_MISS_MAX
#define ARM_RAW_TURN_MISS_MAX        4U     // 兜底；权威值见 config/manip.h
#endif
// 退化通道（盘心不可得、只有物料像素）的位移门，单位 **px**，与角度门分开定义：
// 像素与角度是两种物理量，混用一个门就是把单位当常量（规范 §六.3 禁止）。
// 该通道只做二值"动/不动"，且宁可判"还在动"——盘心不可得时不应冒险下爪。
#ifndef ARM_RAW_TURN_STILL_PX
#define ARM_RAW_TURN_STILL_PX        2.0f   // 兜底；权威值见 config/manip.h
#endif

// 量纲契约（编译期锁死）：静止门必须严格小于运动门，否则同一份样本会同时被判成
// "在动"和"不动"，状态机自相矛盾。这不是安全网，是判据本身的自洽条件。
#if defined(__cplusplus)
static_assert(ARM_RAW_TURN_STILL_DEG < ARM_RAW_TURN_MOVING_DEG,
              "still threshold must be strictly below moving threshold");
static_assert(ARM_RAW_TURN_STILL_SAMPLES >= 2U,
              "confirming 'stopped' needs at least 2 consecutive samples");
static_assert(ARM_RAW_TURN_MOVING_SAMPLES >= 1U,
              "confirming 'moving' needs at least 1 sample");
static_assert(ARM_RAW_TURN_SAMPLE_MIN_MS > 0U,
              "sample interval floor must be positive");
#endif

typedef enum {
    ARM_RAW_TURN_UNKNOWN = 0,   // 还判不出来（样本不足 / 观测断档）
    ARM_RAW_TURN_MOVING  = 1,   // 正在转
    ARM_RAW_TURN_STILL   = 2,   // 已停稳（可抓）
} arm_raw_turn_state_t;

typedef struct {
    // 调用方填：本次观测时刻与通道
    uint32_t now_ms;
    bool     has_angle;     // true = angle_deg 有效（物料相对盘心极角）
    float    angle_deg;     // 物料相对转盘盘心的极角（deg）
    bool     has_px;        // true = 像素通道有效（盘心不可用时的退化通道）
    float    cu_px, cv_px;  // 物料像素中心
} arm_raw_turn_obs_t;

typedef struct {
    // ── 判定参数快照（init 时从宏拷入，便于主机测试换值；运行期不改）──
    uint32_t sample_min_ms;
    float    moving_deg;
    float    still_deg;
    uint32_t still_samples;
    uint32_t moving_samples;
    uint32_t miss_max;
    float    still_px;         // 退化通道（像素）静止门，单位 px

    // ── 运行状态（调用方持有，本模块不隐藏全局状态）──
    bool     started;          // 是否已有过第一个有效样本
    uint32_t last_ms;          // 上一个参与判据的样本时刻
    bool     last_by_angle;    // 上一个样本用的通道
    float    last_angle_deg;
    float    last_cu_px, last_cv_px;

    uint32_t still_run;        // 连续静止样本数
    uint32_t moving_run;       // 连续"在转"样本数
    uint32_t miss_run;         // 连续无有效观测次数
    uint32_t still_since_ms;   // 本轮"停稳"从哪一刻开始算（进入 STILL 的样本时刻）
    arm_raw_turn_state_t state;
} arm_raw_turn_wait_t;

// 用编译期宏初始化判据参数（不可重复调用；调用方须先清零结构）。
void arm_raw_turn_wait_init(arm_raw_turn_wait_t *w);

// 喂一个观测，更新状态并返回当前判定。
// 返回 ARM_RAW_TURN_STILL 只是"看起来停了"，**不代表可以抓**——是否下爪、抓哪个角度由
// 动作层决定；本函数不做任何安全/配额判断。
arm_raw_turn_state_t arm_raw_turn_wait_feed(arm_raw_turn_wait_t *w,
                                            const arm_raw_turn_obs_t *obs);

// 取停稳时的极角（仅 state==STILL 时有意义）。返回 false = 当前没判停稳。
bool arm_raw_turn_wait_angle(const arm_raw_turn_wait_t *w, float *angle_deg_out);

// ── 抓取时机契约 ───────────────────────────────────────────────────
// 判出 STILL 只是必要条件，不是充分条件：从"判出停稳"到"臂真正下爪"之间还有一段
// 机械动作时间（转臂+伸缩+升降），这段时间里转盘可能又开始转。所以下爪前必须确认
// "已经稳了足够久"，且这个时长要覆盖一段完整的动作时间。
//
// 判据用**时间**而不是样本数：命题明确"每转停留次数和时间以现场为准"，
// 停窗长短未定；用样本数会把"帧率"偷偷变成时间判据（帧率一变判据就变），
// 用时间才对齐物理事实。still_ms 由调用方传入，本模块只做比较。
#ifndef ARM_RAW_TURN_GRAB_SETTLE_MS
#define ARM_RAW_TURN_GRAB_SETTLE_MS  1500U   // 兜底；权威值见 config/manip.h
#endif
#if defined(__cplusplus)
// 时长门必须覆盖"判停→咬合"的动作时间。两者都为 0 会让下面的用例失去意义，
// 这里锁住下界不是安全网，而是判据本身要成立的必要条件。
static_assert(ARM_RAW_TURN_GRAB_SETTLE_MS > 0U,
              "grab settle time must be positive");
#endif

// 当前是否满足"可以下爪"：state==STILL 且 已连续静止 ≥ grab_settle_ms。
// 不满足时返回 false；reason 可给出原因码（只用于日志，不作失败判据）。
typedef enum {
    ARM_RAW_GRAB_OK          = 0,   // 可以下爪
    ARM_RAW_GRAB_NOT_STILL   = 1,   // 还没判停稳
    ARM_RAW_GRAB_TOO_SHORT   = 2,   // 停稳了但持续时间还不够
    ARM_RAW_GRAB_NO_ANGLE    = 3,   // 停稳但给不出极角（退化通道）
} arm_raw_grab_state_t;

arm_raw_grab_state_t arm_raw_turn_wait_grab_ready(const arm_raw_turn_wait_t *w,
                                                  uint32_t now_ms,
                                                  uint32_t grab_settle_ms,
                                                  float *angle_deg_out);

// 已连续静止多久（ms）；未判停稳返回 0。只读，供日志/上层判断。
uint32_t arm_raw_turn_wait_still_ms(const arm_raw_turn_wait_t *w, uint32_t now_ms);

// 清空运行状态（保留判据参数）。换工位/重新开始观察时调用。
void arm_raw_turn_wait_reset(arm_raw_turn_wait_t *w);

#endif // MANIP_ARM_GETRING_RAW_TURN_WAIT_H
