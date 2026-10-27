#ifndef CHASSIS_CHASSIS_LEARN_H
#define CHASSIS_CHASSIS_LEARN_H

#include <stdbool.h>
#include <stdint.h>

#include "Chassis_Route.h"

// ══ 有向腿 2D 滚动均值校正（RAM，复位清零，不落 flash）══════════════════════
// 要解决的问题：0x16 站点精定位暴露的**物理**残差（|df0,dr0| 实测 44.6~61.5mm）远大于
// Map 偏差（2.2~5.4mm）。Map 每站被 0x16 硬重锚到标称，死推算出的偏差因此被抹掉，
// 但车在物理上仍然偏移 —— 下一次规划仍按标称目标走，同样的偏移会重复。
//
// **关键实测事实（11 轮 22 个 code=0 样本，yaw-loop-analyst）**：
//   · 0x16 残差里约 70% 是逐腿**随机滑移**（σ ≈ 30~38mm），不是固定偏移；
//   · 4→5 方向常值分量不显著（均值 (8.7,−0.4)mm，置信区间跨 0）；5→4 显著（(29.7,24.7)mm）；
//   · 因此"逐样本 μ·e"的经典 ILC 是在追噪声：它会把随机滑移也学进补偿，
//     而单次 |e| ≤20mm 的目标在统计上不可稳定达成（bootstrap 10~16%）。
//
// 所以本模块学的是**每个有向腿的均值**，不是单次残差：
//   · 每腿维护 {N, mean, M2(Welford 方差), c}；
//   · 新样本先更新统计，再按**显著性门**决定要不要动补偿：
//       N ≥ 3 且 |mean| > 2·sd/√N（≈95% 置信）才认为"存在系统性偏移"；
//   · 补偿 c 以**积分**形式吸收 mean（c ← clamp(c + mean)），而非直接 c = mean：
//       c 与残差构成负反馈（残差 e ≈ −(c + d)），积分式才收敛到 c = −d；
//       直接赋值会在补偿生效后把 c 拉回 0（残差随补偿变小），属于自毁。
//       当补偿到位后 mean 进入噪声带 ⇒ 门自动关闭 ⇒ c **冻结在收敛值**（这正是验收要的
//       "补偿进入噪声带"判据，是自然结果，不需要额外状态机）。
//   · 随机滑移**不靠学习消除**（学不掉，也不该学）；它只体现在 sd 与门限里。
//
// 红线：本模块不设"收敛才算成功"的判据、不设次数/时长配额、不改站点名义坐标。
// 样本不足或不显著时补偿为 0（等价原行为）；学习失败绝不影响本条腿的执行。

#define CHASSIS_LEARN_N      ((int)ROUTE_ST_COUNT)          // 站数（6）
#define CHASSIS_LEARN_SLOTS  (CHASSIS_LEARN_N * CHASSIS_LEARN_N)

// 样本接收结果（只用于诊断打印；不参与任何"放弃/停止"判定）
typedef enum {
    CHASSIS_LEARN_ACCEPT = 0,        // 样本已进统计，且本次补偿已更新（显著）
    CHASSIS_LEARN_HELD = 1,          // 样本已进统计，但未达显著性 ⇒ 补偿不变（噪声带）
    CHASSIS_LEARN_REJECT_BAD_ID = 2, // 站号越界 / 起终同站
    CHASSIS_LEARN_REJECT_FROZEN = 3, // 该腿已判"非系统性偏差"：只记统计，不再动补偿
    CHASSIS_LEARN_REJECT_ANOMALY = 4,// 样本非有限值 / 模长超限（不进统计）
    CHASSIS_LEARN_REJECT_BAD_ANCHOR = 5 // 上一锚点不是 0x16 重锚（人工摆放/3 参数 calibrate
                                        // 后的首腿）：位姿基准来源不同，残差不属于本腿的执行偏差
} chassis_learn_rc_t;

// 位姿锚定类型：记录"本次到站之前，Map 位姿是靠什么对齐的"。
// 为什么需要：人工摆放/0x06 三参数 calibrate 之后，Map 位姿与场地的关系是**人给的**，
// 该腿的 0x16 残差里混着摆放误差，不是这条腿执行的可学习偏差 ⇒ 该样本必须剔除。
// 判据只看"本腿出发后是否发生过合法重锚"，**不拿 Map 位姿当判据**（那会把噪声当事实）。
typedef enum {
    CHASSIS_LEARN_ANCHOR_NONE = 0,     // 未锚定（开机后尚未 0x16 / 刚 calibrate）⇒ 不学习
    CHASSIS_LEARN_ANCHOR_STATION = 1   // 0x16 站点重锚（合法）：此后到站的腿都可学习
} chassis_learn_anchor_t;

// 设置当前位姿锚定状态。0x06（人工摆放/三参数 calibrate）必须以 NONE 调用，
// 0x16 成功重锚后以 STATION 调用。只由 main.cpp 在对应事件里调用，不接受推测。
void Chassis_Learn_SetAnchor(uint8_t anchor_kind);
uint8_t Chassis_Learn_GetAnchor(void);

// ── 视觉航向锚（0x17 → 0x06 的衔接标志）──────────────────────────────────
// 用途：每站"0x20 action=8 → 0x17 量测 → 0x06 声明真值 → 0x08 摆正 → 0x16 位置重锚"
// 这条链里，0x06 是**由视觉量测驱动**的（不是人工摆放）。此时它不应像人工 0x06 那样
// 清学习统计（那等于每站把 ILC 打回原点），而应保留统计、只把锚定标为合法并消费标志。
//
// 有效期判据（三个都要满足，否则视为无效、按人工 0x06 处理）：
//   · 有未消费的标志；
//   · 站号与本次 0x06 所属站一致（跨站不认）；
//   · 距标记时刻 ≤ CHASSIS_LEARN_VIS_HEADING_WINDOW_MS（超时不认）。
// 标志**只能消费一次**：消费即清，避免后续人工 0x06 被误判成视觉重锚。
#define CHASSIS_LEARN_VIS_HEADING_WINDOW_MS 60000u   // 视觉航向锚有效期（ms）
// 量测合理性口径：|h_true − 当前 Map 航向| 超过该值 ⇒ 认为本次 0x17 量测不可用于视觉重锚
// （典型成因：ref_psi 跨站失效、三环顺序被 180° 翻转）。工具侧也用它做同一判断，
// 固件这里再做一次是**双重防线**——它只决定"这次重锚算不算视觉驱动"，不是进度/配额判据：
// 超限时按人工 0x06 语义处理（清统计 + 首腿不学），本条动作照常执行完毕。
#define CHASSIS_LEARN_VIS_HEADING_MAX_DEV_DEG 30.0f

// ── "最近 0x1A 到站站号"latch（**不随 0x16 重锚清除**）───────────────────────────
// 为什么需要它：现场 rawlog 显示 0x17 之后的 0x06 恒被判成人工重播种 ⇒ ILC 样本 n 一直
// 是 1。根因是重排后 0x16 先执行，而 Map_Calibrate 会把 Map 的 s_station_target 清成 -1，
// 于是 0x17/0x06 再读 Map_StationTarget() 就拿不到站号，视觉锚永远记不上。
// 因此这里维护一份**独立于 Map 的 latch**：
//   · 0x1A 正常到站时写入（Chassis_Learn_LatchStation）；
//   · **0x16 站点重锚不清**；
//   · 0x06 视觉消费成功后清；
//   · 人工/非站点动作（0x01/0x04/0x07/0x08/0x0C）清。
// 只存站号与"是否有效"，不参与任何控制/判据。
void    Chassis_Learn_LatchStation(uint8_t station_id);
void    Chassis_Learn_ClearLatchedStation(void);
int16_t Chassis_Learn_LatchedStation(void);   // -1 = 无（未到站 / 已被动作或消费清掉）

// 0x17 量测成功后调用：记录"该站的视觉航向锚"（站号 + 时间戳）。
// station_id 传 -1 表示调用方没有站号：此时**自动用 latch 的站号**（推荐用法），
// 因为 0x16 重锚后 Map_StationTarget() 已不可靠。
void Chassis_Learn_NoteVisualHeading(int16_t station_id, uint32_t now_ms);
// 查询是否存在**有效**的视觉航向锚（站号匹配且未超时）。不清标志。
bool Chassis_Learn_VisualHeadingValid(uint8_t station_id, uint32_t now_ms);
// 消费视觉航向锚：返回 true = 本次 0x06 是视觉驱动的（调用方应保留统计）；
// 并把标志清掉（只能消费一次）。站号不匹配/超时/无标志 ⇒ false（且不清标志，让调用方
// 按人工语义处理；超时标志会在下一次 NoteVisualHeading 时被覆盖）。
bool Chassis_Learn_ConsumeVisualHeading(uint8_t station_id, uint32_t now_ms);
// 量测合理性：|h_true − Map_h| ≤ CHASSIS_LEARN_VIS_HEADING_MAX_DEV_DEG 才认为该量测
// 适合用于视觉重锚（超限时调用方按人工 0x06 语义处理）。不改 0x17 的量测公式。
bool Chassis_Learn_VisualHeadingConsistent(float h_true_deg, float map_h_deg);

// 应用开关：1 = 把已学补偿真正加进规划目标；0 = "只学不用"（学习照常，规划用名义目标）。
// 默认值见 Chassis_Config.h 的 LEARN_APPLY_DEFAULT_ENABLE（与共享向量对齐前默认关）。
void Chassis_Learn_SetApplyEnable(uint8_t on);
uint8_t Chassis_Learn_GetApplyEnable(void);

// 清统计但**保留已验证补偿**（0x06/0x11/0x12 复位事件后调用）：该腿需要重新积累证据，
// 期间补偿仍按旧值生效（不因"还没重新验证"就退化成 0）；冻结标志一并解除。
void Chassis_Learn_ClearStats(uint8_t from_sid, uint8_t to_sid);
void Chassis_Learn_ClearStatsAll(void);

// ── 接口 ──────────────────────────────────────────────────────────────

// 清空整张表（开机/复位）。唯一清表入口；运行中不因任何"判据"清表。
void Chassis_Learn_Reset(void);

// 喂一个 0x16 样本。df0/dr0 = 首次修正量（车体系：f=车头前、r=车体右，单位 mm），
// heading_deg = 到达该站时的实测航向（视觉角）。from_sid = 本条腿的**出发站**。
// 前提：调用方已通过 Chassis_Learn_SetAnchor 反映"本腿出发时的锚定状态"；
// 若锚定不是 STATION，本函数返回 CHASSIS_LEARN_REJECT_BAD_ANCHOR 且不进统计。
chassis_learn_rc_t Chassis_Learn_AddSample(uint8_t from_sid, uint8_t to_sid,
                                           float df0_mm, float dr0_mm, float heading_deg);

// 查询 A→B 的补偿（场地系 mm，加在目标点坐标上）。无补偿时输出 0 并返回 false。
// 返回 true 仅表示"该腿当前有非零补偿"，**不是**可行性/可信判据。
bool Chassis_Learn_GetComp(uint8_t from_sid, uint8_t to_sid, float *cx_mm, float *cy_mm);

// 学习结果查询：**不受 apply 开关影响**（诊断/验收核对"学了什么"，与实际施加解耦）。
bool Chassis_Learn_PeekComp(uint8_t from_sid, uint8_t to_sid, float *cx_mm, float *cy_mm);

// ── 只读诊断（实机核对/验收用）───────────────────────────────────────
uint16_t Chassis_Learn_Samples(uint8_t from_sid, uint8_t to_sid);   // N
bool     Chassis_Learn_Mean(uint8_t from_sid, uint8_t to_sid, float *mx, float *my);
bool     Chassis_Learn_Sd(uint8_t from_sid, uint8_t to_sid, float *sx, float *sy);  // 0 = N<2
// 逐轴 t 值：**仅诊断**，不参与启用判决（见 Chassis_Learn.cpp 的 learn_decide 注释）。
bool     Chassis_Learn_TStat(uint8_t from_sid, uint8_t to_sid, float *tx, float *ty);
// 2D 合成门 t_2D（启用依据；N<MIN_N 时返回 false）。
bool     Chassis_Learn_TStat2D(uint8_t from_sid, uint8_t to_sid, float *t2);
uint8_t  Chassis_Learn_Enabled(uint8_t from_sid, uint8_t to_sid);    // 1 = 2D 门已通过
uint8_t  Chassis_Learn_Frozen(uint8_t from_sid, uint8_t to_sid);     // 1 = 已锁定

#endif // CHASSIS_CHASSIS_LEARN_H
