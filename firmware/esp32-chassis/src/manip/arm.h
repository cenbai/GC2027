#ifndef MANIP_ARM_H
#define MANIP_ARM_H

#include <stdbool.h>
#include <stdint.h>

#include "zdt_motor.h"  // zdt_event_t（事件路由入口）

#ifdef __cplusplus
extern "C" {
#endif

// ── 臂机构：ZDT #5 抬臂（升降）+ #6 伸缩，位置模式 ──────────────
// 设计全文见 docs/操纵子系统设计.md §五。
// 与轮电机策略差异：位置模式 + REACHED 应答；心跳 2000ms（ARM_HEARTBEAT_MS）
// + 本模块 200ms 周期位置/状态回读喂狗；软限位（config/manip.h 行程宏）
// + 堵转/过流故障锁存。
//
// 心跳写入与回读由本模块自管（§五：main 巡检只覆盖轮 1-4，臂 5/6 在此补齐）。
//
// 零点语义：arm_home() = 把【当前位置】置为电机零点，本体不产生任何运动
// （0x0A 0x6D）。零点建立的方式是"软接触回零"（arm_soft_home：低速顶到收拢极限
// 后被机械挡住 → 就地置零），见本文件下半段红线与 docs/机械臂零点获取调研.md。
// ⛔ 不要用 0x06 0x45（编码器线性化校准）代替置零：那条命令会让电机正转一圈再
//    反转一圈，属于"会动的校准"，与"置零语义干净、不触碰任何其它东西"直接冲突。
//
// 离线判定：连续 ARM_OFFLINE_MS 无任何应答 → 判离线，运动命令
// 立即失败（桌面空跑/总线断线时快速失败，不傻等超时）。
//
// 注意：离线判据是"无应答"（响应级），不是"TX 失败"（发送级）——
// 总线在、电机不在（如臂未上总线）时 TX 照样成功，只有响应计数能说真话。

typedef enum {
    ARM_AXIS_LIFT = 0,   // 抬臂（ZDT 地址 ARM_ZDT_ADDR_LIFT=5）
    ARM_AXIS_EXTEND = 1, // 伸缩（ZDT 地址 ARM_ZDT_ADDR_EXTEND=6）
    ARM_AXIS_COUNT = 2
} arm_axis_t;

// 初始化：向 5/6 写入心跳保护时间（存储）+ 回读核对 + 状态自检。
// 返回 false = 心跳写入失败（CAN 异常）。不阻塞。
bool arm_init(void);

// 主循环周期入口：内部按 ARM_POLL_MS 节流——位置/状态回读（喂狗 + 到位
// 跟踪 + 离线计数）、单轴命令超时判失败、心跳周期回读。
void arm_tick(void);

// ZDT 事件路由入口：main 的事件回调（app_zdt_event）转发给本函数。
// 只处理地址 5/6 的事件（REACHED / 位置回读 / 状态标志），其余忽略。
void arm_handle_zdt_event(const zdt_event_t *event);

// 单轴移到绝对脉冲目标（软限位限幅，越过限位钳到边界并打印告警）。
// 返回 false = 参数/总线/离线失败。命令已提交不代表已到位——到位看
// arm_axis_busy() 转 false，失败看 arm_axis_failed()。
bool arm_move(arm_axis_t axis, int32_t target_pulses, uint16_t rpm);

// 置零：把当前位置写为电机零点（0x0A 0x6D，**不产生运动**）。
// 调用前提：轴已经物理停在收拢极限（软接触回零命中，或操作员已摆好位）。
// ⛔ 纯轴级操作：不碰轮系/取放序列/互锁。
bool arm_home(arm_axis_t axis);

// 单轴立即停止（zdt_stop），清除 moving 状态（不判失败）。
bool arm_stop_axis(arm_axis_t axis);
// 双轴急停（0x02 STOP 全机急停用）。
void arm_stop_all(void);

// 相对点动（标定/调试通道）：以"相对当前位置"模式下发，不依赖软件侧绝对坐标已知。
// 【为什么必须用相对模式】绝对模式（arm_move）要求先知道电机内部坐标：若软件侧 pos
// 尚未回读（或过期），用它算出的绝对目标会让轴反向猛冲（实测风险，见 docs/机械臂标定清单.md）。
// 软限位按"回读位置 + delta"预判，越限【拒绝】而不是钳位（钳位会真往端点走）。
// delta 正负由调用方决定（方向符号待 B01/B02 标定）。
bool arm_jog(arm_axis_t axis, int32_t delta, uint16_t rpm);

// ── 软接触回零（断电丢零点后的真值重建，见 docs/机械臂零点获取调研.md）──────
// ⛔ **红线（2026-10-08 用户定案）：臂端两电机（#5 升降 / #6 伸缩）的速度模式
//    仅供软接触回零校准使用，任何其它场景一律禁止。**
//    理由：臂轴是位置模式（带绝对坐标与软限位）；速度模式无目标位置、不参与
//    软限位预判，一旦用于常规动作，arm_move/arm_jog 的全部保护都不成立，
//    等于绕开安全网盲驱。故速度模式只允许出现下面 arm_soft_home() 这一处入口。
//    实现约束：全模块只有 arm_soft_home 调用 zdt_set_speed()；新增调用点即违红线。
// 原理：以【速度模式】朝收拢方向持续低速驱动，直到"顶住机械硬限位"。
//
// 【判据：**电流为主**（aux_ma>0）／位置停滞（aux_ma=0）】——初版"位置为主"已被实测推翻
//   初版设计假定"顶住后编码器读数必然停止推进"。2026-10-08 升降轴实测证明该假定在本机构
//   上【不成立】：
//     · 慢速朝收拢端（上端）驱动：15rpm×3s 命令 ≈ 49152 counts，实测推进 48504（≈98.7%）
//       全程无停滞；再顶 1.5s（10rpm）又推进 5932 counts。
//     · 同期人眼确认：滑台【已贴死上端定位块】⇒ 顶住后传动在打滑/跳齿——
//       电机转、编码器跟着转、滑台不动 ⇒ **位置判据永远等不到"停滞"**，只会拖到超时，
//       而超时期间一直在磨齿条（有损）。
//     · 同期电流：静止 ~380mA、行程/上升负载 478~1076mA、顶住瞬间 **2567mA**
//       ⇒ 电流区分度 >2×，才是"真的顶到底"的可靠判据。
//   故实现：
//     · aux_ma > 0：主判据 = 连续 stall_win 次采样电流 > aux_ma（**不看位置**）；
//     · aux_ma = 0：退回位置停滞判据（连续 stall_win 次 |Δpos| <= stall_eps_counts）。
//   防误触发：要求"连续"stall_win 次本身即去抖（启动涌流/途中负载波动不会连续命中）；
//   aux_ma 取正常行程电流之上、顶住电流之下（建议 1600~2000；实测顶住 2567）。
//   遥测读不到时（arm_read_telem 失败）**不**按电流触发，宁可超时失败也不误判命中。
//   ⚠ 到顶后每多驱动一次都在磨齿条：命中即停，且不要反复长时间试探。
//   ⛔ **必须有行程硬上限 max_travel_counts**：本机构到端部是"跳齿"而非堵转，
//      一旦判据没命中，光靠 timeout 兜底会让电机一直磨齿条（实测两次共多磨 ~32000 counts）。
//      累计推进超过 max_travel_counts 即判失败并立即停轴（reason=7 超程）。
//
// ⛔ **中止语义（红线，2026-10-08 用户定案）**：校准动作只能影响**它自己那根轴**。
//   本函数的中止 = 只对该轴发 zdt_stop()，**绝不调用全机急停（0x02 STOP）**，
//   也绝不触碰轮系、取放序列或互锁状态。
//   【为什么】曾用 /stop 中止校准 → 触发全机急停（停轮+停臂+冻结序列），
//   把一次纯轴级校准外溢成整车动作，正是"校准语义分散"造成的破坏风险。
//   校准的语义必须完整收敛在 arm 内：谁开始、谁中止、谁判定、谁置零，全在本模块。
//
// 触发后：停该轴 → 0x0A 6D 置零 → 解除该轴堵转保护。
// 【为什么自己做而不是用 0x9A mode=02】驱动器内置碰撞回零把速度/判据写在电机里，
// ESP32 无法控制、不上报过程；自己做可控、可中止、可如实上报。
// 参数必须先用只读遥测（arm_read_telem）标定基线，**禁止臆填**。
// 同步阻塞：内部轮询推进。**返回＝命令是否执行**（拒绝/失败才 false：离线、正忙、
// 参数非法、TX 失败、命中后置零失败）；**执行结果一律看 out->hit/reason** ——
// 未命中（超程/超时/被中止）属执行结果，**不是拒绝**（2026-10-09 修，见 arm.cpp）。
// 成功后该轴软件侧 pos 已置零，与机械真值一致。
typedef struct {
    uint16_t rpm;            // 驱动速度（低速，建议 <=60）
    uint16_t poll_ms;        // 位置采样节拍（建议 100）
    int32_t  stall_eps_counts; // 位置停滞判定阈值（计数；相邻两次变化 <= 此值算"没动"）
    uint8_t  stall_win;      // 连续多少次"没动"/"超流"判顶住（建议 5~10）
    uint16_t aux_ma;         // 电流阈值（0=退回位置判据；>0=电流为主判据）
    int32_t  max_travel_counts;// ⛔ 行程硬上限（累计推进超过即判失败并停；0=不启用）
    uint32_t timeout_ms;     // 总超时（到点未触发即失败并停该轴）
    uint8_t  direction;      // 0=CW 1=CCW（朝零点端）；#5、#6 两轴的零点端都是 CCW(dir=1)
} arm_soft_home_cfg_t;

typedef struct {
    int32_t  last_pos;      // 最近一次位置读数（计数）
    uint16_t last_ma;       // 最近一次相电流
    uint32_t elapsed_ms;    // 本次耗时
    uint8_t  hit;           // 1=判据满足并已置零
    uint8_t  reason;        // 0=OK 1=超时 2=离线 3=参数非法 4=TX失败 5=正忙 6=被中止 7=超程保护
} arm_soft_home_result_t;

bool arm_soft_home(arm_axis_t axis, const arm_soft_home_cfg_t *cfg,
                   arm_soft_home_result_t *out);

// 校准专用中止：**只停指定轴**（zdt_stop + 清 moving/fail），
// 不碰轮系、不碰取放序列、不碰互锁 —— 与 0x02 全机急停严格区分。
//
// ⚠ **能力边界（诚实说明，勿过度依赖）**：本函数【不能中断正在进行中的 arm_soft_home】。
//   原因是单线程：link_feed() 只在 main.cpp loop() 里跑，而 arm_soft_home 是同步阻塞，
//   阻塞期间 loop() 不再执行 ⇒ 期间到达的 0x2D（以及 0x02）只能在软接触返回**之后**才被解析，
//   它置的 s_soft_home_abort 标志那时已无人消费。
//   因此软接触过程真正的"可停"保障是参数里的 **max_travel_counts（行程硬上限）+ timeout_ms**。
//   本函数用途：软接触返回后把该轴停在明确状态、复用"只停本轴"语义（其它轴级校准脚本）。
//   若将来需要"运行中可打断"，须把软接触改成非阻塞状态机（或把 link 收帧放独立任务），
//   属架构改动，不在本次范围。
bool arm_calib_abort(arm_axis_t axis);

// 只读遥测：主动读一次"实时转速 + 相电流"（标定堵转阈值用）。
// 返回 false = 该轴离线/未初始化。转速取绝对值。
bool arm_read_telem(arm_axis_t axis, uint16_t *rpm_out, uint16_t *ma_out);

bool arm_axis_busy(arm_axis_t axis);   // 命令已提交未到位
bool arm_axis_failed(arm_axis_t axis); // 故障锁存（超时/堵转保护/过流/离线）
bool arm_axis_present(arm_axis_t axis);// 单轴在线（响应级判据）
bool arm_is_busy(void);                // 任一轴 busy
bool arm_is_present(void);             // 双轴均在线（任一离线即 false）
int32_t arm_get_pos(arm_axis_t axis);  // 最近回读位置（脉冲）
int32_t arm_get_target(arm_axis_t axis); // 最近一次命令目标（脉冲；未命令过=0）
const char *arm_axis_name(arm_axis_t axis);

#ifdef __cplusplus
}
#endif

#endif // MANIP_ARM_H
