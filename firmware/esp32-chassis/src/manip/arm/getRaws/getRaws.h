#ifndef MANIP_ARM_GETRAWS_H
#define MANIP_ARM_GETRAWS_H

#include <stdbool.h>
#include <stdint.h>
#include "manip/arm/arm_types.h"
#include "manip/arm/vision_servo/vision_servo_session.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct { float u_px, v_px; } arm_raw_target_t;
typedef struct {
    bool active;
    float u_px, v_px;         // 上一帧观测（帧间关联用）
    float ref_u_px, ref_v_px; // 本轮停稳窗口的锚点（窗口内累计位移判据用）
    uint32_t stable_since_ms;
    uint16_t win_samples;     // 本停稳窗内已接受的独立样本数（丢帧不算，防"时间长=静止"误判）
} arm_raw_track_t;

void arm_raws_track_reset(arm_raw_track_t *track);
bool arm_raws_track_update(arm_raw_track_t *track, float u_px, float v_px, uint32_t now_ms);
void arm_raws_track_miss(arm_raw_track_t *track);

// ── 只看不动：示教位上"看一眼"────────────────────────────────────────
// 读最近一帧（arm_cam_latest）、按"离工具轴最近"选一颗料、推进停稳窗，
// **不启动视觉伺服、不发任何运动命令**。这是"在示教位等目标色"的唯一入口：
// 用整段视觉伺服去"看颜色"会把臂推到那颗料上（看=动手），等待时间反而更贵。
// 返回 false = 当前没有可用观测（链路离线 / 本帧没有料）。
// color：这一帧看到的那颗料的颜色 ID（0=相机未给）；ready：本帧处于停稳窗内（可用于采信）。
bool arm_raws_peek(uint8_t *color, bool *ready);

// ── 等色期的【诊断】（只打印，**没有任何终止权**）────────────────────────
// 设计公理（用户 2026-11-02 裁决，最高优先）：**原料抓取没有失败，也不可能有失败**。
// 命题已保证成功所需的全部条件（料在盘上、匀速间歇停、停位固定、几何已知）⇒ 策略正确则必然成功。
// 所以"看不见目标色"**不是任务失败**，它只可能是三种策略情形，各有各的"继续做什么"：
//   ① 位姿盲（有帧但零可用观测）⇒ 回退到可用示教位（R2-D3/D4）
//   ② 判色失效（有观测、转满一圈、仍没见到目标色）⇒ 重发 palette 再判（幂等）
//   ③ 转盘没推进（物理停窗推进不足一圈）⇒ 继续等（转盘是外力，等它）
// 本函数只把"现在属于哪种情形 + 数字证据"交给调用方打印，**禁止**用它决定终止。
typedef struct {
    uint32_t elapsed_ms;       // 距锚点多远（纯诊断）
    uint32_t t_turn_ms;        // 3 × 生效周期（3 = 三槽盘一圈的停窗数；纯诊断/命题交叉校验）
    uint32_t stops_advanced;   // 窗口内物理停窗推进了几个
    uint32_t stops_needed;     // 一圈需要的停窗数 = ARM_RAW_STOPS_PER_REV
    bool     saw_other_color;  // 窗口内是否见过非目标色
    bool     obs_ok;           // 窗口内是否有可用观测
    bool     period_measured;  // 生效周期是实测(true) 还是命题区间中点兜底(false)
    uint8_t  last_seen_color;  // 最近一次看到的颜色（0=从未看到任何料）
} arm_raws_wait_ev_t;

// 等色期情形（**只用于决定"继续做什么"**，不产生任何结果码）
typedef enum {
    ARM_RAW_DIAG_OK = 0,          // 正常：还没到需要干预的程度
    ARM_RAW_DIAG_NO_OBS,          // 位姿盲/观测通道 ⇒ 回退可用示教位（R2-D3/D4）
    ARM_RAW_DIAG_NOT_ROTATED,     // 物理停窗没推进满一圈 ⇒ 继续等（转盘是外力）
    ARM_RAW_DIAG_COLOR_SUSPECT    // 有观测 + 转满一圈仍没见到目标色 ⇒ 重发 palette 再判
} arm_raws_wait_diag_t;

// 诊断（锚点 = max(本步开始时刻, 最近一次见到该颜色的时刻)）；ev 可传 NULL。
arm_raws_wait_diag_t arm_raws_wait_diagnose(uint8_t color, uint32_t step_start_ms,
                                            arm_raws_wait_ev_t *ev);
// 强制重发本批 palette（判色失效时用；幂等，1s 限流打印）。返回 false = 本批还没有 palette。
bool arm_raws_palette_reassert(void);

// ── 示教位可用性（统一判据，唯一落点）──────────────────────────────────
// **"摆得到"不等于"看得见"**：入口位姿摆得到，不等于看得见料、也不等于够得着。
// 判据：本批内该示教位能看见料 —— 有在位事实且未夹紧需求量 over ≤ 0；
// 无在位事实 ⇒ 允许试一次（那一趟就是标定它）；实测 over>0 或判盲 ⇒ 本批内永久不可用。
// 批次入口选择、挪位目标选择、"整组不可用"出口**只准引用这一条**（禁止第二套判断）。
bool arm_raws_slot_usable(uint8_t slot);
bool arm_raws_slot_is_blind(uint8_t slot);
void arm_raws_slot_mark_blind(uint8_t slot, uint32_t waited_ms);   // 记盲（日志只打一次）
uint8_t arm_raws_usable_slot_count(void);
// S6：三槽全不可用 → **立即**上报环境前提（result=5），不需要"等转满一圈"：
// 可用性是几何属性（三槽相对臂系固定、转盘只换料不换槽位），等也等不回来。

// ── 在示教位上看一眼（只看不动）──────────────────────────────────────
// 循环 peek 直到"眼前那颗料停稳"，把它的颜色 ID 交给调用方判断；**不移动机械臂**。
// 一次稳定框里同时做完三件事：取颜色、记物理停窗放行（停窗号 + 周期采样）、取转向遥测；
// 三者互不等待（原始相机框直接处理，颜色分支不影响遥测）。
// 返回 POSE_READY = 拿到稳定观测（*color 有效）；STOPPED = 0x02 打断（唯一允许收尾的入口）；
// BLIND_SLOT = 该示教位判盲（到位后 LINK_LOSS_MS 内零可用观测且有帧）⇒ 调用方回退可用示教位。
// **本函数永不返回"缺色/失败"**（设计公理 A0-1/A0-4）：看不到目标色只打诊断，继续等。
// target_color 1..6 = 顺便把"等色情形"诊断打印出来；0 = 不限色（调试）不诊断。
// step_start_ms = 本步开始等目标色的时刻（诊断锚点）。
vision_servo_result_t arm_raws_peek_stable(uint8_t *color, uint8_t target_color,
                                           uint32_t step_start_ms);

// ── 本批三色 palette（0x3F）──────────────────────────────────────────
// 固件侧留一份：既转发给相机做三色配对，也作为"一条指令抓完一批"（action=12）的
// **批次规格** —— 颜色顺序就是配方顺序（第 i 件 → 车载槽 i+1），件数 = palette 条数。
// 校验：条数 1..ARM_RAW_PALETTE_MAX、颜色 1..6 且互异；条数与相机三色配对容量不符则拒绝
// （单帧判色会抖，不静默退化）。
bool arm_raws_set_palette(const uint8_t *colors, uint8_t n);
bool arm_raws_get_palette(uint8_t *out, uint8_t *n);
uint8_t arm_raws_palette_count(void);   // 0 = 本批还没下发
// 回执校验 + 丢失重发（D7）：相机侧 palette 在 RAM，进程重启就丢；判据 = 相机 ACK 回执
// 覆盖这次下发且回显一致。缺失 ⇒ 重发并打印（1s 限流），不静默退化成单帧判色。
bool arm_raws_palette_ensure(void);

// 原料动作收尾时把臂端相机拉回 STANDBY（A5 按需接入：非动作窗口不上行）。
// 只由 task 在 RAW_LOCATE 步退出时调用；peek 自己会在需要时重新拉 PERIODIC。
void arm_raws_cam_idle(void);

// 阻塞执行公共观测会话；交付“当前位姿 + 残余”估计出的原料目标位姿。
// color_id：1..6=命题任务码颜色，0=调试不限色。只选该颜色，找不到继续等。
// 不要求机械臂实际对齐；STOPPED 与真实故障/不可达严格区分。
vision_servo_result_t arm_raws_locate_target(arm_pose_t *out, uint8_t color_id);

// ── 槽位在位观测表（示教位只是入口，抓取位姿必须来自本次观测）────────────
// 每次定位会把它当前站的槽号记进来；交付成功时把**本次观测出的位姿**存进该槽；
// UNREACHABLE 时存**未夹紧的需求量**（可达性依据，不是可执行位姿）。
// 上层判断"哪个槽位现在够得着"时只看这张表，示教值不作可达依据。
void arm_raws_slot_set(uint8_t slot);                 // 本次会话所在的示教位槽号 1..3
bool arm_raws_slot_pose(uint8_t slot, float *psi_deg, float *retract_mm);  // 该槽最近一次在位观测/需求量
// 该槽"未夹紧需求量的超带量"（mm）：>0 = 够不着；false = 该槽还没有在位事实。
// 带口径 = arm_reach.h 的唯一可达带（含伺服速度余量），与伺服夹紧同源。
bool arm_raws_slot_over_mm(uint8_t slot, float *over_mm);
// 事实表失效（唯一失效口）：任何"底盘可能动过 / 臂被 STOP 打断 / 新批次开始"之后必须调。
// 未知必须回到未知：在位位姿与示教位可用性（判盲）全部作废，不许拿旧值判。
void arm_raws_slot_clear(void);

// ── 转盘节拍（运行时实测；只读）──────────────────────────────────────
uint32_t arm_raws_stop_period_ms(void);        // 实测停-转-停周期（0=还没有合格样本）
// 有效周期：运行时实测值（夹进命题区间 [2.0,3.5]s）；没有合格样本时返回区间中点兜底。
// 禁止把台架上看到的节奏当赛场值写死 —— 赛场停顿按命题"以现场为准"。
uint32_t arm_raws_stop_period_eff_ms(void);
// 最近一次观测到的那颗料的颜色 ID（0=未知）。配合"不限色测量"用：
// 颜色只作为附带信息返回，**不参与要不要测量**——槽位位姿与颜色无关，等待时间要拿来干活。
uint8_t  arm_raws_last_observed_color(void);

#ifdef __cplusplus
}
#endif
#endif
