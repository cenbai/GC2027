// getRaws：原料选料、锁料关联与转盘停稳；观测修正与位姿估计统一委托公共层。
#include "manip/arm/getRaws/getRaws.h"

#include <Arduino.h>
#include <math.h>
#include "chassis_config.h"
#include "link/arm_cam.h"
#include "link/usb_tx.h"
#include "manip/arm/arm.h"           // arm_stop_requested：等色循环的 0x02 打断通道
#include "manip/arm/arm_reach.h"        // 可达带唯一口径（伺服夹紧/需求超带量同源）
#include "manip/arm/ctrl/ctrl.h"
#include "manip/arm/vision_servo/vision_servo.h"

static float dist2(float u0, float v0, float u1, float v1) {
    const float du = u0 - u1, dv = v0 - v1;
    return du * du + dv * dv;
}
static float clampf_local(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
// 转盘停稳门：关联跳变、窗口内累计位移超带或丢帧都从当前样本重新计时；
// 这段只回答“能不能开始测量”，不是公共会话的终态收敛判据。
//
// 判据必须是"窗口内累计位移"，不能是"帧间位移"：命题图 2 的原料转盘**匀速转动
// 6–10 秒/圈**、只在随机位置间歇停。φ200 圆上的料在图像里约 130~260 px/s（kd≈2.5px/mm），
// 30fps 下每帧只动 4~9px —— 按帧间位移判（旧实现：单帧位移 <ARM_RAW_STABLE_PX 即算静止）
// 会把 10 秒/圈的转动判成"停稳"，控制环于是追着转动的料跑（2026-11-01 原料站实测：
// 同一次会话 u 在 +35/+44/−48 之间来回、8~14 次迭代、单次 6.6~19.4s）。
// 改成以窗口锚点判累计位移后，转动段永远凑不满 STABLE_MS，只有真停住才放行测量。
// 停窗观测埋点（只读遥测，不参与任何判据）：本次会话里"窗口因目标移动/关联跳变而重锚"
// 的次数。用来实测转盘驻留与间隔（轮询 1 次 = 一次停窗里量到的样子）。
static uint32_t s_win_resets;
// 停稳窗内的**独立样本数**：只按"距上次重锚的时间"判会漏掉"丢帧/稀疏帧"的情形——
// 转盘一直在转时，若中间几帧没检出目标，时间照样过去，窗口就被误判成"静止"而放行
// （2026-11-01 实测：转盘全程在转、窗口重锚 47 次/3.4s，却仍会周期性放行）。
// 所以要求窗口内至少有 ARM_RAW_STABLE_MIN_SAMPLES 个被接受的样本，否则不放行。
// ── 割线配对可信度（只读标志，不参与任何运动/重试/时长判据）────────────────
// 学到的 kψ/kd 只有来自"目标自己没动过"的那一段才可信：转盘在转时料自己走了，两次观测
// 之间 Δu/Δv 混进它的位移（实测有会话把 kψ 学成 2.67、真值 7.5 ⇒ 交付 ψ 偏 6°以上）。
// 关键是把两种重锚分开：**臂在动时的重锚是我们自己下的命令**造成的（预期，不能算脏），
// 臂已停稳（≥ ARM_VIS_PSI_OBSERVE_MS）之后停稳窗还被重锚 ⇒ 是料自己在走（转盘转位）。
static bool s_track_reanchored;    // 本次 track_update 是否重锚了停稳窗
// **"料在画面里动了"**（区别于"我们重锚了窗"）：只有下面两种重锚才算，它们是 ③运行时事实：
//   ① 关联跳变（目标框相对上一帧位移 > ARM_RAW_ASSOC_PX）
//   ② 相对窗口锚点超停稳带（> ARM_RAW_STABLE_PX）
// **不算**的情况：跟踪器 inactive 时的第一帧 —— 那是我们自己 track_reset（看色入口/定位入口）
// 或目标刚重新捕获造成的，是我们制造的锚点，不是物理事实。
// 历史事故（2026-11-02 实机验收 D-A）：把"inactive 首帧"也算成料动 ⇒ peek 每进一次就把
// 停窗号 +1，一次物理停窗内放出 20 个号（#74→#93 只跨 4.2s）。
static bool s_track_moved;
// 目标自身运动代数：每次"s_track_moved 且臂静止"时 +1（供"学习节点是否被污染"判定）。
static uint32_t s_self_resets;
static uint32_t s_self_reset_seen; // 上次被接受的观测时的代数（比较基准）
static uint32_t s_arm_idle_ms;     // 臂停稳起点；0 = 正在动/未就绪
// ── 物理停窗的唯一判据（D-A）──────────────────────────────────────────
// "转盘动过"待生效标志：观察到**料动**（s_track_moved，臂静止）或**料从画面消失超过
// ARM_RAW_LOST_MOTION_MS**（臂静止）时置位；下一次"停稳放行"消费它 ——
// 消费 = 那是一次**新的物理停窗**。同一物理停窗内的重复放行不消费、不推进停窗号。
// 一个物理量（物理停窗）只有这一处定义：停窗号与"停-转-停周期"都用它。
static bool     s_motion_pending;
static uint32_t s_lost_since_ms;   // 目标从画面消失的起点（0 = 现在有目标）
void arm_raws_track_reset(arm_raw_track_t *track) {
    if (!track) return;
    track->active = false; track->u_px = 0.0f; track->v_px = 0.0f;
    track->ref_u_px = 0.0f; track->ref_v_px = 0.0f;
    track->stable_since_ms = 0u; track->win_samples = 0u;
}
bool arm_raws_track_update(arm_raw_track_t *track, float u_px, float v_px, uint32_t now_ms) {
    if (!track) return false;
    s_track_reanchored = false;
    s_track_moved = false;
    if (!track->active || dist2(track->u_px, track->v_px, u_px, v_px) >
                          ARM_RAW_ASSOC_PX * ARM_RAW_ASSOC_PX) {
        // 新目标/关联跳变：窗口从这一帧重算。
        // 只有"原本就在跟踪一个目标、它跳了"才是料动；inactive 首帧不算（见文件头 D-A 说明）。
        if (track->active) { ++s_win_resets; s_track_moved = true; }
        s_track_reanchored = true;
        track->active = true; track->stable_since_ms = now_ms; track->win_samples = 0u;
        track->ref_u_px = u_px; track->ref_v_px = v_px;
    } else if (dist2(track->ref_u_px, track->ref_v_px, u_px, v_px) >
               ARM_RAW_STABLE_PX * ARM_RAW_STABLE_PX) {
        // 相对窗口锚点超带 ⇒ 仍在动；窗口从这一帧重算（转动段样本不计入停稳时长）。
        // 单帧判据是刻意的：它同时起"只在确实静止的帧上测量"的作用——允许单帧跳变通过
        // 会让伺服拿臂运动中的帧去决策（2026-11-01 实测：改 2 帧判据后原会话从 5 次迭代
        // 劣化到 17 次、单次 6.8s→27.9s，已回退）。
        ++s_win_resets;
        s_track_reanchored = true;
        s_track_moved = true;      // 相对锚点超带 = 料在画面里走了（这是物理事实）
        track->stable_since_ms = now_ms; track->win_samples = 0u;
        track->ref_u_px = u_px; track->ref_v_px = v_px;
    }
    track->u_px = u_px; track->v_px = v_px;                // 记录本帧（下一帧的关联基准）
    if (track->win_samples < 250u) ++track->win_samples;   // 本帧也算一个独立样本

    if ((uint32_t)(now_ms - track->stable_since_ms) < ARM_RAW_STABLE_MS) return false;
    // 时间够只是必要条件：还必须有足够多的**独立样本**落在窗口里，
    // 否则"丢帧期间时间照走"会把转动的料误判成静止。
    return track->win_samples >= ARM_RAW_STABLE_MIN_SAMPLES;
}
void arm_raws_track_miss(arm_raw_track_t *track) { arm_raws_track_reset(track); }

static bool s_locked;
static float s_lock_u, s_lock_v;
static arm_raw_track_t s_track;
static uint8_t s_required_color;   // 1..6=任务码颜色；0=不限色（只测量、颜色由上层判）
static uint8_t s_last_obs_color;   // 最近一次交付/观测到的那颗料的颜色 ID（0=未知）
// ── 槽位实测位姿事实表 ──────────────────────────────────────────────
// 示教位只是入口：底盘位移误差会把三个位姿整体平移，示教值不能当"确定能用"的位姿。
// 每个槽最近一次**在位观测**出来的位姿存在这里；示教值只作入口，可达性判断只看在位观测。
static uint8_t s_wait_slot = 1;
static bool  s_slot_valid[3];
static float s_slot_psi[3], s_slot_d[3];
// 示教位可用性事实（与在位位姿/需求量同属"臂系事实"，slot_clear 一起作废）：
//   s_slot_blind     该示教位被判"看不见料"（本批内永久弃用）
// 判据见下面 arm_raws_slot_usable()（唯一落点）。
static bool s_slot_blind[3];
static uint32_t s_last_obs_ok_ms;   // 最近一次"有可用观测"的样本时刻（P1 条件 (a) 用）
// 停窗计数与周期（D-A/D5）：停窗序号 = **物理停窗序号**，只在"这一窗确实转过"时 +1；
// "转过"的唯一判据 = s_motion_pending（见上）。同一物理停窗内的重复放行不推进号。
static uint32_t s_stop_idx;              // 物理停窗序号（1 = 第一窗）
static uint32_t s_stop_prev_ms;          // 上一**新停窗**的放行时刻（周期样本用）
static bool     s_stop_have_prev;
static uint32_t s_period_ms;             // 停-转-停周期：**首个**落在命题区间的合格样本即用
// 颜色"什么时候被看见"(③运行时事实)：每次识别到某颜色都记，与停稳无关 —— P1 整圈预算
// 判的是"这个颜色在不在盘上"，停稳门只决定"能不能拿来测位姿"，两者是不同问题。
static uint32_t s_color_seen_ms[7];      // 颜色 1..6 → 最近一次被看见的样本时刻（0=从未）
static uint32_t s_color_seen_stop[7];    // 该时刻的物理停窗序号（P1 证据："期间停窗推进量"）
static uint8_t  s_seen_any_color;        // 最近一次被看见的颜色（0=从未）——P1 证据用
// P1 的"本步基线"：step_start_ms 一变（= 新的一步）就记一次当时的物理停窗号，
// 用于"从没见过的颜色"的停窗推进量取证（见过的颜色用该颜色的 seen_stop）。
static uint32_t s_budget_step_ms;
static uint32_t s_budget_step_stop;

// 转向遥测（只读）：新料从哪一侧进入视野。命题"转向每次随机" ⇒ 图像符号随料的位置/转向
// 变号，只能当遥测打印，**不参与任何判据**。
static int8_t   s_dir_img;              // +1=新料从右侧进 / −1=左侧 / 0=未采信
static uint8_t  s_dir_vote;             // 同号连击计数
static int8_t   s_dir_last_sign;
static bool     s_appeared_now;
// 本批 palette 的固件侧副本（也是 action=12 的批次规格；定义与判定见下方 palette 段）。
// 声明提前是因为看色/定位循环都要先校验 palette 回执（相机重启会丢，D7）。
static uint8_t  s_palette[ARM_RAW_PALETTE_MAX];
static uint8_t  s_palette_n;
static uint32_t s_palette_sent_ms;
void arm_raws_slot_set(uint8_t slot) { s_wait_slot = (slot >= 1 && slot <= 3) ? slot : 1u; }
// ── 事实表失效（唯一失效口）────────────────────────────────────────────
// 什么时候必须调：任何"底盘可能动过 / 臂被 STOP 打断 / 新批次开始"的事件之后。
// 为什么：槽位在位位姿与示教位可用性（判盲）全是**臂系**事实，底盘一动整体平移，
// 旧值就不再描述任何物理位置；未知必须回到未知，拿旧值判 = 拿另一套位姿当事实。
// 保留什么：停-转-停周期是转盘自身的节拍（③运行时实测，与底盘位姿无关）⇒ 不清。
// 调用点（五处，见 src/main.cpp 与 task/task.cpp）：0x06 重播种 / 0x1B 到站事务 /
// 0x16 站点纠偏 / 0x20 action=12 整批启动 / 0x02 STOP 收尾。
void arm_raws_slot_clear(void) {
    for (uint8_t i = 0; i < 3; ++i) {
        s_slot_valid[i] = false; s_slot_psi[i] = 0.0f; s_slot_d[i] = 0.0f;
        s_slot_blind[i] = false;   // 可用性事实随底盘位姿一起作废
    }
    s_last_obs_color = 0u;
    s_locked = false; s_lock_u = s_lock_v = 0.0f;
    arm_raws_track_reset(&s_track);
}
// 停-转-停周期：只信运行时实测值，并夹进命题给的合法区间（6~10s/圈 ÷ 3 停 = 2~3.5s）。
// 还没测到（或测到的明显不在命题区间 ⇒ 那不是转盘的停节拍）就用区间中点兜底。
uint32_t arm_raws_stop_period_eff_ms(void) {
    if (s_period_ms < ARM_RAW_STOP_PERIOD_MIN_MS || s_period_ms > ARM_RAW_STOP_PERIOD_MAX_MS) {
        return ARM_RAW_STOP_PERIOD_DEF_MS;
    }
    return s_period_ms;
}
uint8_t arm_raws_last_observed_color(void) { return s_last_obs_color; }
uint32_t arm_raws_stop_period_ms(void) { return s_period_ms; }
bool arm_raws_slot_pose(uint8_t slot, float *psi_deg, float *retract_mm) {
    if (slot < 1 || slot > 3 || !s_slot_valid[slot - 1]) return false;
    if (psi_deg) *psi_deg = s_slot_psi[slot - 1];
    if (retract_mm) *retract_mm = s_slot_d[slot - 1];
    return true;
}
bool arm_raws_slot_over_mm(uint8_t slot, float *over_mm) {
    float psi = 0.0f, d = 0.0f;
    if (!arm_raws_slot_pose(slot, &psi, &d)) return false;
    float over = arm_raws_reach_over_mm(d);
    // 交付成功存的是"夹紧后的可执行位姿"（永远在带内）；只有 UNREACHABLE 才存**未夹紧的
    // 需求量**（见下）。所以这里读到的 over>0 就等于"该示教位此刻的需求量在带外"。
    if (over_mm) *over_mm = over;
    return true;
}
// ── 示教位可用性（统一判据，唯一落点；R2-D1/R2-D2/R2-D3 共用）────────────
// **"摆得到"不等于"看得见"**（本车实测：示教位2/3 的入口位姿都能摆到，但一个需求量
// 出带 45.17mm、另一个出带 26.01mm，而且停在上面相机是**盲**的——画面被转盘白面填满）。
// 所以"这个示教位能不能用"只有一条判据（判据来源 ②机械量 + ③运行时事实）：
//   **本批内，在这个示教位上能看见料**：
//     · 有在位事实且未夹紧需求量 over ≤ 0（在可达带内）⇒ 可用；
//     · 无在位事实 ⇒ **允许试一次**（这一趟就是标定它：要么得到位姿/需求量事实，要么被判盲）；
//     · 实测 over > 0 ⇒ **本批内永久不可用**（底盘不动 ⇒ 纯几何事实，与当下是哪颗料无关）；
//     · 被判盲（到位后 ARM_RAW_PEEK_LINK_LOSS_MS 内零可用观测）⇒ **本批内永久不可用**。
// 这个判据一个地方定义、三处引用：批次入口选择、挪位目标选择、"整组不可用"出口。
// 禁止在别处再写"over ≤ 0 就算能用"之类的第二套判断。
bool arm_raws_slot_usable(uint8_t slot) {
    if (slot < 1u || slot > 3u) return false;
    if (s_slot_blind[slot - 1u]) return false;          // 盲 ⇒ 不可用
    float over = 0.0f;
    if (!arm_raws_slot_over_mm(slot, &over)) return true;  // 无事实 ⇒ 允许试一次
    return over <= 0.0f;                                 // 需求量出带 ⇒ 不可用
}
void arm_raws_slot_mark_blind(uint8_t slot, uint32_t waited_ms) {
    if (slot < 1u || slot > 3u) return;
    if (s_slot_blind[slot - 1u]) return;   // 只打一次
    s_slot_blind[slot - 1u] = true;
    LOG.printf("[RAW!] 示教位%u 判盲：到位后 %lums 内零可用观测（有帧但画面里没有料）"
               "⇒ 本批内弃用（不挪过去、不当入口、不在这里等）\n",
               (unsigned)slot, (unsigned long)waited_ms);
}
bool arm_raws_slot_is_blind(uint8_t slot) {
    return (slot >= 1u && slot <= 3u) && s_slot_blind[slot - 1u];
}
uint8_t arm_raws_usable_slot_count(void) {
    uint8_t n = 0u;
    for (uint8_t s = 1u; s <= 3u; ++s) if (arm_raws_slot_usable(s)) ++n;
    return n;
}
// S6：**不需要**"转满一圈"复核门 —— 可用性是几何属性（三槽相对臂系固定，转盘只换料
// 不换槽位），三槽全不可用即充分。原来的复核计数已删（它会在位姿停在错处、停窗号冻结时
// 永远不满足，第三轮就是这么卡死的）。
// ── 物理停窗（唯一采集点，D-A/D4/D5）────────────────────────────────────
// 定义（本文件唯一）：**一次停稳放行，且自上次放行以来转盘确实动过**（s_motion_pending）。
// 这个定义同时服务两件事，不许再有第二套：
//   ① 停-转-停周期样本；② 等色诊断里的"期间物理停窗推进量"证据。
// 为什么必须以"转盘动过"为准、而不是"放行次数"：看色入口（peek）每次进入都会
// track_reset 并重新凑停稳样本，同一物理停窗内会**反复放行**；一次实机验收里同一示教位
// 同一颜色放出 #74→#93 共 20 个号却只跨 4.2s（20 次假停窗）。
// 所以：重复放行 **不推进** 序号，只有"转动 → 再停稳"才是新的一窗。
//
// 已知边界（如实写在代码里，不许假装没有）：**臂正在运动期间**发生的转动可能检测不到
// （画面位移归因于我们自己的动作，"料消失"也只从看色路径采样）⇒ 这时停窗号会**少记**，
// 周期样本与等色诊断的推进量随之偏小（等色阶段臂静止，才是干净的采样窗口）。
static void raws_note_stop_release(uint32_t sample_ms) {
    const bool new_window = s_motion_pending;   // 这一窗确实转过吗（唯一判据）
    s_motion_pending = false;                   // 消费：同一次转动只开一个窗
    if (new_window) {
        ++s_stop_idx;   // 这一窗确实转过 ⇒ 新的物理停窗（同一窗内重复放行不推进）
    } else if (s_stop_idx == 0u) {
        s_stop_idx = 1u;   // 首个放行：还没有"转过"的参照，按第 1 窗计
    }

    // 周期样本（D5）：首个落在命题区间 [2000,3500]ms 的合格样本即用，不做多样本中位。
    // 依据：命题"6~10s/圈、每圈停 3 次" ⇒ 每停 2~3.5s；区间外的 dt 不是转盘节拍（被丢掉）。
    // 只在**新停窗**上采样：同窗重复放行的 dt 是"我们自己的轮询节拍"，不是转盘的节拍。
    if (new_window && s_stop_have_prev && s_period_ms == 0u && sample_ms > s_stop_prev_ms) {
        const uint32_t dt = sample_ms - s_stop_prev_ms;
        if (dt >= ARM_RAW_STOP_PERIOD_MIN_MS && dt <= ARM_RAW_STOP_PERIOD_MAX_MS) {
            s_period_ms = dt;
            LOG.printf("[RAW] 停-转-停周期实测 = %lums（首个落命题区间[%u,%u]的合格样本，即用）\n",
                       (unsigned long)dt, (unsigned)ARM_RAW_STOP_PERIOD_MIN_MS,
                       (unsigned)ARM_RAW_STOP_PERIOD_MAX_MS);
        }
    }
    s_stop_prev_ms = sample_ms;
    s_stop_have_prev = true;
}

// ── 转向遥测（只读，唯一采集点）──────────────────────────────────────
// "新料从哪一侧进入视野"就是转向在画面里的符号：料往右走，下一颗就从左边进来。
// 单框即可判（不需要同帧两颗，也不需要转盘中心），且与料当前在画面哪个位置无关。
// 命题"转向每次随机" ⇒ 这个符号会随转向反转，**只作遥测打印、不参与任何判据**。
// 臂在动时不下结论（可能是我们自己摆臂）。
static void raws_note_turn_telemetry(bool appear, bool arm_busy, float cu_px) {
    if (!appear || arm_busy) return;
    const int8_t side = (cu_px > ARM_VIS_CX_PX) ? 1 : -1;   // +1 从右侧入，−1 从左侧入
    if (side == s_dir_last_sign) { if (s_dir_vote < 250u) ++s_dir_vote; }
    else { s_dir_last_sign = side; s_dir_vote = 1u; }
    if (s_dir_vote >= 2u && s_dir_img != side) {
        s_dir_img = side;
        LOG.printf("[RAW] 转向遥测：新料从%s进入视野（连击 %u，u=%.1f 工具轴 %.1f；只读）\n",
                   (side > 0) ? "右" : "左", (unsigned)s_dir_vote, (double)cu_px,
                   (double)ARM_VIS_CX_PX);
    }
}

// ── "料动"的两个采集口（唯一）；物理停窗判据只认这里 ─────────────────────
// ③运行时事实：料动有两种可见形态，二者都只在"臂静止"时成立：
//   ① 框位移超停稳带 / 关联跳变（track_update 置 s_track_moved）；
//   ② 料从画面里**消失**超过 ARM_RAW_LOST_MOTION_MS 又出现（我们没动，它却不在画面里
//      那么久 ⇒ 只能是转盘把它带走了）。
// 为什么②需要时间窗：单帧漏检（33ms 级）不算料动，否则又变成"我们的检测抖动 = 转盘转了"。
static void raws_note_no_sample(bool frame_missing) {
    // 没帧（链路/TTL）不能推断料动：那是相机链路问题，不是转盘。
    if (frame_missing) return;
    if (s_lost_since_ms == 0u) { const uint32_t now = millis(); s_lost_since_ms = now ? now : 1u; }
}
static void raws_note_motion(bool arm_idle) {
    const uint32_t now = millis();
    const bool had_gap = (s_lost_since_ms != 0u);
    const uint32_t gap = had_gap ? (uint32_t)(now - s_lost_since_ms) : 0u;
    s_lost_since_ms = 0u;                      // 不论算不算，间隙到这里就算消费掉
    // 臂在动时：画面位移与"料不见了"都可能由我们自己造成 ⇒ 一律不算料动。
    if (!arm_idle) return;
    if (had_gap && gap >= ARM_RAW_LOST_MOTION_MS) s_motion_pending = true;
    if (s_track_moved) {
        s_motion_pending = true;
        if (s_self_resets < 0xFFFFFFF0u) ++s_self_resets;
    }
}
// 颜色被看见的时刻（P1 的唯一采集口）：**与停稳无关** —— 判的是"这个颜色在不在盘上"，
// 停稳门只决定"能不能拿来测位姿"。未停稳的一帧同样证明料在盘上。
static void raws_note_color_seen(uint8_t color, uint32_t sample_ms) {
    if (color < 1u || color > 6u) return;
    s_color_seen_ms[color - 1u] = sample_ms ? sample_ms : 1u;
    s_color_seen_stop[color - 1u] = s_stop_idx;
    s_seen_any_color = color;
}

// ── 候选是否是"材料观测"（S3：口径统一到根上）──────────────────────────
// **"有东西"不等于"看得到目标"**（与 R2 的"摆得到不等于看得见"同构，并列记在这里）。
// 判据（③运行时事实）：VALID|IS_BALL **且能给出颜色 target_slot≠0**。
// 为什么：转盘白面、三环、反光块都会出 VALID|IS_BALL 的大框（实测 w=70 c=0、[AC] item0 w=134 no=3），
// 它们没有颜色 ⇒ 既不能判色、也不能定位。把它们当"看见料"会让判盲不触发、把"没有可用观测"
// 伪装成"在等颜色"，第三轮就是这样在盲位姿里空转 189 次、停窗号冻在 #41。
// 有目标色过滤时（s_required_color≠0）颜色必须等于它：c=0 一律不算料（S2）。
static bool raws_item_is_material(const arm_cam_item_t &it) {
    const uint8_t need = ARM_CAM_IF_VALID | ARM_CAM_IF_IS_BALL;
    if ((it.flags & need) != need || it.w_px == 0 || it.h_px == 0) return false;
    return it.target_slot >= 1u && it.target_slot <= 6u;
}

// ── 只看不动（peek）────────────────────────────────────────────────
// 在示教位上等目标色时唯一允许的观测入口：读最近一帧、就近选一颗、推进停稳窗，
// 不启动视觉伺服、不下发任何运动命令。用整段伺服去"看颜色"等于把臂推到那颗料上
// （看=动手），等待时间反而更贵；每次换颜色试探都要付 1.4~8s 的定位开销。
// 相机按需上行（A5）：定位会话结束时是 STANDBY，所以 peek 自己把抓帧模式拉到 PERIODIC。
static bool s_peek_streaming;
static bool     s_peek_had_item;    // 上一帧是否有可用物料框（判"新料进入视野"边沿）
static uint32_t s_last_sample_ms;   // 最近一次被接受样本的**采样时刻**（帧时刻，不是消费时刻）
bool arm_raws_peek(uint8_t *color, bool *ready) {
    if (color) *color = 0u;
    if (ready) *ready = false;
    if (!s_peek_streaming) {
        if (!arm_cam_set_capture_mode(ARM_CAP_PERIODIC)) return false;
        s_peek_streaming = true;
    }
    // 每次看色都校验一次 palette 回执（D7）：相机重启会丢 palette，丢掉后单帧判色会抖，
    // "按色取料"就会周期性等不到目标色 —— 这不是可以静默容忍的退化。
    if (s_palette_n != 0u) (void)arm_raws_palette_ensure();
    if (!arm_cam_vision_ready(0)) { arm_raws_track_miss(&s_track); raws_note_no_sample(true); return false; }
    arm_cam_item_t items[ARM_CAM_MAX_ITEMS];
    uint8_t n = 0;
    uint32_t age_ms = 0;
    if (!arm_cam_latest(items, &n, &age_ms)) {
        arm_raws_track_miss(&s_track); raws_note_no_sample(true); return false;
    }
    // S3：只有"有颜色"的候选才算材料观测；满帧只有 c=0 ⇒ 等同于没有可用观测
    // （⇒ 3s 后判盲/回退，而不是"在等颜色"空转）。
    int best = -1;
    float best_d2 = 0.0f;
    for (uint8_t i = 0; i < n; ++i) {
        const arm_cam_item_t &it = items[i];
        if (!raws_item_is_material(it)) continue;
        const float d2 = s_locked ? dist2(it.cu_px, it.cv_px, s_lock_u, s_lock_v)
                                  : dist2(it.cu_px, it.cv_px, ARM_VIS_CX_PX, ARM_VIS_CY_PX);
        if (best < 0 || d2 < best_d2) { best = i; best_d2 = d2; }
    }
    if (best < 0) {
        arm_raws_track_miss(&s_track); s_peek_had_item = false; raws_note_no_sample(false);
        return false;
    }
    const arm_cam_item_t &it = items[best];
    s_locked = true;
    s_lock_u = it.cu_px;
    s_lock_v = it.cv_px;
    s_last_obs_color = it.target_slot;
    // 转向遥测在**原始相机框**上直接采（不等颜色分支、不等任何判定）：用户流程第 2 条
    // 要求"一有稳定框就同时取颜色/取转向/记槽位事实"，三者互不阻塞。
    const bool arm_busy = ctrl_rotate_busy() || ctrl_axis_busy(ARM_AXIS_LIFT) ||
                          ctrl_axis_busy(ARM_AXIS_EXTEND);
    raws_note_turn_telemetry(!s_peek_had_item, arm_busy, it.cu_px);
    s_peek_had_item = true;
    const uint32_t sample_ms = (uint32_t)(millis() - age_ms);
    s_last_sample_ms = sample_ms;
    const bool st = arm_raws_track_update(&s_track, it.cu_px, it.cv_px, sample_ms);
    // 料动的证据（唯一采集点之一）：看色阶段我们不下发任何运动命令 ⇒ 只有"框位移超带/关联
    // 跳变"（s_track_moved）和"目标消失超过 ARM_RAW_LOST_MOTION_MS"才是料在动。
    // 注意：本函数入口的 track_reset 是**我们**干的，它的首帧 s_track_moved=false，
    // 绝不参与"转盘动过"的判定（D-A 根因）。
    raws_note_motion(!arm_busy);
    // 颜色的"看见时刻"与停稳无关（P1 判"这个颜色在不在盘上"，停稳门只管能不能测位姿）。
    raws_note_color_seen(it.target_slot, sample_ms);
    // 可用观测（③运行时事实）：本帧至少有一个通过 VALID|IS_BALL 的候选框。
    // 它是 P1 条件 (a) 的唯一来源，也是"这个示教位看得见料"的取证。
    s_last_obs_ok_ms = sample_ms ? sample_ms : 1u;
    if (color) *color = it.target_slot;
    if (ready) *ready = st;
    return true;
}

// ── 等色期的诊断（**只打印，永不终止**；设计公理 A0-1/A0-4）──────────────────
// 三颗料 120°、每圈停 3 次 ⇒ 一圈内每种颜色必经过每个示教位恰好一次（①命题几何）。
// 所以"一整圈没见到目标色"**不是**"缺料"这种失败，只可能是：
//   ① 位姿盲（窗口内零可用观测）      ⇒ 回退可用示教位（R2-D3/D4）
//   ② 判色失效（有观测、转满一圈仍无）⇒ 重发 palette 再判（幂等）
//   ③ 转盘没推进（推进不足一圈）      ⇒ 继续等（转盘是外力，等它）
// 时间不参与判断（两轮周期样本 2460/3337ms 差 35%）；T_turn=3×周期 只用于打印与命题交叉校验。
arm_raws_wait_diag_t arm_raws_wait_diagnose(uint8_t color, uint32_t step_start_ms,
                                            arm_raws_wait_ev_t *ev) {
    if (color < 1u || color > 6u) return ARM_RAW_DIAG_OK;
    const uint32_t idx = (uint8_t)(color - 1u);
    if (s_budget_step_ms != step_start_ms) {   // 新的一步：记停窗基线
        s_budget_step_ms = step_start_ms;
        s_budget_step_stop = s_stop_idx;
    }
    const uint32_t now = millis();
    const uint32_t seen = s_color_seen_ms[idx];
    const bool seen_in_step = (seen != 0u) && (int32_t)(seen - step_start_ms) >= 0;
    const uint32_t anchor = seen_in_step ? seen : step_start_ms;
    const uint32_t stops_ref = seen_in_step ? s_color_seen_stop[idx] : s_budget_step_stop;
    const uint32_t stops_advanced = s_stop_idx - stops_ref;
    if (ev) {
        ev->elapsed_ms = now - anchor;
        ev->t_turn_ms = ARM_RAW_STOPS_PER_REV * arm_raws_stop_period_eff_ms();
        ev->stops_advanced = stops_advanced;
        ev->stops_needed = ARM_RAW_STOPS_PER_REV;
        bool other = false;
        for (uint8_t c = 1u; c <= 6u; ++c) {
            if (c == color || s_color_seen_ms[c - 1u] == 0u) continue;
            if ((int32_t)(s_color_seen_ms[c - 1u] - anchor) > 0) other = true;
        }
        ev->saw_other_color = other;
        ev->obs_ok = (s_last_obs_ok_ms != 0u) && ((int32_t)(s_last_obs_ok_ms - anchor) >= 0);
        ev->period_measured = (s_period_ms >= ARM_RAW_STOP_PERIOD_MIN_MS &&
                               s_period_ms <= ARM_RAW_STOP_PERIOD_MAX_MS);
        ev->last_seen_color = s_seen_any_color;
    }
    if (s_last_obs_ok_ms == 0u || (int32_t)(s_last_obs_ok_ms - anchor) < 0) {
        return ARM_RAW_DIAG_NO_OBS;             // ① 盲/通道
    }
    if (stops_advanced < ARM_RAW_STOPS_PER_REV) return ARM_RAW_DIAG_NOT_ROTATED;  // ③
    return ARM_RAW_DIAG_COLOR_SUSPECT;          // ② 判色失效（重发 palette 再判）
}
// 判色失效 ⇒ 强制重发 palette（幂等；1s 限流打印）。不改变任何判据。
bool arm_raws_palette_reassert(void) {
    if (s_palette_n == 0u) return false;
    const bool ok = arm_cam_set_expected_palette(s_palette);
    s_palette_sent_ms = millis() ? millis() : 1u;
    static uint32_t s_last_ms;
    if ((uint32_t)(millis() - s_last_ms) >= 1000u) {
        s_last_ms = millis();
        LOG.printf("[RAW!] 判色疑似失效（一圈内有观测但没见过目标色）⇒ 强制重发 palette %u/%u/%u"
                   "（%s），继续看色（不判失败）\n",
                   (unsigned)s_palette[0], (unsigned)s_palette[1], (unsigned)s_palette[2],
                   ok ? "已排队" : "下发失败");
    }
    return ok;
}

// ── 在示教位上看一眼（只看不动）────────────────────────────────────
// 用户设计的第一步：臂停在示教位、升降在观测深度，**只看**眼前那颗料的颜色；
// 颜色不是目标就不动臂，等转盘把下一颗送过来。等待成本 = 一次读帧（~0ms），
// 而不是一次视觉伺服（一次会话 1~2s，遇到转盘在动更久）。所以"看"必须是 peek，不能是 locate：
// 用 locate 去"看"会把臂推到那颗料上，等到的颜色已不是示教位此刻的颜色。
// 返回稳定观测时把颜色交给调用方判断（要不要抓由 task 决定）。
// target_color 1..6 = 顺便做整圈预算检查（P1）；0 = 不限色（调试），不检查。
vision_servo_result_t arm_raws_peek_stable(uint8_t *color, uint8_t target_color,
                                           uint32_t step_start_ms) {
    if (!color) return VISION_SERVO_MOVE_FAIL;
    *color = 0u;
    s_required_color = 0u;          // 看色阶段不按颜色过滤：颜色正是要读的量
    s_locked = false; s_lock_u = s_lock_v = 0.0f;
    arm_raws_track_reset(&s_track);
    uint32_t last_ok_ms = millis();
    uint32_t last_rearm_ms = 0u;
    uint32_t logged_color = 255u;   // 只在上报颜色变化时打一行，避免 40ms 刷屏
    for (;;) {
        uint8_t c = 0;
        bool ready = false;
        if (arm_raws_peek(&c, &ready)) {
            last_ok_ms = millis();
            s_last_obs_color = c;
            if (ready) {
                *color = c;
                // 一次稳定框 = 一个停窗事件，两件事一次做完（用户流程第 2 条）：
                //   ① 颜色 = c（本帧）；② 停窗序号/周期（raws_note_stop_release）。
                // 转向遥测已在 peek 的原始框边沿里采，与这里无关、也不等这里。
                raws_note_stop_release(s_last_sample_ms);
                LOG.printf("[RAW] 眼前色%u（停稳，可采信，示教位%u，停窗#%lu）\n", (unsigned)c,
                           (unsigned)s_wait_slot, (unsigned long)s_stop_idx);
                return VISION_SERVO_POSE_READY;
            }
            if (c != logged_color) {
                logged_color = c;
                LOG.printf("[RAW] 看色中：眼前色%u（尚未停稳）\n", (unsigned)c);
            }
        }
        if (arm_stop_requested()) return VISION_SERVO_STOPPED;
        // ── R2-D3 盲位姿快速判决（判据 ③运行时事实；与示教位可用性同一判据）──────
        // 到位后 ARM_RAW_PEEK_LINK_LOSS_MS 内**零可用观测** ⇒ 该示教位"看不见料"⇒ 判盲、记事实、
        // 立刻换位，**不许在这里空等**（第二轮实测：盲视位姿每次白等 5~6s，其中 3s 是这个空等）。
        // 为什么 3s 够：三颗料常驻盘上，任何正常示教位在转动的任何时刻都该有料在视野里。
        // 但必须先排除"相机链路死"：只有"有帧且帧是新的、却一个可用框都没有"才算盲位姿；
        // 没帧是链路问题（按下面的自愈分支处理），不能冤枉这个示教位。
        const uint32_t starve_ms = (uint32_t)(millis() - last_ok_ms);
        if (starve_ms >= ARM_RAW_PEEK_LINK_LOSS_MS) {
            if (arm_cam_vision_ready(0)) {
                arm_raws_slot_mark_blind(s_wait_slot, starve_ms);
                return VISION_SERVO_BLIND_SLOT;
            }
            if ((uint32_t)(millis() - last_rearm_ms) >= ARM_RAW_PEEK_LINK_LOSS_MS) {
                last_rearm_ms = millis();
                s_peek_streaming = false;      // 强制重发抓帧模式
                LOG.printf("[RAW!] 看色期间 %lums 无可用观测 ⇒ 重发抓帧模式（不判失败，继续等）\n",
                           (unsigned long)starve_ms);
            }
        }
        // ── 等色期诊断（**只打印，永不终止**；设计公理 A0-1/A0-4）─────────────────
        // "看不见目标色"不是失败：按诊断结果继续做对应的事（回退 / 重发 palette / 继续等）。
        // 时间不参与判断，"转了一圈"由物理停窗推进量判。
        if (target_color >= 1u && target_color <= 6u) {
            arm_raws_wait_ev_t ev;
            memset(&ev, 0, sizeof(ev));
            const arm_raws_wait_diag_t dg =
                arm_raws_wait_diagnose(target_color, step_start_ms, &ev);
            if (dg != ARM_RAW_DIAG_OK) {
                static arm_raws_wait_diag_t s_last_diag;
                static uint32_t s_diag_ms;
                // 情形变化或每 3s 打印一次（纯诊断限流，不参与判据）
                if (dg != s_last_diag || (uint32_t)(millis() - s_diag_ms) >= 3000u) {
                    s_last_diag = dg; s_diag_ms = millis();
                    if (dg == ARM_RAW_DIAG_NO_OBS) {
                        LOG.printf("[RAW] 等色诊断：自锚点起没有可用观测（盲位姿/观测通道）⇒ 按设计回退"
                                   "可用示教位后继续看色；目标色%u｜物理停窗推进=%lu 个\n",
                                   (unsigned)target_color, (unsigned long)ev.stops_advanced);
                    } else if (dg == ARM_RAW_DIAG_NOT_ROTATED) {
                        LOG.printf("[RAW] 等色诊断：物理停窗推进 %lu/%u 个（还没转满一圈）⇒ 继续等转盘"
                                   "（转盘是外力；不判失败，也不存在失败）\n",
                                   (unsigned long)ev.stops_advanced, (unsigned)ev.stops_needed);
                    } else if (dg == ARM_RAW_DIAG_COLOR_SUSPECT) {
                        // ② 判色疑似失效 ⇒ 幂等重发 palette 再判（getRaws 内限流打印）
                        (void)arm_raws_palette_reassert();
                    }
                }
            }
        }
        delay(ARM_RAW_PEEK_MS);
    }
}

// ── 本批三色 palette：固件侧副本（也是"一条指令抓完一批"的批次规格）──────
// 件数由 palette 的**实际条数**派生（arm_raws_palette_count），不在 task 里写死 3：
// palette 就是批次规格本身（颜色顺序 = 配方顺序，第 i 件 → 车载槽 i+1）。
// 下发 + 记录（D7）：相机侧 palette 在 RAM 里，进程重启就丢；丢失后相机会退化成
// 单帧判色（同一颗料在相邻帧里可能被判成不同颜色），按色取料会周期性等不到。
// 处置不是"容忍"，而是：每批下发后校验回执 → 缺了就重发并打印（见 palette_ensure）。
bool arm_raws_set_palette(const uint8_t *colors, uint8_t n) {
    s_palette_n = 0u;
    if (!colors || n < 1u || n > ARM_RAW_PALETTE_MAX) return false;
    for (uint8_t i = 0; i < n; ++i) {
        if (colors[i] < 1u || colors[i] > 6u) return false;
        for (uint8_t j = 0; j < i; ++j) {
            if (colors[j] == colors[i]) return false;
        }
    }
    // 相机侧三色配对只支持 3 色（PROTOCOL 0x09 定长 3B）。件数 < 3 时无法靠相机配对，
    // 只能单帧判色 —— 那是 D7 明令禁止的静默退化 ⇒ 如实拒绝，不"凑合跑"。
    if (n != (uint8_t)ARM_RAW_PALETTE_MAX) {
        LOG.printf("[RAW!] palette 条数 %u ≠ 相机三色配对容量 %u ⇒ 拒绝（单帧判色会抖，不静默退化）\n",
                   (unsigned)n, (unsigned)ARM_RAW_PALETTE_MAX);
        return false;
    }
    for (uint8_t i = 0; i < n; ++i) s_palette[i] = colors[i];
    s_palette_n = n;
    s_palette_sent_ms = millis() ? millis() : 1u;
    const bool sent = arm_cam_set_expected_palette(s_palette);
    LOG.printf("[RAW] 本批 palette：%u/%u/%u（%u 件；第i件→车载槽i）下发%s\n",
               (unsigned)s_palette[0], (unsigned)s_palette[1], (unsigned)s_palette[2],
               (unsigned)s_palette_n, sent ? "已排队" : "失败（链路未初始化）");
    return sent;
}
bool arm_raws_get_palette(uint8_t *out, uint8_t *n) {
    if (!out || s_palette_n == 0u) return false;
    for (uint8_t i = 0; i < s_palette_n; ++i) out[i] = s_palette[i];
    if (n) *n = s_palette_n;
    return true;
}
uint8_t arm_raws_palette_count(void) { return s_palette_n; }
// 回执校验 + 丢失重发（D7）：判据 = 相机对这次下发回过 ACK 且回显三色一致
// （arm_cam_expected_palette_acked）。缺失就重发并打印 —— 只在"确实没回执"时发，
// 不是定时重发；也不设次数上限（"没回执"不是放弃的理由，链路上行本来就可能丢帧）。
// 打印按 1s 限流，避免 40ms 的看色循环刷屏。
bool arm_raws_palette_ensure(void) {
    if (s_palette_n == 0u) return false;
    if (arm_cam_expected_palette_acked(s_palette, s_palette_sent_ms)) return true;
    static uint32_t s_last_warn_ms;
    const bool resend = arm_cam_set_expected_palette(s_palette);
    s_palette_sent_ms = millis() ? millis() : 1u;
    if ((uint32_t)(millis() - s_last_warn_ms) >= 1000u) {
        s_last_warn_ms = millis();
        LOG.printf("[RAW!] 相机 palette 回执缺失 ⇒ 重发 %u/%u/%u（%s；不静默退化成单帧判色）\n",
                   (unsigned)s_palette[0], (unsigned)s_palette[1], (unsigned)s_palette[2],
                   resend ? "已排队" : "下发失败");
    }
    return false;
}

void arm_raws_cam_idle(void) {
    if (!s_peek_streaming) return;
    arm_cam_set_capture_mode(ARM_CAP_STANDBY);
    s_peek_streaming = false;
}

static uint32_t s_session_start_ms;  // 本次定位会话起点（停窗埋点用）
static uint32_t s_session_win0;      // 会话起点时的窗口重锚计数（日志按差值打印）
// ── 交付前馈用的像素速度（px/s）──────────────────────────────────────
// 停稳门放行只说明"窗口内位移够小"，不等于零速；从观测到夹爪真正闭合还有约
// ARM_RAW_LEAD_MS 的机械时间，这段漂移必须补进交付位姿，否则会变成落点偏差。
// 只取"臂没在动 + 本帧没有重新关联"的相邻帧算速度（自己摆臂造成的位移不是料的速度）。
static float s_vel_u_ps, s_vel_v_ps;
static bool s_vel_have;
static float s_vel_pu, s_vel_pv;
static uint32_t s_vel_ms;

// 原料选目标（S2）：**只锁"和 peek 同一颗"的材料**，不许自由重选。
// 判据（①命题的按色取料 + ③运行时事实）：
//   ① 候选必须是材料观测（VALID|IS_BALL **且有颜色** target_slot≠0）—— c=0 的大块
//      （转盘白面/三环/反光）既不能判色也不能定位，第三轮就是被 w=70 c=0 的块把臂拉走的；
//   ② 有目标色过滤（s_required_color≠0）时颜色必须等于它 ⇒ c=0 一律不算料；
//   ③ 多个合格候选时先比颜色（上面两条已保证），再比**离上次观测/工具轴的距离** ——
//      像素邻域关联，这样锁的仍是 peek 看见的那一颗，而不是画面里另一颗。
static bool select_raw(void *, const arm_cam_item_t *items, uint8_t n_items, uint32_t age_ms,
                       vision_servo_observation_t *out) {
    int best = -1;
    float best_d2 = 0.0f;
    uint8_t count = 0;
    for (uint8_t i = 0; i < n_items; ++i) {
        const arm_cam_item_t &it = items[i];
        if (!raws_item_is_material(it)) continue;             // ① c=0 不算料（S3 同一判据）
        if (s_required_color && it.target_slot != s_required_color) continue;  // ② 按色过滤
        ++count;
        const float d2 = s_locked ? dist2(it.cu_px, it.cv_px, s_lock_u, s_lock_v)
                                  : dist2(it.cu_px, it.cv_px, ARM_VIS_CX_PX, ARM_VIS_CY_PX);
        if (best < 0 || d2 < best_d2) { best = i; best_d2 = d2; }   // ③ 邻域关联
    }
    // 现场"这一帧到底看见什么"的定标遥测（0.5s 一条，只读）：料盘模型/示教位标定靠它判定
    // "一帧能看到几颗、分别什么颜色、像素在哪"。不参与任何判据。
    static uint32_t s_dump_ms = 0;
    if (millis() - s_dump_ms >= 500u) {
        s_dump_ms = millis();
        LOG.printf("[RAW] 本帧有效 %u 颗：", (unsigned)count);
        for (uint8_t i = 0; i < n_items; ++i) {
            const arm_cam_item_t &it2 = items[i];
            if ((it2.flags & (ARM_CAM_IF_VALID | ARM_CAM_IF_IS_BALL)) !=
                (ARM_CAM_IF_VALID | ARM_CAM_IF_IS_BALL)) continue;
            // c=0 用 "c=0(非材料)" 标出：它不是材料观测（S3），别被当成"看见了料"。
            LOG.printf(" (%.1f,%.1f w=%u c=%u%s)", (double)it2.cu_px, (double)it2.cv_px,
                       (unsigned)it2.w_px, (unsigned)it2.target_slot,
                       (it2.target_slot == 0u) ? "(非材料)" : "");
        }
        LOG.println("");
    }
    if (best < 0) { arm_raws_track_miss(&s_track); s_appeared_now = true; return false; }
    const arm_cam_item_t &it = items[best];
    // 关联跳变意味着运动前后可能已不是同一个观测目标；本帧使旧测量锚点失效。
    const bool reassociated = s_track.active &&
        dist2(s_track.u_px, s_track.v_px, it.cu_px, it.cv_px) > ARM_RAW_ASSOC_PX * ARM_RAW_ASSOC_PX;
    s_locked = true;                 // 首次最近工具轴选料；此后只相对上一观测连续关联
    s_lock_u = it.cu_px; s_lock_v = it.cv_px;
    out->u_px = it.cu_px; out->v_px = it.cv_px; out->w_px = it.w_px; out->h_px = it.h_px;
    out->target_count = count; out->edge_sides = 0; out->shape_ok = true;
    s_last_obs_color = it.target_slot;   // 这一帧看到的料是什么颜色（不限色测量时由上层判）
    // 稳定时长按帧样本时刻计，不把 FIFO 补消费时刻误当独立采样时间。
    const uint32_t sample_ms = (uint32_t)(millis() - age_ms);
    const bool ready = arm_raws_track_update(&s_track, it.cu_px, it.cv_px, sample_ms);
    raws_note_color_seen(it.target_slot, sample_ms);   // 颜色的"看见时刻"（P1 用，与停稳无关）
    // ── 配对可信度（只读，喂给公共会话的学习门）──────────────────────────
    // 本帧没有重新关联、且"上次被接受的观测"以来目标自己没动过 ⇒ 这段 Δ 只归因于我们
    // 自己下的命令，割线干净。臂在动时的重锚是我们造成的（预期），只有当臂已停稳
    // ≥ 机械响应窗、停稳窗却还被重锚时，才算"料自己在走"。
    const uint32_t now_ms = millis();
    const bool arm_busy = ctrl_rotate_busy() || ctrl_axis_busy(ARM_AXIS_LIFT) ||
                          ctrl_axis_busy(ARM_AXIS_EXTEND);
    if (arm_busy) s_arm_idle_ms = 0;
    else if (s_arm_idle_ms == 0) s_arm_idle_ms = now_ms;
    // 料动的证据（唯一采集点之二，与 peek 共用 raws_note_motion）：定位会话里臂在动，
    // 只有"臂已停稳 ≥ 机械响应窗"之后发生的位移类重锚才算料动；这条守卫是定位路径专有的
    // （看色阶段臂本来就不动，不需要它）。"转盘动过"的判定只在这里与 peek 两处产生。
    const bool arm_settled = !arm_busy && s_arm_idle_ms != 0 &&
        (uint32_t)(now_ms - s_arm_idle_ms) >= ARM_VIS_PSI_OBSERVE_MS;
    raws_note_motion(arm_settled);
    // 像素速度（交付前馈）：臂没在动、且这一帧没有跳变 ⇒ 位移只归因于料自己在动。
    if (arm_busy || reassociated) { s_vel_have = false; }
    else if (!s_vel_have) { s_vel_have = true; s_vel_pu = it.cu_px; s_vel_pv = it.cv_px; s_vel_ms = sample_ms; }
    else {
        const uint32_t dt_ms = sample_ms - s_vel_ms;
        if (dt_ms >= 10u && dt_ms <= 250u) {
            const float vu = (it.cu_px - s_vel_pu) * 1000.0f / (float)dt_ms;
            const float vv = (it.cv_px - s_vel_pv) * 1000.0f / (float)dt_ms;
            s_vel_u_ps = s_vel_u_ps + ARM_RAW_VEL_EMA * (vu - s_vel_u_ps);
            s_vel_v_ps = s_vel_v_ps + ARM_RAW_VEL_EMA * (vv - s_vel_v_ps);
        }
        s_vel_pu = it.cu_px; s_vel_pv = it.cv_px; s_vel_ms = sample_ms;
    }
    // ── 转向遥测（只读，采集点与 peek 共用 raws_note_turn_telemetry）────────
    // "新料出现"的两个来源：上一帧丢了目标（miss）、或这一帧关联跳变（旧料走了/新料来了）。
    // 自己摆臂也会造成跳变 ⇒ 必须 arm_busy=false 才采信。
    {
        const bool appear = s_appeared_now || reassociated;
        raws_note_turn_telemetry(appear, arm_busy, it.cu_px);
        s_appeared_now = false;
    }
    out->track_dirty = reassociated || s_self_resets != s_self_reset_seen;
    if (ready) s_self_reset_seen = s_self_resets;   // 只有被接受的观测才推进比较基准
    // 停稳放行边沿 = 一个停窗事件（唯一采集点，与 peek 的放行沿共用同一套推进）：
    // 停窗序号 / 周期（D5）→ raws_note_stop_release
    // 本行日志只是遥测（会话起多久拿到可测停窗、重锚几次、残余速度），不参与判据。
    static bool s_ready_prev = false;
    if (ready && !s_ready_prev) {
        raws_note_stop_release(sample_ms);
        LOG.printf("[RAW] 停稳放行：会话起 %lums，窗口重锚 %u 次｜停窗#%lu 周期=%lums 转向遥测=%d"
                   " 槽%u=色%u｜u=%.1f v=%.1f 速度=(%.0f,%.0f)px/s\n",
                   (unsigned long)(sample_ms - s_session_start_ms),
                   (unsigned)(s_win_resets - s_session_win0),
                   (unsigned long)s_stop_idx, (unsigned long)s_period_ms, (int)s_dir_img,
                   (unsigned)s_wait_slot, (unsigned)it.target_slot,
                   (double)it.cu_px, (double)it.cv_px, (double)s_vel_u_ps, (double)s_vel_v_ps);
    }
    s_ready_prev = ready;
    out->ready = ready;
    return !reassociated;
}

// 与三环共用“当前命令位姿 + 残余 / 局部增益”的估计契约。
// 这里只计算并交付目标位姿，不把机械臂实际对齐到工具轴作为成功条件。
static bool estimate_pose(const vision_servo_status_t &vs, arm_pose_t *out) {
    const float kpsi = (isfinite(vs.kpsi_px_per_deg) && vs.kpsi_px_per_deg > 0.1f)
                           ? vs.kpsi_px_per_deg : ARM_RAW_K_PSI;
    const float kd = (isfinite(vs.kd_px_per_mm) && vs.kd_px_per_mm > 0.1f)
                         ? vs.kd_px_per_mm : ARM_RAW_K_D_PX_PER_MM;
    const float psi_now = ctrl_rotate_command_deg();
    const float d_now = ctrl_axis_mm(ARM_AXIS_EXTEND);
    // 交付前馈：从这次观测到夹爪闭合还有约 ARM_RAW_LEAD_MS 的机械时间（一条三轴位姿的
    // 下降段 + 落稳）。料若还在缓慢漂移，就按 v×LEAD 提前瞄准，而不是等它完全停住。
    // 幅值夹在 ±ARM_RAW_LEAD_MAX_PX：估歪了最多多补这么多，不会把落点带跑。
    const float lead_s = (float)ARM_RAW_LEAD_MS / 1000.0f;
    const float lead_u = clampf_local(s_vel_u_ps * lead_s, -ARM_RAW_LEAD_MAX_PX, ARM_RAW_LEAD_MAX_PX);
    const float lead_v = clampf_local(s_vel_v_ps * lead_s, -ARM_RAW_LEAD_MAX_PX, ARM_RAW_LEAD_MAX_PX);
    float psi_target = psi_now, d_target = d_now;
    // 反算目标夹进**唯一口径**的可执行带（arm_reach.h，含伺服速度余量）：
    // 与伺服粗修夹紧、任务侧入口可达性同一个数，不再有第二套行程口径。
    const arm_reach_band_t band = [] { arm_reach_band_t b; arm_raws_reach_band(&b); return b; }();
    if (!arm_vs_estimate_pose(psi_now, d_now, vs.err_u_px + lead_u, vs.err_v_px + lead_v, kpsi, kd,
                              band.d_lo_mm, band.d_hi_mm, &psi_target, &d_target)) return false;
    out->rotate_cmd_deg = psi_target;
    out->retract_mm = d_target;
    out->lower_mm = ctrl_axis_mm(ARM_AXIS_LIFT);
    // 存进"槽位在位观测表"：这就是该槽位此刻的位姿（示教值只是入口，不是可用位姿）。
    if (s_wait_slot >= 1 && s_wait_slot <= 3) {
        const uint8_t i = s_wait_slot - 1;
        s_slot_psi[i] = psi_target; s_slot_d[i] = d_target; s_slot_valid[i] = true;
    }
    LOG.printf("[RAW] 目标位姿估计：u=%.2f+lead=%.2f v=%.2f+lead=%.2f kpsi=%.2f kd=%.2f ⇒ ψ %.2f→%.2f d %.2f→%.2f\n",
               (double)vs.err_u_px, (double)lead_u, (double)vs.err_v_px, (double)lead_v,
               (double)kpsi, (double)kd,
               (double)psi_now, (double)psi_target, (double)d_now, (double)d_target);
    return true;
}

// 阻塞驱动公共观测会话，在可测量的宽验收带内交付原料目标位姿。
// 宽验收带只是局部模型的测量条件，不是“实际对齐容差”；本函数不做第二次精对齐。
vision_servo_result_t arm_raws_locate_target(arm_pose_t *out, uint8_t color_id) {
    if (!out || color_id > 6) return VISION_SERVO_MOVE_FAIL;
    s_required_color = color_id;
    // 定位会话也校验 palette 回执（D7）：相机丢了 palette 会退化成单帧判色，target_slot 会抖，
    // 这里按目标色过滤就选不到料 —— 那不是"没有目标色"，是相机侧规格丢了。
    if (s_palette_n != 0u) (void)arm_raws_palette_ensure();
    if (!arm_cam_set_expected_color(color_id)) return VISION_SERVO_OFFLINE;
    s_peek_streaming = false;   // 会话自己会设 PERIODIC/STANDBY，peek 的流状态失效
    LOG.printf("[RAW] 目标颜色：%u（0=不限）\n", (unsigned)color_id);
    s_locked = false; s_lock_u = s_lock_v = 0.0f;
    arm_raws_track_reset(&s_track);
    // 窗口重锚计数只作**日志遥测**（会话内差值）：它把"我们自己的命令"造成的重锚也算进来，
    // 所以不能当"转盘转没转"的判据（那个判据是 s_self_resets，见 raws_note_stop_release）。
    // 会话起点只记基准、不清零：清零会让同一条日志序列的差值失真。
    s_session_win0 = s_win_resets;
    // s_self_resets 同样**必须单调**：它是"两次放行之间料自己动没动"的判据（决定停窗序号
    // 是否 +1）。清零点会让停窗计数倒退。
    // 这里只把"已见基线"对齐到当前值：本会话第一帧不因历史运动被误判成 track_dirty。
    s_track_reanchored = false; s_self_reset_seen = s_self_resets; s_arm_idle_ms = 0;
    s_vel_u_ps = 0.0f; s_vel_v_ps = 0.0f; s_vel_have = false;
    s_session_start_ms = millis();
    vision_servo_config_t cfg = {};
    cfg.tool_u_px = ARM_VIS_CX_PX; cfg.tool_v_px = ARM_VIS_CY_PX;
    cfg.initial_kpsi_px_per_deg = ARM_RAW_K_PSI;
    cfg.initial_kd_px_per_mm = ARM_RAW_K_D_PX_PER_MM;
    cfg.min_kd_px_per_mm = 0.20f; cfg.max_kd_px_per_mm = 12.0f;
    // 粗修退出带 = 快速交付带：原料的"够用"标准就是"残余能反算出位姿"，不是"像素归零"。
    // 两处用同一对常量 ⇒ 不会再出现"粗修判已到位、交付判还不够"的缝隙。
    cfg.coarse_u_px = ARM_RAW_QUICK_U_PX; cfg.coarse_v_px = ARM_RAW_QUICK_V_PX;
    cfg.fine_u_px = ARM_VIS_FINE_SETTLE_PX; cfg.fine_v_act_px = ARM_VIS_FINE_V_ACT_PX;
    cfg.final_u_px = ARM_VIS_DZ_PX; cfg.final_v_px = ARM_VIS_DZ_V_PX;
    cfg.final_euclidean_px = 0.0f;
    cfg.coarse_max_psi_deg = ARM_RAW_COARSE_MAX_PSI_STEP_DEG;
    cfg.coarse_max_d_mm = ARM_RAW_COARSE_MAX_D_STEP_MM;
    // 首步按实测 kψ 走满残余：视野位移上限从公共 35px 放开到原料自己的 200px。
    cfg.coarse_max_px = ARM_RAW_COARSE_MAX_PX;
    // 耦合步（转臂+伸缩一次提交）：Δd 采信门必须 ≥ 单步伸缩限幅，否则耦合样本全被丢。
    cfg.coarse_couple_mm = ARM_RAW_COARSE_COUPLE_MM;
    cfg.coupled_coarse = true;
    cfg.kd_first_replace = true;
    // 0.9：模型 kψ 最坏误差 ±30% 时仍单调收敛；每多一步就多一次停稳窗重锚（≈0.3s），
    // 所以首步宁可走满残差也不留 30% 反复。
    cfg.coarse_damp = ARM_RAW_COARSE_DAMP;
    cfg.start_acquire = false;
    cfg.capture_already_running = false;
    cfg.width_gain_model = false;
    // 绝对粗修：每一步都是"到绝对目标的闭环 + 零速保持"，交付时两轴静止、
    // 位姿与残差来自同一状态。连续速度粗修的刹车段会让"当前实测 d"与真帧对不上
    // （60mm/s 的余速在收尾几十 ms 里能再走 2~4mm），把交付位姿打偏。
    cfg.absolute_coarse = true;
    cfg.euclidean_final = false;
    cfg.ring_stages = false;
    // 转臂到机械分辨率（上一步修正 ≤0.5°、本次观测无改善、残余 ≤20px）就按当前残余交付：
    // 与三环同一判据；原料没有下降段，落点由 estimate_pose 用残余反算，不需要机械对齐。
    // 依据：2026-11-01 原料站实测单次会话 17 次迭代里 9 次是 0.34° 地板步空转（每步 ~0.5s），
    // 会话被拖到 19.4s；同类判据在三环已实机验证（docs/实测/2026-11-01-三环位姿段机械分辨率终止.md）。
    cfg.res_limited_exit = true;
    // 已下发 1 次修正、残余进入快速带（|u|≤30px、|v|≤50px）且两轴增益已实测 ⇒ 直接交付：
    // 位姿 = 当前命令位姿 + 残余/k，残余大小只决定反算量，不决定精度；再迭代是空转。
    // 典型形态 = 第 1 次耦合移动后一个观察窗就交付；带外由第 2 次耦合移动兜底。
    cfg.deliver_after_iters = 1;
    cfg.select = select_raw;
    if (!vision_servo_start(&cfg)) return VISION_SERVO_MOVE_FAIL;
    while (vision_servo_busy()) {
        vision_servo_tick();
        if (vision_servo_busy()) vTaskDelay(pdMS_TO_TICKS(1));
    }
    const vision_servo_result_t result = vision_servo_result();
    if (result != VISION_SERVO_POSE_READY) {
        // 未交付也要把"实测落点"记下来：够不着（UNREACHABLE）时正是靠它判"差多少、往哪边差"，
        // 上层据此决定"退到最近可达示教位等"还是"整组示教位都够不着 ⇒ 上报可达性事实"。
        // 没有这条事实就只能瞎等。
        vision_servo_status_t vs = {};
        vision_servo_get_status(&vs);
        // 注意：estimate_pose 会把 d 夹进行程（这是我们希望执行的位姿），但"够不够得着"要看
        // **未夹紧的需求量**。所以这里单独算一次未经夹紧的反算值，作为可达性事实存表。
        const float kd_now = (isfinite(vs.kd_px_per_mm) && vs.kd_px_per_mm > 0.1f)
                                 ? vs.kd_px_per_mm : ARM_RAW_K_D_PX_PER_MM;
        const float kpsi_now = (isfinite(vs.kpsi_px_per_deg) && vs.kpsi_px_per_deg > 0.1f)
                                   ? vs.kpsi_px_per_deg : ARM_RAW_K_PSI;
        const float d_req = ctrl_axis_mm(ARM_AXIS_EXTEND) + vs.err_v_px / kd_now;
        const float psi_req = ctrl_rotate_command_deg() - vs.err_u_px / kpsi_now;
        if (result == VISION_SERVO_UNREACHABLE) {
            if (s_wait_slot >= 1u && s_wait_slot <= 3u) {
                const uint8_t i = s_wait_slot - 1u;
                s_slot_psi[i] = psi_req; s_slot_d[i] = d_req;   // 未夹紧的需求量 = 可达性依据
                s_slot_valid[i] = true;
            }
            out->rotate_cmd_deg = psi_req;
            out->retract_mm = d_req;
            out->lower_mm = ctrl_axis_mm(ARM_AXIS_LIFT);
            // 超带量按**唯一口径**（arm_reach.h）算，与伺服夹紧、任务侧可达性同一个数。
            LOG.printf("[RAW] 示教位%u 未夹紧需求 psi=%.2f d=%.2f（超可达带 %.2fmm，供上层判退让/唯一出口）\n",
                       (unsigned)s_wait_slot, (double)psi_req, (double)d_req,
                       (double)arm_raws_reach_over_mm(d_req));
        } else {
            LOG.printf("[RAW] 槽%u 本次未交付 result=%u（在位观测表保留上一次）\n",
                       (unsigned)s_wait_slot, (unsigned)result);
        }
        return result;
    }
    vision_servo_status_t vs = {};
    vision_servo_get_status(&vs);
    return estimate_pose(vs, out) ? VISION_SERVO_POSE_READY : VISION_SERVO_MOVE_FAIL;
}
