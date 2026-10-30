#ifndef MANIP_ARM_ALIGN_INTERNAL_H
#define MANIP_ARM_ALIGN_INTERNAL_H

// ── align 内部共享面（只对本目录实现文件可见）────────────────────────────
// 职责：三环适配上下文与阶段函数声明；二维闭环状态由 vision_servo 自己持有。
// 单位：u/v/w/h 是**像素**，psi_* 是**度**，毫米量用 _mm 后缀；d_preset 是下发用的编码器读数。
// 依赖：align.h、vision_servo_session.h、ctrl.h、link/arm_cam.h、ring_geom.h。
// 禁止：模块外 include 本头；本头不定义可变状态（只 extern），不 include 器件层头。

#include <stdint.h>
#include <math.h>
#include "chassis_config.h"

#include "link/arm_cam.h"
#include "manip/arm/ctrl/ctrl.h"
#include "manip/arm/getring/align/align.h"   // 对外状态/原因枚举与快照类型（唯一定义）
#include "manip/arm/vision_servo/vision_servo_session.h"
#include "manip/arm/getring/ring_geom.h"     // 半径↔读数换算 + 环跟踪常量

// 一轮对中的全部中间状态（单实例，定义在 align_core.cpp）。
// 只存"本轮的决策量"，不复制器件状态；器件状态一律现查 ctrl_*。
struct AlignContext {
    // 三环状态机与 0x31 快照。二维闭环的窗口/增益/探针状态在 vision_servo 内部，不在此复制。
    uint8_t state, reason, preset_step, hold, iters, n_rings, ring_no;
    uint16_t w_px, h_px, psi_cmds;
    float u, v, psi_deg;                    // 最近一帧的像素残差与转臂命令角（度）
    float psi_target_deg, psi_preset_deg;   // 本轮目标角 / 高侧预置角（度）
    int32_t d_preset;                       // 预置目标伸出读数；<=0 ⇒ 保持当前 d（"保半径"起对中）
    // 本轮期望平面半径（mm；<=0 不约束）。**唯一用途 = 最终验收基准**，
    // 不参与行进/入口准入（行进方向只由视觉残差决定）。
    float accept_radius_mm;
    bool  handoff;                          // 本轮是交接启动（指定目标角）：首个可信框一次性锁定
    bool  handoff_full_locked;              // 交接轮是否已锁到完整框（只升不降，避免被残框替换）
    int8_t psi_direction;
    uint8_t edge_sides, preset_retries;
    uint32_t t0, t_state, last_tick, command_ms, frame_id;
    bool have_target, target_edge, scale_ready;
    float cu, cv;                           // 最近目标框中心（px）
    bool preset_swing;
    // 预置②的**实测摆幅**（度）：③的观察窗按它取——大摆才需要等满观察窗。
    float preset_swing_deg;
    // 公共粗段割线/kd 学习状态；三环只读 kd 用于半径反算交付。
    arm_vs_control_t visual;
    // 多点持续判据与下降日志节流（只服务三环下降/排他，不参与二维控制）。
    uint32_t bad_rings_ms, drop_log_ms;
    // 到点复核：复核时间、新帧数、收敛式追加修正次数与最终反算位姿。
    bool verify_done;
    uint32_t verify_ms;
    uint8_t verify_frames;
    uint8_t verify_iter;
    float final_psi, final_d_mm;
};

// 本轮结果的轨迹标识（由 align_start 写入，供 align_take_result 回带）
extern uint16_t s_track_id;
// 结果是否已被取走（取走后不再重复交付同一结果）
extern bool s_result_taken;

// 全局上下文与快照（定义在 align_core.cpp）
extern AlignContext s;
extern align_status_t s_pub;
extern arm_cam_item_t s_frame_items[ARM_CAM_MAX_ITEMS];
extern uint8_t s_frame_n;
extern uint32_t s_frame_age;
extern arm_cam_item_t s_acq_log[ALIGN_ACQ_LOG_N][ARM_CAM_MAX_ITEMS];
extern uint8_t s_acq_n[ALIGN_ACQ_LOG_N], s_acq_count;
extern uint32_t s_acq_age[ALIGN_ACQ_LOG_N];

// ── 编码器计数 ↔ mm（只在本文件族内使用）────────────────────────────────
// 视觉控制律内部按 counts 计算（与已实机验证的控制律逐字一致；改成 float 会改变判据行为），
// 但**对外接口只出现 mm**：进 ctrl 前换算、出 ctrl 后换算，单位转换点只在这两个函数。
// 两轴零点语义与 arm_pose_t 一致：counts 增大 = 下降（升降）/ 回缩（伸缩）。
static inline float align_lift_mm(int32_t counts) { return (float)counts / ARM_LIFT_COUNTS_PER_MM; }
static inline float align_ext_mm(int32_t counts)  { return (float)counts / ARM_EXTEND_COUNTS_PER_MM; }

// ── 跨文件函数（实现位置见注释）───────────────────────────────────────
// 启动/终止与状态派发（align.cpp）
bool align_start_at(float psi_target_deg, int32_t d_counts);
void align_publish(uint32_t now);
void align_finish(uint8_t reason);
void align_enter(uint8_t state);
void align_begin_verify(void);
void align_do_verify(uint32_t now);
void align_corrected_pose(float *psi_out, float *d_mm_out);

// 上下文/感知/运动原语（align_core.cpp）
float clampf(float v, float lo, float hi);
// 连续速度：axis 0=升降 1=伸缩（与 device 轴号一致），mm_s 符号同 counts（>0=下降/回缩）。
bool align_velocity(uint8_t axis, float mm_s);
void align_stop_velocity(void);          // 两轴一起退出连续速度（收尾/中止统一走这里）
bool align_lift_can_descend(void);
float align_k_psi_px_per_deg(void);
// 发一条转臂绝对角增量命令（度）。visual=true 表示命令后要等视觉观察窗。
bool align_command_psi_deg(float delta_deg);
bool align_shape_ok(uint16_t w_px, uint16_t h_px);
bool align_is_ring(const arm_cam_item_t &it);
bool align_read_target(void);
float align_coarse_u_band_px(void);
bool align_multi_persist(uint32_t now);
bool align_coarse_needed(void);
bool align_single_large(void);
bool align_centered(void);
bool align_drive_extend(float band_px, float gain = ARM_VIS_V_D_PER_PX);

// ── 期望半径带（**只做最终验收**，不做行进/入口否决）───────────────────
// 基准是该环的绝对期望半径 accept_radius_mm（由 getring 逐环给）。
// 半径带只能回答"最后交付的这个环对不对"，不能回答"能不能往那边走"：
// 行进方向由视觉残差决定（drive_extend / 精修），在行进段夹带会把
// "靠移动才能收敛到目标环"这一正常过程判死（成功轮次本来就在环3/环2 半径间穿越）。
static inline bool radius_band_on(void) {
    return s.accept_radius_mm > 0.0f && isfinite(s.accept_radius_mm);
}
// 观测推出的半径：当前伸缩读数 + 纵向残余 v 按 kd 折算。**判带必须用观测半径**：
// 只看读数会让裁决与视觉残差脱钩，等于没判。
static inline float align_radius_observed_mm(void) {
    const float d_mm = align_ext_mm(ctrl_axis_counts(ARM_AXIS_EXTEND));
    const float w = (float)s.w_px;
    if (w <= 1.0f) return ring_radius_mm(d_mm);      // 无框宽没法折算，退回读数
    const float kd = (s.visual.kd_est > 1.0f) ? s.visual.kd_est : ring_kd_px_per_mm(w);
    if (kd < 0.01f || !isfinite(kd)) return ring_radius_mm(d_mm);
    return ring_radius_mm(d_mm + s.v / kd);
}
// 观测到的环是否落在期望半径带内（带外 = 看到的不是想要的那个环）。
// **唯一调用点 = 到点复核的最终验收。**
static inline bool radius_observed_in_band(void) {
    if (!radius_band_on()) return true;
    return fabsf(align_radius_observed_mm() - s.accept_radius_mm) <= ARM_ALIGN_RADIUS_BAND_MM;
}

// 阶段入口（align.cpp 的 tick 派发）
void align_do_preset(uint32_t now);
void align_do_descend(uint32_t now);

#endif