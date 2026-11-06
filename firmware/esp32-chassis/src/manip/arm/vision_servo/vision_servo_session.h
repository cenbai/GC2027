#ifndef MANIP_ARM_VISION_SERVO_SESSION_H
#define MANIP_ARM_VISION_SERVO_SESSION_H

// ── 公共二维视觉伺服会话（非阻塞状态机，不选目标、不驱动升降）──────────────
// 职责：消费任务适配层选好的一个目标，推进 ACQUIRE/COARSE/FINE/SETTLE 并给出结束原因。
// 契约：所有时间/位移均为物理单位；tick 不阻塞；只有真实故障或显式 STOP 才结束。
// 依赖：link/arm_cam.h（items 类型）；运动实现与 ctrl 依赖留在 .cpp。
#include <stdbool.h>
#include <stdint.h>
#include "link/arm_cam.h"

#ifdef __cplusplus
extern "C" {
#endif

// 阶段：EXTERNAL 只给三环插入下降/复核；原料不会进入 EXTERNAL。
typedef enum {
    VISION_SERVO_IDLE = 0, VISION_SERVO_ACQUIRE, VISION_SERVO_COARSE,
    VISION_SERVO_FINE, VISION_SERVO_SETTLE, VISION_SERVO_EXTERNAL,
    VISION_SERVO_DONE, VISION_SERVO_FAILED
} vision_servo_phase_t;
// 结束原因：STOPPED 必须由 task 冻结且不发 0x29；其余真实失败才允许上报。
// BLIND_SLOT 只由原料"看色"入口（arm_raws_peek_stable）返回：该示教位有帧但零可用观测
// ⇒ 调用方回退到可用示教位（R2-D3/D4）。
// **不存在"缺色/取料失败"这一档**（设计公理 A0-1/A0-4：原料抓取没有失败，也不可能有失败）。
typedef enum {
    VISION_SERVO_RUNNING = 0, VISION_SERVO_POSE_READY, VISION_SERVO_STOPPED,
    VISION_SERVO_OFFLINE, VISION_SERVO_MOVE_FAIL, VISION_SERVO_UNREACHABLE,
    VISION_SERVO_BLIND_SLOT,
    VISION_SERVO_NO_TARGET   // 锁过目标后连续 N 个独立新帧零候选（目标确实没了）
} vision_servo_result_t;
typedef enum {
    VISION_SERVO_EVENT_COARSE_DONE = 0,
    VISION_SERVO_EVENT_SETTLED,
    VISION_SERVO_EVENT_MULTI_RING
} vision_servo_event_t;

// 适配层已选目标：ready=false 表示“转盘未停稳/关联丢失”，会话只等待不动作。
typedef struct {
    float u_px, v_px, w_px, h_px;
    uint8_t target_count, edge_sides; // 环语义；原料填 count=1/edge=0
    bool shape_ok, ready;
    // 割线配对是否被"目标自己动过"污染（适配层填；**零值 = 干净**，三环适配层不填 ⇒
    // 行为与之前一字不变）。原料转盘在转时，两次观测之间料自己走了，Δu/Δv 里混进它的
    // 位移（实测有会话把 kψ 学成 2.67、真值 7.5）⇒ 用脏割线反算交付位姿会偏 6°以上。
    // true ⇒ 本次观测对应的这段 Δ 不可用于学习局部增益（丢弃样本，保留上次估计）。
    bool track_dirty;
} vision_servo_observation_t;
// 选目标回调：只做领域选择/关联，不改公共状态。返回 false 或 ready=false = 本帧不可用，
// 会话停伸缩并清窗等待；不得在这里发运动命令。
typedef bool (*vision_servo_select_cb)(void *ctx, const arm_cam_item_t *items,
    uint8_t n_items, uint32_t age_ms, vision_servo_observation_t *out);
typedef void (*vision_servo_event_cb)(void *ctx, vision_servo_event_t event);
typedef void (*vision_servo_external_cb)(void *ctx, uint32_t now_ms);

typedef struct {
    float tool_u_px, tool_v_px;              // 夹爪工具轴像素（实测，不是画幅中心）
    float initial_kpsi_px_per_deg;           // 转臂模型增益初值（px/度）
    float initial_kd_px_per_mm;              // 伸缩模型增益初值（px/mm）
    float min_kd_px_per_mm, max_kd_px_per_mm; // 在线 kd 采信带；带外保留上次估计
    float coarse_u_px, coarse_v_px;          // 粗修退出带（px）
    float fine_u_px, fine_v_act_px;          // 精修动作门（px）
    float final_u_px, final_v_px;            // 分轴最终验收带（px）
    float final_euclidean_px;                // >0 时改用欧氏最终容差（原料实际到位）
    float coarse_max_psi_deg, coarse_max_d_mm; // 粗修单步限幅（原料绝对粗修使用 d）
    // 粗修单步的视野位移上限（px）；0=ARM_VIS_COARSE_MAX_PX（三环 35px）。
    // 原料给大值（ARM_RAW_COARSE_MAX_PX=160px）才能"首步走满残差"：35px 封顶时 140px 残余要 4 步。
    float coarse_max_px;
    // 粗修单步阻尼；<=0 用公共控制律的自动档（无实测割线 0.7 / 有实测割线 0.9）。
    // 原料固定 0.9（ARM_RAW_COARSE_DAMP）：现场"每多一步就多一次停稳窗重锚"，宁快不宁稳。
    float coarse_damp;
    // 耦合步的 Δd 采信上限（mm）；0=ARM_VS_COARSE_MAX_COUPLE_MM（2mm，两轴同时动就不学）。
    // 耦合步必须放行到 ≥ 单步伸缩限幅，否则每条耦合样本都被丢 ⇒ kψ 永远学不到。
    float coarse_couple_mm;
    // true=COARSE 阶段 |u|、|v| 同时超带时，用一次 ctrl_pose_start 同时提交转臂与伸缩
    // （运动耗时从 sum 变 max）；lower 传当前实测值、不驱动升降。单轴情形仍走原路径。
    bool coupled_coarse;
    // true=首条足够大的实测 kd 直接采用（与两条测量探针同口径），而不是从初值做 EMA；
    // 原料交付位姿在 1~2 次移动后就要用 kd 反算，初值偏差会被 EMA 拖成落点误差。
    bool kd_first_replace;
    bool start_acquire;                      // true=先 ACQUIRE 再 COARSE；false=直接 COARSE
    bool capture_already_running;            // true=任务层已开周期流，交接时不重启相机
    bool width_gain_model;                   // true=按框宽缩放 kpsi（环）；false=固定初值（原料）
    bool absolute_coarse;                    // true=一次一轴绝对位置；false=环连续速度粗修
    bool euclidean_final;                    // 最终容差形状；原料圆形，环分轴矩形
    bool ring_stages;                        // 只影响三环专有触边/多环/升降故障判据
    bool res_limited_exit;                   // 允许"转臂到机械分辨率就按当前残余交付"退出（原料用）
    // >0：已下发 N 次修正（转臂或伸缩绝对步都算一次）且残余进入 ARM_RAW_QUICK_* 带 ⇒
    // COARSE 内直接交付，不等 FINE 的 6 帧窗；原料用，0=禁用（三环）。
    uint8_t deliver_after_iters;
    vision_servo_select_cb select;           // 必须：选目标并给 ready（转盘停稳门在 raw 内）
    vision_servo_event_cb event;             // 可选：COARSE_DONE/SETTLED/MULTI_RING
    vision_servo_external_cb external;       // 可选：EXTERNAL 阶段每新帧调用
    void *ctx;                               // 回调上下文，可为空
} vision_servo_config_t;

// ── 画内余量（唯一几何口径）────────────────────────────────────────────
// 框完整落在画内时，中心相对工具轴允许的最大偏移（px）：
//   limit(size) = min(tool − size/2 − EDGE_MARGIN, 画幅 − tool − size/2 − EDGE_MARGIN)
// size 取 max(当前框宽, 目标框宽)：下降过程中框只会更大，按最终尺度判才能提前打断。
// 粗修退出带 = min(粗修"够用"上限, limit)；三环下降的折回判据 = |u| > limit。
// 两者同源 ⇒ "折回"必然蕴含"粗修需要动"，不存在"折回说别降、粗修说已到位"的缝隙。
float vision_servo_frame_u_limit_px(float w_px);
float vision_servo_frame_v_limit_px(float h_px);

// 只读遥测：err 为 target-tool；frame_age 是样本龄，elapsed 只观测耗时、不是失败门。
typedef struct {
    uint8_t phase, result;
    float err_u_px, err_v_px, kd_px_per_mm, kpsi_px_per_deg;
    float u_px, v_px, w_px, h_px;
    uint32_t frame_id, frame_age_ms, elapsed_ms;
    uint16_t iters;                 // 已下发修正数（饱和遥测）
    uint8_t hold;                   // SETTLE 连续合格帧计数
    bool target_valid, psi_pending; // 目标有效 / 转臂响应窗未结束
} vision_servo_status_t;

// 启动一轮会话。false=参数非法/已忙/未校准/器件离线；不阻塞。
bool vision_servo_start(const vision_servo_config_t *config);
// 目标宽运行时切换：暂存区用物料框替代环时，下降/尺度门的目标宽要换成物料框实测宽度
// （ARM_MATERIAL_TARGET_W_PX），否则会按环的目标宽继续下压。0/非法 ⇒ 回默认。
void vision_servo_target_w_px_set(float w_px);
// 10ms 自节流推进；无新帧只等，不按累计时长失败；STOP 检查不参与节流。
void vision_servo_tick(void);
// 外部显式中止：映射 STOPPED，停轴并回 STANDBY。
void vision_servo_abort(void);
// 外部结果收口（三环 align_finish 用）；对已结束会话幂等。
void vision_servo_complete(vision_servo_result_t result);
bool vision_servo_busy(void);
vision_servo_result_t vision_servo_result(void);  // 结束后有效；RUNNING 表示未结束
uint8_t vision_servo_phase(void);
void vision_servo_get_status(vision_servo_status_t *out); // 只读快照，不消费结果
// EXTERNAL 阶段交回粗修/精修；非 EXTERNAL 时为空操作。
void vision_servo_resume_coarse(void);
void vision_servo_resume_fine(void);

#ifdef __cplusplus
}
#endif
#endif
