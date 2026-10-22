#ifndef MANIP_ARM_GETRING_INTERNAL_H
#define MANIP_ARM_GETRING_INTERNAL_H

// ── getring 内部共享面（只对本目录实现文件可见）──────────────────────────
// 职责：定义跨文件共享的数据类型（环2 搜索弧、扫弧上下文）、模块内状态与
//       跨文件函数声明。模块外只能用 getring.h 的对外接口。
// 单位：长度 mm、角度 度、时间 ms；弧参数 t∈[0,1]（0=外端，1=内端）。
// 依赖：getring.h（对外类型）、ring_geom.h（半径↔读数换算 + 本域临时常量点）。
// 禁止：本头不定义可变状态（只 extern）、不 include 器件层头或 .cpp。

#include <stdbool.h>
#include <stdint.h>

#include "manip/arm/arm_types.h"
#include "manip/arm/getring/getring.h"
#include "manip/arm/getring/ring_geom.h"

#ifdef __cplusplus
extern "C" {
#endif

// ── 环2 搜索弧（几何）────────────────────────────────────────────────────
// 环2 在"以环3 为圆心、环心距 G 为半径"的圆上；该圆与臂可达半径环带 [Rlo,Rhi]
// （R = ARM_VIS_R0_MM − 伸缩读数）相交，得到环2 可能出现的位置弧（只取环列方向先验的一侧）。
typedef struct {
    bool  valid;
    float sign;             // 相对环3 方位的方向（−1/+1）
    float phi_lo, phi_hi;   // 相对角范围（rad，已带方向）
    float psi_a, psi_b;     // 弧端点（转臂命令角，度）
    float d_a_mm, d_b_mm;   // 端点对应伸缩收回读数（mm）
    float r_a_mm, r_b_mm;   // 端点对应距升降轴半径（mm）
} ring_arc_t;

// ── 环2 扫弧上下文（定义在 getring_sweep.cpp）───────────────────────────
typedef struct {
    bool     running;              // 扫弧进行中
    uint8_t  arc_i, step;          // 当前弧号 / 弧内站号
    bool     moving;               // 本站在动（等轴停后才取帧）
    bool     aligning_ring2;       // 正在对中扫到的环2
    bool     ring2_aligned;        // 环2 已对中（不再重复）
    bool     hit_center_pending;   // 看到环2 后已下发居中，等它停稳再起对中
    float    station_psi;          // 当前站转臂命令角（度）
    uint8_t  hits;                 // 环2 观测计数（诊断）
    arm_ring_pose_result_t ring3;  // 扫完再交付的环3 结果
    ring_arc_t arc[2];
    float    psi3_deg, R3_mm;
} getring_sweep_t;

// ── 模块内共享状态 ───────────────────────────────────────────────────────
extern getring_status_t   s_gr;            // 对外状态快照（定义在 getring.cpp）
extern getring_request_t  s_gr_req;        // 本轮请求
extern arm_ring_hint_t    s_gr_hint;       // 本轮候选观测
extern float              s_gr_hint_accept_r_mm;   // 本轮期望平面半径（mm；<=0 不约束）
extern bool               s_gr_hint_valid;
extern bool               s_gr_relocate_pending;   // 有待执行的"送到标称半径"移动
extern bool               s_gr_relocate_tried;     // 本目标是否已重新定位过一次
extern bool               s_gr_relocate_moving;    // 移动已下发、等轴到位
extern float              s_gr_relocate_d_mm;      // 要送到的伸缩读数（mm）
extern bool               s_gr_active;
extern bool               s_gr_aligning;           // 已把候选交给 align
extern uint8_t            s_gr_delivered;          // 已交付位姿数
extern arm_ring_pose_result_t s_gr_pending;        // 已算出但未被取走的结果
extern bool               s_gr_pending_valid;
extern uint32_t           s_gr_t0;
extern float              s_gr_pred_psi_deg, s_gr_pred_d_mm, s_gr_pred_z_mm, s_gr_pred_r_mm;
extern bool               s_gr_ring1_aligning;
extern arm_ring_pose_result_t s_gr_ring3_res, s_gr_ring2_res;   // 验收显式配对（视觉环号会误读）
extern bool               s_gr_chain_mode;         // 1 = 逐环交付模式
extern uint8_t            s_gr_chain_step;         // 0=下一个是环3 1=环2 2=环1 3=链已走完
extern getring_ring_t     s_gr_rings[GETRING_RING_SLOTS];   // 本轮已定位环表（不跨轮）
extern uint8_t            s_gr_ring_n;
extern float              s_gr_R3_obs_mm;          // 本环实测环3 半径（mm；0=尚未定位到环3）
extern getring_sweep_t    s_gr_sweep;

// ── 跨文件函数 ───────────────────────────────────────────────────────────
// 状态机与流程（getring_flow.cpp）
void    getring_fail(uint8_t reason);
bool    getring_axes_ready(void);
bool    getring_axes_idle(void);
void    getring_scan_step(void);
bool    getring_start_align(const arm_ring_hint_t *h);
void    getring_update_elapsed(void);

// 几何先验与预测（getring_plan.cpp）
void    getring_ring_table_clear(void);
void    getring_ring_table_add(const arm_ring_pose_result_t &res);
float   getring_expected_r_for(uint8_t ring);
void    getring_predict_ring1_from(const arm_ring_pose_result_t &r3res,
                                   const arm_ring_pose_result_t &r2res);
void    getring_predict_ring1(void);
void    getring_log_chain_acceptance(const arm_ring_pose_result_t &r1);

// 环2 扫弧（getring_sweep.cpp）
float   getring_norm_psi_deg(float deg);
void    getring_ring2_arc_from_ring3(const arm_ring_pose_result_t &r3, ring_arc_t out[2]);
void    getring_sweep_cam_off(void);
bool    getring_sweep_begin(const arm_ring_pose_result_t &res, const ring_arc_t arc[2]);
void    getring_sweep_step(void);
void    getring_sweep_resume_after_align(void);

#ifdef __cplusplus
}
#endif

#endif
