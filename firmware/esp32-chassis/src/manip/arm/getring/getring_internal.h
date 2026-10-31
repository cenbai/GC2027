#ifndef MANIP_ARM_GETRING_INTERNAL_H
#define MANIP_ARM_GETRING_INTERNAL_H

// ── getring 内部共享面（只对本目录实现文件可见）──────────────────────────
// 职责：模块内状态与跨文件函数声明；模块外只能用 getring.h 的对外接口。
// 单位：mm / 度 / ms。平面坐标为臂系极坐标（原点=升降轴、x=转臂命令角 0°）。
// 依赖：getring.h、ring_geom.h。
// 禁止：本头不定义可变状态（只 extern）、不 include 器件层头或 .cpp。

#include <stdbool.h>
#include <stdint.h>

#include "manip/arm/arm_types.h"
#include "manip/arm/getring/getring.h"
#include "manip/arm/getring/ring_geom.h"

#ifdef __cplusplus
extern "C" {
#endif

// ── 模块内共享状态 ───────────────────────────────────────────────────────
extern getring_status_t          s_gr;            // 对外状态快照（定义在 getring.cpp）
extern getring_station_request_t s_gr_st_req;     // 本轮请求
extern uint8_t                   s_gr_st_ring;    // 本轮当前定位的环号（2 或 3）
extern bool                      s_gr_aligning;   // 已把观测交给 align
extern bool                      s_gr_active;     // 本轮流程在跑
extern uint32_t                  s_gr_t0;
extern getring_ring_t            s_gr_rings[GETRING_RING_SLOTS];
extern uint8_t                   s_gr_ring_n;
// 递推环1 时显式配对用（视觉环号会误读，不能按环号查表）
extern arm_ring_pose_result_t    s_gr_ring2_res, s_gr_ring3_res;
extern float                     s_gr_pred_psi_deg, s_gr_pred_d_mm, s_gr_pred_z_mm, s_gr_pred_r_mm;

// ── 跨文件函数 ───────────────────────────────────────────────────────────
// 流程（getring_flow.cpp）
void getring_fail(uint8_t reason);
bool getring_axes_ready(void);
bool getring_axes_idle(void);
void getring_flow_start_ring(uint8_t ring_no);   // 起该环的发现流程（scan）
void getring_flow_scan_done(void);               // scan 完成 → 起 align
void getring_flow_align_step(void);              // align 推进/收结果
void getring_update_elapsed(void);

// 环表与递推（getring_plan.cpp）
void  getring_ring_table_clear(void);
bool  getring_ring_table_add(uint8_t ring_no, const arm_pose_t *pose, bool verified);
void  getring_predict_ring1_from(const arm_ring_pose_result_t &r3res,
                                 const arm_ring_pose_result_t &r2res);
bool  getring_ring1_derive(void);
float getring_norm_psi_deg(float deg);

// 入口位姿累计平均（getring_plan.cpp；只作下一次定位的入口）
void getring_entry_note(uint8_t ring_no, float psi_deg, float d_mm);
void getring_entry_reset(void);   // 复位清零（开机/本模块 init 时）

#ifdef __cplusplus
}
#endif

#endif // MANIP_ARM_GETRING_INTERNAL_H
