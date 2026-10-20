#ifndef TRAJ_H
#define TRAJ_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// ── 轨迹编译器 + 执行器：点位序列 → 时间参数化执行序列 ─────────────
//
// 分工（与桥/规划器的接缝）：
//   桥 planner 只发点位：场地系 (x,y)、stop/via、限速。不传时间/速度/段划分。
//   本模块把点位编译成「时间 → (线速度, 车头参考方向)」的执行序列。
//
// 模型：
//   直线段 + 拐角圆弧（固定半径 corner_radius_mm，切线内切）。
//   拐角速度 = min(√(a_lat·R), ω_max·R, 该点限速)；段间不停车。
//   只有带 STOP 标记的点（站点）和最后一点速度归零。
//
// 使用：
//   1) traj_build() 一次编译（点位进来、车体约束进来）；
//   2) 控制拍里 traj_at(t) 取 (线速度, 车头参考方向)；
//   3) traj_field_to_body() 把场地系速度旋到车体系，交给 mecanum。
//
// 不负责：几何避障（桥）、场地坐标/位姿（map）、轮系逆解（mecanum）。
// ⚠ 规划器走廊校验必须按同一个 corner_radius_mm 计算，否则会「规划按折线、实走圆角」。

#define TRAJ_MAX_WP 16
#define TRAJ_MAX_PH (TRAJ_MAX_WP * 3)   // LINE + ARC + 站点原地转向

// 点位 flags
#define TRAJ_WP_STOP 0x01u   // 到点停稳（站点）；否则为通过点

typedef struct {
    int16_t  x_mm, y_mm;     // 场地系：x 右、y 下，原点=场地左上角
    uint8_t  flags;          // TRAJ_WP_STOP
    uint16_t speed_cap_mm_s; // 该点限速（0=不限）
} traj_wp_t;

typedef struct {
    float v_max_mm_s;        // 巡航上限
    float a_acc_mm_s2;       // 加速
    float a_dec_mm_s2;       // 减速
    float a_lat_mm_s2;       // 拐角横向加速度上限
    float w_max_deg_s;       // 航向角速度上限
    float corner_radius_mm;  // 拐角混合半径（规划器必须用同一值复核走廊）
    float turn_threshold_deg;// 小于该转角视为直行（不减速、不插圆弧）
    float turn_settle_s;     // 原地转向的余量：|Δ|/w_max 之后保持目标角，等 P 环收尾
} traj_cfg_t;

typedef enum {
    TRAJ_PH_LINE = 0,        // 直线段
    TRAJ_PH_ARC  = 1,        // 拐角圆弧（定速、航向线性过渡）
    TRAJ_PH_TURN = 2         // 原地转向（v=0；起点/站点用，航向线性过渡）
} traj_phase_kind_t;

typedef struct {
    uint8_t kind;            // TRAJ_PH_LINE / TRAJ_PH_ARC
    float   t0_s, t1_s;      // 绝对时间
    float   x0_mm, y0_mm;    // 相位起点（几何累加；名义位姿查询用）
    float   h0_deg, h1_deg;  // 车头参考方向（场地系视觉角：0=+x，90=+y）
    float   d_head_deg;      // wrap180(h1-h0)，供执行器插值
    float   len_mm;          // 相位长度（诊断/校验用）
    float   v0_mm_s, v1_mm_s;// 相位起/终速度
    float   v_cruise_mm_s;   // LINE 的巡航速度（ARC 不用）
    float   t_acc_s, t_cr_s, t_dec_s; // LINE 内部分段（相对 t0）
    float   t_ramp_s;                 // TURN：名义斜坡时长（超出部分为 settle 保持）
} traj_phase_t;

typedef struct {
    uint8_t     n_wp;
    traj_wp_t   wp[TRAJ_MAX_WP];
    uint8_t     n_ph;
    traj_phase_t ph[TRAJ_MAX_PH];
    float       arrive_s[TRAJ_MAX_WP]; // 到达各点位的时刻（STOP 点=停稳时刻）
    float       total_s;               // 整条计划时长
    bool        built;
} traj_plan_t;

// 编译：sx/sy 为当前场地坐标（首段起点）。
// 返回 false = 参数非法或点位不可达（长度 0 / 段重叠 / 配置非法）。
// heading_known=false 表示“当前车头方向未知/就绪”，起点不做原地转向；
// true 时若与首段方向差超过 turn_threshold_deg，会在最前面插一个 TURN 相位。
bool traj_build(traj_plan_t *p, const traj_wp_t *wps, uint8_t n,
                const traj_cfg_t *cfg, float sx, float sy,
                bool heading_known, float heading_start_deg);

// 执行器取点：t 为计划内绝对时间（s）。done=true 表示整条计划执行完（v=0）。
typedef struct {
    float v_mm_s;              // 沿 heading_deg 方向的线速度
    float heading_deg;         // 车头参考方向（场地系视觉角）
    float heading_rate_deg_s;  // 参考航向变化率（圆弧/原地转向非零；直线 0）
    bool  done;
} traj_out_t;
void traj_at(const traj_plan_t *p, float t_s, traj_out_t *out);

// 名义位姿：按计划时间查"此刻应该在哪、朝哪"（KF 误差计算用；不等于实测）。
// 直线/圆弧按编译时的几何累加；原地转向位置不变。t>=total 返回末相位终点。
void traj_pose_at(const traj_plan_t *p, float t_s, float *x_mm, float *y_mm,
                  float *heading_deg);

// 场地系速度 → 车体系速度（车体 +X=车头、+Y=车体左；heading 为实测车头场地角）。
// vx_f/vy_f 为场地系（x 右 y 下）。输出可直接喂 mecanum_nav_speed()。
void traj_field_to_body(float vx_f, float vy_f, float heading_meas_deg,
                        int32_t *vx_body, int32_t *vy_body);

#ifdef __cplusplus
}
#endif

#endif // TRAJ_H