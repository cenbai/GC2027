#ifndef EST_CHASSIS_KF_H
#define EST_CHASSIS_KF_H

#include <stdbool.h>
#include <stdint.h>

#include "../chassis/Chassis_Path.h"   // chassis_path_t（离线误差预算沿计划传播；相对路径不依赖 -I）

// ══ 位姿误差估计：EKF 核心（估计层：Map 同步预测 + 站点视觉量测；**不接入控制修正、不调参**）══
// 为什么有它：连续路径是纯前馈（时间参数化），腿内误差只会在站点被视觉重锚吸收；
// 要把"这条腿会不会跑出车道/接近误差预算"变成可计算量，并给后续两件事留好结构：
//   ① 设计期/离线：沿计划轨迹传播协方差 → 腿末与全程最大 3σ 横向误差（误差预算）；
//   ② 运行时（下一阶段才接线）：轮式里程计 + 陀螺 + 站点视觉量测 = 有界修正的依据。
// 依据 docs/底盘固件架构与编码规范.md §十三 与《底盘连续运动-基础结构》§4.5/§4.6。
//
// 状态 x = [x_mm, y_mm, heading_deg, gyro_bias_dps]
//   x/y：场地系位置（x 右、y 下）；heading：车头场地视觉角（0=东 90=南 180=西 270=北）；
//   gyro_bias_dps：陀螺零偏（"视觉航向变化率"口径，加到 rate 上的系统性误差）。
//   为什么把 bias 放状态里：腿内没有绝对航向参考时它不可观测；只有站点视觉给绝对
//   航向量测时，bias 才被观测到（KF 不产生信息，只能如实给出越漂越大的协方差）。
//
// 预测（每拍，控制输入 = 里程计/陀螺量测）：
//   θ⁻ = θ + (rate_meas − bias)·dt
//   x⁻ = x + R(θ)·(dx_f, −dy_l)   —— 与 Map 积分同口径（dy_l 车体左正）
//   P⁻ = F·P·Fᵀ + Q(dt)
//   Q 由四个"待实机实测标定"的噪声参数构成（见 chassis_kf_params_t 注释）。
//
// 量测更新（站点视觉）：
//   z = [x, y, heading]（场地系绝对位姿观测；**换算由视觉/站点模块负责**，
//   本模块只定义"观测某几个分量的绝对量测"接口）；mask 位选择参与更新的分量，
//   未观测的分量不参与。
//
// 接线边界（规范 §十三）：
//   · 已接估计层：Map 的 20ms 位姿任务同步调用 Predict（同一份里程计/陀螺增量）；
//     0x16 精定位成功后的带航向 0x06 调用 UpdateStation（标称站点位姿 = 绝对位姿观测），
//     随后 Reset。量测只给 x/y（mask），航向无量测源；
//   · 不接入控制修正：底盘执行仍是纯前馈，没有"有界修正"（v_cmd = 名义 + 修正）这一段；
//   · 不整定参数：Q/R/P0 全部是占位初值（实机实测后同批标定，见 §十三 标定清单）；
//   · 不做任何"是否到位/是否失败/是否放弃"判断（EST_MOD 只估计，不决策）；
//   · 不做视觉像素→场地坐标的几何换算（属站点/视觉域）。
//
// 纯逻辑模块：不依赖 Arduino/FreeRTOS/Map/Imu；无全局状态，可在主机编译测试。

#define CHASSIS_KF_N 4   // 状态维数：[x, y, heading, bias]

typedef struct {
    // ── 过程噪声（占位初值；实机实测后标定）──────────────────────────
    // 物理含义与标定方法见规范 §十三：全部按"每单位量"给密度，逐拍乘实际增量。
    float q_odom_mm2_per_mm;      // 轮式位移噪声方差密度（打滑/比例误差）: var += q·|Δs|
    float q_heading_deg2_per_s;   // 航向随机游走（陀螺噪声）: var += q·dt
    float q_scale;                // 航向标度误差 1σ（无量纲）: var += (Δh·q_scale)²
    float q_bias_dps2_per_s;      // 陀螺零偏随机游走: var += q·dt
    // ── 站点视觉量测噪声（绝对位姿观测的方差）────────────────────────
    float r_station_xy_mm2;       // 位置观测方差（mm²）
    float r_station_heading_deg2; // 航向观测方差（deg²）
    // ── 初始协方差（上电/0x06 重播种后）──────────────────────────────
    float p0_xy_mm2;
    float p0_heading_deg2;
    float p0_bias_dps2;
} chassis_kf_params_t;

// 站点视觉量测 mask：本轮实际观测到的分量（未置位的分量不参与更新）。
#define CHASSIS_KF_M_X (1u << 0)
#define CHASSIS_KF_M_Y (1u << 1)
#define CHASSIS_KF_M_H (1u << 2)

typedef struct {
    chassis_kf_params_t params;             // 当前参数（Init/SetParams 拷入；唯一参数源是 Config 宏）
    float x[CHASSIS_KF_N];                  // 状态估计
    float P[CHASSIS_KF_N][CHASSIS_KF_N];    // 协方差（对称；只维护上/下三角对侧亦可，接口按全矩阵）
    uint32_t n_predict;                     // 预测次数（诊断）
    // 最近一次量测更新的诊断量（离线一致性/NEES 用；无更新时 valid=false）。
    // 存储映射：按**状态分量下标** [x,y,heading] 展开，未观测分量置 0（不压缩），
    // innovation_mask 记录本轮实际观测位。稀疏 mask 时 S 只在被观测行列非零，
    // 因此 S 是"诊断用子矩阵"，**不是可逆的完整创新协方差 S=HPHᵀ+R** —— 不要拿它
    // 做 νᵀ·S⁻¹·ν 一致性检验（NEES 走状态协方差 P，不受影响）。
    bool  innovation_valid;
    uint8_t innovation_mask;
    float innovation[3];                    // z − h(x⁻)（按状态分量下标；未观测=0）
    float S[3][3];                          // S=H·P⁻·Hᵀ+R 的对应子块（未观测行列=0）
} chassis_kf_t;

// 默认参数：从 Chassis_Config.h 的 KF_* 宏生成（唯一参数源；占位值待实机标定）。
chassis_kf_params_t Chassis_KF_DefaultParams(void);

// 初始化：状态清零（x/y/heading/bias=0），P=diag(p0_*)，参数拷入（NULL = 全零参数，仅用于纯数学测试）。
void Chassis_KF_Init(chassis_kf_t *kf, const chassis_kf_params_t *params);
// 参数原地更新（0x16/调试）；不改变当前状态与协方差。
void Chassis_KF_SetParams(chassis_kf_t *kf, const chassis_kf_params_t *params);
// 重锚（0x06 标定/站点重播种）：状态置为给定位姿、P 回到 P0；**零偏状态保留**
// （零偏只能由绝对航向量测间接观测，而重锚正是量测到来的时刻；清掉 = 刚拿到信息就抹掉）。
void Chassis_KF_Reset(chassis_kf_t *kf, float x_mm, float y_mm, float heading_deg);
// 零偏残差归零：x[3]=0、P 的零偏行列回 P0 对角、交叉项清零。
// 调用时机 = IMU 软件零偏重采完成（Imu_BiasGeneration 变化）。本状态是"软件零偏之后的残差"，
// 上游刚换了权威值，残差必须从 0 重新开始（同一物理量只允许一个权威；否则会出现实测过的
// b=0.5989 被重锚永久保留、KF 航向以 36°/min 跑飞）。
void Chassis_KF_ResetBias(chassis_kf_t *kf);

// 预测一拍：dx_f/dy_l = 车体系位移(mm，dy_l 左正)；rate_dps = 视觉航向变化率(deg/s，
// 即 d(heading)/dt；与 IMU 的 ω_ccw 差一个负号，接线时由采集层换算并对拍）；
// dt_s > 0；dt_s<=0 直接返回（不推进）。
// 契约：调用方保证输入为有限值（NaN/Inf 是上游 bug，本模块不加运行时门去掩盖）。
void Chassis_KF_Predict(chassis_kf_t *kf, float dx_f_mm, float dy_l_mm,
                        float rate_dps, float dt_s);

// 站点视觉量测更新：场地系绝对位姿观测 + mask。返回 false = 数值退化（创新协方差
// 不可逆）或 mask 无有效位——此时不更新、协方差与状态保持不变，创新诊断清空
// （调用方如实报"未更新"）。
bool Chassis_KF_UpdateStation(chassis_kf_t *kf, float x_mm, float y_mm,
                              float heading_deg, uint8_t mask);

// 最近一次更新诊断（z−h 与 S）；无更新返回 false。供离线一致性监测/实机整定打印。
bool Chassis_KF_LastInnovation(const chassis_kf_t *kf, float z[3], float S[3][3]);

// NEES = (truth−est)ᵀ·P⁻¹·(truth−est)（前 3 维；heading 按 wrap180 处理）。
// 离线一致性实验用：无偏模型下 mean(NEES) ≈ 3（3 自由度 χ² 的期望）。
float Chassis_KF_NEES(const chassis_kf_t *kf, float x_mm, float y_mm, float heading_deg);

// ── 离线误差预算（阶段 0；设计期/主机工具，不进运行时）──────────────
// 沿一条已编译的腿（Chassis_Path）以固定步长积分名义速度，同时用 Q 传播协方差；
// 输出三个数：腿末沿路径 3σ、腿末横向 3σ、全程最大横向 3σ（mm）。位置积分用先验
// 航向（与 Predict 一阶一致，差 O(dt²)）；不计 RunPath 腿末 settle（v=0 不产生位移，
// 只影响航向方差）。Q/R/P0 是占位值时，数值只用于回归与趋势验证；实机标定后才能作为
// 腿长/限速的设计判据。
typedef struct {
    float nominal_dist_mm;       // 名义路程
    float end_sigma3_along_mm;   // 腿末沿路径方向 3σ
    float end_sigma3_cross_mm;   // 腿末横向 3σ
    float max_sigma3_cross_mm;   // 全程最大横向 3σ（误差预算主判据）
} chassis_kf_bound_t;

bool Chassis_KF_PlanBound(const chassis_path_t *plan,
                          const chassis_kf_params_t *params,
                          chassis_kf_bound_t *out);

#endif // EST_CHASSIS_KF_H