#ifndef CHASSIS_CHASSIS_PATH_H
#define CHASSIS_CHASSIS_PATH_H

#include <stdbool.h>
#include <stdint.h>

// ══ 连续路径：点位序列 → 时间参数化执行计划（一条腿）══════════════════════
// 职责：把路线层给的场地系折线编译成「时间 → (世界系速度, 参考航向, 参考航向速率,
// 路径曲率)」，供执行端每 2ms 查表。坐标/单位：场地系 x 右、y 下，heading = 车头场地
// 视觉角（0=东，90=南，180=西，270=北）；mm / mm·s⁻¹ / deg / deg·s⁻¹ / deg·s⁻² / s。
//
// ── 运动模型（2026-10-25 用户定案 + Lead 裁决，取代旧"折线+恒半径圆弧"）──
// ① 位置路径 = C2 连续曲线：**折线 + 内点 κ 连续圆角**。
//    每个内点尖角换成一段 κ 线性变化的过渡（两段回旋线：κ 从 0 线性升到 κ_pk 再线性降回 0，
//    即"三角形 κ 剖面"），目标斜率 |dκ/ds| = 6.5e-5 1/mm²（5mm 采样 Δκ≈3.25e-4；独立复核按
//    5mm 重采样/插值实测约高 12% ⇒ ~3.6e-4，对 5e-4 门槛留 ~28% 余量）。
//    为什么不对折线直接做插值样条：C2 曲线若要"过"90° 尖角顶点，必须在
//    角点前后做 S 形反向曲率摆动 ⇒ |dκ/ds| 超一个量级、峰值 κ≈0.024（R≈41mm，实车不可执行）；
//    圆角切入折线 ≤~40mm（90° 时 39mm）正是"最短路径"方向，安全性由路线层用**真实编译路径**
//    逐拍 OBB 扫掠复核（不靠"过点"保证）。依据 + 实测：temp/design/LANDING_CONTRACT.md
//    （Lead 2026-10-25 裁决：内点尖角允许圆角，起点/终点/共线点仍精确）。
//    · 起点/终点精确；2 点腿 / 共线点 = 精确直线；末段 tail_mm 内 κ=0（直线进近）；
//    · 圆角切点长 T(转角, λ) 固定律（T ∝ 1/√λ；90°→185mm、45°→114mm、18°→70mm @λ=6.5e-5），
//      再按相邻直线段可用长自适应加大 λ（缩短 T）；极端紧凑几何的 λ 会超 G1 门槛，由
//      kappa_slope_max_1_mm2 字段如实反映（route 层用真实编译路径扫掠复核拦下不合格几何）。
//    · tail 与末段：末段 tail_mm 保持精确直线（κ=0），最后一个内点的圆角只允许占用末段前
//      (末段长 − tail_mm) 的长度；装不下就加大该角 λ，仍装不下则返回 false（不把圆角推进 tail）。
//    · C2：直线↔圆角、升↔降 κ 都连续（κ 连续 ⇒ 位置二阶连续）；无自交/尖点
//      （|转角|>179.5° 的折返按退化输入拒绝）。
// ② 速度 = 时间最优剖面：v ≤ 限速，|a| ≤ PATH_ACC/DEC，横向 |v²κ| ≤ PATH_LAT_ACC，
//    腿首末速度 0；按弧长均匀网格做前向/后向可达性传播。速度表按 1/16 mm/s 量化、只用
//    floor 降低 ⇒ 约束在存下来的数上严格成立（v² 段内线性 ⇒ a=(v_{j+1}²−v_j²)/(2ds)）；
//    量化损失 <0.03%（1mm/s 分辨率会让 1200mm 直线腿慢 0.2%，计时不可接受）。
//    ∫v dt = 整腿弧长严格成立（段内 v(t) 线性、时长取 2ds/(v_j+v_{j+1})）⇒ 末点精确。
// ③ 航向 = 与位置解耦的梯形 ω（mecanum 可任意方向平移、边走边转）：
//    在路线层指定的**弧长窗口** [w0_frac·L, w1_frac·L] 对应的时间区间内完成 Δψ，
//    两端 ω 回 0（斜率 ≤ 496°/s²、峰值 ≤ 180°/s），∫ω dt = Δψ 严格，窗口外 ω=0；
//    tail_mm 段内航向恒为到站航向。窗口时长装不下 Δψ 时对**整腿限速二分**（v_scale<1，
//    如实反映在 total_s / v_scale 上）。
// 纯逻辑模块：不依赖 Arduino/FreeRTOS/Map；无堆、无 STL；纯函数、确定性；不读反馈。
// 禁止：状态机、运行时安全网/重试/超时、按位姿判到位。

#define CHASSIS_PATH_MAX_WP     14                              // 单帧协议点位数上限（LINK_MAX_PAYLOAD=64）
#define CHASSIS_PATH_MAX_NODE   (CHASSIS_PATH_MAX_WP + 1)       // 节点 = 起点 + 点位
#define CHASSIS_PATH_MAX_SEG    CHASSIS_PATH_MAX_WP             // 段数（≤ 点数）
#define CHASSIS_PATH_MAX_PIECE  (CHASSIS_PATH_MAX_SEG * 3)      // 直线段 + 每拐角 2 段回旋线（≤42）
#define CHASSIS_PATH_MAX_SAMP   144                             // 速度剖面弧长网格区间数上限

typedef struct { float x_mm, y_mm; } chassis_wp_t;   // 场地系点位（不含起点）

// 一段"κ 线性"路径：κ(s) = k0 + (k1−k0)·(s−s0)/len；直线段 k0=k1=0。
// 切线角 θ(s) = θ0 + ∫κ ds（解析），κ 连续 ⇒ 位置 C2。
typedef struct {
    float len_mm;      // 该段弧长
    float k0_1_mm;     // 起点曲率 (1/mm)
    float k1_1_mm;     // 终点曲率 (1/mm)
} chassis_path_piece_t;   // 12B

typedef struct {
    bool    built;                 // 编译成功
    uint8_t n_wp;                  // 输入点位数
    uint8_t n_piece;               // 路径段数
    uint8_t n_samp;                // 速度剖面弧长网格区间数 N（s_j = j·L/N）
    uint8_t has_rot;               // 是否有航向旋转（= 1 时 rot_* 有效）
    uint8_t n_ph;                  // 兼容字段：built ⇒ 1（Chassis_KF_PlanBound 只用它判"计划可用"）
    float   total_s;               // 整腿时长
    float   len_mm;                // 整腿弧长 L
    float   v_scale;               // 实际限速 / 请求限速（<1 = 为装下航向窗对整腿降速）
    float   v_max_mm_s;            // 实际生效限速
    float   h_start_deg;           // 腿起点航向（= 输入 sh）
    float   h_end_deg;             // 腿末航向（NAN 输入时 = 末段方向）
    float   tan_start_deg;         // 路径起始切向（场地视觉角；与车头航向解耦）
    // 航向梯形 ω：t<rot_t0_s 恒 h_start，t>=rot_t1_s 恒 h_end，窗内梯形
    float   rot_t0_s, rot_t1_s;
    float   rot_w_pk_dps;          // 峰值角速率（有符号）
    float   rot_w_ramp_s;          // 单侧斜坡时长（0 = 不转）
    float   rot_dh_deg;            // 有符号总转角（wrap180 最短方向；±180 统一固定 +180）
    // 轮加速度预算（Lead 2026-10-25 裁决）：旋转斜坡期需求 = 窗口内线性加速度 + |ω̇|·216mm，
    // 必须 ≤ PATH_WHEEL_ACC_MM_S2（否则 Mecanum 逆解被限幅 → 单侧截断 → 沿程短走）。
    float   rot_w_dot_dps2;          // 实际采用的 ω̇（预算不足时会从 PATH_W_DOT_TARGET 下调）
    float   wheel_acc_demand_mm_s2;  // 旋转期轮加速度需求峰值（无旋转 = 0）
    float   wheel_acc_ratio;         // 需求 / PATH_WHEEL_ACC_MM_S2（≤1 = 不触发限幅）
    // 诊断（不进控制；供 host 回归/独立复核记录）
    float   kappa_slope_max_1_mm2; // 实际最大 |dκ/ds|（G1 = 5mm 采样 max|Δκ| ≈ 5·该值）
    float   kappa_peak_1_mm;       // 峰值 |κ|
    float   max_inset_mm;          // 圆角把路径切入折线的最大偏离 mm（曲线到折线距离）
    // 几何：n_piece 段 κ 线性路径
    chassis_path_piece_t piece[CHASSIS_PATH_MAX_PIECE];
    // 速度剖面：统一弧长网格 s_j = j·L/n_samp；段内 v(t) 线性、∫v dt = ds 严格
    float    t_samp[CHASSIS_PATH_MAX_SAMP + 1];   // 节点累计时间
    uint16_t v_samp[CHASSIS_PATH_MAX_SAMP + 1];   // 节点速度（mm/s，整数）
    // 兼容字段（Chassis_KF_PlanBound 读 ph[0].h0_deg 作名义起点航向）：新代码不要用。
    struct { float h0_deg; } ph[1];
} chassis_path_t;

// 编译一条腿：wps 为场地系点位（不含起点），起点 = (sx_mm, sy_mm, sh_deg)。
// speed_cap_mm_s <= 0 时用 PATH_SPEED_DEFAULT_MM_S；返回 false = 退化输入/几何不可执行。
// 腿末航向 = 末段方向（末段直线的方向）。
// 旋转时长下界（秒，含 path 层 0.2% 余量）：给定 |Δψ|°，返回按 PATH_W_DOT_TARGET/PATH_ROT_W_MAX_DPS
// 的梯形 ω 最短时长。route 层用它判断"窗口裁到匀速段后是否仍装得下转角"（选窗决策）。
float Chassis_Path_RotDurDeg(float dh_abs_deg);

bool Chassis_Path_Build(chassis_path_t *plan, const chassis_wp_t *wps, uint8_t n,
                        float speed_cap_mm_s, float sx_mm, float sy_mm, float sh_deg);

// 同上，但指定到站航向 end_h_deg：腿内边走边转（梯形 ω，∫ωdt=Δψ），到站不必原地转。
// 转向窗口默认 = 整条腿（[0,1]）；末段方向与到站航向解耦。
bool Chassis_Path_BuildTo(chassis_path_t *plan, const chassis_wp_t *wps, uint8_t n,
                          float speed_cap_mm_s, float sx_mm, float sy_mm, float sh_deg,
                          float end_h_deg);

// 同上，另指定"末段直线入位长度" straight_tail_mm：该段内 κ=0 且航向恒为 end_h_deg
// （贴墙站点入位必须已经摆正，否则 45° 包络 212mm 会扫出界）。0 = 不需要直线入位。
bool Chassis_Path_BuildTo2(chassis_path_t *plan, const chassis_wp_t *wps, uint8_t n,
                           float speed_cap_mm_s, float sx_mm, float sy_mm, float sh_deg,
                           float end_h_deg, float straight_tail_mm);

// 同上，并把转向限制在**该腿弧长窗口** [w0_frac·L, w1_frac·L]（占整腿弧长的比例）里完成：
// 转向在"已走过 w0·L 到 w1·L 弧长"对应的时间区间内走完梯形 ω；窗口终点被 tail_mm 截断
// （tail 段内航向必须已是 end_h）。为什么按弧长：宽区/窄区是几何量，路线层在 S 空间直接
// 算出可用弧长区间。窗口时长装不下 Δψ 时对整腿限速二分（不扩窗——窄区不能扩）。
bool Chassis_Path_BuildToW(chassis_path_t *plan, const chassis_wp_t *wps, uint8_t n,
                           float speed_cap_mm_s, float sx_mm, float sy_mm, float sh_deg,
                           float end_h_deg, float straight_tail_mm,
                           float w0_frac, float w1_frac);

// 查 t 时刻的执行量：世界系速度（= 速度大小 × 路径切向）+ 参考航向 + 参考航向速率
// + 该时刻路径曲率（1/mm；G1 复核用，执行端不用）。
// t<0 按 0 处理；t>=total_s 输出 v=0、航向=h_end、ω=0。
typedef struct {
    float vx_field_mm_s, vy_field_mm_s;
    float heading_deg;
    float heading_rate_dps;
    float kappa_1_mm;            // 该时刻路径曲率（dθ/ds，航向角增大为正）
} chassis_path_out_t;
void  Chassis_Path_At(const chassis_path_t *plan, float t_s, chassis_path_out_t *out);
float Chassis_Path_Duration(const chassis_path_t *plan);

// ── 弧长几何查询（执行端腿内轨迹闭环用；只读、确定性）──────────────────
// 弧长 s → (切向角 deg, 曲率 1/mm)，s 越界按端点处理。切向角为**未归一**的
// tan_start_deg + ∫κ ds（只保证 cos/sin 正确；不要直接做角度比较/平均）。
void  Chassis_Path_GeomAtS(const chassis_path_t *plan, float s_mm, float *tan_deg, float *kappa_1_mm);
// 弧长 s → 计划时间 t（速度剖面 s(t) 的逆）：把"按时间定义"的航向窗口/前馈搬到
// 里程域执行——腿内位置、航向、速度前馈三者共用同一个弧长进度 s。
float Chassis_Path_TAtS(const chassis_path_t *plan, float s_mm);
// 计划时间 t → (计划速度大小, 计划弧长 s_des)：**诊断/核对用**（不参与指令）。
// 执行端把 v_plan 与 s_des 连同实测速率 v_meas、实测弧长 s_track 一起打进 [D] 行，
// 实机据此核对"计划速度 / 实测推进速率 / 计划弧长进度"三者是否一致。
// t<0 按 0；t≥total_s 输出 (0, len_mm)。
void  Chassis_Path_SVAtT(const chassis_path_t *plan, float t_s, float *v_mm_s, float *s_mm);
// 弧长 s → (计划航向 deg, dθ/ds [deg/mm])：**解析**前馈，替代"前后两点弦差分"。
// 为什么必须解析：dθ/ds = ω(t)/v(t)（链式法则，t = TAtS(s)）。弦差分在窗口首尾各有一个
// 采样宽度的平滑，导致前馈在窗尾提前归零（实测旋转"早收"）、窗首滞后（实测 5° 穿越点
// 晚 +6~+30mm、85° 穿越点早 −22~−57mm；依据 CLOSED_LOOP_TRAJ_DIFF.md §2.3）。
// 解析式在旋转窗的精确弧长边界上给出正确相邻值，两端都不截断。
void  Chassis_Path_HeadingAtS(const chassis_path_t *plan, float s_mm,
                              float *heading_deg, float *dtheta_ds_deg_per_mm);

// 角度归一到 (-180, 180]（本模块与 Chassis 共用同一约定）。
static inline float Chassis_Path_Wrap180(float d) {
    while (d > 180.0f) d -= 360.0f;
    while (d <= -180.0f) d += 360.0f;
    return d;
}

#endif // CHASSIS_CHASSIS_PATH_H