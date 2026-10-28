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
} chassis_path_t;

// 编译一条腿：wps 为场地系点位（不含起点），起点 = (sx_mm, sy_mm, sh_deg)。
// speed_cap_mm_s <= 0 时用 PATH_SPEED_DEFAULT_MM_S；返回 false = 退化输入/几何不可执行。
// 腿末航向 = 末段方向（末段直线的方向）。
// 旋转时长下界（秒，含 path 层 0.2% 余量）：给定 |Δψ|°，返回按 PATH_W_DOT_TARGET/PATH_ROT_W_MAX_DPS
// 的梯形 ω 最短时长。route 层用它判断"窗口裁到匀速段后是否仍装得下转角"（选窗决策）。
float Chassis_Path_RotDurDeg(float dh_abs_deg);

// 同上，但 ω 峰值上限由调用方给定（° /s）：route 层用 PATH_ROT_W_TURN_TARGET_DPS(90) 反解
// "转角窗长度"与"转弯腿速度"（窗口钉在路径转角，Lead 2026-10-28）。w_cap_dps 必须 >0；
// 物理下界（ω̇ ≤ PATH_W_DOT_TARGET）仍然生效，故结果 ≥ Chassis_Path_RotDurDeg 的值。
float Chassis_Path_RotDurDegAt(float dh_abs_deg, float w_cap_dps);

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

// ══ 最终优化层：Route 折线腿 → 可执行腿（C2/时间/窗口/tail/真实扫掠最终复核）══════
// 职责（用户定案三层架构 Avoid→Route→Path；规范 §十二）：
//   输入 = Route 给的折线腿（点位/到站航向/速度）+ 当前位姿；
//   输出 = 可执行腿契约（wp/end_h/speed + 航向窗口 w0/w1 + tail）或不可行+原因。
//   决定"怎么走"（速度、航向窗口、tail、圆角 λ），不决定"走哪条路"（那是 Avoid/Route）。
//   最终安全裁定：路径层编译出的 C2 曲线，按执行端同一 Chassis_Path_At 逐拍积分扫掠，
//   四个 450×450 静态块按车体 OBB 包络 + **边朝向余量**（外廊侧 25mm / 十字侧 0）复核。
//   雷达点只由 Avoid 消费（用户架构裁决：雷达不进 Route/Path 签名，见规范 §十）。
//   不可行如实返回 false（不重试、不兜底、不放宽）。
//
// 航向语义（契约）：end_h_deg = 到站航向（有效值）；NAN = 本腿**不做航向变化**
//   （保持腿起点航向；多腿计划的中间腿用）。注意与 BuildToW 的 NAN 语义不同：
//   BuildToW 的 NAN = 腿末航向取末段方向（0x0C 调试通路沿用）。
#define CHASSIS_PATH_MAX_LEG   8       // 一次 0x1A 的最大腿数（与 Route 同）
#define CHASSIS_PATH_STATIC_CLEAR_MM  25.0f  // 四个 450×450 静态块车体余量下限（唯一来源）。
                                             // **只加在挨外廊的边**（外廊环带 = 四角块与场边之间）：
                                             // 挨中央十字通行区的边余量 = 0（用户 2026-10-27 裁决：
                                             // 十字通道 400mm，300×300 车在内只能保持航向平移通过，
                                             // 内侧再留 25mm 会压掉可用窗口）。判据实现在 Path 扫掠里，
                                             // Avoid/Route 不拿它选路。
#define CHASSIS_PATH_WIN_S_MIN_MM      2.0f  // 旋转窗口 45° 包络余量下限（G8 生产要求）
#define CHASSIS_PATH_TURN_MAX_DEG    179.5f  // 单点转角绝对值上限：> 此值 = 折返尖点（不可执行）。
                                             // 唯一来源 = 本模块的折返判据；Route 的 relax 否决
                                             // 与"整条单腿尝试"门槛同用这一个口径。
// 纯转向腿（站端原地转）**不经过本模块**：它由 Chassis_Route 的 route_leg_t.pure_turn 显式标志
// 直达执行端（main.cpp 调 Chassis_TurnTo），本模块只编译"能走的位移腿"。

typedef struct {
    uint8_t      n_wp;                              // 2..CHASSIS_PATH_MAX_WP（Path 不产 1 点腿）；
                                                    // pure_turn 腿为 0（无位移腿，main 走 TurnTo）
    uint8_t      pure_turn;                         // 1 = 纯转向腿（Route 显式标志直传；Path 不编译它，
                                                    // 本结构里只带 end_h_deg / est_s 供计划装配与日志）
    chassis_wp_t wp[CHASSIS_PATH_MAX_WP];           // 场地系点位（不含起点；末点 = 准到位置）
    float        end_h_deg;                         // 到站航向；NAN = 保持起点航向
    uint16_t     speed_mm_s;                        // 实际生效腿速（跟踪约束可能下调）
    float        w0, w1;                            // 航向窗口（占该腿弧长比例）
    float        tail_mm;                           // 末段直线入位长度（该段内航向恒定）
    float        h_end_deg;                         // 编译结果的实际腿末航向（下一腿起点航向）
    uint8_t      reason;                            // 0=OK；失败原因见 chassis_path_plan_t.reason 说明
    float        est_s;                             // 该腿计划时长（Chassis_Path_Duration）
    float        len_mm;                            // 折线长度
    // 只读诊断（验收/台架；不进控制）
    float        min_margin_mm;                     // 判据口径最小扫掠余量（≥0 = 合规）
    float        min_static_margin_mm;              // 静态块**物理**最小间距（诊断；未扣边朝向余量）
    float        min_static_clear_mm;               // 静态块**边朝向判据**最小余量（≥0 = 合规；
                                                    // 外廊侧边已扣 CHASSIS_PATH_STATIC_CLEAR_MM，十字侧未扣）
    float        win_s_min_mm;                      // 旋转窗口 45° 包络最小余量（G8）
    float        win_len_mm;                        // 旋转窗口弧长
    float        wheel_acc_ratio;                   // 轮加速度需求/上限（≤1 = 不触发限幅）
    float        rot_w_pk_dps;                      // 旋转 ω 峰值（有符号；0 = 无旋转）
} chassis_path_leg_t;

typedef struct {
    bool    feasible;
    uint8_t reason;      // 0=OK 1=BAD_INPUT 2=NO_WINDOW 3=SWEEP 4=GEOMETRY 5=TRACK
                         // 6=NO_PATH（可通行通道无解；RouteTask 填）
    uint8_t n_leg;
    chassis_path_leg_t leg[CHASSIS_PATH_MAX_LEG];
    float   est_s;        // 逐腿时长 + 每腿停车收尾（MOVE_SETTLE_MS，与执行端一致）
    float   total_len_mm; // 折线总长（含起点→首点）
    // 计划级只读诊断（Path 最终优化结果；取各腿最小值）：
    float   min_margin_mm;        // 判据口径最小扫掠余量（静态块边朝向 25mm/0 已计入）
    float   min_static_margin_mm; // 静态块物理最小间距（诊断）
    float   min_static_clear_mm;  // 静态块边朝向判据最小余量（≥0 = 合规；逐腿阈值同源）
} chassis_path_plan_t;

// 最终优化一条腿：给定折线 + 起点位姿 + 到站航向 + 速度上限。
// 内部流程：到站跟踪约束选速 → 探针编译 → 找 45° 包络安全的航向窗口 → 选 tail →
//   BuildToW 编译 → 轮加速度/G1 门槛 → 真实 At() 逐拍积分扫掠复核（静态块边朝向 25mm/0）。
// 返回 false = 不可行（out->reason 给原因），不产生可执行腿。
bool Chassis_Path_CompileLeg(chassis_path_leg_t *out,
                             const chassis_wp_t *wps, uint8_t n,
                             float sx_mm, float sy_mm, float sh_deg,
                             float end_h_deg, uint16_t speed_mm_s);

// 同 CompileLeg，但**窗口/tail/速度由调用方显式给出**（Route 的腿级可执行性结果）：
//   直接按给定 w0/w1/tail/speed 构建 → 到站跟踪约束（仅下调本腿 speed_eff）→ G1/轮加速度 →
//   **pth_sweep 真实逐拍 OBB 最终扫掠（静态块边朝向 25mm / 十字侧 0）** → 末点/末航向校验。
// 不做窗口搜索、不做候选；Path 仍是最终裁定者（返回 false = 该腿不可执行，原因码同 CompileLeg）。
// 输出与 CompileLeg 同口径：out->w0/w1/tail_mm = 本次实际使用值（当前实现不做 remap；
//   若未来内部 remap，必须在此回报实际值）；speed_mm_s = 实际生效 speed_eff。
bool Chassis_Path_CompileLegToW(chassis_path_leg_t *out,
                                const chassis_wp_t *wps, uint8_t n,
                                uint16_t speed_cap_mm_s,
                                float sx_mm, float sy_mm, float sh_deg,
                                float end_h_deg, float tail_mm,
                                float w0, float w1);

// 圆角切点长（Route 的 staging 用；唯一来源 = 本模块的圆角/λ 口径）：
//   返回"转角 dh_deg 时，G1（5·λ ≤ CHASSIS_PATH_G1_DKAPPA_MAX）门槛内允许的最短切点长"。
// Route 用它判断某个内点是否"太挤"（相邻段短于该值 ⇒ 该点必须当腿端点/拆腿，不能做内点
// 圆角），避免把腿拼成 Path 必然 G1 超标的形状。不是新门槛，只是把 Path 的既有口径外置。
float Chassis_Path_CornerTangentG1MaxMm(float dh_deg);
// 目标 λ（PATH_KAPPA_DOT_TARGET）下的切点长 T_ref：Route 用它在估计"圆角内切点"位置时
// 判断该内点圆角是否会把车体带进静态块 25mm 之内（进则必须拆腿/当端点，不能做内点圆角）。
float Chassis_Path_CornerTangentTargetMm(float dh_deg);

// 静态几何评估（Route 的 staging 用；唯一来源 = 本模块的静态块/25mm/45° 包络口径）：
// 返回 (x,y) 处"原地转向是否放得下"的保守余量（mm，≥0 可转）。判据 = 车体 300×300 的
// 45° 包络（含边界）对四个静态块按**边朝向**余量（外廊侧 25mm、十字侧 0）取余量。
// Route 只拿它挑"宽区转向点/拆腿"，不重复定义静态几何常量（口径单一来源）。
float Chassis_Path_StaticRotMargin(float x_mm, float y_mm);

// 中央十字通行区判定（用户 2026-10-27 裁决；口径单一来源）：四角块之间两条 400mm 通道 + 交点。
// 十字内强制禁止任何航向变化（300×300 车在 400mm 通道内转不开）：Route 用它排除转向腿，
// Path 用它过滤航向窗口；Route/测试不得各自复制区域定义。
bool Chassis_Path_InCrossZone(float x_mm, float y_mm);

// 静态块余量查询（诊断/验收用；与扫掠判据同源，避免测试自己复制 25mm 口径）：
//   Chassis_Path_StaticClearMm = **边朝向判据口径**（外廊侧边扣 25mm、十字侧 0）⇒ ≥0 = 合规；
//   Chassis_Path_StaticGapMm   = **物理**距离（不扣任何余量）。
// h_deg 为车体航向（车体 OBB 真实姿态）。
float Chassis_Path_StaticClearMm(float x_mm, float y_mm, float h_deg);
float Chassis_Path_StaticGapMm(float x_mm, float y_mm, float h_deg);

// 计划装配（RouteTask 用；由 Path 统一维护腿列表与计划级诊断，避免调用方各自算口径）：
//   PlanReset：清空计划；PlanAddLeg：追加一条已编译腿并更新 est_s/total_len/极小余量。
void Chassis_Path_PlanReset(chassis_path_plan_t *plan);
void Chassis_Path_PlanAddLeg(chassis_path_plan_t *plan, const chassis_path_leg_t *leg);

#endif // CHASSIS_CHASSIS_PATH_H
