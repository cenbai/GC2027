#ifndef CHASSIS_CHASSIS_CONFIG_H
#define CHASSIS_CHASSIS_CONFIG_H

#include "zdt_motor.h"   // ZDT_EMM_COUNTS_PER_REV（编码器计数/圈的唯一权威定义）

// ══ 底盘全部物理/控制常数：唯一来源 ═══════════════════════════════════
// 单位写进名字：_MM / _MM_S / _DEG / _DPS / _MS / _RPM / _PX。
// 纪律：一次一变量；改完必须实机验证并在 docs/实测/ 留记录；运行时调参走协议 RAM。
// 坐标系/角度约定见 docs/底盘固件架构与编码规范.md §五。

// ── 机械几何（实测 2026-09）────────────────────────────────
// 本段与下段可用 build_flags -D 覆盖（platformio.ini 有示例），故逐个 #ifndef 保护。
#ifndef WHEEL_DIAMETER_MM
#define WHEEL_DIAMETER_MM   100.0f
#endif
#ifndef WHEEL_TRACK_MM
#define WHEEL_TRACK_MM      227.0f   // 左右轮中心距
#endif
#ifndef WHEEL_BASE_MM
#define WHEEL_BASE_MM       185.0f   // 前后轮中心距
#endif
#ifndef TURN_RADIUS_MM
#define TURN_RADIUS_MM      216.0f   // 原地转向等效半径（90° 命令实测 61° 反解，2026-09-30）
#endif
#ifndef WHEEL_MAX_RPM
#define WHEEL_MAX_RPM       3000.0f  // ZDT X42S 物理上限（速度模式命令限幅用）
#endif

// ── 速度标定：命令与里程计同源（卷尺 A/B 定标 2026-10-05 / 2026-10-01）──
#ifndef MOVE_GAIN_F
#define MOVE_GAIN_F         0.9790f  // 前进方向：实际位移/编码器读数
#endif
#ifndef MOVE_GAIN_L
#define MOVE_GAIN_L         0.9627f  // 横向（车体左）
#endif

// ── ZDT 驱动器参数 ────────────────────────────────────────
#define MOTOR_ACCEL         200      // ZDT 加减速档（手册 §5.3.7；200 ≈ 1870mm/s²）
// 编码器计数/圈：唯一权威定义在 zdt_motor.h（ZDT_EMM_COUNTS_PER_REV，与 0xFD 命令脉冲
// ZDT_CMD_PULSE_PER_REV 同源），此处只按底盘里程计的 float 口径引用，不复制数值。
#define ENCODER_COUNTS_PER_REV ((float)ZDT_EMM_COUNTS_PER_REV)

// ── IMU 安装/采样 ─────────────────────────────────────────
#define IMU_VERT_SIGN       (+1.0f)  // 垂直轴投影符号（实机 8.6 教训：显式定符号，勿自动猜）

// ── 节拍 ──────────────────────────────────────────────────
#define CTRL_PERIOD_MS      2        // 控制任务周期（参考 zpclyn 2ms 一拍）
#define MOTOR_REFRESH_MS    10       // 四轮帧刷新周期（参考 TIM6 1.5ms×6 槽 ≈ 9ms）
#define ODOM_PERIOD_MS      20       // 编码器轮询/位姿积分周期
#define STATUS_PERIOD_MS    100      // 0x05 状态帧周期

// ── 航向环（参考 zpclyn Chassis_PID：Kp4/Ki0/Kd3，死区 0.5°，限幅 200）──
#define YAW_KP              4.0f     // deg/s per deg
#define YAW_KI              0.0f
#define YAW_KD              3.0f
#define YAW_DEADBAND_DEG    0.5f
#define YAW_MAX_DPS         180.0f   // ω 限幅（deg/s）
#define YAW_SETTLE_TICKS    2        // 误差连续进带拍数（参考"连续两拍误差为 0"）

// ── 动作时间参数（参考 zpclyn MoveOnce/GuiWei）──────────────
#define MOVE_RAMP_MS        200      // 加/减速时长（正弦剖面）
#define MOVE_SETTLE_MS      100      // 动作末端归位（参考 GuiWei 50 拍×2ms）
#define MOVE_DEFAULT_MM_S   300      // 协议速度缺省

// ── 中止条件（两类：传感器无数据的故障检测 + 参考队同款动作超时）──────
#define IMU_STALE_ABORT_MS  500      // 陀螺样本停止更新 > 此值 ⇒ 航向环不可能收敛（传感器故障）
#define ODOM_STALE_ABORT_MS 500      // 里程增量停止更新 > 此值 ⇒ 腿内闭环完成判据不可能成立（编码器/CAN 故障）
#define ALIGN_FRAME_TIMEOUT_MS 2500  // 精定位测量窗内无新视觉帧（相机/链路故障）

// ── 站点精定位（0x16；参考 zpclyn Chassis_SeHuanOrientate 的"测→动→再测"）──
// J = 车体系 px/mm：Δe(px) = J·(Δf, Δr)ᵀ，f=车头前，r=车体右。
// 实机标定 2026-10-20（臂 ψ=180°、伸缩 80mm、升降 100mm 观测位姿）。
#define ALIGN_J0            2.054f   // ∂u/∂f
#define ALIGN_J1            0.094f   // ∂u/∂r
#define ALIGN_J2            0.079f   // ∂v/∂f
#define ALIGN_J3            1.832f   // ∂v/∂r
#define ALIGN_REF_U_PX      133.0f   // 环心参考像素 u
#define ALIGN_REF_V_PX      174.0f   // 环心参考像素 v
#define ALIGN_TOL_MM        8.0f     // 收手量（验收 1cm，留 2mm 余量）
#define ALIGN_SPEED_MM_S    80       // 修正移动限速
#define ALIGN_FRAME_MIN     30       // 每阶段最少有效帧（~59fps ⇒ 0.5s）

// ── 连续路径（0x0C PATH_LEG / 0x1A GOTO_STATION）──────────────────
// 位置 = C2 连续曲线：折线 + 内点 κ 连续圆角（两段回旋线、三角形 κ 剖面，无曲率阶跃）。
// 速度 = 时间最优剖面（|a|、横向 v²κ、限速约束；首末速度 0）。
// 航向 = 与平移切线解耦的梯形 ω（mecanum 边走边转），在路线层给的弧长窗口内走完 Δψ。
// 依据与实测：docs/底盘固件架构与编码规范.md §十二、temp/landing/EVIDENCE.md。
#define PATH_KAPPA_DOT_TARGET   6.5e-5f // 目标 |dκ/ds|，单位 1/mm²（G1：5mm 采样 Δκ≈3.25e-4）。
                                        // 取 6.5e-5 而非 9.0e-5：独立复核按 5mm 弧长重采样实测比
                                        // 名义值高约 12%，9e-5 会贴 5e-4 门槛（2026-10-25 定）。
#define PATH_KAPPA_DOT_HARD     2.0e-3f // 极端紧凑几何的允许上限；超出 ⇒ 该腿不可执行
#define PATH_LAT_ACC_MM_S2      800.0f  // 曲率横向加速度上限：v ≤ sqrt(a_lat/|κ|)
#define PATH_ROT_W_MAX_DPS      180.0f  // 航向角速率上限（梯形 ω 峰值；与 YAW_MAX_DPS 同量级）
#define PATH_ROT_W_TRACK_MAX_DPS 120.0f // 跟踪约束：旋转窗口内 ω 峰值上限 °/s（Lead 2026-10-26 确定性策略）
                                        // 依据：航向环 τ≈80ms ⇒ 滞后 ≈ω_pk·τ；ω_pk≤120° 时 ≈9.6°（旧 180° 时
                                        // ≈14~20° 会把平移方向掰弯）。等价"窗时长 ≥ 1.15×最短旋转时长"量级
                                        // （90° 时 1.15×0.863=0.993s vs 120°档 0.992s；180° 时 1.742s > 1.567s）。
#define PATH_W_DOT_TARGET       495.5f  // 航向角加速度目标 °/s²（物理上限 496.0，float32 留余量）
#define PATH_WHEEL_ACC_MM_S2    1870.0f // 轮速加速度上限（实机标定；ω̇_max = 1870/216 = 496.03 °/s²）
#define PATH_WHEEL_LEVER_MM     216.0f  // 轮加速度杠杆：ω̇(rad/s²)×216mm = 轮线加速度 mm/s²
                                        // 轮加速度需求 = |平移加速度| + |ω̇|×该杠杆，必须 ≤ PATH_WHEEL_ACC_MM_S2
#define PATH_ACC_MM_S2          800.0f  // 平移加速度
#define PATH_DEC_MM_S2          800.0f  // 平移减速度
#define PATH_TURN_MIN_DEG       5.0f    // 航向差小于该值不安排转向
#define PATH_SPEED_DEFAULT_MM_S 600     // 协议未给限速时的默认腿速
// 0x0C PATH_LEG 帧不带 end_h/tail/w0/w1（协议只到 [n][speed][点位]）⇒ Chassis_RunPath 用
// 默认到站航向 = 末段方向、旋转窗口占整腿弧长。腿末留该比例弧长恒航向（w0=0, w1=1-该值），
// 让航向环在腿末 settle 前收稳：孪生同实跑 legs 回放，**相对计划末段方向的跟踪残差** 2.75°→0.52°
// （w1=0.95；w1=0.90 档 0.27°），代价≈0（旋转仍在窗口内完成、v_scale=1；终点 Map 约 +7mm trade-off）。
// 注意跟踪残差 ≠ 验收口径：1 点腿的计划末段方向可被 Map 起点漂移带偏（几何项，P1 不修）。0x1A 腿带显式 w0/w1。
// 该默认窗口服务当前验收/过渡期生产通路（桥 /run → 0x0C PATH_LEG），不是仅调试。
#define PATH_RUN_TAIL_FRAC      0.05f   // 腿末恒航向尾段占弧长比例（5%）。10% 会压缩大转角腿的旋转窗口、把 ω_pk 顶高（leg5 180° 腿实测 -41.69°/819mm 失控），禁止增大

// ── 连续路径执行闭环（腿内轨迹跟踪；用户 2026-10-26 裁决"轨迹必须闭环"）──────
// 语义：位置闭环在**本腿里程**上（腿起点为原点的车体系位移经实测航向旋到场地轴向），
// 不读 Map 绝对位姿；闭环量 = 沿程弧长 s 与横向误差（由里程位置投影路径得到）。
// 完成判据 = 里程位置到达计划终点（位置判据），而不是墙钟到点即停。
#define PATH_TRACK_LOOKAHEAD_MM 60.0f   // 纯追踪前视距离（沿路径切线方向量）
#define PATH_TRACK_END_TOL_MM   1.5f    // 到达计划终点的判据（里程位置距终点）
#define PATH_TRACK_CREEP_MM_S   120.0f  // 计划时长走完后若尚未到达：末端爬行速度上限
#define PATH_TRACK_CREEP_GAIN   2.5f    // 末端爬行速度 = 增益 × 距终点距离（mm/s per mm）
#define PATH_TRACK_CREEP_MIN_MM_S 25.0f // 末端最小爬行速度（抵消静摩擦；不是稳定窗/到位复核）
#define PATH_TRACK_CURV_LA_FRAC 0.35f   // 前视距离随曲率缩短：la ≤ 该值/|κ|（0.35 rad 弧长）
#define PATH_TRACK_LA_MIN_MM    15.0f   // 前视距离下限（过短会随里程噪声左右摆）
// 起步保底与末端收口（速度指令 = 里程域计划前馈 + 起步保底 + creep 收口，不做速度域闭环）
#define PATH_TRACK_LAUNCH_MM    5.0f    // 起步保底生效的弧长范围（起点处计划速度=0，必须给起动力）
#define PATH_TRACK_MIN_MOVE_MM_S 60.0f  // 起步保底速度（mm/s；只在 PATH_TRACK_LAUNCH_MM 内生效）
#define PATH_TRACK_DSDT_WIN_N   6       // 实测里程推进速率 ds/dt 的观测窗 = 6 组里程增量
                                        // （ODOM_PERIOD_MS=20 ⇒ 5 个间隔 = 100ms；单组 20ms 太抖）。
                                        // 只为**航向**速率前馈提供 ds/dt（hr = dθ/ds × ds/dt），
                                        // 不参与速度指令。

// ── 腿内航向环（**主攻**：et 的主因是航向没跟上参考，见 CLOSED_LOOP_TRAJ_DIFF.md §2.4/§2.5）──
// 参考航向的域 = 里程域（Chassis_Path_TAtS 把 s 映射回计划 t）；本区参数只描述"怎么把参考
// 变成前馈"与"控制器要知道多少滞后"，不含任何时间窗/稳定窗判据。
// 执行滞后前馈 lead = v_meas · τ：评估点取"车在 τ 秒后将走到的弧长"，而不是当前弧长。
// 为什么：航向环 = 2ms 控制拍 + ZDT 轮速度环，整体是一个一阶滞后环节；按当前 s 查表前馈
// 永远落后这个环节一个相位。依据 CLOSED_LOOP_TRAJ_DIFF.md §2.4：出窗瞬间的收尾超调形态
// 与一阶滞后一致，τ≈0.13s。这是补偿执行器相位，不是"等稳定"、不是时间窗判据。
// 前馈公式 = ω_plan(s_lead)（**解析**时间域角速率，经 TAtS 映射到 lead 弧长）。
// 已用同 plant 双公式 A/B 裁决（用例 test_heading_ff_formula_ab 每次回归都复跑并打印）：
//          g=1.0（实况）        g=0.78（欠交付，仅鲁棒性参考）
//   τ=0.10  A 4.78  B 3.68      A 3.25  B 5.08
//   τ=0.13  A 3.88  B 2.76      A 2.53  B 5.13     ← 选定 B+0.13
//   τ=0.20  A 5.83  B 6.43      A 3.54  B 5.76
//   （A = dθ/ds·v_meas，B = ω_plan；指标 = max|h − 计划在该弧长航向|，单位度）
// 按 g=1.0 选型（机轮速交付 ≈100%，g≈1 才是真实工况）：B 比 A 优 29% ⇒ 采纳 B。
// g<1 时反过来是 A 更贴（A 用实测速率、B 高估 1/g 倍），差异随欠交付加剧 ⇒ 若实机出现
// 明显欠交付，先查轮速标定，不要为了让 A 好看而换公式。
// τ 取 g=1.0 档最优点 0.13s：lead=0 → 6.8°、0.05 → 6.7°、**0.13 → 2.76°（最优）**、
// 0.20 → 6.43°；改前的弦差分前馈同 plant 是 8.2°。实机若整体滞后更大，τ 是唯一要动的旋钮。
// 注意：lead 只前移**评估点**，不加 τ·ω̇ 二次项（那是把同一相位重复计入）。
#define PATH_TRACK_YAW_TAU_LEAD_S 0.13f
// 前馈增益（1.0 = 完全按计划的 ω_plan 前馈）。单留常量供实机 A/B：>1 会把滞后补过头成超前。
#define PATH_TRACK_YAW_FF_GAIN   1.0f


// ── 站点声明区（0x1A 起点接受模型；见 temp/design/STATION_OFFSET_PLAN.md）──────────
// 站点标称点 ± ROUTE_ST_ZONE_MM 的轴对齐方形 = 车体停靠时占据的 300×300 区域。
// 物理含义：车心相对停靠点的允许残差——超过半个车体就不算"停在站点上"（取放/扫码不成立），
// 应由任务层用视觉量测 + 0x06 带航向重锚处理，而不是让规划器继续按站点出发。
// 依据：台架 2026-10-25 八段链实测到站位置残差 23~120mm（<150，余量 25%）。
#define ROUTE_ST_ZONE_MM        150.0f  // 站点声明区半宽（= 车体半宽 ROUTE_CAR_HALF_MM）
// 站点声明区航向容差：航向死区 0.5° + 台架到站航向残差 ≤0.46° ≈ 1.0°；
// 1° 对应车体包络增量 = 150·(cos1°+sin1°−1) ≈ 2.6mm，远小于声明区半宽。
#define ROUTE_ST_ZONE_DEG       1.0f    // 站点声明区航向容差

// ── 有向腿 2D 滚动均值校正（Chassis_Learn.cpp）────────────────────────────────
// 补的是 0x16 暴露的**物理**落点偏差中**系统性**的那一部分（Map 每站被硬重锚到标称，
// 但车体物理上仍偏）。纯前馈：c 加在该有向腿的目标点上，下次 0x1A 规划时应用并重跑扫掠。
//
// 为什么是"滚动均值 + 显著性门"而不是逐样本 ILC（11 轮 22 个 code=0 样本实测）：
//   · 0x16 残差约 **70% 是逐腿随机滑移**（σ ≈ 30~38mm）；
//   · 4→5 常值分量不显著（均值 (8.7,−0.4)mm，CI 跨 0）；5→4 显著（(29.7,24.7)mm）；
//   · 单次 |e|≤20mm 在统计上不可稳定达成（bootstrap 10~16%）。
//   ⇒ 逐样本学习会把随机滑移也学进补偿；本设计只吸收"跨多轮仍在"的分量，
//     随机滑移靠 N 平均与方差门自然滤掉，**不靠学习消除**。
//
// 判据（**2D 合成门**，唯一启用依据）：
//   t_2D = |mean(u)| / (hypot(sd_ux, sd_uy)/√N)，u = w + c（w=c_comp），sd 为 n−1 标准差、
//   **全程累计**（非窗口）。N ≥ LEARN_MIN_N 且 t_2D > LEARN_T_GATE 才启用（c = mean(u)）。
//
// 门槛为何是 N≥8 且 t≥3（cl-twin 纯噪声蒙特卡洛仿真）：
//   · N≥3 + t>2   ⇒ 纯噪声下误启用率 26~38%（4→5 那种"本不该学"的腿会被误启用）；
//   · **N≥8 + t≥3 ⇒ 误启用率降到 1.5~4.5%**；
//   · 且与共享向量兼容：5→4 在 N=10、t_2D=3.03 时启用；4→5 历史峰值仅 1.92，永不启用。
//   N 门槛同时保证"前 7 轮天然无补偿"——验收的基线段不需要额外开关。
//
// 红线：不设"收敛才成功"的判据、不设次数/时长配额；样本不足/不显著时补偿=0（等价原行为）。
#define LEARN_MIN_N         8        // 启用所需最少样本数（同时=验"基线段"长度：前 7 轮无补偿）
#define LEARN_T_GATE        3.0f     // 2D 合成门阈值 t_2D > 3。**不因验收困难而降低**
#define LEARN_COMP_MAX_MM   50.0f    // 补偿总量上限（4↔5 验证工况；向量模长，等比缩放不改方向）
#define LEARN_E_LIMIT_MM    200.0f   // 单样本模长超此值 ⇒ 不进统计（换站/顶撞/视觉误检）
#define LEARN_BAD_STREAK_LATCH 2     // 连续异常样本达到该次数才 latch frozen（单次可能是偶然）
                                     // 复位事件（0x06/0x11/0x12）会解除 frozen
// 应用开关默认值：1 = 启用施加。**不新增协议帧**：施加与否完全由上面的门槛自动决定
// （不显著 ⇒ 补偿恒 0 ⇒ 等价原行为；显著 ⇒ 自动生效）。验收的"基线/学习/冻结"只是
// 分析分段，不是固件状态机。
#define LEARN_APPLY_DEFAULT_ENABLE 1
// 补偿后目标点的软钳容差：规划器的 rt_nearest_in 若把目标移动超过该值、或扫掠余量比名义
// 劣化超过 LEARN_MARGIN_TOL_MM，本次补偿判"未应用"并回退名义目标（只换规划输入，不重试运动）。
#define LEARN_TARGET_SHIFT_TOL_MM  1.0f
#define LEARN_MARGIN_TOL_MM        2.0f

// ── 位姿误差估计（EKF；**占位初值，待实机实测标定**）───────────
// 已接估计层（Map 同步预测 + 0x16 站点硬重锚 + 0x17 航向量测）；
// 未接 2ms 控制环、不参与到位/失败判定、不写回 Map；参数未重标定（本轮不动 Q/R/P0）。
// 标定方法与"如何从实测反推这些值"见 docs/底盘固件架构与编码规范.md §十三；
// 标定前这些数不得当作设计判据。
// ── KF 噪声参数（2026-10-23 实机标定；依据 docs/实测/2026-10-22-转向误差标定.md）──
// ⚠ 2026-10-22 那批数（q_odom=0.8 / P0_xy=25）是在「零偏冻结、静止 yaw 恒速膨胀」的固件上取的：
//   幻影航向漂移把里程计旋出位置误差（长腿创新 13~14mm），全部被记进了轮式噪声 ⇒ 量级虚高。
//   零偏链修好（窗判据 + 在线微调）后重测：位置创新 0.4~14.1mm、按轴 ν²=38mm² vs S=954mm²（NIS 0.06）。
// 方法：原地转圈（4×90° 绝对 TURN_TO）×15 样本/批，三环臂定位给物理真值，
//       陀螺/轮速航向走 0x3D，点集误差走 0x3E，每批由 temp/kf_calibrate.py 换算。
// 标定路径：先修陀螺标度（IMU_GYRO_SCALE，属性系统性误差），再按残余散差定这些方差——
// 反过来（用放大 q 去盖系统性漂移）只会让滤波既迟钝又不一致。
#define KF_Q_ODOM_MM2_PER_MM   0.04f    // 轮式位移噪声密度（mm²/mm）：漂移修好后 5 腿实测
                                        // 长腿 L≈2400mm 侧 |ν|²/2≈100mm² ⇒ q≈0.04；短腿 L≈400~800mm
                                        // 侧 |ν|²/2=0.1~2.6（上界）⇒ 取 0.05（旧 0.8 是幻影漂移的产物）
#define KF_Q_HEADING_DEG2_PER_S 0.003f  // 航向随机游走：按新批 ν²=0.730 vs S=2.190 ⇒ 整链缩 1/3
#define KF_Q_SCALE             0.0007f  // 标度残余 1σ：标度修正后 k=1.00026±0.00073（n=15）
#define KF_Q_BIAS_DPS2_PER_S   5.0e-7f  // 零偏随机游走：残余零偏 0.00833 dps，q=(db)²/dt
#define KF_R_STATION_XY_MM2    0.3f     // 站点位置量测噪声 = **0x16 对齐之后**的残差（不是进场残差！
                                        // 进场残差 0.7~15mm 由像素环纠掉）：2026-10-23 短腿 0x06 创新
                                        // |ν|=0.3~0.5mm ⇒ R≈0.3mm²（旧取进场残差 sd 1.43 ⇒ 2.0 偏大 6 倍）
#define KF_R_STATION_HEAD_DEG2 0.29f    // 同批实测：同腿两次 0x17（中间插 LOCATE）的 Δν var=0.37、
                                        // 扣转向死区 0.34² ⇒ R≈0.07；按 ν²/S 整链缩 1/3 取 0.29
#define KF_P0_XY_MM2           1.0f     // 重锚后位置初值不确定度 ≈ 同一残差量级（R 同源）⇒ 1mm²
#define KF_P0_HEADING_DEG2     0.33f    // 同批航向 ν²=0.730 ⇒ P0+R 应 ≈0.7（R 取 0.29 ⇒ P0≈0.33）
#define KF_P0_BIAS_DPS2        1.0e-4f  // 开机零偏清零后残余 0.00833 dps ⇒ 方差 6.94e-05
// 开机航向的**真实**不确定度（播种值只是规划默认，不是可信基准）：±180° 均匀 ⇒ 360²/12。
// 为什么必须大：KF 的零偏增益 K[bias][θ]=P[3][2]/S，S≈P[2][2]+R_head；P[2][2] 小则一次 180°
// 播种差会把零偏推到 0.06dps（2026-10-23 实测 b=0.0601）。用大方差 = 如实声明"开机航向未知"，
// 结构性压制零偏污染，不引入任何门限。
#define KF_P0_HEADING_BOOT_DEG2 10800.0f

// ── 站点三环航向（0x17；三环位姿由 arm 模块 action=8 纯定位提供）─────────
// 三环线在臂系的方向角 → 航向误差；参考角是标定常量（吸收臂系安装角与站点摆位）。
// 量测质量判据来自 arm 三环实测：环心距 150mm；修正后共线残差 3.65mm、间距 146.7/145.0。
// 线角→航向误差符号。**2026-10-22 实机定符号为 −1**：车被 TURN(12) 转过（地图航向 +11.78，
// 该值由 IMU 闭环+已标定标度保证）时，三环线实测 psi 从 −91.63 变到 −80.58、ref=−91.32；
// +1 会算成 h_true=−10.75（与真实 +11.78 差 22.5°）⇒ TurnTo(0) 把误差**翻倍**（实测"越纠越偏"）；
// −1 算成 h_true=+10.75 ≈ 真实，TurnTo(0) 才把它转回来。
#define STATION_HEADING_SIGN              (-1.0f)
// 参考线角：**车头与站点环线平行（即站点标称航向）时，三环线在臂系里的方向角**。
// 它是"重锚能否纠绝对航向"的唯一基准：0x17 的误差 = SIGN*(本常量 − 实测 psi)。
// 为什么必须是常量而不是"首次测量自建立"：复位后第一次测量若自建立，就等于把**当时的
// 物理朝向标成 0**——物理航向偏移被原样留存，重锚只纠位置不纠航向（2026-10-22 实机证实）。
// 标定方法：车按站点摆正（车头朝东、环在车右）→ 复位后跑一次 0x17（此时它会打印
// [ST] psi=... 且 e=0、不转车）→ 把该 psi 写回本常量。之后每次量测都给绝对航向误差。
// 当前值 = 2026-10-22 车按站点摆正后**同一位姿 5 次实测**（−91.309 ×4、−91.389，均值 −91.325，
// sd 0.036°）——这是标定两次的结果：早期 6 批的 −89~−96 散布是"各自自建立参考"导致的，
// 不能当基准；本值落定后每次量测都用它算绝对航向误差（0x17 len==6 可在运行时改，RAM，复位回本宏）。
#define STATION_HEADING_REF_PSI_DEG       (-91.325f)
#define STATION_HEADING_PITCH_TOL_MM      30.0f    // 相邻环心距允许偏差（相对 ARM_RING_PITCH_MM）
                                                   // 实机两站三环：140.0/155.6、145.2/156.0、148.9/147.5
                                                   // （臂位姿映射的纵向比例残差，不影响两端点定线；只作识别合理性）
#define STATION_HEADING_COLLINEAR_TOL_MM  10.0f    // 中点偏离两端点连线的允许值（实测 1.0~7.9mm；3.65mm 为臂模块最佳值）

// ── 航向/IMU ──────────────────────────────────────────────
#define IMU_GYRO_SCALE      1.0018f  // 陀螺标度：2026-10-22 三环真值实测 k=1.00183±0.00066
                                     // （n=15，物理每圈 360.601°/IMU 读数 −359.94°；读数低 0.183%
                                     //  ⇒ 每圈系统性少报 0.66°，15 圈累积 9.9°。见 docs/实测/
                                     //  2026-10-22-转向误差标定.md）。0x12 运行时可改，0x0B 回读真值。
#define IMU_BIAS_MS         1500     // 开机零偏采样窗口（上电必须静止：使用规范，非运行时判据）
// 重标定零偏窗（0x03/0x06 这类"操作者声明静止"的手势上重采软件零偏）：比开机窗长，
// 靠样本数把均值噪声压下来（实测单样本 σ≈0.09dps ⇒ n≈1000 时 σ_mean≈0.003dps≈0.17°/min）。
// 重采期间用旧零偏继续积分、窗满原子切换 —— 不冻结积分、不写模块黑箱寄存器。
#define IMU_BIAS_RECAL_MS   10000
// 零偏窗有效性（标定条件，不是运行时保护；判据只看陀螺信号本身，不看车辆状态）：
// 样本数下限 + 窗内极差上限。含真实转动的窗一律作废重开 —— 桥在 0x06 后只等 0.4s 就发第一步，
// 10s 重采窗几乎必然横跨首个动作，不判有效就等于把"窗内扫过的转角/窗长"冻成零偏。
#define IMU_BIAS_MIN_N            60
#define IMU_BIAS_STILL_SPAN_DPS   0.8f
// 在线零偏微调（2026-10-20 bcac049 全盘重写时被删掉的机制；2026-10-23 实机确认它是
// "静止 yaw 不漂"的唯一保证）：每 IMU_BIAS_TRACK_MS 用同一静止判据的**残差**窗把零偏朝
// 传感器真实零点推 K 步 ⇒ τ = TRACK_MS/K。它做两件冻结常量做不到的事：
//   ① 脱离模块 1 LSB = 2000/32768 = 0.061 dps = 3.66°/min 的量化栅格。实测同版固件连续
//      上电，1.5s 开机窗的均值在 −0.0488 / −0.0579 / −0.0696 dps 之间散（散布 0.021 dps =
//      1.25°/min），而三次漂移都能被反推到同一个真零点 ⇒ 窗均值不能冻成常量。
//   ② 跟随模块状态相关的慢漂（微调后零偏稳定在 −0.060±0.004 dps，与独立反推的真零点一致）。
// 窗内 |残差均值| 上限是防"把真实转动吃进零偏"的关键：真实转动（起步几十 dps）远大于它。
#define IMU_BIAS_TRACK_MS         4000
#define IMU_BIAS_TRACK_K          0.5f
#define IMU_BIAS_STILL_MEAN_DPS   0.15f
// 微调窗另用**更松**的极差上限：实测静止微调窗的极差会被噪声尖峰顶到 1.946 dps，而同一窗
// 的 |残差均值| 只有 0.001 —— 用 0.8 会把这类窗误杀，微调可用率下降、零偏退回冻结常量。
// 真实转动由 |残差均值| ≤ 0.15 挡住；极差这里只需挡"整窗被扰动/被撞"。
#define IMU_BIAS_TRACK_SPAN_DPS   2.0f
#define IMU_BIAS_TRACK_STEP_MIN_DPS 1.0e-4f  // 步长小于此视为已收敛（也不刷 KF 零偏代际）
#define IMU_RATE_PERIOD_MS  2        // IMU 采样/积分任务周期

// ── CAN 总线（TWAI）故障快速失败 ────────────────────────────
// 总线无电时每个 TX 吃满 50ms 超时会把主循环拖到 ~2Hz：连续失败到这个次数后进
// bus-down 快速失败（can_send 直接返回 false、不碰 TWAI），每 CAN_TX_PROBE_MS 放行一个探针帧真发。
#define CAN_TX_DOWN_STREAK  5        // 连续 TX 失败次数阈值
#define CAN_TX_PROBE_MS     1000     // bus-down 后探针帧放行间隔（ms）

// ── 地图 ──────────────────────────────────────────────────
#define MAP_BOOT_X_MM       2250.0f  // 上电默认播种启停区1（docs：复位默认位姿）
#define MAP_BOOT_Y_MM       150.0f
#define MAP_BOOT_HEADING_DEG 180.0f  // 上电车头朝西

#endif // CHASSIS_CHASSIS_CONFIG_H
