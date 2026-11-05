#ifndef CHASSIS_CHASSIS_CONFIG_H
#define CHASSIS_CHASSIS_CONFIG_H

#include "zdt_motor.h"   // ZDT_EMM_COUNTS_PER_REV（编码器计数/圈的唯一权威定义）
#include "config/manip.h"    // ARM_VIS_CX_PX/CY_PX：臂端相机工具轴像素（0x16 参考点同源，见 ALIGN_REF_*）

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

// ── 速度标定：命令与里程计同源（F 卷尺 2026-10-05；L 2026-10-28 0x16 端点重标）──
#ifndef MOVE_GAIN_F
#define MOVE_GAIN_F         1.0005f  // 前进方向：**有效**增益（含 500mm/s 停稳尾段的折损）
                                     //   实测：命令 1000mm、地图行程 1016mm；0.9925 时物理 1008mm，
                                     //   取 1.0005 ⇒ 同命令物理 ≈1000mm。诚实口径（物理/编码器）≈0.9847，
                                     //   即里程计会系统性多报 ~1.5%：靠出站/到站重锚兜，肉眼精度 1m 内 ±5mm
#endif
#ifndef MOVE_GAIN_L
#define MOVE_GAIN_L         0.9170f  // 横向（车体左）：实际位移/编码器读数（2026-10-28 卷尺：395 ÷ (379/0.88)）
                                     // 2026-10-28 600mm/s、MoveOnce 里程闭环后按两端 0x16
                                     // 残差反解（P/O≈0.95，k=0.9252×0.95≈0.88）
#endif

// ── ZDT 驱动器参数 ────────────────────────────────────────
#define MOTOR_ACCEL         200      // ZDT 加减速档（手册 §5.3.7；200 ≈ 1870mm/s²）
// 加减速档 → 轮线加速度（mm/s²）：与 MOTOR_ACCEL 同一件事的线量纲写法，供平移剖面的
// 刹车包线使用。改档必须同批改本值：剖面的减速度比驱动器能力更陡 ⇒ 轮子跟不上，
// 包围律算出的"刚好停在目标"会变成"冲过目标还在滑行"。
#define MOTOR_ACC_MM_S2     1870.0f
// 编码器计数/圈：唯一权威定义在 zdt_motor.h（ZDT_EMM_COUNTS_PER_REV，与 0xFD 命令脉冲
// ZDT_CMD_PULSE_PER_REV 同源），此处只按底盘里程计的 float 口径引用，不复制数值。
#define ENCODER_COUNTS_PER_REV ((float)ZDT_EMM_COUNTS_PER_REV)

// ── IMU 安装/采样 ─────────────────────────────────────────
#define IMU_VERT_SIGN       (+1.0f)  // 垂直轴投影符号（实机 8.6 教训：显式定符号，勿自动猜）

// ── 节拍 ──────────────────────────────────────────────────
#define CTRL_PERIOD_MS      2        // 控制任务周期（参考 zpclyn 2ms 一拍）
#define MOTOR_REFRESH_MS    10       // 四轮帧刷新周期（参考 TIM6 1.5ms×6 槽 ≈ 9ms）
#define MECANUM_ODOM_DELTA_MAX_MM 1200.0f // 单组里程增量合理性上限（只挡编码器天文数字读数）：
                                          // 20ms 正常组 ≤20mm@1000mm/s；CAN 抖动时一组可能延迟到 ~1s，
                                          // 80mm 会把合法增量当异常丢掉（实测 600mm/s 蟹行丢掉 82.9mm ⇒ Map 少 83mm）。
                                        // 超过即判编码器异常读数，丢弃该组并重新锁存基准（否则一拍能把 Map 打到几亿毫米）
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
#define MOVE_RAMP_MS        200      // 起步加段时长（正弦剖面；只用于起步，减速由刹车包线给）
#define MOVE_SETTLE_MS      100      // 动作末端归位（参考 GuiWei 50 拍×2ms）
#define MOVE_DEFAULT_MM_S   300      // 协议速度缺省
// 平移收口（位置判据）：速度律 v = min(正弦起步前馈, √(2·MOVE_BRAKE_MARGIN·MOTOR_ACC_MM_S2·剩余距离))，
// 完成判据 = 里程位置到目标（|剩余距离| ≤ MOVE_END_TOL_MM）。
// 为什么减速必须由**剩余距离**反解：驱动器按 MOTOR_ACCEL 跟随，剖面若按墙钟减速、
// 且减速度比 MOTOR_ACC_MM_S2 更陡，轮子跟不上 —— 剖面结束时车还在滑行，位置判据
// 无从生效（受限 plant 实测：500mm/s 下 250mm 命令实走 271mm、直行/蟹行同幅 +21mm）。
// 500mm/s 时正弦峰值加速度 = π/2·V/T_ramp = 3925mm/s²，是驱动器能力的 2.1 倍。
#define MOVE_BRAKE_MARGIN     0.5f   // 刹车包线裕量：v_brk = √(2·a_brake·剩距)，
                                     // a_brake = 裕量·MOTOR_ACC_MM_S2 / 轮速杠杆。
                                     // 1.0 时命令减速度恰好等于驱动器能力 ⇒ 速率环永远饱和、
                                     // 跟不上曲线（受限 plant 实测 +9.4mm 过冲）；留裕量后
                                     // 命令减速度 < 驱动器能力，轮速才能真正贴合包线。
                                     // 杠杆 = |车体系前分量|+|车体系左分量|（纯直行/蟹行 1.0，
                                     // 45° 斜行 √2）：驱动器限幅加在轮上，四轮速是两分量之和。
                                     // 0.5 ⇒ a_brake=935mm/s²：2026-10-29 实机反推驱动器实际减速度
                                     // ≈1000mm/s²（0.7 档 1309 时每段冲过 2.5~4%、20~40mm）。
#define MOVE_END_TOL_MM       1.5f   // 到位容差（里程位置与目标的差）
#define MOVE_CREEP_MIN_MM_S   25.0f  // 起步/收尾最小速度（抵消静摩擦）

// ── 中止条件（两类：传感器无数据的故障检测 + 参考队同款动作超时）──────
#define IMU_STALE_ABORT_MS  500      // 陀螺样本停止更新 > 此值 ⇒ 航向环不可能收敛（传感器故障）
#define ODOM_STALE_ABORT_MS 500      // 里程增量停止更新 > 此值 ⇒ 距离域完成判据不可能成立（编码器/CAN 故障）
#define ALIGN_FRAME_TIMEOUT_MS 2500  // 精定位测量窗内无新视觉帧（相机/链路故障）

// ── 站点精定位（0x16；参考 zpclyn Chassis_SeHuanOrientate 的"测→动→再测"）──
// J = 车体系 px/mm：Δe(px) = J·(Δf, Δr)ᵀ，f=车头前，r=车体右。
// 实机标定 2026-10-20（臂 ψ=180°、伸缩 80mm、升降 100mm 观测位姿）。
#define ALIGN_J0            2.054f   // ∂u/∂f
#define ALIGN_J1            0.094f   // ∂u/∂r
#define ALIGN_J2            0.079f   // ∂v/∂f
#define ALIGN_J3            1.832f   // ∂v/∂r
// 参考点 = **三环对齐用的工具轴像素**（与 align/scan 完全同源，不另立一份）：
// 0x16 把车拉到"环心正落在夹爪工具轴上"的位置，之后环2 就地精定位的初始残差就是 0。
// 旧的 2026-10-20 标定值 (133, 174) 已过时（与工具轴差 (−31.4, +17.5)px ≈ 车体 18.8mm），作废。
// 换相机/改裁切窗口时本组与 ARM_VIS_CX_PX/CY_PX 同批更新。
#define ALIGN_REF_U_PX      ARM_VIS_CX_PX   // 环心参考像素 u = 工具轴 u
#define ALIGN_REF_V_PX      ARM_VIS_CY_PX   // 环心参考像素 v = 工具轴 v
// 0x16 的标定观测位姿（臂）：J 与参考像素**只在该位姿成立**，进 0x16 前必须先摆到这里
// （换臂/重标 J 时本组与上面的 ALIGN_J*/ALIGN_REF_* 同批标定；同一组标定参数不拆两处）。
// 与桥 app/routine.py 的 OBS_PSI_DEG/OBS_RETRACT_MM/OBS_LOWER_MM 同值（桥侧仅调试端点用）。
#define ALIGN_OBS_PSI_DEG    180.0f   // 转臂命令角
#define ALIGN_OBS_RETRACT_MM 80.0f    // 伸缩收回读数
#define ALIGN_OBS_LOWER_MM   ARM_OBS_LOWER_MM   // 观测高度唯一来源 = config/manip.h 的 ARM_OBS_LOWER_MM
#define ALIGN_TOL_MM        8.0f     // 收手量（验收 1cm，留 2mm 余量）
#define ALIGN_SPEED_MM_S    80       // 修正移动限速
#define ALIGN_FRAME_MIN     30       // 每阶段最少有效帧（~59fps ⇒ 0.5s）
// ── 0x16 自适应步长（2026-11-01 实机）──────────────────────────────────
// 实测像素响应是 ALIGN_J 模型的 2.1~2.3 倍（由逐轮遥测反算）：步长走满模型反解量 ⇒ 每步
// 过冲约 1.2 倍残差 ⇒ 在容差边缘来回摆（v 方向实测 ±16~22px 反复反向），一次 50mm 初始偏差
// 要 9 轮/12.4s，异常样本 19~46s。处置：用"上一步命令 vs 随之变化的像素"在线估 真实/模型
// 增益比 g，步长按 1/g 缩放；第一轮还没有 g 时先走半步（未知增益下的保守阻尼）。
// 停表提前量（mm）：实测 2026-11-01（80mm/s、n=6，命令 10/20/40mm）**每次移动都比命令多走
// 5~10mm，均值 6.8mm，且与命令距离无关** ⇒ 是"到位判据成立"到"车真正停住"的滞后（里程/控制
// 延迟 + 制动滑行），不是比例误差。0x16 每步走满残差 ⇒ 每步过头 ≈6.8mm ⇒ 残差反号 ⇒ 极限环
// （实测 9 轮/12.4s、异常样本 19~46s）。这里按实测值把命令距离前移同样多，交付量才对得上残差。
// 只在 0x16 的闭环步里用：它是"测→走→再测"，补偿值错了下一轮会自己纠回来；不动 /move、/goto。
#define ALIGN_STOP_LEAD_MM    6.8f
#define ALIGN_GAIN_EMA        0.5f   // 增益估计的 EMA 系数（每轮一次观测）
#define ALIGN_GAIN_MIN        0.5f   // 采信下界：比例落带外视为跳帧/误检，不更新估计
#define ALIGN_GAIN_MAX        4.0f
#define ALIGN_GAIN_FIRST_DAMP 0.5f   // 未知增益时首步的阻尼（×0.5）

// ── 默认腿速（协议帧 speed=0 时的兜底）────────────────────────────
// 0x1B FALLBACK_GOTO_STATION 的 speed 字段为 0 表示"未给限速"，用本值作为站间动作的速度。
#define PATH_SPEED_DEFAULT_MM_S 600     // 协议未给限速时的默认速度（mm/s）

// ── 航向误差估计（KF；仅航向状态 [heading_deg, gyro_bias_dps]）───────────
// 已接估计层（Map 20ms 航向预测 + 0x17 三环航向量测）；位置 = Map 里程计纯积分，不经 KF；
// 未接 2ms 控制环、不参与到位/失败判定、不写回 Map/航向基准。
// 标定方法与"如何从实测反推这些值"见 docs/底盘固件架构与编码规范.md §十三；
// 标定前这些数不得当作设计判据。
// ── KF 噪声参数（2026-10-23 实机标定；依据 docs/实测/2026-10-22-转向误差标定.md）──
// 方法：原地转圈（4×90° 绝对 TURN_TO）×15 样本/批，三环臂定位给物理真值，
//       陀螺/轮速航向走 0x3D，点集误差走 0x3E，每批由 temp/kf_calibrate.py 换算。
// 标定路径：先修陀螺标度（IMU_GYRO_SCALE，属性系统性误差），再按残余散差定这些方差——
// 反过来（用放大 q 去盖系统性漂移）只会让滤波既迟钝又不一致。
#define KF_Q_HEADING_DEG2_PER_S 0.003f  // 航向随机游走：按新批 ν²=0.730 vs S=2.190 ⇒ 整链缩 1/3
#define KF_Q_SCALE             0.0007f  // 标度残余 1σ：标度修正后 k=1.00026±0.00073（n=15）
#define KF_Q_BIAS_DPS2_PER_S   5.0e-7f  // 零偏随机游走：残余零偏 0.00833 dps，q=(db)²/dt
#define KF_R_STATION_HEAD_DEG2 0.29f    // 同批实测：同腿两次 0x17（中间插 LOCATE）的 Δν var=0.37、
                                        // 扣转向死区 0.34² ⇒ R≈0.07；按 ν²/S 整链缩 1/3 取 0.29
#define KF_P0_HEADING_DEG2     0.33f    // 同批航向 ν²=0.730 ⇒ P0+R 应 ≈0.7（R 取 0.29 ⇒ P0≈0.33）
#define KF_P0_BIAS_DPS2        1.0e-4f  // 开机零偏清零后残余 0.00833 dps ⇒ 方差 6.94e-05
// 开机航向的**真实**不确定度（播种值只是规划默认，不是可信基准）：±180° 均匀 ⇒ 360²/12。
// 为什么必须大：KF 的零偏增益 K[bias][θ]=P[1][0]/S，S≈P[0][0]+R_head；P[0][0] 小则一次 180°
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
                                                   // （臂位姿映射的纵向比例残差；只作"认对环"的合理性判据）
// 为什么没有"共线残差门"：环1 是 P1=2·P2−P3 的递推点，共线是构造出来的，判它等于形式主义
// （用户 2026-10-31 裁决：两点定线，只保留环心距这一条物理判据）。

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