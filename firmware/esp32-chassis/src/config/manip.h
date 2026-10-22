#ifndef CONFIG_MANIP_H
#define CONFIG_MANIP_H

// ── 操纵子系统配置：舵机 4 路 + 臂 ZDT 电机（机械臂/物料盘/雷达收放）────
// 设计全文见 docs/机械臂模块设计.md。
// 引脚按 GC2027PCB-v260921 原理图登记（舵机模块未插、未经电学验证，
// 上电前先万用表核对，见 app/pins.h 警告）。

// ── 舵机引脚（LEDC 通道 0-3，50Hz）──────────────────────────────
#ifndef SERVO_PIN_ARM_ROTATE
#define SERVO_PIN_ARM_ROTATE 14   // 机械臂 SIG：转臂舵机（2026-10-08 起与夹爪路对调，见下）
#endif
#ifndef SERVO_PIN_MAST
#define SERVO_PIN_MAST 12         // 雷达 SIG：雷达收放舵机
#endif
#ifndef SERVO_PIN_TRAY
#define SERVO_PIN_TRAY 13         // 物料 SIG：物料盘舵机
#endif
#ifndef SERVO_PIN_GRIPPER
#define SERVO_PIN_GRIPPER 11      // 夹爪 SIG：夹爪舵机（2026-10-08 起与转臂路对调）
#endif
// ⚠ 引脚与物理舵机的对应（当前实物接线，改线前勿动）：
//   SERVO_ARM_ROTATE(id0) → GPIO14 → 物理【转臂】舵机
//   SERVO_GRIPPER(id3)    → GPIO11 → 物理【夹爪】舵机
//   两条路曾经是 11=转臂 / 14=夹爪，实物对调后必须同步交换上面的宏，
//   否则 id0 会去驱动夹爪、id3 去驱动转臂（语义整体错位）。

// ── 舵机上电默认位（**上电必须进入确定状态，禁止 duty=0 悬空**）────────
// 【2026-10-06 用户定案】四路舵机都没有型号手册、且舵机本身无位置反馈；若上电只写
// duty=0（不输出脉冲）它们就**松轴悬空**，位姿变成任意值，后果按路不同：
//   · 雷达收放（GPIO12）：雷达外参（+175,−75 / β0=180.05°）只在"展开"位成立
//     ⇒ 悬空则**所有障碍场地坐标全错**；还可能扫到自身/支架造出**稳定假障碍**
//     （实机 R7 实测到极差为 0 的假簇，卡在启停区2 出口带 ⇒ 该区永久 DOCK_BLOCKED、无法发车）。
//   · 转臂（GPIO11）：悬空时臂的朝向任意，取放定位失效。
//   · 转盘（GPIO13）/夹爪（GPIO14）：同理会乱。
// 定案：**上电即把四路都驱动到各自的确定默认位**（不依赖上层先发命令），
// 并由固件上报"舵机状态是否已确定"，未确定时不允许真实运行。
// 下面 4 个宏就是各自的默认位；用户口径：未展开/未动作时理应默认 0°。
#ifndef SERVO_BOOT_EN
#define SERVO_BOOT_EN 1               // 总开关：1=按下方各路开关驱动到默认位（0=全部不驱动）
#endif

// ── 各路独立的上电驱动开关（2026-10-08 事故后新增，红线）────────────────
// 【为什么必须按路控制】上电默认位是"首个脉宽**直写跳变**、无斜坡、固件无法中止"的动作
// （servo.cpp write_deg）。对已组装的转臂来说，"上电必定被驱到某个角度"本身就是风险：
//   2026-10-08 实测事故 —— 上电直写把转臂驱向 ARM_ROT_BOOT_DEG，臂大幅转动，
//   夹爪撞上底盘损毁。且该舵机（YANTRS B0850-MGX-E，14bit 编码器位置舵机）铭牌标
//   "180/270/360/Many laps"【多量程且当前值未标明】⇒ 固件按 0-180° 假设发的脉宽，
//   物理落到哪个角度【不可预知】。
// 而雷达收放那一路恰恰必须"上电即确定位"（外参 +175,-75 / β0 只在展开位成立）。
// 两者需求相反 ⇒ 只能按路控制，不能一刀切。
//
// ⚠ 路面效应：某路开关=0 时该路上电不输出脉冲（duty=0 = 舵机松轴）。转臂松轴时臂可能
//   因重力摆动 ⇒ **必须由人工先摆到安全位并有人看管**。这是"驱动到未知角度"与
//   "松轴自由摆动"之间的取舍，当前选后者（因为前者已知会撞）。
#ifndef SERVO_BOOT_EN_ARM_ROT
#define SERVO_BOOT_EN_ARM_ROT 0       // 转臂：**上电不驱动**（用户 2026-10-09 定案，见下方说明）
#endif
// 【2026-10-09 用户定案】转臂那路改为**上电不驱动**：上电直写 0° 在"臂不在 0 位"
// 时就是一次撞机（同一类事故已发生过一次）。**上电后该路舵机的第一个信号只能是
// 臂模块完整校准（0x25 / arm_calibrate）的回 0 信号**；该路舵机因此归属臂模块，
// 其它模块/上位机角度命令都走 ctrl_rotate_to_deg（未校准时拒绝）。
// 夹爪那路保持上电驱动到 SERVO_GRIPPER_OPEN_DEG（90°=张开，松爪防夹料硬拽）。
// 注意：角度是"命令角"，不代表物理绝对角；该路量程/零点仍待标定。
// ⚠ 夹爪角度语义以宏为准：SERVO_GRIPPER_OPEN_DEG=90°（张开安全位）、
//   SERVO_GRIPPER_CLOSE_DEG=10°（夹取）；齿轮重装后必须重新逐档试夹。
#ifndef SERVO_BOOT_EN_MAST
#define SERVO_BOOT_EN_MAST 1          // 雷达收放：**必须**1（外参只在确定位成立）
#endif
#ifndef SERVO_BOOT_EN_TRAY
#define SERVO_BOOT_EN_TRAY 1          // 车载物料盘：上电到槽位 1 基准
#endif
#ifndef SERVO_BOOT_EN_GRIPPER
#define SERVO_BOOT_EN_GRIPPER 1       // 夹爪：上电到张开（90°=最松侧，见 GRIPPER_BOOT_DEG）
#endif
// 夹爪上电默认位 GRIPPER_BOOT_DEG=90°=张开；转臂上电不驱动（ARM_ROT_BOOT_DEG 仅作记录，见下）。

#ifndef ARM_ROT_BOOT_DEG
#define ARM_ROT_BOOT_DEG 0.0f         // 转臂"上电位"记录值（当前开关=0，不生效；开回去前先读上面红线）
#endif
#ifndef TRAY_BOOT_DEG
#define TRAY_BOOT_DEG 0.0f            // 用户定义槽1=0°固定抓取位；上电输出开环命令角。
                                     // ⚠ 0/120/240°按三等分推导，槽2/3方向和安全路径均未实测。
#endif
#ifndef GRIPPER_BOOT_DEG
#define GRIPPER_BOOT_DEG 90.0f        // 夹爪：默认 90°（= 张开侧，安全，且不入镜）。不要写夹取角（14°）：上电就夹紧会堵转
#endif

// ── 舵机脉宽/角度区间（**按路**；实机标定后按路覆盖）──────────────────
// 默认值 500-2500us ↔ 0-180° 是"通用模拟舵机"惯例，本车四路舵机**均未按此验证**：
// 实测型号 YANTRS B0850-MGX-E 铭牌标 "180/270/360/Many laps" 多量程且当前值未标明
// ⇒ 500us 未必是"0°"。**未标定前不得假定这套映射成立**（2026-10-08 事故根因之一）。
#ifndef SERVO_MIN_US
#define SERVO_MIN_US 500
#endif
#ifndef SERVO_MAX_US
#define SERVO_MAX_US 2500
#endif
#ifndef SERVO_MIN_DEG
#define SERVO_MIN_DEG 0.0f
#endif
#ifndef SERVO_MAX_DEG
#define SERVO_MAX_DEG 180.0f
#endif

// ── 转臂舵机：**270° 量程**（2026-10-08 用户定案，修正此前 180° 误配）──────
// 实物为 270° 配置舵机。此前按 0-180° 发脉宽 ⇒ 命令角被压缩到实际行程的 2/3，
// 中位也错（发 90° 实际只到 135° 的一半行程位置上）。现按 270° 全行程映射：
//   500µs ↔ 0°，2500µs ↔ 270° ⇒ 全程线性 2000µs/270° = 7.407µs/°。
// ⚠ 端点语义未逐点复测（此前量角器读数是在 180° 假设下记的），
//   下列 MIN/MAX 是"按 270° 量程 + 同一脉宽区间"的推算值，**待实测复核**。
#ifndef ARM_ROT_MIN_US
#define ARM_ROT_MIN_US 500
#endif
#ifndef ARM_ROT_MAX_US
#define ARM_ROT_MAX_US 2500
#endif
#ifndef ARM_ROT_MIN_DEG
#define ARM_ROT_MIN_DEG 0.0f
#endif
#ifndef ARM_ROT_MAX_DEG
#define ARM_ROT_MAX_DEG 270.0f    // 270° 量程（用户定案；非 180°）
#endif
// ── 转臂"软件上限"（2026-10-14 用户定案：实机试摆 230/235/240° 后取 230）──────
// 语义：**软件允许下发的转臂命令角上端 = 230°**。
// 与 ARM_ROT_MAX_DEG 不是一回事，禁止合并：MAX_DEG 是 deg_to_duty() 的**映射量程**
//    上端（500..2500us ↔ 0..270°），改它等于改脉宽标度；本宏只限制"准不准许驱动到"。
// 执行点 = ctrl_rotate_to_deg()（转臂唯一的命令入口，manip 模板 / 0x21 id0 / 臂端视觉与
// 扫描全部经它）对 > 本值的命令**拒绝**，不静默钳位（理由同 servo_set_deg 的量程拒绝：
// 钳位会让上层以为执行了另一个位置，臂端视觉还会拿错命令角当实测角继续推）。
// ⚠ 不覆盖 0x2A 脉宽直控 servo_set_us：那是量程标定探边界的通道，故意留口。
// ── 底盘安全包络（2026-10-18 实机逐点实测）─────────────────────────────
// 语义：低位（降深超过底盘投影内上限）时，**收回读数 r 不得超过该角度的包络**：
//   r 越大＝越缩回＝末端越靠近转轴＝越容易在低位压到底盘。
// 实测包络表（ψ 115..230°，5~10° 间隔）在 manip/arm/ctrl/safe_geometry.cpp：
//   区间内线性插值；未测角段（<115° / >230°）一律按"底盘投影区内"处理（不放开深降）。
// ⚠ "以前跑通过"不构成安全依据，只有这张实测表 + 两档深度上限才是判据。

// 扫描观测半径（收回读数）：必须 <= 实测包络的最小值（表内最小 36.09mm @115°）。
// 取 11641 counts = 21.91mm：在包络内（余量 ~14mm），又是实机真正发现过三环的观测半径。
// ⚠ 旧值 38072 counts = 71.65mm 超包络 ⇒ 禁止用于低位扫描。
#ifndef ARM_SCAN_RADIUS_COUNTS
#define ARM_SCAN_RADIUS_COUNTS 11641
#endif

// ── 扫描初始入口姿态（2026-10-17 实机示教）────────────────────────────
// 扫描直接从该位姿开始（转臂入口角 + 升降下降深度 + 伸缩收回读数），
// 不再先下探到视觉工作高度（144.81mm）。该位姿高于底盘护栏 105mm，
// 扫掠包络判据不适用（深度分档由两端姿态检查兜底）。
#ifndef ARM_SCAN_ENTRY_PSI_DEG
#define ARM_SCAN_ENTRY_PSI_DEG        135.0f
#endif
#ifndef ARM_SCAN_ENTRY_LIFT_COUNTS
#define ARM_SCAN_ENTRY_LIFT_COUNTS    103584   // 62.52mm 下降深度（实测）
#endif
#ifndef ARM_SCAN_ENTRY_RETRACT_COUNTS
#define ARM_SCAN_ENTRY_RETRACT_COUNTS 34878    // 65.64mm 收回读数（实测）
#endif

// ── 下降深度上限（2026-10-18 实机实测，用户现场定案）─────────────────
// ⚠ 坐标语义（读本段前必须先读）：升降零点在上端定位块，**计数/数值增大 = 下降**。
//   本段所有数值都是"从顶端零位往下的**下降深度**"，不是空间高度。
//   "数值更大" = "更低/更深"，两者不可混用"上/下""高/低"这类空间词。
//   · 底盘投影区内：最深 72mm（实测 ψ=0° 全伸出 71.24mm、ψ=90° 内缩 71.99mm）。
//   · 底盘投影区外（收回读数不超该角包络）：最深 170mm（实测 170.41mm，最低 172.99mm）。
//   两档不可互换：前者管"压到底盘"，后者管"底盘外最低工作位"。
#define ARM_SAFE_DEPTH_CHASSIS_MM  72.0f
#define ARM_SAFE_DEPTH_OUTSIDE_MM 170.0f

// ── 伸缩包络（"末端会不会伸进底盘投影区"）的适用场景开关（2026-10-18 用户定案）──
// 包络表 safe_geometry.cpp 的 k_envelope[] 是"**降到底盘高度以下**时末端不得伸进
// 底盘投影区"的实测数据；它只在"臂已经在低处"时才有意义。
// 车载物料盘取料是在**底盘上方**作业（实测 lower=65.34mm < ARM_SAFE_DEPTH_CHASSIS_MM），
// 此时无论伸缩多远都不会撞底盘 —— 拿低处的包络去拦它是不合理的限制。
// 语义：lower_mm ≤ 本值时视为"在底盘上方作业"，伸缩包络不参与判定（仍受行程软限位约束）。
// 实测标定期间可临时调大；定案后按下发的真实取料构型填。
#ifndef ARM_SAFE_ENVELOPE_MIN_DEPTH_MM
#define ARM_SAFE_ENVELOPE_MIN_DEPTH_MM  72.0f
#endif

#ifndef ARM_ROT_SOFT_MAX_DEG
#define ARM_ROT_SOFT_MAX_DEG 230.0f
#endif
// 回中角：270° 行程的中位 = 135°
#ifndef SERVO_HOME_DEG
#define SERVO_HOME_DEG 135.0f
#endif

// 舵机角速度（°/s）：用于把"命令已下发"推算成"物理何时到位"（servo_busy）。
// 实测 **0.16s/60° = 375°/s**（转臂舵机，2026-10-09 用户实测；旧值 750°/s 是错的）。
// ⚠ 这个值直接决定"什么时候敢发下一条命令"：偏乐观 ⇒ 以为到位了其实还在斜坡中，
//   下一条命令打断斜坡，一次一次抖动叠成持续晃动（2026-10-09 实机因果）。
// ⚠ 其余三路舵机速度【未知】，暂用同一值——**偏保守（多等）比偏乐观（提前动）安全**；
//   标定那三路后须分别修正（可能要改成按路取值）。
#ifndef SERVO_SPEED_DPS
#define SERVO_SPEED_DPS 375.0f
#endif

// ── 臂 ZDT 电机（CAN 地址 5/6；P2 用，先登记）────────────────────
#ifndef ARM_ZDT_ADDR_LIFT
#define ARM_ZDT_ADDR_LIFT 5    // 抬臂（Z 升降）
#endif
#ifndef ARM_ZDT_ADDR_EXTEND
#define ARM_ZDT_ADDR_EXTEND 6  // 臂伸缩（伸出夹爪）
#endif
// 心跳策略与轮电机不同（docs/机械臂模块设计.md §9.3）：位置模式到位后长时间
// 无命令，轮式 500ms 心跳会误急停；放宽心跳 + arm 模块周期位置回读喂狗。
// L1 心跳保护：速度模式下固件卡死时电机**不会自己停**（无目标位置），
// 所以这层从 2000 收到 500（与四轮同值，已验证）：30mm/s 限速 ⇒ 最坏冲 15mm。
// 代价：必须保证每 <500ms 有帧到达该地址——arm_tick 的 200ms 巡检与
// 速度闭环的 20ms 下发都满足。
#ifndef ARM_HEARTBEAT_MS
#define ARM_HEARTBEAT_MS 500
#endif
// 停止未 ACK 时，用"位置回读连续不变"作为停止已生效的独立证据。
// 200ms ≈ 10 拍闭环周期：足以排除减速斜坡中的短暂平台，又远短于任何人工介入。
#ifndef ARM_STOP_STILL_MS
#define ARM_STOP_STILL_MS 200
#endif

#ifndef ARM_POLL_MS
#define ARM_POLL_MS 200        // 位置回读周期：喂心跳 + 到位跟踪
#endif

// ── 臂运动参数 ───────────────────────────────────────────────
// 速度/超时为起步值，待实机整定；软限位为宽松占位（见下方行程宏），标定后收窄。
#ifndef ARM_MOVE_RPM
#define ARM_MOVE_RPM 300       // 单轴位置模式转速
#endif
#ifndef ARM_MOVE_ACCEL
#define ARM_MOVE_ACCEL 5       // 加速度档（ZDT 协议参数）
#endif
#ifndef ARM_HOME_RPM
#define ARM_HOME_RPM 100       // 回零/预摆位转速
#endif
// ── chain 的 LIFT 步是否走位置模式（0xFD）─────────────────────────────
// 0 = 现状（本层每拍重算梯形速度 + 爬行段 + 零速保持），1 = 位置模式（电机内部规划）。
// 依据：2026-10-21 单轴 A/B，LIFT 20mm 位置模式中位 479ms vs 速度模式 716ms，
// 两组样本完全不重叠（见 docs/实测/2026-10-21位置模式AB实测LIFT快33%.md）。
// 只切 LIFT：EXT 位置模式实测 338~1393ms 四倍波动，未归因前不得切。
// 验收唯一指标 = 整轮全流程平均总时间；< 47.87s 基线才继续，否则整条线归档。
#ifndef ARM_CHAIN_LIFT_POS_MODE
#define ARM_CHAIN_LIFT_POS_MODE 1
#endif
// chain 的 EXTEND 步是否走位置模式。**实测为倒退，保持 0**。
// 2026-10-21 实机整轮：EXT 位置模式 44.90s vs 仅 LIFT 位置模式 42.17s ⇒ +2.73s。
// 原因：EXT 两模式**斜率几乎相同**（位置 13.90ms/mm vs 速度 13.34ms/mm，巡航
// 71.9 vs 75.0mm/s），位置模式只省固定开销（478ms vs 610ms），而该轴位置模式耗时
// 逐次随机（同一动作 12 次 553~748ms），随机性吃掉了那点固定收益。
// extended 结论见 docs/实测/2026-10-21EXT位置模式双峰归因.md。
#ifndef ARM_CHAIN_EXT_POS_MODE
#define ARM_CHAIN_EXT_POS_MODE 0
#endif
// 到位到达窗口（编码器计数）：|目标-实测| <= 此值即判到位。
// 用位置回读判到位，不依赖 0x9F REACHED（后者需周期上报配置，本工程未配，永不触发）。
// 取值依据：默认到达窗口 0.8°（手册 3.4.1）→ 0.8/360*65536 ≈ 146 counts；
// 适当放宽到 300 counts（≈1.6°）以吸收回读抖动与负载残差。待实测收紧。
#ifndef ARM_REACHED_WINDOW_COUNTS
#define ARM_REACHED_WINDOW_COUNTS 300
#endif
#ifndef ARM_OFFLINE_MS
#define ARM_OFFLINE_MS 3000      // 超过该时长无任何应答判离线（轮询 200ms 一次，3s=15 拍全丢）
#endif
#ifndef ARM_HB_READBACK_MS
#define ARM_HB_READBACK_MS 5000    // 臂电机心跳保护时间周期回读（与轮 1-4 巡检互补）
#endif

// ── 臂行程软限位（**编码器计数**，65536/圈；占位值，待实机标定收窄）────────
// ⚠ 单位红线（2026-10-08 实机事故）：本分片所有 ARM_*_PULSES 一律是【编码器计数】
//   （65536/圈，= 0x36 位置回读单位），不是 0xFD 位置命令的脉冲（3200/圈）。
//   两者差 20.48 倍；换算在 manip/arm.cpp 的 counts_to_cmd_pulses() 内完成，
//   **任何地方不得把本分片的数直接当命令脉冲下发**。
//   历史缺陷：arm_move/arm_jog 曾直接下发本值，导致实际行程是意图的 20.48 倍。
// 零点语义：零点由 arm_soft_home（软接触顶到机械限位）建立，arm_home() 只做
// 无运动的置零（0x0A 0x6D）。
// 两轴的零点端不同，不要互相套用（口径表见 docs/机械臂模块设计.md §2）：
//   #5 升降 → 零点在【收拢极限＝上端定位块】（已实测定案）。
//   #6 伸缩 → 零点在【伸长端机械限位】；缩回侧没有止挡 ⇒ 伸缩的"收拢位"
//              是零点正向的一段距离，不等于零点。
// ── 臂 mm 口径（2026-10-09 实机标定，单源；标定过程开过的原始通道已全部剔除）──
// 对外只有两类语义：arm_calibrate() 完整校准；arm_move_mm() 上升/降低/伸长/收回 N mm。
// 全行程实测（零点 → 另一端，0x36 编码器计数，65536/圈）：
//   升降 #5：270063 counts ＝ 163mm（零点＝上端定位块，另一端＝最低点）
//   伸缩 #6： 77046 counts ＝ 145mm（零点＝伸长端硬限位，另一端＝收拢到底）
#ifndef ARM_LIFT_TRAVEL_COUNTS
#define ARM_LIFT_TRAVEL_COUNTS 270063
#endif
#ifndef ARM_EXTEND_TRAVEL_COUNTS
#define ARM_EXTEND_TRAVEL_COUNTS 77046
#endif
#ifndef ARM_LIFT_COUNTS_PER_MM
#define ARM_LIFT_COUNTS_PER_MM 1656.8f
#endif
#ifndef ARM_EXTEND_COUNTS_PER_MM
#define ARM_EXTEND_COUNTS_PER_MM 531.35f
#endif
#ifndef ARM_TRAVEL_MARGIN_COUNTS
#define ARM_TRAVEL_MARGIN_COUNTS 1500   // 软限位余量（升降 ≈0.9mm；伸缩见 ARM_EXTEND_SAFE_MARGIN_COUNTS）
#endif
// 完整校准参数（软接触回零；数值来自 2026-10-18 实机重标定，禁止臆改）
// ⏱ 校准耗时＝从当前位姿走到零点的距离。判据节拍 25ms×3 拍（命中滞后 ≈75ms）。
// 转速上限由【自由行程电流必须明显低于顶住电流】决定，不由驱动能力决定：
//    实测 30rpm 时升降从最低点上行，自由行程电流就冲到 2487mA（电机已饱和），
//    而顶住是 2509~3211mA —— 两者重叠 ⇒ 判据在行程 10mm 处假命中、零点静默错位；
//    伸缩 30rpm 同样（自由 561 vs 阈值 600，11.6mm 处假命中）。
// 2026-10-18 实测 8rpm 与 12rpm 对比后仍取 8rpm：
//   伸缩轴 12rpm 更优（两带拉得更开：行程 665~1025 / 顶住 1805~2476）；
//   但**升降轴 12rpm 下两带几乎重叠**（行程峰值 2006~2376，顶住只有 1526~2022~
//   2934 波动）⇒ 阈值放到 2480 时顶住那一刻电流反而达不到，轴持续顶住跳齿 23s
//   后撞行程硬上限（reason=7，编码器被推到 -1780756，位置跟踪失效）。
//   ⇒ 两根轴共用同一个转速，只能按更苛刻的升降轴定 ⇒ 8rpm。
//   ⚠ 想给伸缩轴单独提速必须走代码改动（分轴 rpm），不属于本次"改宏"范围。
// ⚠ 命中打印带"全程峰值 mA"（ma_peak）：峰值贴近阈值就说明该转速下还得再调，别硬跑。
#ifndef ARM_CAL_RPM
#define ARM_CAL_RPM 8
#endif
#ifndef ARM_CAL_POLL_MS
#define ARM_CAL_POLL_MS 25
#endif
#ifndef ARM_CAL_STALL_EPS_COUNTS
#define ARM_CAL_STALL_EPS_COUNTS 50
#endif
#ifndef ARM_CAL_STALL_WIN
#define ARM_CAL_STALL_WIN 3
#endif
// ═══ 软件电流阈值的使用范围（红线）═══════════════════════════════════
// ① 校准流程（arm_soft_home / arm_calibrate）**全程**使用软件电流阈值：
//    从软接触第一拍采样起就判，直到命中——这是设计，不是缺陷。
// ② **校准之外一律不得引入软件电流阈值**：正常运动/序列/保护都不许用电流去判
//    "堵没堵"。保护由电机自身承担（X42S 内部 stall_rpm/stall_current_ma/
//    stall_time_ms/overcurrent_ma 始终生效），固件只读它的状态位
//    （0x08 堵转保护 / 0x80 过流过温）。
// ③ 两条线各自独立：校准阈值 ≠ 电机保护参数，不许互相顶替、不许共用一个数。
//
// 判据阈值：软接触循环从第一次采样起就在判，所以它要同时满足两件事：
//   ① 行程中不许被负载电流擦过（否则把"途中负载"当"顶住"⇒ 零点静默错位）；
//   ② 顶住时必须稳定判到。
//   用户 2026-10-09 定案口径：阈值 = 行程峰值 + 500mA 余量；与顶住值必须拉开差距。
//   升降 2000（行程峰值按 ~1500 计）。
//   不要用"把不同起点/方向/转速下的电流放在一起比大小"的办法定这个数
//     （2026-10-09 这样做过一次，推导已作废）。
// 升降阈值 1750（2026-10-18 重标定，8rpm）。
//   原 1850 的问题：8rpm 下行程峰值实测到 1848，只差 2mA ⇒ 会偶发假命中；
//   12rpm 下两带彻底重叠（行程 2006~2376 vs 顶住 1526~2934 乱跳），
//   把阈值抬到 2480 后顶住电流反而达不到 ⇒ 轴顶住跳齿 23s 撞行程上限
//   （lift_reason=7、编码器被推到 -1780756）——**12rpm 方案已作废并回退**。
//   ⇒ 转速回到 8rpm；阈值取 1750。本轮 8rpm 四次复测：
//     行程峰值 1467 / 1468 / 1491 / 1627 mA；命中值（真顶住）1855 / 1868 / 1868 / 1888 mA。
//     ⇒ 1750：高于行程峰值最高 1627 约 123mA，低于真顶住最低 1855 约 105mA，两侧均衡。
//     零点重复性 pos=-586 / -612 / -586 / -726（≈0.26mm 内），满足要求。
//   ⚠ 该轴两带只隔约 230mA，余量天生只有 ±110mA 量级：这是升降轴的固有信噪比。
//     若命中打印的"全程峰值"逼近本值，说明行程负载又变了 ⇒ 重测后重定，不要凭感觉调。
//   ⚠ 阈值不能抬到顶住电流之上：顶住时电流只有 1855~1888，抬过它就永远不命中、
//     顶住跳齿撞行程上限（本日已实测踩过这个坑）。
#ifndef ARM_CAL_HIT_MA_LIFT
#define ARM_CAL_HIT_MA_LIFT 1750
#endif
// 伸缩阈值 1550（2026-10-18 重标定）：原 600 落在自由行程电流带内 ⇒ 行程尖峰被判"顶住"，
//   **这正是"伸缩经常没到限位就停止"的根因**：零点在离限位 6mm 处就落下且每次乱跳
//   （实测 pos=+3081 / -4498 / -612 / +3412，正负不一）。
//   本轮 8rpm 实测（dir=1 上行，最终生效转速）：
//     · 改前（阈值 600）：命中点乱跳 pos=+3081/-4498/-612/+3412，命中电流 639~787。
//       那 639~787 是**行程尖峰**被误判，不是真顶住。
//     · 阈值 950 时：命中 pos=32/98/26（≈0.2mm 内，重复性已达标），
//       此时打印的行程峰值 808/901/922、命中电流 1700/1864/1891 —— 这才是真顶住。
//   ⇒ 取 1550：高于 8rpm 观测到的最高行程峰值 1294 约 256mA，
//            低于 8rpm 真顶住最低 1836 约 286mA —— 两侧对称。
//   ⚠ 950 / 1300 都试过：950 剩 28mA 上侧余量、1300 遇到峰值 1294（剩 6mA），
//     两者都踩到"行程峰值漂移"这个坑，故抬到两侧均衡的 1550。
//   ⚠ 12rpm 实测（供将来分轴提速参考，本版不启用）：
//     行程峰值 665~1472（随连续标定单调上升）；真顶住 2201~2476；
//     取 1800 时命中 pos 0~104 counts（≈0.2mm 内），重复性最好。
//   ⚠⚠ 伸缩行程电流会**随机构状态漂移上升**（连续标定中 946→1025→1249→1472）。
//      阈值只能按"观测到的最高峰值"留余量，不许按某一次的低峰值定。
//   ⚠ 定型后 6 轮 + 上电 1 轮验收（8rpm，阈值 1550）：
//     行程峰值 1303 / 1326 / 1327 / 1343 / 1373 / 1381 / 1528 mA；
//     命中值（真顶住）1974 / 1985 / 1989 / 2019 / 2113 / 2272 mA；
//     零点 pos 42~76（≈0.06mm 内），7/7 命中，无假命中、无超时。
//     若后续出现假命中（零点明显不到限位），先复测"全程峰值"再决定是否抬阈值；
//     但不要抬过真顶住值（1900+），否则永远不命中、超时磨齿条。
#ifndef ARM_CAL_HIT_MA_EXT
#define ARM_CAL_HIT_MA_EXT 1550
#endif
#ifndef ARM_CAL_LIFT_MAX_TRAVEL
#define ARM_CAL_LIFT_MAX_TRAVEL 300000  // 行程硬上限（判据没命中时的兜底，防磨齿条）
#endif
#ifndef ARM_CAL_EXT_MAX_TRAVEL
#define ARM_CAL_EXT_MAX_TRAVEL 90000
#endif
#ifndef ARM_CAL_LIFT_TIMEOUT_MS
#define ARM_CAL_LIFT_TIMEOUT_MS 45000
#endif
#ifndef ARM_CAL_EXT_TIMEOUT_MS
#define ARM_CAL_EXT_TIMEOUT_MS 25000
#endif
#ifndef ARM_CAL_ROT_DEG
#define ARM_CAL_ROT_DEG 0.0f            // 校准序第二步：臂端转臂舵机回 0°
#endif
#ifndef ARM_CAL_ROT_WAIT_MS
#define ARM_CAL_ROT_WAIT_MS 5000        // 等该路舵机【物理到位】的上限（超时按未确认到位记账）
#endif

#ifndef ARM_LIFT_MIN_PULSES
#define ARM_LIFT_MIN_PULSES 0            // 0 以下＝再往收拢端定位块里顶
#endif
#ifndef ARM_LIFT_MAX_PULSES
#define ARM_LIFT_MAX_PULSES (ARM_LIFT_TRAVEL_COUNTS - ARM_TRAVEL_MARGIN_COUNTS)
#endif
// #6 伸缩：零点就在伸长端限位上 ⇒ MIN 必须是 0（0 以下＝再往挡块里顶）。
// MAX 是缩回行程（占位，未标定；真值由 B04 一次带行程硬上限的收口行程测得）。
// ⚠ 上电即用陷阱（2026-10-09 实测）：X42S 无掉电记录 ⇒ 上电后 pos 不是绝对位置；
//   MIN=0 的前提是"0＝伸长端"，两者不一致时**伸出方向(dir=1)会被本限位整个堵死**
//   （实机：pos=-3 时 dir=1 点动被拒 `[A!] EXT 点动越限`）。上电后要动伸缩，
//   先做一次软接触回零（B06）；无回零窗口时可用软接触通道带上限走受限行程。
#ifndef ARM_EXTEND_MIN_PULSES
#define ARM_EXTEND_MIN_PULSES 0
#endif
// 伸缩缩回端安全限位余量：**在标定的缩回极限（ARM_EXTEND_TRAVEL_COUNTS）基础上再往里收 20mm**
// （用户 2026-10-09 定案：缩回侧没有机械挡块，全靠软限位兜住，2.8mm 的通用余量不够）。
// 531.35 counts/mm × 20mm = 10627 counts ⇒ 上限 = 77046 − 10627 = 66419 counts（≈125.02mm）。
// ⚠ 这与 ARM_TRAVEL_MARGIN_COUNTS(1500) 是两个不同口径：那是"防顶挡块的通用余量"，
//   这是"缩回端独立的安全行程上限"（缩回端无挡块，所以余量按用户要求单独给足）。
// ⚠ 2026-10-19 用户现场定案：余量收到 400 counts（≈0.75mm）。
//   原因：物料盘舵机行程 270° 实测不足以把物料2 转到物料1 的取料位，槽2 只能靠
//   伸缩多伸 38.6mm 补偿；实测槽2 需要 76094 counts，而全行程 77046 ⇒ 只剩 952 counts。
//   原 10627(20mm) 余量会把槽2 挡在门外（上限只有 66419），所以必须让出这段行程。
//   代价：缩回侧安全余量从 20mm 降到 0.75mm，缩回端**没有机械挡块**，全靠本软限位兜住。
#ifndef ARM_EXTEND_SAFE_MARGIN_COUNTS
#define ARM_EXTEND_SAFE_MARGIN_COUNTS 400
#endif
#ifndef ARM_EXTEND_MAX_PULSES
#define ARM_EXTEND_MAX_PULSES (ARM_EXTEND_TRAVEL_COUNTS - ARM_EXTEND_SAFE_MARGIN_COUNTS)
#endif

// ── 取放序列关键位（**编码器计数**，65536/圈；占位值，待实机标定）──────
// 单位同上方软限位（见那条红线说明）；下发时由 arm 层折算成命令脉冲。
//
// **零点位置与符号（2026-10-08 升降实测，影响下面每一个宏）**：
//   升降零点由软接触回零建立在**收拢极限（上端定位块）**上，故
//     计数【增大 = 下降 = 离开零点】，计数【减小 = 上升 = 顶向零点】。
//   ⇒ 收拢位必须留余量、且余量为**正值**：零点正上方就是挡块，停在那里 = 持续堵转保持
//     （实测 1692~1860mA；退开 15000 counts 后仅 85mA）。
//   PICK/RING_BASE共用已示教的正值未码垛操作高度。
//   PREPICK/CARRY/STACK增量仍为未标定负值，与下降正方向相反，自动序列不得使用。
//
// **#6 伸缩的零点端与符号（用户现场给定＋2026-10-09 目视复核确认）**：
//   伸缩零点取在【伸长端机械限位】（缩回侧无止挡，只有伸长端有）；且
//     dir=1（CCW，计数**减小**）＝ **伸长** ＝ 顶向零点；
//     dir=0（CW，计数**增大**）＝ 缩回 ＝ 离开零点。
//   ⇒ **两轴"顶向零点"都是 dir=1(CCW)**；两轴一律"计数增大 = 离开零点"。
//   ⇒ 下面 ARM_EXTEND_* 的正值宏，在新口径下含义是**从零点缩回**，与注释里的
//      "伸出…"字样相反——数值与注释都待 B04/B06 标定后重取。
#ifndef ARM_LIFT_STOW_PULSES
#define ARM_LIFT_STOW_PULSES 15000      // 收拢待机位：零点下方留余量（实测此值电流 1692→85mA）
#endif
// ── 车载物料抓取位姿（2026-10-18 用户现场示教，桥回读取真值）───────────
//   转臂 ψ=41°、升降 108254 counts（桥显示 65.34mm）、伸缩 55592 counts（104.62mm）。
// 取值一律用**计数真值**（mm 只是桥的显示口径）。
//
// 抓取序列的四个高度（用户 2026-10-18 定的完整稳健序列）：
//   ① 转臂前的安全高度 45mm：夹爪正好在物料上方、转臂扫过时打不到物料；
//   ② 抓取高度 65.34mm；
//   ③ 提起后停 9.05mm（= ARM_LIFT_STOW_PULSES 15000 counts）：撞壁不会打倒其他物料。
// ⚠ 不取 lower_mm=0：零点＝顶死上端定位块，实测持续堵转 1692~1860mA（见根 AGENTS.md）。
#ifndef ARM_LIFT_TURNTABLE_SAFE_MM
#define ARM_LIFT_TURNTABLE_SAFE_MM  45.0f
#endif
#define ARM_LIFT_TURNTABLE_SAFE_PULSES ((int32_t)(ARM_LIFT_TURNTABLE_SAFE_MM * ARM_LIFT_COUNTS_PER_MM + 0.5f))
#ifndef ARM_LIFT_PICK_PULSES
#define ARM_LIFT_PICK_PULSES        108254   // 抓取高度（示教真值）
#endif
// 未码垛的场地物料操作高度：2026-10-10放料示教，用户确认原料区/加工区抓取释放通用。
// 原始升降回读239924 counts，桥显示144.81mm；以计数作为唯一执行真值。
#ifndef ARM_LIFT_GROUND_CONTACT_COUNTS
// 安全红线（2026-10-11 用户实测口径）：转臂 ψ<100° 时夹爪在底盘正上方，
// 升降可下降空间受限，大行程下降会撞底盘。所以"抬离上端定位块"以上、超过
// ARM_LIFT_PSI_GUARD_COUNTS 的下降，必须先让 ψ 越过 ARM_LIFT_PSI_GUARD_DEG。
#define ARM_LIFT_PSI_GUARD_DEG     100.0f
// ⚠ 2026-10-12 用户现场标定定案：105mm。
//   含义：转臂 ψ<ARM_LIFT_PSI_GUARD_DEG(100°) 时，升降最深只允许降到 105mm（≈173964
//   counts，按 1656.8 counts/mm）；超过就拒绝，必须先转臂越过 100°。
//   背景：原值 30000(≈18mm) 把车载料位（ψ=40°、降 55.73mm）挡死，标定期曾临时放开；
//   车载取料姿态实测落点 55.73mm，本值在其上有约 49mm 余量。
//   要更深/更浅只改本值，不要再动角度阈值。
#define ARM_LIFT_PSI_GUARD_COUNTS  173964

#define ARM_LIFT_GROUND_CONTACT_COUNTS 239924
#endif

// 提料后的收拢高度（用户 2026-10-18 现场定案）：
//   9.05mm(15000 counts) 会**打到物块**，2mm 是极限。
//   取 2mm = 3314 counts：既在"撞壁不碰其它物料"的安全高度，也不压上端定位块。
//   ⚠ 不能用 lower_mm=0：零点＝顶死定位块，实测持续堵转 1692~1860mA。
#ifndef ARM_LIFT_CARRY_MM
#define ARM_LIFT_CARRY_MM           2.0f
#endif
#define ARM_LIFT_CARRY_PULSES       ((int32_t)(ARM_LIFT_CARRY_MM * ARM_LIFT_COUNTS_PER_MM + 0.5f))
#ifndef ARM_LIFT_RING_BASE_PULSES
#define ARM_LIFT_RING_BASE_PULSES ARM_LIFT_GROUND_CONTACT_COUNTS // 未码垛释放高度，与抓取同源
#endif
#ifndef ARM_LIFT_STACK_STEP_PULSES
#define ARM_LIFT_STACK_STEP_PULSES -25000 // 码垛每加一层的高度增量（可负）
#endif
// 零点余量红线（两轴同）：零点就顶在机械限位上，停在零点＝持续堵转保持
//    （升降 1692~1860mA；伸缩顶住停置 1141mA，10-09 实测）。收拢/待机位必须是正值余量。
// 下面 PICK/PLACE 的注释写"伸出…"，但在"零点＝伸长端限位"口径下正值＝缩回，
//    注释与数值都必须在 B04/B06 标定后重取。在此之前臂不得进入自动序列。
#ifndef ARM_EXTEND_HOME_PULSES
#define ARM_EXTEND_HOME_PULSES 15000    // 占位余量（沿用升降已验证的卸载量级，非 #6 标定值）
#endif
#ifndef ARM_EXTEND_PICK_PULSES
#define ARM_EXTEND_PICK_PULSES      55592    // 抓取位伸缩读数（示教真值，＝从伸长端缩回 104.62mm）
#endif
#ifndef ARM_EXTEND_PLACE_PULSES
#define ARM_EXTEND_PLACE_PULSES 120000  // 占位：新口径下＝缩回 120000，不是"伸出放料位"
#endif

// ── 舵机角（单位 °；夹爪10°单次完整取放实测成功，重复可靠性待验）──────────
// 张开90°；夹取10°。仅夹取时闭合，上电/收拢使用张开位。
// 齿轮相位/松紧改变后必须重新逐档试夹，软件角度不等于夹持力。
#ifndef SERVO_GRIPPER_APPROACH_DEG
// 取料时"伸进去"的临时开度（用户 2026-10-18 定案）：
//   90° 张太开，伸进物料盘时会打倒其他物料 ⇒ 取料前先收到 50°。
//   ⚠ 50° 只能用作取料过程中的过渡开度，**平时的开/安全位仍是 90°**，
//     不得把 50° 当成默认张爪角。
#define SERVO_GRIPPER_APPROACH_DEG 50.0f
#endif
#ifndef SERVO_GRIPPER_OPEN_DEG
#define SERVO_GRIPPER_OPEN_DEG 90.0f    // 实机标定：90° = 张开（安全位）
                                        // ⚠ 2026-10-10：60° 时爪片会入镜、干扰臂端相机的圆环识别，
                                        //    用户定案安全角改 90°（张开更大、彻底退出视野）
#endif
#ifndef SERVO_GRIPPER_CLOSE_DEG
#define SERVO_GRIPPER_CLOSE_DEG 10.0f   // 单次全程及用户照片确认成功；装配/物料变化需复验
#endif

// ── 夹爪舵机：**180° 量程**（2026-10-08 用户定案）────────────────────
// 与转臂（270°）不同路、不同量程 ⇒ 必须按路取参，不能共用 SERVO_MIN/MAX_*。
//   500µs ↔ 0°、2500µs ↔ 180° ⇒ 11.11µs/°。
// 上电默认位 0° = 张开侧（最松），安全。
#ifndef GRIPPER_MIN_US
#define GRIPPER_MIN_US 500
#endif
#ifndef GRIPPER_MAX_US
#define GRIPPER_MAX_US 2500
#endif
#ifndef GRIPPER_MIN_DEG
#define GRIPPER_MIN_DEG 0.0f
#endif
#ifndef GRIPPER_MAX_DEG
#define GRIPPER_MAX_DEG 180.0f    // 180° 量程（用户定案）
#endif
// 转臂站位角（270° 量程；由旧 180° 假设的等比例位置换算，待实机精标）
//   旧值(180°) → 行程% → 新值(270°)：90→50%→135、10→6%→15、170→94%→255
#ifndef ARM_ROT_HOME_DEG
#define ARM_ROT_HOME_DEG 135.0f    // 转臂收拢（行程中位）
#endif
#ifndef ARM_ROT_TURNTABLE_DEG
#define ARM_ROT_TURNTABLE_DEG 41.0f  // 转臂对准车载物料盘取料位（2026-10-18 示教）
#endif
#ifndef ARM_ROT_RING_DEG
// ⚠ 2026-10-14：原 255° 被新的 ARM_ROT_SOFT_MAX_DEG=230° 挡在门外，若不改，
//   PLACE_RING/STACK 的第一步 ST_SERVO(ARM_ROTATE,255) 会被 ctrl_rotate_to_deg 拒绝
//   ⇒ 整个放料动作直接失败。这里收到上限上，**该角本身仍是待实机精标的换算占位值**
//   （由旧 180° 假设等比推出，见上一段注释），放料位姿必须重新示教后才算可信。
#define ARM_ROT_RING_DEG 230.0f    // 转臂对准圆环/码垛位（受软上限约束）
#endif

// ── 车载物料取料位姿（PICK_ONBOARD 用；2026-10-10 实机示教）──────────
// 语义：车载物料位置**固定不变** ⇒ 取料走开环示教，不做视觉闭环
//       （用户定案：车载抓取用闭环只徒增复杂度和时间消耗）。
// 臂端相机的闭环只服务于位置不固定的目标（场地圆环对中）。
// 示教方法：升顶 → 转 ψ → 截图，用红色阈值质心把物料对到画面中心；实测
//   红块质心 (163.9,163.1) vs 画面中心 (160,160) ⇒ 偏差 (+3.9,+3.1) px 已对准。
// 升降零点＝收拢端限位 ⇒ 取料观察位就是 z=0（顶）。
// ── 车载物料夹取/放下姿态（2026-10-12 用户现场示教定案）──────────────────
// 标定方法：手动逐轴逼近——伸缩 100mm → 转 ψ → 降 50mm（此时需放开 ψ 下降护栏）
//          → 微调 ψ 40/41/42/41.5°、伸缩 ±5/10mm、升降 5/1mm → 目视对准。
// 实测该姿态：ψ=40.0° / 升降 pos=92340（55.73mm）/ 伸缩 pos=55360（104.19mm）。
// ⚠ 这是**同一个姿态同时用于夹取与放下**（用户明确口径）。
// ⚠ 升降原点＝收拢端限位，所以取料观察位 z=0 与夹取位 z=92340 是两回事，
//   不要再把 ARM_ONBOARD_LIFT_PULSES 当 0。
#ifndef ARM_ONBOARD_PSI_DEG
#define ARM_ONBOARD_PSI_DEG 40.0f
#endif
#ifndef ARM_ONBOARD_LIFT_PULSES
#define ARM_ONBOARD_LIFT_PULSES 92340  // 55.73mm（2026-10-12 实测夹取/放下高度）
#endif
#ifndef ARM_ONBOARD_EXTEND_PULSES
#define ARM_ONBOARD_EXTEND_PULSES 55360 // 104.19mm（2026-10-12 实测）
#endif
// 横向转移高度：车载夹取位上升50mm，下降为正，安全位计数减小。
#ifndef ARM_ONBOARD_CLEARANCE_MM
#define ARM_ONBOARD_CLEARANCE_MM 50.0f
#endif
#define ARM_ONBOARD_CLEARANCE_COUNTS ((int32_t)(ARM_ONBOARD_CLEARANCE_MM * ARM_LIFT_COUNTS_PER_MM + 0.5f))
#define ARM_ONBOARD_TRANSFER_PULSES (ARM_ONBOARD_LIFT_PULSES - ARM_ONBOARD_CLEARANCE_COUNTS)

// 物料盘槽位角（2026-10-18 用户现场口径）：**槽1 与槽2 都是 0°**。
// 槽2 的 120° 是早期"三槽 120° 均布"的推算值，与实机不符：转臂固定 41° 取料时，
// 物料盘把目标槽转到同一取料位即可 ⇒ 槽1/槽2 的盘角相同，不需要 120° 偏移。
// 槽3 尚未实测，保留推算值，实机标定后改。
#ifndef TRAY_SLOT1_DEG
#define TRAY_SLOT1_DEG 0.0f
#endif
#ifndef TRAY_SLOT2_DEG
#define TRAY_SLOT2_DEG 0.0f
#endif
// ── 逐槽取料位姿（2026-10-18 现场示教，桥回读真值）──────────────────
// 运动序列三槽共用（降到安全高度→转臂→伸到→夹爪50°→降到抓取高度→闭爪→提料），
// 每槽只差两个数：转臂角、伸缩读数。升降抓取高度三槽相同。
//   槽1：ψ=41°、伸缩 55592(104.62mm)
//   槽2：ψ=63°、伸缩 76094(143.21mm)
//   槽3：待实测（暂沿用槽1 值，未标定）
#ifndef ARM_ROT_TURNTABLE_SLOT1_DEG
#define ARM_ROT_TURNTABLE_SLOT1_DEG 41.0f
#endif
#ifndef ARM_ROT_TURNTABLE_SLOT2_DEG
#define ARM_ROT_TURNTABLE_SLOT2_DEG 63.0f
#endif
#ifndef ARM_ROT_TURNTABLE_SLOT3_DEG
#define ARM_ROT_TURNTABLE_SLOT3_DEG 41.0f   // 与槽1 相同（用户现场口径）
#endif
#ifndef ARM_EXTEND_PICK_SLOT1_PULSES
#define ARM_EXTEND_PICK_SLOT1_PULSES 55592
#endif
#ifndef ARM_EXTEND_PICK_SLOT2_PULSES
#define ARM_EXTEND_PICK_SLOT2_PULSES 76094
#endif
#ifndef ARM_EXTEND_PICK_SLOT3_PULSES
#define ARM_EXTEND_PICK_SLOT3_PULSES 55592   // 未实测
#endif
// 槽3：物料盘转到 170°（用户 2026-10-18 现场口径），转臂/伸缩位姿与槽1 相同。
#ifndef TRAY_SLOT3_DEG
#define TRAY_SLOT3_DEG 170.0f
#endif

// ── 链式取放（一环一链：定位 → 取料 → 放料 → 下一环；轨迹连续）───────────
// 语义：按**定位顺序**（环3→环2→环1）逐环闭环，不回 HOME 重来。
// 环号 ↔ 物料槽不是固定对应（命题：物料按任务码颜色/顺序摆放、转盘停位随机），
// 所以映射必须是**运行时**量；默认占位 1↔1 / 2↔2 / 3↔3。
// 下发入口：0x3A CHAIN_MAP [环1槽][环2槽][环3槽]（桥 POST /chain_map）。
// 放料高度偏移：放料落点就是该环自己搜到的精确位姿（lower_mm 来自环表）。
#ifndef ARM_CHAIN_PLACE_EXTRA_MM
#define ARM_CHAIN_PLACE_EXTRA_MM 0.0f
#endif

// 放料后抬离量：放料落点＝环心平面（物料底面可视为贴桌面），爪张开后必须
// 先抬起来再横摆，否则爪指会把刚放好的物料推倒。取 50mm（远高于物料高度）。
#ifndef ARM_CHAIN_LIFT_AFTER_PLACE_MM
#define ARM_CHAIN_LIFT_AFTER_PLACE_MM 50.0f
#endif

// 链内夹爪时序（与取料段同源语义）：
//   90°(安全/不挡相机) → 50°(伸入物料盘时收窄) → 10°(闭合夹持)
// 放料后必须回 90° 才能横摆（张爪状态下带料横摆会扫倒相邻物料）。
#ifndef ARM_CHAIN_GRIPPER_APPROACH_DEG
#define ARM_CHAIN_GRIPPER_APPROACH_DEG SERVO_GRIPPER_APPROACH_DEG
#endif

// 环与槽的默认映射（占位：1→1、2→2、3→3）。运行时用 0x3A 覆盖。
#ifndef ARM_CHAIN_SLOT_OF_RING1
#define ARM_CHAIN_SLOT_OF_RING1 1
#endif
#ifndef ARM_CHAIN_SLOT_OF_RING2
#define ARM_CHAIN_SLOT_OF_RING2 2
#endif
#ifndef ARM_CHAIN_SLOT_OF_RING3
#define ARM_CHAIN_SLOT_OF_RING3 3
#endif

#ifndef TRAY_MIN_US
#define TRAY_MIN_US 500
#endif
#ifndef TRAY_MAX_US
#define TRAY_MAX_US 2500
#endif
#ifndef TRAY_MIN_DEG
#define TRAY_MIN_DEG 0.0f
#endif
#ifndef TRAY_MAX_DEG
#define TRAY_MAX_DEG 270.0f
#endif
#ifndef MAST_UP_DEG
#define MAST_UP_DEG 90.0f
#endif
#ifndef MAST_DOWN_DEG
#define MAST_DOWN_DEG 0.0f
#endif
// ── 雷达收放舵机：上电必须进入确定状态（禁止无信号悬空）────────────────
// 【2026-10-06 用户指出 + 实机 R7 印证】该舵机**没有型号可查**（实物无丝印/无手册），
// 若上电后 LEDC 输出 duty=0（无脉冲）它就**松轴悬空**，雷达安装角变成一个任意值：
//   · 雷达外参（+175,−75 / β0=180.05°）只在"展开"位成立 ⇒ 角度不对则**所有场地坐标全错**；
//   · 悬空位还可能让雷达扫到自己/支架，制造**稳定假障碍**（R7 实测到极差为 0 的假簇，
//     卡在启停区2 出口带，直接把该区判成 DOCK_BLOCKED）。
// 因此：上电即把该路驱动到 MAST_BOOT_DEG（= 放=展开，与"外参只对展开位有效"一致），
// 并在 manip/规划入口校验"桅杆状态已确定"，未确定时**不允许真实运行**。
#ifndef MAST_BOOT_DEG
#define MAST_BOOT_DEG 0.0f        // = MAST_DOWN_DEG（展开位；外参以此为准）
#endif
// 上电驱动到确定位后，等待舵机走完斜坡的确认时间（ms）。舵机无位置反馈，
// 这里靠"命令已下发 + 斜坡走完预估"给出确定态，不谎称有闭环。
#ifndef MAST_SETTLE_MS
#define MAST_SETTLE_MS 1200
#endif

// ── 取放序列时序参数 ─────────────────────────────────────────
#ifndef GRIP_SETTLE_MS
#define GRIP_SETTLE_MS 400       // 夹爪闭合后稳定等待
#endif
#ifndef MANIP_MAX_STEPS
#define MANIP_MAX_STEPS 24       // 车载定位→夹取→放置含17步
#endif

// ── 上电自动完整校准 ─────────────────────────────────────────────────
// 为什么必须有：ZDT X42S **硬件无掉电记录**（docs/机械臂模块设计.md §2/§9.3），
// 每次上电/烧录零点都失效 ⇒ 不重标的话 st->pos 只是编码器原始读数，
// 软限位（相对零点定义）判据失效，臂可能被开过真实机械极限。
// 由 arm 模块自己在 arm_tick() 里触发（机械臂器件唯一对外入口，见模块设计 §三）。
// ⚠ arm_calibrate() 是**同步阻塞**的（最长 ~90s，期间 loop 不转）：上电那一下
//    桥会看到 ESP32 短暂无响应，属预期。
// ⚠ 前置：两轴在线且空闲（arm_calibrate 自带判据）。臂离线时跳过，不反复重试。
#ifndef ARM_CAL_AUTO_EN
#define ARM_CAL_AUTO_EN 1
#endif
#ifndef ARM_CAL_AUTO_DELAY_MS
#define ARM_CAL_AUTO_DELAY_MS 3000   // 与底盘地图自动标定同量级（MAP_DEFAULT_CALIB 3s）
#endif

#endif // CONFIG_MANIP_H


// ═══════════════════════════════════════════════════════════════════
//  视觉伺服对中（抓取前置：转臂 180° + 升降 + 伸缩 三器件实时联动）
//  设计全文 docs/机械臂视觉伺服对中设计.md；实现 manip/arm/getring/align/。
//  增益来源：B01 实机实测（2026-10-09，ψ=180°、z=5.1mm、d=0）——
//  三轴近解耦，所以控制律是三条独立比例律，**不需要矩阵求逆**。
// ═══════════════════════════════════════════════════════════════════

// 圆环对齐参考：夹持物料→用户现场微调→释放，固定当前位姿采50个不同检测帧。
// 框几何中心平均(129.65,154.53)px；σ=(0.6726812023536856,0.42906875905849867)px。
// 对应未码垛操作高度239924counts，转臂命令172.2°、伸缩54012counts。
// 来源docs/calibration/arm_ring_center_2026-10-10.json；相机/夹爪装配变化须重标。
// UART中心为整像素，50帧其均值(129.54,154.4)，保留几何均值不先截断参考。
#define ARM_VIS_CX_PX      129.65f
#define ARM_VIS_CY_PX      154.53f

// ── 实测增益（B01；改这些数必须附新的实机依据）──────────────────
#define ARM_VIS_K_PSI      4.66f    // ∂cu/∂ψ = +4.66 px/°（5° ⇒ 23.3px）
#define ARM_VIS_K_D        0.65f    // 收回 1mm ⇒ cv 减 0.65px（∂v/∂d = −0.65）
#define ARM_VIS_K_Z_PCT    0.467f   // 下降 1mm ⇒ 框宽 +0.467%（k_z = w×0.467/100 px/mm）

// ── 预置位（S2）─────────────────────────────────────────────────
// 快速对中预置（2026-10-11 用户硬指标：对中 ≤5s）。不再绕 60mm 观察高度+下降排他：
// 直接到示教位姿（转臂172.2°/伸缩54012/升降239924，即放置示教那一位姿），
// 圆环在那里 w≈254px、示教300帧单环，检测条件本来就成立。
// 预置分两步：先摆到示教角+3°（高侧），再**减角**回到示教角——复现放置示教当时的
// 逼近方向（用户当时是 173.2→172.2 递减到位），否则转臂回差会让 v 偏出 7..8px，
// 精修段要花两段伸缩脉冲去追（实测 t82：4.79s，其中 1.3s 就是这两段）。
#define ARM_VIS_PSI_PRESET_DEG  175.2f // 高侧预置角 = 示教目标角 + 3°（缺省值；0x2E sub=3 可运行期指定目标角）
#define ARM_VIS_PSI_TARGET_DEG  172.2f // 放置示教当时的转臂命令角（参考点就在此位姿测得）
#define ARM_VIS_PSI_SMALL_DEG    15.0f // 转臂离目标角这么近就免"抬离+大摆"（赛时上一动作多半已就位）
#define ARM_VIS_COARSE_DAMP        0.70f // 粗段转臂步长阻尼：斜率模型±30%内，0.7步仍单调收敛；
                                        // 0.35 在车身偏移时要把 110px 分成 6~8 步（实测 ~5s）
#define ARM_VIS_COARSE_EXIT_PX      6.0f // 粗段退出带。试过收到 3px 想让精修只剩一步，
                                         // 实测反而更差（t140~t143 全 FAIL，13~28 条命令）：
                                         // 粗段步长本身就大于 3px，收窄只会让它自己churn。
#define ARM_VIS_MULTI_HOLD_MS      400   // 多环持续这么久才退回下降；瞬时闪烁只停轴等下一帧
// 低位剔除小环：另一个检出的宽、高**都**比本帧最大框小这么多像素 ⇒ 不是同一个环。
// 只在最大框已达测量尺度时启用（高位误检框又大又不稳，不能在那里用这条）。
#define ARM_VIS_DROP_SMALL_PX       15
#define ARM_VIS_D_PRESET_COUNTS 38072  // 示教伸缩位再**伸长 30mm**（54012 − 30×531.35）；原 54012 在斜角位形下随动板贴底盘，2026-10-13 实机撞底盘后改
#define ARM_VIS_PSI_OUT_DEG   180.0f  // 旧"外侧"观测角；仅保留给 B01 增益换算
// 伸缩预置＝行程中点：零点在伸长端硬限位，取中才换来 ±62.5mm 双向行程。
// 66419 counts(125.0mm) / 2 = 33209 counts(62.5mm)。
#define ARM_VIS_D_MID_COUNTS  33209
// 观察高度已取消：预置直接到工作高度（示教位姿）。旧值60.0mm仅留作历史记录。
#define ARM_VIS_Z_ACQUIRE_MM  144.81f // = ARM_LIFT_GROUND_CONTACT_COUNTS/1656.8
#define ARM_VIS_Z_START_MM    (ARM_LIFT_STOW_PULSES / ARM_LIFT_COUNTS_PER_MM) // 已验证卸载余量15000 counts；不压顶端保持

// ── 目标与判据 ─────────────────────────────────────────────────
// 测量尺度下限（非夹取高度）：先下降放大目标并排他，之后固定高度精对中。
// 当前场景220px下限：达到后仍多环继续降；锁定低位后不追框宽小幅波动。
#define ARM_VIS_TARGET_W_PX   220.0f
#define ARM_VIS_RANGE_TOL_PX  1.0f    // 尺度下限的像素量化余量
// 最终中心验收按用户定案±2px；仍瞄准示教中心，不改变单环/大小/形状/贴边防御。
// 停准带：只要求"机械停在 6px 内"，位姿精度由结果里的残余偏差反算保证（见 align_take_result）。
#define ARM_VIS_DZ_PX         6.0f    // |u|、|v| 同时≤6px 即累计最终稳态（远半径量化≈3.7px，2px 会磨到分钟级）
#define ARM_VIS_COARSE_V_PX   20.0f // 下降前纵向保视带（放宽：残余由位姿反算吃掉，不再要求机械居中）
#define ARM_VIS_COARSE_PX     40.0f   // 粗定位→精定位切换阈值
#define ARM_VIS_N_HOLD        3       // 连续 N 帧落在死区内才算稳
#define ARM_VIS_MIN_SCORE     25      // 有效环最低置信度（0..100）
#define ARM_VIS_EXCL_MIN_RINGS 1      // 排他要满足的"画面内环数"
// 完整圆环几何防御：大小双轴判，长宽比max/min；阈值为待实机核验起值，不放宽中心验收。
#define ARM_VIS_BOX_ASPECT_MAX   1.15f // 当前300帧max1.032258；兼容B01完整133/117=1.136752，半环约2拒绝
#define ARM_VIS_BOX_MIN_FRAC     0.90f // 锁高度后两边仍>=目标尺度的90%，防小残框
// 纵向停准带可以放宽：伸缩残余 v 由结果位姿反算（d += v/kd）补掉，估计精度不降。
#define ARM_VIS_DZ_V_PX          50.0f   // 纵向允许更大：顶到伸缩极限时靠 kd 探针 + 反算保证精度
#define ARM_VIS_IMAGE_W_PX       320
#define ARM_VIS_IMAGE_H_PX       320
#define ARM_VIS_EDGE_MARGIN_PX   8.0f // 近边预警/下降保视，不直接判截断
// 真正"被画面切掉"的阈值：框边**越出/贴到**画面边界才算截断。
// 参考点在 129.65（偏左），框宽 255 时 u=0 处左距只有 2.15px——1.0px 阈值会把
// 验收带 |u|≤2 里的落点判成截断，精修与粗修来回踢（实测 t99 白耗 ~2s）。
// 被切掉一半的环，其框是从 x=0 起算的（l=0），这条依然拦得住。
#define ARM_VIS_CLIP_MARGIN_PX   0.0f
#define ARM_VIS_BOX_MAX_PX       255.0f // u8最大可表达尺寸，当前252..256源框饱和到255
#define ARM_VIS_EDGE_PSI_DEG     2.0f  // 方向恢复的一条完整角度命令，非精修最小步长
#define ARM_VIS_EDGE_D_MM_S      8.0f  // 方向恢复伸缩速度，正常arm限位/TTL继续生效

// ── 时序 ───────────────────────────────────────────────────────
// 100Hz。相机 58.9FPS(17ms/帧)：20ms 拍会把"取到新帧"再延迟平均 10ms，
// 且与帧率拍频。取 10ms 后每帧都能被及时消费（消费侧已改为只取最新帧）。
#define ARM_VIS_TICK_MS       10
#define ARM_VIS_CMD_HOLD_MS    60     // 下发动作后的最小静默；命令后另有观察窗兜住
#define ARM_VIS_ACQUIRE_FULL_MS 500   // 首批残框不立即锁定，先等完整可信目标
#define ARM_VIS_ACQUIRE_MIN_PX  64      // 首选完整框两边至少64px，其他仍计入环数
// 无帧/丢目标先停住等恢复；不按累计时长放弃本轮对中。
#define ARM_VIS_SETTLE_MS     250     // 终态稳定观察窗（5s指标下按新帧数保证，不靠时长）
// 对中耗时仅作遥测/性能评价，不设累计时间失败门。


// ═══════════════════════════════════════════════════════════════════
//  臂端速度模式闭环（2026-10-09 用户定案：臂端控制全换速度模式）
//  位置模式（0xFD）＝一条命令一个有限目标、到位前不能再动 ⇒ 视觉闭环的控制
//  周期被锁死在秒级（实测一次对中 RANGE 段 19 步、收敛 20s）。
//  速度模式让 ESP32 每 20ms 重算一次速度，闭环才做得起来。
//  实现见 manip/arm.cpp「速度模式闭环」一节；红线替换理由见该节顶部注释。
// ═══════════════════════════════════════════════════════════════════
#define ARM_SERVO_TICK_MS        20       // 闭环周期（50Hz）
#define ARM_SERVO_ACCEL          0        // ZDT 加速度档：0=直接（速度曲线由本层规划）
// 限速用物理量（mm/s），再按各轴 counts/mm 折算——两轴齿条导程差 3 倍，
// 用同一个 rpm 会让两轴的实际线速度差 3 倍。这个值同时是心跳兜底的最坏冲程：
// 120mm/s × 0.5s(ARM_HEARTBEAT_MS) = 60mm —— 上电时轴若在行程中段，心跳失联的
// 最坏冲程相应变大，软限位余量(ARM_SERVO_VEL_MARGIN_C2)与停止余量必须一起看。
// 2026-10-11：对中要进 5s，位置模式这一段是主要瓶颈（z 行程 144.8mm）。30→120mm/s
// 后 z 满程约 1.2s。减速常数同步抬高，否则规划减速度会让它在目标前 60mm 就开始减速。
#define ARM_SERVO_VMAX_MM_S      120.0f
#define ARM_SERVO_DECEL_C2       1500000.0f // 规划减速度 counts/s²：满速(120mm/s)停住≈8mm(LIFT)
// 起步最小速度 counts/s，防死区外爬不动。
// ⚠ 本值不等于生效值：servo_rpm_of() 做 v/1092.27 整数取整，
//    请求 4000 实兑 3rpm=3277 counts/s（6000→5rpm=5461、8000→7rpm=7646）。
// 爬行段（减速曲线落到底之后一直到进死区）时长 = (死区 260 counts + 停止余量) ÷ 实兑 VMIN。
//
// 2026-10-21 实测否决了"抬 VMIN / 收 MARGIN 压缩爬行段"这条路（保留 4000/800）：
//    改 VMIN 4000→6000 + MARGIN 800→400（爬行段名义 244ms→73ms，模型预期 −6.2s/轮）
//    实跑 3 轮：58.8 / 57.4s（另有 1 轮 30.8s 中途失败），对照基线 47.87s ⇒ **+10.2s 倒退**。
//    把固定开销按轴分解（回归 ms = 截距 + 斜率×mm，各 27~46 个样本）：
//        LIFT  479→546ms（+67，可接受）    EXT  611→1292ms（+681，元凶）
//    行程斜率、每拍时、残差分布都没变（LIFT 残差中位反而 162→96 更好），
//    说明不是"没走对位置"，而是 **MARGIN 相对本轴死区太小**：
//    MARGIN=400 只剩 1.54×死区(260)，而 EXT 每 count 只有 0.49mm 的当量、
//    一拍位移 109 counts 就吃掉 MARGIN 的 27%，末段减速曲线来不及落到 VMIN
//    就已经进死区 ⇒ 触发"进死区→残差超容差→重新给速度"的循环，每轮多付 680ms。
//    LIFT 因为行程精度高（1656.8 counts/mm）同样条件只多付 67ms。
//    ⇒ 800 这个值对 EXT 是**必要余量**不是浪费。要再压缩必须按轴分别定 MARGIN，
//      不能用一个全局值同时压在两个量纲差 3.1 倍的轴上。
#define ARM_SERVO_VMIN_C2        4000
#define ARM_SERVO_DEAD_COUNTS    260      // 到位死区（LIFT 0.16mm / EXT 0.49mm）
#define ARM_SERVO_FB_TIMEOUT_MS  120      // 位置回读失联 ⇒ 停车（最内层兜底）
#define ARM_SERVO_STALL_MS       900      // 位置长时间无进展 ⇒ 停车（顶硬端/堵转）
#define ARM_SERVO_PROGRESS_C2    60       // 判"有进展"的最小位移 counts
// 目标位置运动不以绝对时长判故障；失联/无进展/限位保护在每拍执行。

#define ARM_SERVO_VEL_TTL_MS     300     // 连续速度模式：调用方停更 ⇒ 自动停车
#define ARM_SERVO_VEL_MARGIN_C2  3000    // 软限位前的停止余量（counts）
// 软限位"允许越界带"：减速滞后必然让轴在硬端多冲几十~几百 counts（实测 LIFT
// 停在 -276）。零点本身就是硬端，这点过冲是机械正常的，不能当故障——否则
// 越限后所有运动被拒，状态机会死锁（2026-10-09 实机）。
#define ARM_SERVO_LIMIT_SLACK_C2 3000
// 减速提前量：把规划减速度的起点往前挪，减少撞硬端的过冲
// 2026-10-20 五轮计时实测（docs/实测/2026-10-20三环链式取放五轮计时实测.md）：
// 本常量就是减速曲线降到 VMIN 后剩下的爬行距离，1500 counts 在 VMIN=4000 下
// 要走 0.44s/步，而单步固定开销 LIFT 0.81s / EXT 0.86s 正是它主导。收到 800
// （LIFT 0.48mm / EXT 1.51mm 余量）仍远大于死区 260 counts，减速曲线照样在
// 进死区前落到 VMIN，停车判据不变，只缩短爬行段：单步 700 counts ÷ 4000
// counts/s = −0.175s，模型轴时 24.70→20.36 s/轮（−4.34 s，−18%）。
// 死区 260 counts 不动：align/align_coarse.cpp 拿它当预置位复检门。
//
// 2026-10-21 实测否决了继续下压（800→400 与 VMIN 4000→6000 同批）：
//    名义爬行段 323ms→121ms、模型预期 −6.2s/轮，实跑 58.8/57.4s ⇒ 倒退 +10.2s，
//    已回退到 800/4000。根因与为什么 800 对 EXT 是**必要余量**，见上方 VMIN 段注释。
#define ARM_SERVO_STOP_MARGIN_C2 800
// 进死区后的"稳住"拍数：到位不能立刻摘闭环。
// 实测（2026-10-18 车载取料）：目标 3314 counts，报到位时 3412（残差 -98 在死区内），
// 但摘闭环后电机按内部斜坡继续滑行，最终停在 1562（冲过头 1752 counts ≈1.06mm），
// 2mm 的收拢高度直接变成 0.94mm。修法：进死区先零速保持 N 拍，位置稳定才收尾。
// 2026-10-21 单变量下调 12→8（满拍 240ms→160ms，一次满拍动作省 4 拍 = 80ms）。
// 依据：实测 53 次动作里 41 次用满拍、12 次用 TRANSIT(4)，零速保持合计 10.32s
// （LIFT 5.28 + EXT 5.04），折算 34 次/轮约 6.6s，纯等待、不改变任何运动结果。
// 停稳证据由「拍数 × 每拍位移 ≤ ARM_SERVO_HOLD_TOL_C2、超容差重新数拍」保证
// （device_axis.cpp 零速保持段），缩短拍数只缩短"多久报到位"，不放松任何安全判据。
//
// 2026-10-21 再单变量下调 8→4（满拍 160ms→80ms）。这一维就是"每个动作末尾的停顿"：
// 单轮实测 33 次绝对运动、每次满拍 ⇒ 160ms×33 = 5.3s 是纯等待。收到 4 拍后等于
// 与 ARM_SETTLE_TRANSIT 同档（该档已在 LIFT 的 [1]/[7]/[12] 三步上跑过多轮，
// 链式几何验收通过），因此效果可预期为每轮 −80ms×绝对运动次数 ≈ −2.6s。
// 为什么不会"提前报到位"：保持段逐拍比 |pos−hold_pos|，超过 HOLD_TOL_C2 就重新
// 数拍（device_axis.cpp:671），所以仍在滑的轴不会被误判；缩短的只是"已经稳住之后
// 还要再确认几拍"。最坏情况是停在 39 counts/拍（≈1.2mm/s LIFT / 3.9mm/s EXT）的
// 极慢漂移被判稳，多走的距离 ≤ (8−4)×39 counts ≈ 0.09mm(LIFT)/0.29mm(EXT)。
#ifndef ARM_SERVO_HOLD_TICKS
#define ARM_SERVO_HOLD_TICKS 4       // 50Hz 闭环 ⇒ 80ms 零速保持
#endif
#ifndef ARM_SERVO_HOLD_TOL_C2
#define ARM_SERVO_HOLD_TOL_C2 40     // 保持期间允许的位置抖动（counts）
#endif

// ── 阶段内控制参数（所有行为由 arm 域消费）────────────────────────
#define ARM_VIS_TRACK_GATE_PX     80.0f  // 同一目标的帧间最近邻门；失配停车、不换环
// 交接入口（0x2E sub=3，带目标角启动）**锁定首个可信框**：连续扫描“发现→交接”时，
// 上一环的残框与刚发现的邻环可能同帧（窗口 50° > 环间距 37.25°）。实测 2026-10-13：
// 不锁定时 n_rings 在 1↔2 反复、COARSE↔RANGE 打 131s/36 条命令不收敛；锁定后两次复验
// n_rings 全程=1。规则：先锁第一个可信框 → 来了完整框就升级 → 同级别只看“离参考点最近”，
// 且一旦锁到完整框只升不降；关联仍用常规 80px 门（门只管“别改选另一环”，
// 不能用来卡锁定目标自身的帧间跳动，否则贴边目标一跳就丢、退回死等）。
#define ARM_VIS_HANDOFF_LOCK       1
#define ARM_VIS_PSI_STEP_MAX_DEG  10.0f  // 固定高度精修单条上限
#define ARM_VIS_PSI_COARSE_MAX_DEG 30.0f // 粗保视单条上限，不拆成软件斜坡
// 命令后观察窗。
// 2026-10-11 两次压它失败（t151~t154、t222~t227）都是**在 FIFO 积压没修的时候**做的：
// 当时每次决策用的帧本身就旧 ~136ms，再砍观察窗 ⇒ 测量取在命令之前的画面上，必然跑飞。
// arm_cam_pop 改成"只取最新帧"后实测消费龄 age=1~7ms（原来积满 8 帧 ≈136ms），
// 观察窗只需覆盖相机侧管线（曝光+检出14~17ms、EMA 4帧≈68ms、UART≈4ms）≈90ms + 余振余量。
// 相机侧 DET_SMOOTH_ENABLE 关掉后管线只剩 ≈25ms，但仍实测 150ms 不够：
// 6 轮 3/6 DONE（同配置 250ms 时 15/15）⇒ 卡住观察窗的是**机械余振**，不是链路。
// 命令后机械沉降等待。两处实测边界：去掉(0ms) ⇒ 6 轮只 1 轮 DONE；收到 180ms ⇒
// 10 轮里 9 轮 >5s（median 7.01s，机构还没停稳就被采信，落点噪声把扫描带偏）。保持 250。
#define ARM_VIS_PSI_OBSERVE_MS    250
#define ARM_VIS_PSI_SETTLE_CAP_MS  900    // 观察窗硬上限：结构余振让漂移判据不过时也放行，
                                          // 否则精修段会在一次转臂后空等数秒（实测 t96 等了3.5s）
#define ARM_VIS_CAL_W_PX         148.0f // B01增益对应尺度
#define ARM_VIS_PSI_NORMALIZE_BIAS_DEG 0.9f // 当前dec→inc同角落点约7px；仅首次方向归一化
// 高侧预置量。实测（t158/t159）：低位一次 1.2° 预置摆动，会让落点整体挪 13~14px
// （≈40px/°的等效跳变，是齿系回差+结构柔度的合力），而验收带只有 ±2px。
// 结论：**预置在低位是有害的**，步进必须直接下发给目标角，靠"每步同向小步"保持落点一致。
// 设 1.2 的版本实测 2/4，设 0 的版本 3/4。不是软件斜坡。
#define ARM_VIS_PSI_APPROACH_DEG  0.0f
#define ARM_VIS_PSI_RESPONSE_TIMEOUT_MS 1200
#define ARM_VIS_PSI_WINDOW_MS      320 // 真实响应后整个水平窗口（漂移判据是速率量，与窗长无关）
#define ARM_VIS_PSI_DRIFT_PX_S      0.5f // 窗口两半中心均值的最大漂移速度
#define ARM_VIS_PSI_STABLE_SD_PX    0.8f // 已录静止Q4水平噪声约0.2..0.5px
// 低位精修：先伸缩做出纵向余量，再固定伸缩用转臂逼近；终止判据与验收带一致。
// 旧判据 mean+2.5σ≤2px 在当前静止抖动（σ≈0.4..0.7px）下无解 ⇒ 实测 t43/t45/t47/t56/t57
// 终态已在±2px内仍30s超时。现在窗口均值进入"半格带"即停稳，逐帧±2px仍由SETTLE判。
#define ARM_VIS_FINE_WINDOW_MS      60  // 静止窗下限；真正的门是"独立新帧数"（见 FINE_SAMPLES）
#define ARM_VIS_FINE_SAMPLES         6  // 窗口**独立新帧**数：6帧@58.9FPS ≈ 100ms（加速精修）
#define ARM_VIS_PSI_MIN_SAMPLES     9   // 水平稳定窗最少样本（30Hz 下 9 帧≈300ms）
#define ARM_VIS_FINE_SETTLE_PX     6.0f // 交SETTLE前窗口均值上限：与停准带一致（位姿由残余偏差反算）
                                        // （0.8 会为 -0.85px 这种已达标的落点再发一段逼近，t61/t66即此超时）
#define ARM_VIS_FINE_SIGMA_MAX_PX  2.0f // 窗口样本σ上限（原 1.0）：留出转臂量化/停稳抖动余量
#define ARM_VIS_FINE_ACCEPT_PX     2.0f // 已到最优可执行档位时不再重发（≥最小步可分辨误差），交SETTLE逐帧判
// 纵向动作门 = 验收带本身(2px)。取 1.2px 时每个伸缩脉冲都会把 v 顶出带外再回来，
// 实测 t243 在带内来回发了 14 条伸缩脉冲（d 在 38124~38958 间振荡），纯属自激。
#define ARM_VIS_FINE_V_ACT_PX      50.0f   // 与 ARM_VIS_DZ_V_PX 对齐：够不着的纵向残余由反算补，不再发"动不了"的脉冲
                                        // 最小一段脉冲已≈0.7px，门限低于它只会来回推（t68七个脉冲即此）
#define ARM_VIS_FINE_IMPROVE_PX    0.4f // 一次逼近把|u|改善不到这么多就算"没改善"
#define ARM_VIS_FINE_D_PULSE_MS    150  // 伸缩脉冲下限：太短电机不动（旧120ms×0.8mm/s≈0.06px）
#define ARM_VIS_FINE_D_PULSE_MAX_MS 320
// 伸缩轴换向空程（实测 0.62mm：t441_6 第一条 0.677mm 脉冲只换来 0.20px，
// 同向第二条 0.248mm 换来 0.85px ⇒ kd≈3.4px/mm）。不补则纵向永远要两段脉冲。
#define ARM_VIS_FINE_D_SLACK_MM    0.6f
// 水平步"完全没动"时，把 b 的下界抬到"已累积命令 + 本步 + 余量"。
#define ARM_VIS_PSI_SLIP_MARGIN_DEG 0.4f
// 单个"没动"样本最多把回差下界抬这么多：防止一步顶到 2.5° 上限后全线过冲。
#define ARM_VIS_PSI_B_STEP_MAX_DEG  0.5f
#define ARM_VIS_FINE_D_DAMP        0.7f // 低位伸缩脉冲阻尼：kd 实测 2.6..3.9px/mm 会跳，满量必过冲
// 超过它算大残差：脉冲下限 150ms + 斜坡必然欠交付，改用满量。
// ⚠ 必须 > 动作门(ARM_VIS_FINE_V_ACT_PX=2.0)：等于门限时，恰好 2px 的残差走满量，
//   kd 一低估就过冲到反侧 2.1~2.4px（> 门）→ 再触发一次反向脉冲，形成 ±2.1px 极限环
//   （t465_4/t465_10 各烧掉 4 条脉冲，单轮 8.2s）。留 3.0 让这一档走 0.7 阻尼。
#define ARM_VIS_FINE_V_BIG_PX      3.0f
#define ARM_VIS_FINE_D_DAMP_BIG    1.0f // 大残差阻尼（最坏 kd=3.9 时过冲 ≈1.7px < 动作门 2px）
#define ARM_VIS_FINE_PSI_DAMP      0.7f // 低位转臂落点插值阻尼：饱和框落点噪声大，插值零点易过头
// 跟踪关联里"尺寸差"相对"位置差"的权重：1px 尺寸差 ≈ 0.5px 位置差（0.25 = 0.5²）。
// 软代价：抖动只是代价略增，不会硬拒；但能压住"同帧两个框来回抢目标身份"。
// 2026-10-11 A/B：0.25 实测 3/6 DONE（t188~t193），0.0（只按中心距离）实测 5/6（t182~t187）。
// 同为 n=6，噪声范围内，但既然没有证据支持就取更简单的那条。
// 粗修单步的**视野位移**上限（像素）：视野位移有界 ⇒ 相邻帧检出框可比 ⇒
// 不会把"自己猛摆出来的新画面"当成新目标再折回去（用户 2026-10-11 观察到的自激振荡）。
#define ARM_VIS_COARSE_MAX_PX       35.0f
// 下降途中允许的偏心上限：超过它才折回粗修（否则下降的耦合会把 u/v 推过粗修带，
// 形成 RANGE↔COARSE 自激）。水平对中留给低位精修。
#define ARM_VIS_DESCEND_U_MAX_PX    22.0f
// 无对应命令时，粗修认为"测量跳变需先确认"的门限（px）。
#define ARM_VIS_COARSE_JUMP_PX      8.0f
// 相机断流看门狗：超过它没有新帧就重发抓帧模式（臂端相机只在收到模式后才上行；
// 那条命令一旦丢失/被吞，整轮会一直"尚未收到任何帧"直到超时——实测就是这个形态）。
#define ARM_VIS_STREAM_WD_MS        700
// 断流恢复的 STANDBY 停留时间。实测 2026-10-13：700ms 级快速来回（149 次/144s）**几乎无效**，
// 相机要停一会儿才重新开始上行；桥侧那条能成功的恢复路径中间也隔了 ~0.5s 且期间状态机已中止。
// 取 1500ms 先落 STANDBY，再回 PERIODIC。
#define ARM_VIS_STREAM_DWELL_MS    1500
#define ARM_VIS_DESCEND_V_MAX_PX    25.0f
// 精修扫描末段：|mu| 小于它就把步长收到 1 个 PWM 步（低位 ≈1.3px），
// 否则固定 2 步(2.6px)会落在 ±2.6px，正好卡在验收带外。
#define ARM_VIS_FINE_FINE_STEP_PX   4.0f
// 实测割线相对模型的采信区间：污染时它会给出一半的斜率，步长翻倍就是猛摆的来源。
#define ARM_VIS_COARSE_GAIN_LO      0.6f
#define ARM_VIS_COARSE_GAIN_HI      1.6f
#define ARM_VIS_ASSOC_SIZE_W       0.0f
// 低位转臂换向回差（等效单向偏移）。标定口径：换向步落点 u1 = u0·(1−gt/g) − sign(u0)·gt·(b_used−b_true)，
// 用 15 条换向步（t400_1/3/5/6）反解 b_true：均值 1.33°、标准差 0.09°（gt 取实机量到的 7.2px/°@w=255）。
// 关键不对称：b 用大 ⇒ 每步都冲过零点 ⇒ 必然再换向 ⇒ 极限环（实测 t400_1 在 ±3~5px 无限折返到停滞）；
// b 用小 ⇒ 首步欠冲不越零 ⇒ 后续同向续步（不付回差）一步到位。故先验取实测均值，并在轮内按落点残差在线修正。
#define ARM_VIS_PSI_BACKLASH_DEG   1.35f // 低位转臂换向回差（15 条换向步反解：1.33±0.09°）
#define ARM_VIS_SETTLE_KICK_MS     400  // 终态持续出带这么久才退回精修；单帧抖动只重置计数
#define ARM_VIS_PSI_FINE_STEP_MAX_DEG 3.0f // 精修单向扫描首步上限
// 精修一律用**模型**增益：实测割线（coarse_gain）被回差/耦合污染到 0.6×模型以下（t400 实测 g=4.74~4.94），
// 而模型 k=4.66·w/148 在 w=255 给 8.03px/°，实机直接量到 gt≈7.2px/°（与 15 条换向步反解一致）。
// 取模型（略大于真值）⇒ 首步欠冲、绝不越零；只有越零才触发换向，换向才付回差。
#define ARM_VIS_FINE_GT_FRAC       0.9f  // 实测真值/模型 = 7.2/8.03，在线修正回差时用
#define ARM_VIS_FINE_CONT_STEP_MAX_DEG 2.0f // 同向续步上限（续步不付回差，落点 = gt·Δψ）
#define ARM_VIS_FINE_V_FAST_PX     3.0f // （保留）连续闭环阈值；实测因 EMA 滞后易过冲，当前不用
#define ARM_VIS_FINE_V_STOP_PX     1.0f // 连续模式进带即停（再由窗口均值判是否达标）
#define ARM_VIS_FINE_V_FAST_MAX_MS 600  // 连续模式最长驱动时间（防呆；正常 ~400ms 就进带） // 上限必须<ARM_SERVO_VEL_TTL_MS=300：调用方停更会被底层自动停车
// 速度随残差缩放：底层速度量化到整数RPM（1RPM=2.05mm/s），固定8mm/s时最小一段就有0.93mm≈2.2px，
// 会把 ±1px 的残差直接推过目标 ⇒ 只能来回。小残差用小速度，最小一段降到≈0.31mm≈0.7px。
#define ARM_VIS_FINE_V_D_PER_PX    2.0f // 每px残差给多少mm/s
#define ARM_VIS_FINE_D_MM_S_MIN    2.0f // 速度下限（1RPM≈2.05mm/s）
#define ARM_VIS_FINE_D_MM_S        8.0f // 速度上限（8mm/s→3RPM≈6.2mm/s）
#define ARM_VIS_K_D_CAL_W_PX     133.0f // B01 ∂v/∂d=−0.65px/mm 的观测框宽；仅作无实测时的模型
// 低位(w≈220)实测 ∂v/∂d：t60 八次脉冲反算 2.50..2.92px/mm。B01 是高位(w=133)的0.65，
// 两者差4倍，说明该增益随高度强非线性——所以起步给实测值，运行中再按真实位移更新。
#define ARM_VIS_K_D_LOW_PX_PER_MM  2.70f
#define ARM_VIS_PSI_MIN_STEP_DEG   0.17f // 一个PWM步（14位/50Hz、0..270°量程）
#define ARM_VIS_SAT_EDGE_OK_PX      8.0f // 框宽饱和时允许多大的中心偏移不算"贴边假象"
#define ARM_VIS_PSI_EDGE_MIN_DEG    0.7f // 贴边回收的最小步：必须高过舵机死区(≈0.3°)
// 环计数只排除"明显不是环"的细长条（背景/边缘伪框，实测长短边比9.4）；
// 半环≈2.0 仍计数，贴边/低分也仍计数——不是"过滤凑单环"。
#define ARM_VIS_COUNT_ASPECT_MAX    2.5f
// 低位实测 ∂u/∂ψ：t57=8.5、t65=6.16、t66=6.42/4.64/6.91 px/°，而 B01 尺度模型在 w=220 给 6.89，
// 正落在实测区间中部 ⇒ 无实测落点对时直接用模型，不再放大（0.70 会让首次逼近少走 1/3 ⇒ t66 多耗两段）。
// 让步长落在实测增益区间中点上：无实测落点对时用 k_psi()/0.87。样本 6.16/6.42/6.91/8.52/9.63，
// 取 7.9px/° 使最大相对误差 ±22%（用 6.89 时对 9.63 那轮会多走 1/3 ⇒ 首次落点 +3.2px，t72）。
#define ARM_VIS_PSI_PRIOR_DAMP     0.87f
#define ARM_VIS_PSI_TRIM_DAMP      1.0f // 按尺度修正后的残差目标，一条下发
// ── 精修水平：简化比例步进（2026-10-17 实机标定）────────────────────
// 入口姿态（环3、大半径、w≈243）下旧"回差在线估计 + 换向/续步补偿"策略在
// ±6~15px 之间振荡，实测 53s/107s 才 DONE。改为固定增益的阻尼比例步：
// 每窗只走 damp·|mu|/g，不补回差、不做越零特判，靠同一方向累积穿透回差。
#ifndef ARM_VIS_FINE_G_SCALE
#define ARM_VIS_FINE_G_SCALE       2.00f // 模型增益偏低（实测 gt≈9.6~22 vs 模型 7.65 @w=243；取大步长侧）
#endif
#ifndef ARM_VIS_FINE_PROP_DAMP
#define ARM_VIS_FINE_PROP_DAMP     0.6f  // 每步只走六成残差，避免过冲
#endif
// ── 环间几何（环2 搜索弧）────────────────────────────────────────────
// 三环共线等距，环心距 150mm（环外径 95 + 间隙 55）。
#ifndef ARM_RING_PITCH_MM
#define ARM_RING_PITCH_MM          150.0f
#endif
// 环外径（用于"像素↔毫米"尺度：s_mm = 外径 / 框宽）
#ifndef ARM_RING_OD_MM
#define ARM_RING_OD_MM             95.0f
#endif
// 伸缩读数→真实半径的系统性修正（2026-10-18 三环实测反解）：
// 直接用 d 换算时三环共线残差 10.7mm、间距 147/144（标称 150）；
// 按 d_true = 0.905*d + 5.0 修正后残差 3.65mm、间距 146.7/145.0。
// 只用于"位姿↔平面坐标"换算（链条预测/验收日志），不改变运动控制。
#ifndef ARM_RING_D_SCALE
#define ARM_RING_D_SCALE           0.905f
#endif
#ifndef ARM_RING_D_OFFSET_MM
#define ARM_RING_D_OFFSET_MM       5.0f
#endif
// 臂长：伸缩读数=0（伸长端）时，相机轴心距升降轴的半径（mm）。
// arm_traj 实测反解 r0=282.3mm（2026-10-17 三环等距/共线拟合）；相机/夹爪装配变化须重标。
#ifndef ARM_VIS_R0_MM
#define ARM_VIS_R0_MM              282.3f
#endif
// 对中的"期望半径带"半宽（mm），基准是**该环的期望 R**，不是本轮起始读数。
// 实测均值：环3 R=237.4、环2 R=186.2、入口 R=217.9（d=65.6mm）。
// 两条约束把 B 卡在 [19.5, 25.6]：
//   A 入口 R=217.9 必须落在环3 带内（粗定位"只收不伸"后第一次判带就在入口）⇒ B>=19.5；
//   B 环3/环2 两带不重叠 ⇒ B<=(237.4-186.2)/2=25.6。
// 取 22.0：环3 带[215.4,259.4]、环2 带[164.2,208.2]，带间隙 7.2mm；
// 对应的伸缩读数区间环3 d∈[19.8,68.4]、环2 d∈[76.4,125.0]，d 间隙 8.0mm，
// 入口 d=65.6mm 在环3 带内余量 2.5mm（B=20 只剩 0.5mm，太脆；B=23 间隙缩到 5.7mm）。
// 只在 align_request_t.accept_radius_mm > 0（逐环显式给期望半径）时生效。
#ifndef ARM_ALIGN_RADIUS_BAND_MM
#define ARM_ALIGN_RADIUS_BAND_MM   22.0f
#endif
// 逐环期望平面半径（mm）：对中时用来判"画面里这个环是不是我要找的那个"。
// 实测均值（r6/t7 的 [AV] DONE d= 按 ring_radius_mm 换算）：
//   环3 d=40.3~46.9 ⇒ R=234.8~240.8，均值 237.4；
//   环2 d=99.3~101.5 ⇒ R=185.4~187.4，均值 186.2；两者相距 51.2mm。
// 环1 不在表内：它的期望半径由 P1=2·P2−P3 递推得出（predict_ring1_from 已算好 R1）。
// 标定/换车后须重测；这三个数只用于"选哪个环"，不改变任何运动标定。
#ifndef ARM_RING3_EXPECT_R_MM
#define ARM_RING3_EXPECT_R_MM      237.4f
#endif
#ifndef ARM_RING2_EXPECT_R_MM
#define ARM_RING2_EXPECT_R_MM      186.2f
#endif
// 环3 与 环2 的平面半径差（mm）：三环等距排列的**场地几何量**，与伸缩零点/装配无关。
// 由标定值反解：237.4 − 186.2 = 51.2。
// 用途：环2 的期望半径改为"本环实测的环3 半径 − 本间距"现场推导（见 getring.cpp
// expected_r_for()）。为什么不能只用上面那个绝对值：它把标定当时的**伸缩零点**一起
// 写死了；2026-10-22 实机实测三环 d 整体比标定期大 19~28mm（零点漂移），
// 绝对值就成了"永远差 20mm 的门"——正确观测被拒（环2 观测 R=161.6 对期望 186.2±22），
// 而偏差小的隔壁环反而通过（环3 观测 R=219.4 落进 237.4±22 被当成环2 接受），
// 三环塌缩到同一点。间距是差值，零点漂移对它无影响。
#ifndef ARM_RING_SPACING_MM
#define ARM_RING_SPACING_MM        51.2f
#endif
// 环2 扫弧：伸缩可达上限取实测缩回极限 117.27mm（收回读数）。
#ifndef ARM_RING2_SWEEP_RETRACT_MAX_MM
#define ARM_RING2_SWEEP_RETRACT_MAX_MM   117.27f
#endif
// 环列方向先验：环2 只会在环3 的同一侧（环列是一条直线，环3 是端点，
// 另一侧没有环）。+1 = 环2 在环3 的 ψ 增大侧（本机对位实测：环3 ψ≈131 时环2 ψ≈170）；
// 若换发车区/对位方向相反，改为 −1。
#ifndef ARM_RING2_ARC_SIDE
#define ARM_RING2_ARC_SIDE               1.0f
#endif
// 指定环（三槽批任务）的重新捕获门：连续新帧里没有任何可信目标达这么久，
// 就抬到横移安全高度扫视找回，而不是原地停等。相机断流不计入本计时。
#ifndef ARM_VIS_REACQUIRE_MS
#define ARM_VIS_REACQUIRE_MS      2000

// ── 环表勘测（模型驱动，不是固定梯子）────────────────────────────────────
// 观测位单帧 FOV≈320px÷k_psi(=4.66·w/148，w≈220 ⇒ 6.93px/°)≈46°，实测环距 12°，
// 故步长取 12°（≈2.3 倍重叠、不漏环），缺环未定号时按 6° 细分补测。
#define ARM_VIS_SURVEY_STEP_DEG     12.0f  // 勘测步长（=实测环距）
#define ARM_VIS_SURVEY_STEP_MIN_DEG  6.0f  // 细分步长
#define ARM_VIS_SURVEY_ARC_MIN_DEG 120.0f  // 勘测弧下限（已在实机验证过的转臂区间内）
#define ARM_VIS_SURVEY_ARC_MAX_DEG 228.0f  // 勘测弧上限
#define ARM_VIS_SURVEY_FRAMES         6    // 单站累计新帧数；不足不判决
#define ARM_VIS_SURVEY_SETTLE_MS    250    // 到站静置窗（与 PSI_OBSERVE 同量级）
#define ARM_VIS_SURVEY_MIN_FRAMES     2    // 聚类成立所需帧数：单帧不写表
#define ARM_VIS_SURVEY_CLUSTER_DEG   4.0f  // 站内同一环的聚类门
#define ARM_VIS_SURVEY_ASSOC_DEG     6.0f  // 环表关联门（pitch 未知时的默认值）
#define ARM_VIS_MODEL_MAX              6   // 环表条目上限
#define ARM_VIS_MODEL_VOTE_MIN         2   // 定号所需最少票（单帧标签没有否决权也没有决定权）
#define ARM_VIS_MODEL_CONFIRM_N        1   // 条目可用所需完整框观测次数
#define ARM_VIS_AIM_GATE_DEG         6.0f  // 按号直取/采纳的方位窗（≈pitch/2，不追邻环）
#define ARM_VIS_SURVEY_D_STEP       5400   // 勘测第3趟起交替改变的伸缩量（≈10.2mm，换观察距离再测）
#endif
// 兜底：目标两侧相反边同时贴边（无法对中）持续这么久就丢弃锚点重新识别。
// 只用来防止"方向不明"变成无恢复路径的死等，不是失败门、不结束任务。
#ifndef ARM_VIS_AMBIG_MS
#define ARM_VIS_AMBIG_MS          1000
#endif
// 自动下降尺度上限230；最终几何验收上限独立为BOX_MAX=255，不误挡操作高度大框。
// 近边预警不等于截断；真实触边或近边形状异常才恢复。这些不是防碰传感器。
#define ARM_VIS_MAX_W_PX         230.0f
#define ARM_VIS_V_D_PER_PX         1.20f
#define ARM_VIS_V_D_MAX           60.0f // 粗保视纵向回收速度：车身偏移时残差可达30mm+，
                                        // 25mm/s 要1.2s；轴本身能到120mm/s，粗段不必保守到那个程度
#define ARM_VIS_V_Z_PER_PX         1.00f
#define ARM_VIS_V_Z_MAX           25.0f
#define ARM_VIS_V_Z_EXCL_MM_S      8.0f
#define ARM_VIS_V_STOP_U_PX        1.0f
#define ARM_VIS_V_STOP_V_PX        1.0f
#define ARM_VIS_RANGE_STOP_PX      1.0f
