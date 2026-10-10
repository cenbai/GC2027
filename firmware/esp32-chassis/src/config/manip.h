#ifndef CONFIG_MANIP_H
#define CONFIG_MANIP_H

// ── 操纵子系统配置：舵机 4 路 + 臂 ZDT 电机（机械臂/物料盘/雷达收放）────
// 设计全文见 docs/操纵子系统设计.md。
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
// 其它模块/上位机角度命令都走 arm_rot_set_deg（未校准时拒绝）。
// 夹爪那路保持上电驱动到 SERVO_GRIPPER_OPEN_DEG（90°=张开，松爪防夹料硬拽）。
// 注意：角度是"命令角"，不代表物理绝对角；该路量程/零点仍待标定。
// ⚠ 2026-10-10 齿轮重新安装后**语义翻转**：0°=夹取闭合、60°=张开。
//   上电必须去 60°（张开）——去 0° 等于上电就夹紧，爪间有料或到极限即持续堵转。
#ifndef SERVO_BOOT_EN_MAST
#define SERVO_BOOT_EN_MAST 1          // 雷达收放：**必须**1（外参只在确定位成立）
#endif
#ifndef SERVO_BOOT_EN_TRAY
#define SERVO_BOOT_EN_TRAY 1          // 车载物料盘：上电到槽位 1 基准
#endif
#ifndef SERVO_BOOT_EN_GRIPPER
#define SERVO_BOOT_EN_GRIPPER 1       // 夹爪：上电到张开（90°=最松侧，见 GRIPPER_BOOT_DEG）
#endif
// 夹爪上电默认位 60°=张开；转臂上电不驱动（ARM_ROT_BOOT_DEG 仅作记录，见下）。

#ifndef ARM_ROT_BOOT_DEG
#define ARM_ROT_BOOT_DEG 0.0f         // 转臂"上电位"记录值（当前开关=0，不生效；开回去前先读上面红线）
#endif
#ifndef TRAY_BOOT_DEG
#define TRAY_BOOT_DEG 0.0f            // 转盘：默认 0°（槽位 1 的基准由 TRAY_SLOT*_DEG 定义）
#endif
#ifndef GRIPPER_BOOT_DEG
#define GRIPPER_BOOT_DEG 90.0f        // 夹爪：默认 90°（= 张开侧，安全，且不入镜）。⛔ 不要写夹取角（14°）：上电就夹紧会堵转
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
#define SERVO_SPEED_DPS 750.0f
#endif

// ── 臂 ZDT 电机（CAN 地址 5/6；P2 用，先登记）────────────────────
#ifndef ARM_ZDT_ADDR_LIFT
#define ARM_ZDT_ADDR_LIFT 5    // 抬臂（Z 升降）
#endif
#ifndef ARM_ZDT_ADDR_EXTEND
#define ARM_ZDT_ADDR_EXTEND 6  // 臂伸缩（伸出夹爪）
#endif
// 心跳策略与轮电机不同（docs/操纵子系统设计.md §五）：位置模式到位后长时间
// 无命令，轮式 500ms 心跳会误急停；放宽心跳 + arm 模块周期位置回读喂狗。
// L1 心跳保护：速度模式下固件卡死时电机**不会自己停**（无目标位置），
// 所以这层从 2000 收到 500（与四轮同值，已验证）：30mm/s 限速 ⇒ 最坏冲 15mm。
// 代价：必须保证每 <500ms 有帧到达该地址——arm_tick 的 200ms 巡检与
// 速度闭环的 20ms 下发都满足。
#ifndef ARM_HEARTBEAT_MS
#define ARM_HEARTBEAT_MS 500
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
// 到位到达窗口（编码器计数）：|目标-实测| <= 此值即判到位。
// 用位置回读判到位，不依赖 0x9F REACHED（后者需周期上报配置，本工程未配，永不触发）。
// 取值依据：默认到达窗口 0.8°（手册 3.4.1）→ 0.8/360*65536 ≈ 146 counts；
// 适当放宽到 300 counts（≈1.6°）以吸收回读抖动与负载残差。待实测收紧。
#ifndef ARM_REACHED_WINDOW_COUNTS
#define ARM_REACHED_WINDOW_COUNTS 300
#endif
#ifndef ARM_AXIS_TIMEOUT_MS
#define ARM_AXIS_TIMEOUT_MS 15000  // 单轴命令到位超时（无 REACHED 判失败）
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
// ⛔ 两轴的零点端不同，不要互相套用（口径表见 docs/机械臂模块设计.md §9.5）：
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
// 完整校准参数（软接触回零；数值来自 2026-10-09 实机标定，禁止臆改）
// ⏱ 校准耗时＝从当前位姿走到零点的距离。判据节拍收到 1/4（命中滞后 ≈ poll_ms × win，
//    远小于 8rpm 时代的 100×4ms）⇒ 顶住后的越程量更小。
// ⛔ 转速上限由【自由行程电流必须明显低于顶住电流】决定，不由驱动能力决定：
//    实测 30rpm 时升降从最低点上行，自由行程电流就冲到 2487mA（电机已饱和），
//    而顶住是 2509~3211mA —— 两者重叠 ⇒ 判据在行程 10mm 处假命中、零点静默错位；
//    伸缩 30rpm 同样（自由 561 vs 阈值 600，11.6mm 处假命中）。
//    8rpm 时余量是够的（升降自由 ≤1076、顶住 2500+）⇒ 取 18rpm 折中，余量看 ma_peak。
// ⚠ 阈值随转速重定过（见下 aux_ma 注释）。命中打印带"全程峰值 mA"（ma_peak）：
//   峰值贴近阈值就说明该转速下还得再调，别硬跑。
#ifndef ARM_CAL_RPM
#define ARM_CAL_RPM 8                   // 实测上限：见上"转速上限"注释（30rpm 判据失效）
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
//   ⛔ 不要用"把不同起点/方向/转速下的电流放在一起比大小"的办法定这个数
//     （2026-10-09 这样做过一次，推导已作废）。
// 升降阈值 1850：用户 2026-10-09 现场观察"接触时仍会滑两个齿"⇒ 下调阈值让判据更早
// 抓到接触、减少滑齿量。代价已知并接受：实测行程峰值 1992mA 高于此值，行程中存在被
// 误判成"顶住"的风险（试这一版的目的是看接触端滑齿是否变少，先不动伸缩）。
#ifndef ARM_CAL_HIT_MA_LIFT
#define ARM_CAL_HIT_MA_LIFT 1850
#endif
#ifndef ARM_CAL_HIT_MA_EXT
#define ARM_CAL_HIT_MA_EXT 600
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
#ifndef ARM_EXTEND_SAFE_MARGIN_COUNTS
#define ARM_EXTEND_SAFE_MARGIN_COUNTS 10627
#endif
#ifndef ARM_EXTEND_MAX_PULSES
#define ARM_EXTEND_MAX_PULSES (ARM_EXTEND_TRAVEL_COUNTS - ARM_EXTEND_SAFE_MARGIN_COUNTS)
#endif

// ── 取放序列关键位（**编码器计数**，65536/圈；占位值，待实机标定）──────
// 单位同上方软限位（见那条红线说明）；下发时由 arm 层折算成命令脉冲。
//
// ⛔ **零点位置与符号（2026-10-08 升降实测，影响下面每一个宏）**：
//   升降零点由软接触回零建立在**收拢极限（上端定位块）**上，故
//     计数【增大 = 下降 = 离开零点】，计数【减小 = 上升 = 顶向零点】。
//   ⇒ 收拢位必须留余量、且余量为**正值**：零点正上方就是挡块，停在那里 = 持续堵转保持
//     （实测 1692~1860mA；退开 15000 counts 后仅 85mA）。
//   ⚠ 下方各"下探/取料"占位宏目前是**负值**（历史口径"负=下降"），与上述实测符号**相反**；
//     零点取在收拢极限后，它们会朝"顶过挡块"的方向走。**标定 B03/B04/B05 时必须统一符号后
//     重新取值**，在此之前臂不得进入自动序列。
//
// ⛔ **#6 伸缩的零点端与符号（用户现场给定＋2026-10-09 目视复核确认）**：
//   伸缩零点取在【伸长端机械限位】（缩回侧无止挡，只有伸长端有）；且
//     dir=1（CCW，计数**减小**）＝ **伸长** ＝ 顶向零点；
//     dir=0（CW，计数**增大**）＝ 缩回 ＝ 离开零点。
//   ⇒ **两轴"顶向零点"都是 dir=1(CCW)**；两轴一律"计数增大 = 离开零点"。
//   ⇒ 下面 ARM_EXTEND_* 的正值宏，在新口径下含义是**从零点缩回**，与注释里的
//      "伸出…"字样相反——数值与注释都待 B04/B06 标定后重取。
#ifndef ARM_LIFT_STOW_PULSES
#define ARM_LIFT_STOW_PULSES 15000      // 收拢待机位：零点下方留余量（实测此值电流 1692→85mA）
#endif
#ifndef ARM_LIFT_PREPICK_PULSES
#define ARM_LIFT_PREPICK_PULSES -100000 // 取料预降（环/料上方）
#endif
#ifndef ARM_LIFT_PICK_PULSES
#define ARM_LIFT_PICK_PULSES -140000    // 取料下探位
#endif
#ifndef ARM_LIFT_CARRY_PULSES
#define ARM_LIFT_CARRY_PULSES -60000    // 持料运输高度
#endif
#ifndef ARM_LIFT_RING_BASE_PULSES
#define ARM_LIFT_RING_BASE_PULSES -80000  // 放圆环基础高度
#endif
#ifndef ARM_LIFT_STACK_STEP_PULSES
#define ARM_LIFT_STACK_STEP_PULSES -25000 // 码垛每加一层的高度增量（可负）
#endif
// ⛔ 零点余量红线（两轴同）：零点就顶在机械限位上，停在零点＝持续堵转保持
//    （升降 1692~1860mA；伸缩顶住停置 1141mA，10-09 实测）。收拢/待机位必须是正值余量。
// ⛔ 下面 PICK/PLACE 的注释写"伸出…"，但在"零点＝伸长端限位"口径下正值＝缩回，
//    注释与数值都必须在 B04/B06 标定后重取。在此之前臂不得进入自动序列。
#ifndef ARM_EXTEND_HOME_PULSES
#define ARM_EXTEND_HOME_PULSES 15000    // 占位余量（沿用升降已验证的卸载量级，非 #6 标定值）
#endif
#ifndef ARM_EXTEND_PICK_PULSES
#define ARM_EXTEND_PICK_PULSES 150000   // ⛔ 占位：新口径下＝缩回 150000，不是"伸出取料位"
#endif
#ifndef ARM_EXTEND_PLACE_PULSES
#define ARM_EXTEND_PLACE_PULSES 120000  // ⛔ 占位：新口径下＝缩回 120000，不是"伸出放料位"
#endif

// ── 舵机标定角（单位 °；夹爪已实机标定，其余仍是占位值）──────────
// 【夹爪 2026-10-10 实机标定，用户口径】**14° = 夹取、60° = 张开**：
//   2026-10-10 齿轮重新安装（并再次装紧）后，角度→爪位的对应关系与历史读数完全不同。
//   实测过程：装紧前 3° 才吃住；装紧后逐档试夹 23→21→18→16→14，
//     21° 起爪片内缘才贴上球面，14° 用户定案为"稳定可靠夹取角度"。
//   张开位 90° 由用户定案（原 60°，因 60° 时爪片入镜干扰圆环识别而改），
//   作为上电/收拢/失败回安全态的落点。
// ⚠ 历史口径 0°=张开 / 38°=夹住 / 0°=闭合 均已作废（都是装配状态变化前的读数）。
// ⚠ 待机/上电/失败回安全态一律 60°（张开）。去 14° 只发生在"确实要夹取"的那一刻。
// ⚠ 装配一动（齿轮相位/松紧），本组角度全部作废，必须重新逐档试夹。
#ifndef SERVO_GRIPPER_OPEN_DEG
#define SERVO_GRIPPER_OPEN_DEG 90.0f    // 实机标定：90° = 张开（安全位）
                                        // ⚠ 2026-10-10：60° 时爪片会入镜、干扰臂端相机的圆环识别，
                                        //    用户定案安全角改 90°（张开更大、彻底退出视野）
#endif
#ifndef SERVO_GRIPPER_CLOSE_DEG
#define SERVO_GRIPPER_CLOSE_DEG 14.0f   // 实机标定：14° = 稳定可靠夹取角（2026-10-10 装紧后逐档试夹定案）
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
#define ARM_ROT_TURNTABLE_DEG 15.0f  // 转臂对准转盘取料位
#endif
#ifndef ARM_ROT_RING_DEG
#define ARM_ROT_RING_DEG 255.0f    // 转臂对准圆环/码垛位
#endif

// ── 车载物料取料位姿（PICK_ONBOARD 用；2026-10-10 实机示教）──────────
// 语义：车载物料位置**固定不变** ⇒ 取料走开环示教，不做视觉闭环
//       （用户定案：车载抓取用闭环只徒增复杂度和时间消耗）。
// 臂端相机的闭环只服务于位置不固定的目标（场地圆环对中）。
// 示教方法：升顶 → 转 ψ → 截图，用红色阈值质心把物料对到画面中心；实测
//   红块质心 (163.9,163.1) vs 画面中心 (160,160) ⇒ 偏差 (+3.9,+3.1) px 已对准。
// 升降零点＝收拢端限位 ⇒ 取料观察位就是 z=0（顶）。
#ifndef ARM_ONBOARD_PSI_DEG
#define ARM_ONBOARD_PSI_DEG 45.0f
#endif
#ifndef ARM_ONBOARD_LIFT_PULSES
#define ARM_ONBOARD_LIFT_PULSES 0       // 0 = 升到顶（零点）
#endif
#ifndef ARM_ONBOARD_EXTEND_PULSES
#define ARM_ONBOARD_EXTEND_PULSES 55893 // 伸缩 105.19mm（实测 55893 counts）
#endif
#ifndef TRAY_SLOT1_DEG
#define TRAY_SLOT1_DEG 30.0f
#endif
#ifndef TRAY_SLOT2_DEG
#define TRAY_SLOT2_DEG 90.0f
#endif
#ifndef TRAY_SLOT3_DEG
#define TRAY_SLOT3_DEG 150.0f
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
#define MANIP_MAX_STEPS 16       // 单条原子动作的最大步数（含运行时展开的参数步）
#endif

// ── 上电自动完整校准 ─────────────────────────────────────────────────
// 为什么必须有：ZDT X42S **硬件无掉电记录**（docs/机械臂模块设计.md §9.5/§10），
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
//  设计全文 docs/机械臂视觉伺服对中设计.md；实现 manip/arm_visual.cpp。
//  增益来源：B01 实机实测（2026-10-09，ψ=180°、z=5.1mm、d=0）——
//  三轴近解耦，所以控制律是三条独立比例律，**不需要矩阵求逆**。
// ═══════════════════════════════════════════════════════════════════

#define ARM_VIS_CX_PX      160.0f   // 画面中心 x（CAM 320×320）
#define ARM_VIS_CY_PX      160.0f

// ── 实测增益（B01；⛔ 改这些数必须附新的实机依据）──────────────────
#define ARM_VIS_K_PSI      4.66f    // ∂cu/∂ψ = +4.66 px/°（5° ⇒ 23.3px）
#define ARM_VIS_K_D        0.65f    // 收回 1mm ⇒ cv 减 0.65px（∂v/∂d = −0.65）
#define ARM_VIS_K_Z_PCT    0.467f   // 下降 1mm ⇒ 框宽 +0.467%（k_z = w×0.467/100 px/mm）

// ── 预置位（S2）─────────────────────────────────────────────────
#define ARM_VIS_PSI_OUT_DEG   180.0f  // 转臂"外侧"观测角（B01 观测位姿）
// 伸缩预置＝行程中点：零点在伸长端硬限位，取中才换来 ±62.5mm 双向行程。
// 66419 counts(125.0mm) / 2 = 33209 counts(62.5mm)。
#define ARM_VIS_D_MID_COUNTS  33209
#define ARM_VIS_Z_START_MM    0.0f    // 采集起始高度：0＝最高（视场最大，先看见再排他）

// ── 目标与判据 ─────────────────────────────────────────────────
#define ARM_VIS_TARGET_W_PX   150.0f  // 抓取工作距离对应的框宽（待 B07 标定）
#define ARM_VIS_RANGE_TOL_PX  1.0f    // 测距判据：|w − 目标宽| ≤ 此值（同样按像素级收紧）
// ⛔ 验收带＝任务误差本身。要求是"圆环框落在画面正中央"，所以这里只能给到
//    像素级；给 10px 就等于接受 10px 的偏心（2026-10-10 用户指出：任何放宽都是加大任务误差）。
#define ARM_VIS_DZ_PX         1.0f    // 验收带：|u|、|v| 都必须 ≤ 1px 才算居中
#define ARM_VIS_COARSE_PX     40.0f   // 粗定位→精定位切换阈值
#define ARM_VIS_N_HOLD        5       // 连续 N 帧落在死区内才算稳
#define ARM_VIS_MIN_SCORE     40      // 有效环最低置信度（0..100）
#define ARM_VIS_EXCL_MIN_RINGS 1      // 排他要满足的"画面内环数"

// ── 步长上限（单帧最大动作量；防过冲/防把目标甩出画面）──────────────
#define ARM_VIS_PSI_STEP_DEG  2.0f
#define ARM_VIS_D_STEP_MM     5.0f
// z 步长上限：k_z≈0.6px/mm ⇒ 8mm ≈ 4.8px，仍小于 RANGE_TOL(6px)，
// 所以不会过冲；但把"下降 57mm"从 19 步压到 8 步（首次实测很紧地卡在 20s 超时上）。
#define ARM_VIS_Z_STEP_MM     8.0f

// ── 时序 ───────────────────────────────────────────────────────
#define ARM_VIS_TICK_MS       20      // 控制律 50Hz
#define ARM_VIS_CMD_HOLD_MS   150     // 下发动作后的最小静默（等机构动起来）
#define ARM_VIS_ACQ_MS        3000    // 等首帧 / 等目标出现
#define ARM_VIS_SETTLE_MS     400     // 终态稳定观察窗
#define ARM_VIS_TOTAL_MS      30000   // 全过程超时（首次实测收敛在 ~20s，余量太薄）
#define ARM_VIS_MAX_ITERS     60      // 单次对中最大迭代次数
#define ARM_VIS_RAISE_MM      2       // 每次上升/收回步进的 mm 量化下限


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
// 30mm/s × 0.5s(ARM_HEARTBEAT_MS) = 15mm。
#define ARM_SERVO_VMAX_MM_S      30.0f
#define ARM_SERVO_DECEL_C2       200000.0f // 规划减速度 counts/s²（满速停住约 6k counts）
#define ARM_SERVO_VMIN_C2        4000     // 起步最小速度 counts/s，防死区外爬不动
#define ARM_SERVO_DEAD_COUNTS    260      // 到位死区（LIFT 0.16mm / EXT 0.49mm）
#define ARM_SERVO_FB_TIMEOUT_MS  120      // 位置回读失联 ⇒ 停车（最内层兜底）
#define ARM_SERVO_STALL_MS       900      // 位置长时间无进展 ⇒ 停车（顶硬端/堵转）
#define ARM_SERVO_PROGRESS_C2    60       // 判"有进展"的最小位移 counts
#define ARM_SERVO_TIMEOUT_MS     8000     // 单条速度运动最长时长

#define ARM_SERVO_VEL_TTL_MS     300     // 连续速度模式：调用方停更 ⇒ 自动停车
#define ARM_SERVO_VEL_MARGIN_C2  3000    // 软限位前的停止余量（counts）
// 软限位"允许越界带"：减速滞后必然让轴在硬端多冲几十~几百 counts（实测 LIFT
// 停在 -276）。零点本身就是硬端，这点过冲是机械正常的，不能当故障——否则
// 越限后所有运动被拒，状态机会死锁（2026-10-09 实机）。
#define ARM_SERVO_LIMIT_SLACK_C2 3000
// 减速提前量：把规划减速度的起点往前挪，减少撞硬端的过冲
#define ARM_SERVO_STOP_MARGIN_C2 1500

// ── 视觉闭环的连续速度增益（px 误差 → 速度；每帧重算，不是走一段等一段）──
#define ARM_VIS_V_PSI_PER_PX  0.35f   // °/s per px（水平 → 转臂）
#define ARM_VIS_V_PSI_MAX     20.0f   // °/s 上限
// ψ 的下发规则：**一步到位 + 等它走完**（2026-10-09 用户实测定案）。
// 舵机内部自带斜坡。单条命令 = 一次完整斜坡 = 平滑；把同一次运动拆成多条小命令
// = 在斜坡中途反复改目标 = 斜坡反复重启 = 一次一次抖动叠加成持续晃动。
// 实测：单条 180° 命令不晃；拆成 1.5° 小步反而剧烈晃。
// 所以 ψ **不做速度积分、不做小步量化**，而是：算清这次要转多少 → 发一条 → 等
// arm_rot_busy() 落 + 稳定窗口 → 再量再发。绝不边走边改目标。
// 目标跟踪门（px）：选定目标后按"离上一拍目标最近"跟踪，不再每拍按面积重挑。
// 为什么必须有：read_target() 原先每拍都取"外接框面积最大者"，而状态机虽然有
// SELECT 段，却没有任何东西把选择固定下来 ⇒ 臂下降时远处的环长大、画面边缘被
// 截断的环也参与竞争，目标每拍都可能换人。实测（2026-10-09）目标在 w=120 与
// w=17/47/66 之间乱跳、u 在 ±150px 之间甩，对中从 5/5 掉到 2/5。
// 门限取 80px：正常帧间位移只有几 px（ψ 单条 10° ≈ 55px 也能跟住），
// 而另一个环通常相距几十到几百 px。
#define ARM_VIS_TRACK_GATE_PX 80.0f
#define ARM_VIS_PSI_STEP_MAX_DEG 10.0f // 精修单次修正上限（°），防一步过冲
#define ARM_VIS_PSI_SETTLE_MS    150   // 发完到允许再发的稳定窗口（ms）
#define ARM_VIS_CAL_W_PX         148.0f // ∂cu/∂ψ=4.66px/° 的标定画面宽（B01 位姿）
#define ARM_VIS_PSI_TRIM_DAMP    1.0f  // 精修阻尼：1.0=死拍（一条命令落到目标）。
                                       // 死拍原先会自激，根因是"命令在斜坡中途被重发、
                                       // 两条叠加"；响应门控（RESP_PX）关掉这个前提后
                                       // 死拍才是对的。若再出现来回摆，回到 0.7。
#define ARM_VIS_PSI_MIN_STEP_DEG 1.5f  // 精修最小步进（°）：实测回差 ≈1.1°(=5px)；
                                       // 阻尼后的亚回差小步落在回差里 ⇒ 臂不动、
                                       // 命令反复发 = 停带边缘来回找（抖动）
// ψ 下发的"等它动"判据（**不靠模型猜，靠画面实证**）。
// 为什么需要：SERVO_SPEED_DPS=375°/s 是 60° 行程的**平均**速度；小角度移动的耗时
// 主体是舵机内部斜坡的加/减速段。实测发一条 +4.2° 后 150ms，u 仍**完全没变**
// （−22 → −22）⇒ 用固定窗口就是在斜坡中途改目标，两条叠加直接冲过头到 +11。
#define ARM_VIS_PSI_RESP_PX         3   // 判定"画面确实响应了"的最小 u 变化（px）
#define ARM_VIS_PSI_RESP_TIMEOUT_MS 600 // 等不到响应时的放行上限（ms）
#define ARM_VIS_V_D_PER_PX    1.20f   // mm/s per px（垂直 → 伸缩；正=收回）
#define ARM_VIS_V_D_MAX       25.0f
#define ARM_VIS_V_Z_PER_PX    1.00f   // mm/s per px（尺度 → 升降；正=下降）
#define ARM_VIS_V_Z_MAX       25.0f
#define ARM_VIS_V_Z_EXCL_MM_S 8.0f    // 排他段固定下降速度（慢，边降边数环）

// 停带＝速度给 0 的阈值。**必须与验收带同量级**：给宽了，稳定点就贴在带的上沿
// （实测 v_err 三次都停在 +9px = 旧 DZ 的上沿），永远到不了中心。
// 2026-10-10 用户定案：要求是正中央，停带一律收到 1px。
#define ARM_VIS_V_STOP_U_PX   1.0f    // 水平停带（px）
#define ARM_VIS_V_STOP_V_PX   1.0f    // 垂直停带（px；伸缩无回差）
#define ARM_VIS_RANGE_STOP_PX 1.0f    // 测距停带（px）
