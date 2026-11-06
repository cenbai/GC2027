#ifndef CONFIG_MANIP_H
#define CONFIG_MANIP_H

// ── manip 参数唯一来源：舵机 4 路 + 臂 ZDT 电机（机械臂 / 物料盘 / 雷达收放）──
// 职责：操纵子系统全部物理常数、行程、标定值与控制节拍；其他文件只引用，不得自造常数。
// 单位：长度 mm、角度 °（命令角）、速度 mm/s、转速 rpm、时间 ms、位置 counts。
//   counts 一律是 0x36 位置回读单位（65536 counts/圈），不是 0xFD 命令脉冲（3200/圈）。
// 依赖：无（纯宏文件，不定义状态）。
// 禁止：把可调数值写回 .cpp；改数值必须同批更新本行注释里的单位、来源与换算。
// 设计全文见 docs/机械臂模块设计.md；引脚按 GC2027PCB-v260921 原理图登记
// （舵机模块未插、未经电学验证，上电前先万用表核对，见 app/pins.h 警告）。

// ═══════════════════════════════════════════════════════════════════
//  一、舵机：引脚 / 上电默认位 / 脉宽-角度映射
// ═══════════════════════════════════════════════════════════════════

// 舵机引脚（LEDC 通道 0-3，50Hz）。实物接线：GPIO14=转臂、GPIO11=夹爪。
// 两路曾经对调过；改宏时必须与实物接线同批核对，否则 id0 会去驱动夹爪。
#define SERVO_PIN_ARM_ROTATE 14   // 机械臂 SIG：转臂舵机
#define SERVO_PIN_MAST 12         // 雷达 SIG：雷达收放舵机
#define SERVO_PIN_TRAY 13         // 物料 SIG：物料盘舵机
#define SERVO_PIN_GRIPPER 11      // 夹爪 SIG：夹爪舵机

// ── 上电默认位（禁止 duty=0 悬空）────────────────────────────────────
// 舵机无位置反馈、无手册确认量程：上电只写 duty=0 就是松轴悬空，位姿变任意值。
// 后果按路不同：
//   · 雷达收放：雷达外参（+175,−75 / β0=180.05°）只在展开位成立 ⇒ 悬空则全部
//     障碍场地坐标失效，还可能扫到自身/支架造出稳定假障碍。
//   · 转臂：悬空时臂朝向任意，取放定位失效。
//   · 转臂另一面：在"臂不在默认位"时上电直写某个角度本身就是一次撞机，
//     所以该路上电**不驱动**，它的第一个信号只能是完整校准（0x25）的回 0 信号。
//   · 夹爪：上电到张开侧（90°，最松），避免上电即夹紧堵转。
#define SERVO_BOOT_EN 1               // 总开关：1 = 按各路开关驱动到默认位
#define SERVO_BOOT_EN_ARM_ROT 0       // 转臂：上电不驱动（见上）
#define SERVO_BOOT_EN_MAST 1          // 雷达收放：必须 1（外参只在确定位成立）
#define SERVO_BOOT_EN_TRAY 1          // 车载物料盘：上电到槽位 1 基准
#define SERVO_BOOT_EN_GRIPPER 1       // 夹爪：上电到张开侧

#define ARM_ROT_BOOT_DEG 0.0f         // 转臂"上电位"记录值（开关=0 时不生效）
#define TRAY_BOOT_DEG 0.0f            // 物料盘上电命令角（槽1 基准位，开环）
#define GRIPPER_BOOT_DEG 0.0f         // 夹爪上电默认位（2026-11-06 换 180° 舵机后用户口径：
                                       // 0° 是默认位；90° 才是夹紧位，上电不要写夹紧角，否则堵转）

// ── 脉宽 / 角度映射（按路，未逐点验证）──────────────────────────────
// 500-2500us ↔ 0-180° 是通用模拟舵机惯例，四路实物均未按此验证；未标定前
// 不得假定映射成立。转臂与物料盘按 270° 量程折算（见下），夹爪按 180°。
#define SERVO_MIN_US 500
#define SERVO_MAX_US 2500
#define SERVO_MIN_DEG 0.0f
#define SERVO_MAX_DEG 180.0f

// 转臂：270° 量程（500..2500us ↔ 0..270° ⇒ 7.407us/°）。
// 端点语义按"270° 量程 + 同一脉宽区间"推算，未逐点复测。
#define ARM_ROT_MIN_US 500
#define ARM_ROT_MAX_US 2500
#define ARM_ROT_MIN_DEG 0.0f
#define ARM_ROT_MAX_DEG 270.0f    // 映射量程上端（改它等于改脉宽标度）

// 转臂软件上限：允许下发的命令角上端（与 ARM_ROT_MAX_DEG 不是一回事，禁止合并）。
// 实机试摆 230/235/240° 后取 230°；超限一律拒绝、不静默钳位（钳位会让上层
// 以为执行了另一个位置，视觉还会拿错命令角当实测角继续推）。
#define ARM_ROT_SOFT_MAX_DEG 230.0f

// ── 转臂装配补偿（换臂/重新装配后**唯一**要改的数）────────────────────
// 舵机无位置反馈，装配到位的偏差只表现为"命令角 → 物理角"的一处固定偏移。
// 补偿加在映射层（servo.cpp 的 deg_to_duty），因此上层仍然全部按真实角度建模：
// 示教位、链式步表、视觉交付位姿、参考线角、安全包络与 ψ-guard 都不用跟着改。
// 若把 6° 分别加进上面那些常量里，换一次装配就要改十几处，且必然漏一处。
// 符号：正值 = 同一命令角下发更大的脉宽（= 命令角增大的方向）；欠转（转不到）取正。
// 来源：2026-11-03 换臂后车外目视欠转 6°，初值 6.0；重新装配后必须重测本值，
// 判据是车外角度基准（转台/量角器/贴墙），视觉闭环与里程计与舵机同源、证明不了它。
#define ARM_ROT_TRIM_DEG 6.0f

// 舵机角速度（°/s）：把"命令已下发"推算成"物理何时到位"（servo_busy 用）。
// 转臂实测 0.16s/60° = 375°/s；其余三路速度未知，暂用同值——偏保守（多等）
// 比偏乐观（提前动）安全，标定后按路取值。
#define SERVO_SPEED_DPS 375.0f

// 夹爪：180° 量程（500..2500us ↔ 0..180° ⇒ 11.11us/°）。
#define GRIPPER_MIN_US 500
#define GRIPPER_MAX_US 2500
#define GRIPPER_MIN_DEG 0.0f
#define GRIPPER_MAX_DEG 180.0f    // 180° 量程（**只用于脉宽↔角度映射**，不是命令上限）
// 夹爪软限位（**命令角上限**，与上面的映射量程分开，禁止合并）：
// 本例舵机本体能转 180°，但为了硬件安全（爪片/连杆不顶死）只允许命令到 95°。
// 若把 MAX_DEG 改成 95，等于把 0..180° 挤进 500..2500us ⇒ 0/48/90 三个已标定位置全部失真，
// 所以软限位只能作为独立判据在入口拒绝（与转臂的 ARM_ROT_MAX_DEG / ARM_ROT_SOFT_MAX_DEG 同一模式）。
#define GRIPPER_SOFT_MAX_DEG 95.0f

// 夹爪开度（2026-11-06 换 180° 行程夹爪舵机后按用户现场口径重定）：
//   0°  = 默认位（上电停这里；不是夹紧位，避免上电堵转）
//   48° = 张开/松开位，同时就是伸入物料盘前的过渡开度
//   90° = 夹取/闭合位
// 三个值都是用户实测标定的**命令角**，本路行程仍是 0..180°(500..2500us)，映射不变。
// 软件角度不等于夹持力，装配/物料变化后必须逐档试夹。
#define SERVO_GRIPPER_OPEN_DEG 48.0f    // 张开/松开
#define SERVO_GRIPPER_APPROACH_DEG SERVO_GRIPPER_OPEN_DEG
#define SERVO_GRIPPER_CLOSE_DEG 90.0f   // 夹取/闭合

// 物料盘：270° 量程。槽位角是业务语义（槽号 → 命令角）。
#define TRAY_MIN_US 500
#define TRAY_MAX_US 2500
#define TRAY_MIN_DEG 0.0f
#define TRAY_MAX_DEG 270.0f

// 雷达收放（mast）：展开位=0°（外参以此为准），收起位=90°。
// 舵机无位置反馈，上电确定态按"命令已下发 + 斜坡走完预估"给出。
#define MAST_UP_DEG 90.0f
#define MAST_DOWN_DEG 0.0f
#define MAST_BOOT_DEG 0.0f        // = MAST_DOWN_DEG（展开位）
#define MAST_SETTLE_MS 1200       // 上电驱动到确定位的斜坡等待上限（ms）

// ═══════════════════════════════════════════════════════════════════
//  二、臂 ZDT 电机：CAN 地址 / 心跳 / 器件巡检
// ═══════════════════════════════════════════════════════════════════════

#define ARM_ZDT_ADDR_LIFT 5      // 升降（Z）
#define ARM_ZDT_ADDR_EXTEND 6    // 伸缩（伸出夹爪）

// 心跳保护（电机侧寄存器的"无命令超时停机"）：由 device_init 一次性写入，
// 之后任何一个被寻址的 CAN 帧都算喂狗。
// 为什么是 500ms：速度模式下固件卡死时电机不会自己停（无目标位置），这层是
// 唯一的电气兜底；30mm/s 限速 ⇒ 最坏冲 15mm。代价是必须保证帧率：控制拍的
// 200ms 巡检与 20ms 闭环下发都远快于它。
#define ARM_HEARTBEAT_MS 500

// 器件巡检周期（位置/状态回读 + 离线判定 + 喂心跳）。独立控制拍按此节流。
#define ARM_POLL_MS 200

// 离线判据：超过该时长无任何应答判离线。轮询 200ms 一次 ⇒ 3000ms = 连丢 15 拍。
// 用响应级判据而不是 TX 成败：总线在、电机不在时 TX 照样成功。
#define ARM_OFFLINE_MS 3000
// 「等恢复」窗口：轴被判离线后，动作内**等它回到在线**的最长时间（规范 §一.0 的有界恢复）。
// 与 ARM_OFFLINE_MS 分工不同：后者是"多久没应答算离线"（检测，3s），本值是"离线后等多久"（容错，30s）。
#define ARM_PRESENCE_WAIT_MS 30000

// 单轴绝对运动转速（rpm）与位置模式加速度档（ZDT 协议参数）。
// 速度模式与位置模式的实际限速由下面各轴 *_VMAX_MM_S 决定（两轴分开，见 §三）；本值只作位置模式的请求转速。
#define ARM_MOVE_RPM 300
#define ARM_MOVE_ACCEL 5

// chain 的轴步是否走位置模式（0xFD）：目标脉冲交给电机内部规划器。两轴都是 1 ——
// 位置模式在**耗时**与**过冲**两个账本上都更好（2026-10-31/11-01 实测，见
// docs/实测/2026-10-31-臂指令冗余削减与限速上调实测.md）：
//   · 单轴 50mm 往返 n=10：升降位置 273rpm=588ms / 212rpm=682ms vs 速度闭环 670ms；
//     伸缩位置 68rpm=832ms vs 速度闭环 964ms。
//   · 过冲：升降位置 0.36mm、伸缩位置 1.28mm vs 速度闭环 0.82mm / 2.33mm。
//   · 整条链（同日同序列）：EXT 位置模式 18.1/19.0s vs 速度闭环 19.1~20.6s。
// 旧注释「EXT 位置模式整轮反而慢 2.7s」是旧限速/加速度组合下只测耗时的结论，已被上表推翻。
// 加速度档保持 0（直接启动）：改 1 后 50mm 位置模式实测 2062ms/104 拍（慢 3.5 倍）。
#define ARM_CHAIN_LIFT_POS_MODE 1
#define ARM_CHAIN_EXT_POS_MODE 1
// task 原子动作步表（装车/取放编排）的轴步是否走位置模式。
// 1 = 位置模式：同工况实测速度闭环每步多付"位置无关收尾"（升降 460ms 固定 / 伸缩 371ms 固定，
//     位置模式 176ms / 251ms），装车段 4 条 LIFT + 3 条 POSE 合计 −1.4~2.0s/件；
//     落点残差也更小（0.36/1.28mm vs 0.82/2.33mm）。链式步表早已走位置模式（n=10 result=0）。
// 0 = 退回速度闭环（A/B 用；不改变任何判据）。
#define ARM_TASK_AXIS_POS_MODE 1

// 器件初始化后的总线应答等待（ms）：心跳写入后等电机回帧再回读位置/状态。
#define ARM_INIT_SETTLE_MS 50

// ═══════════════════════════════════════════════════════════════════
//  三、臂行程与软限位（编码器计数，65536/圈）
// ═══════════════════════════════════════════════════════════════════
// 零点语义（两轴不同，禁止互相套用）：
//   升降：零点在收拢端（上端定位块）⇒ 计数增大 = 下降 = 离开零点；
//   伸缩：零点在伸长端机械限位 ⇒ 计数增大 = 缩回 = 离开零点。
// 顶在零点 = 持续堵转（升降实测 1692~1860mA、伸缩 1141mA），任何位姿都要留正余量。
// 全行程实测（零点 → 另一端，0x36 回读计数）：
//   升降 270063 counts = 163mm；伸缩 77046 counts = 145mm。
#define ARM_LIFT_TRAVEL_COUNTS 270063
#define ARM_EXTEND_TRAVEL_COUNTS 77046
#define ARM_LIFT_COUNTS_PER_MM 1656.8f    // counts/mm（270063/163）
#define ARM_EXTEND_COUNTS_PER_MM 531.35f  // counts/mm（77046/145）
// 通用软限位余量（升降 ≈0.9mm）；伸缩缩回端无机械挡块，单独给足余量（见下）。
#define ARM_TRAVEL_MARGIN_COUNTS 1500

// 升降软限位：MIN=0（0 以下=再往收拢端定位块里顶），MAX 留通用余量。
#define ARM_LIFT_MIN_PULSES 0
#define ARM_LIFT_MAX_PULSES (ARM_LIFT_TRAVEL_COUNTS - ARM_TRAVEL_MARGIN_COUNTS)

// 伸缩软限位：MIN=0（零点就在伸长端限位上）。
// 上电即用陷阱：X42S 无掉电记录 ⇒ 上电后 pos 不是绝对位置；MIN=0 的前提是
// "0=伸长端"，两者不一致时伸出方向会被本限位整个堵死 ⇒ 上电后要动伸缩必须先校准。
#define ARM_EXTEND_MIN_PULSES 0
// 缩回端安全余量：缩回侧没有机械挡块，全靠软限位兜住。取 400 counts（≈0.75mm）：
// 物料盘 270° 行程不足以把物料2 转到物料1 取料位，槽2 靠转臂 60° + 多伸 35.4mm 补偿
// （140.00mm = 74389 counts，全行程 77046 ⇒ 余量 2257 counts = 4.25mm）；
// 20mm 余量会把槽2 挡在门外。
#define ARM_EXTEND_SAFE_MARGIN_COUNTS 400
#define ARM_EXTEND_MAX_PULSES (ARM_EXTEND_TRAVEL_COUNTS - ARM_EXTEND_SAFE_MARGIN_COUNTS)

// ── 取放示教位（**mm 是唯一来源**；counts/PULSES 只是 device 下发口径）──────
// 为什么 mm 在前：位置模式（0xFD，3200 脉冲/圈，电机内部位置环）与速度模式（本层
// 20ms 闭环 + 死区收尾）不是同一套落点标定，counts 是编码器口径、mm 才是机械口径。
// 所有示教值按 mm 记录；counts 只在 device 边界由 mm × COUNTS_PER_MM 派生一次。
// 收拢待机位：零点下方 9.0536mm（该处实测电流 85mA，压到 0 就持续堵转）。
#define ARM_LIFT_STOW_MM 9.0536f
#define ARM_LIFT_STOW_PULSES ((int32_t)(ARM_LIFT_STOW_MM * ARM_LIFT_COUNTS_PER_MM + 0.5f))
// 车载物料抓取：转臂前的安全高度（夹爪正好在物料上方、转臂扫过时打不到物料）。
#define ARM_LIFT_TURNTABLE_SAFE_MM 45.0f
#define ARM_LIFT_TURNTABLE_SAFE_PULSES ((int32_t)(ARM_LIFT_TURNTABLE_SAFE_MM * ARM_LIFT_COUNTS_PER_MM + 0.5f))
// 抓取高度（下降深度）：62.00mm。
#define ARM_LIFT_PICK_MM 62.0f
#define ARM_LIFT_PICK_PULSES ((int32_t)(ARM_LIFT_PICK_MM * ARM_LIFT_COUNTS_PER_MM + 0.5f))
// 抓取位伸缩读数（从伸长端缩回）。
#define ARM_EXTEND_PICK_MM 104.6241f
#define ARM_EXTEND_PICK_PULSES ((int32_t)(ARM_EXTEND_PICK_MM * ARM_EXTEND_COUNTS_PER_MM + 0.5f))
#define ARM_EXTEND_HOME_MM 28.23f
#define ARM_EXTEND_HOME_PULSES ((int32_t)(ARM_EXTEND_HOME_MM * ARM_EXTEND_COUNTS_PER_MM + 0.5f))
#define ARM_EXTEND_PLACE_MM 225.8398f
#define ARM_EXTEND_PLACE_PULSES ((int32_t)(ARM_EXTEND_PLACE_MM * ARM_EXTEND_COUNTS_PER_MM + 0.5f))

// ψ-guard：转臂角不足时禁止深下降（夹爪在底盘正上方，先转臂再下降）。
// 转臂 ψ < 100° 时升降最深只允许到 105mm（≈173964 counts，按 1656.8 counts/mm）。
// 原值 30000（≈18mm）把车载料位（ψ=40°、降 55.73mm）挡死；实测该取料姿态在某
// 下方还有约 49mm 下降余量。要更深/更浅只改本值，不要动角度阈值。
#define ARM_LIFT_PSI_GUARD_DEG 100.0f
#define ARM_LIFT_PSI_GUARD_MM 105.0f
#define ARM_LIFT_PSI_GUARD_COUNTS ((int32_t)(ARM_LIFT_PSI_GUARD_MM * ARM_LIFT_COUNTS_PER_MM + 0.5f))

// 场地物料操作高度（未码垛释放/抓取通用）：150.00mm。
#define ARM_LIFT_GROUND_CONTACT_MM 150.0f
#define ARM_LIFT_GROUND_CONTACT_COUNTS ((int32_t)(ARM_LIFT_GROUND_CONTACT_MM * ARM_LIFT_COUNTS_PER_MM + 0.5f))
// **观测高度**（唯一口径）：臂端相机做视觉观测时的升降深度，与 0x16 观测构型是同一个高度。
// 三环定位（align）下降排他的目标就是这个值；**不是**上面的物料放置高度 150.00mm——
// 两者混用会产生 50mm 视差：0x16 在观测高度把环拉到参考像素，align 却在放置高度测量环心，
// 环心像素整体搬移，残余与"工具轴"就带一个常量偏置（2026-11-04 实机定位到的根因）。
// 底盘侧的 ALIGN_OBS_LOWER_MM 引用本值（只引用不复制）。
#define ARM_OBS_LOWER_MM 100.0f
#define ARM_OBS_LOWER_COUNTS ((int32_t)(ARM_OBS_LOWER_MM * ARM_LIFT_COUNTS_PER_MM + 0.5f))
// 三环观测高度 = 环平面 − 25mm = 125mm。**这就是"下降排他"把框宽降到 ARM_VIS_TARGET_W_PX(220px)
// 时的那个高度**（实测 125.6mm ↔ w=221px，150mm ↔ w=250px，100mm ↔ w=187px）；
// 预置直接落到这里，下降排他只做 ≤1mm 微调，不再出现"降到 125 → 升回 100 → 再降回 125"的上下抽动。
// 与 0x16 的 ARM_OBS_LOWER_MM(100mm) 是两个语义（0x16 自己的 J/参考像素按 100mm 标定）。
#define ARM_ALIGN_OBS_LOWER_MM (ARM_LIFT_GROUND_CONTACT_MM - 25.0f)
#define ARM_ALIGN_OBS_LOWER_COUNTS ((int32_t)(ARM_ALIGN_OBS_LOWER_MM * ARM_LIFT_COUNTS_PER_MM + 0.5f))
#define ARM_LIFT_RING_BASE_PULSES ARM_LIFT_GROUND_CONTACT_COUNTS  // 未码垛释放高度，与抓取同源

// 提料后的收拢高度（持料运输位）：**4mm**。用户 2026-11-05 口径"改成 4mm，留足空间"：
// 原 2mm 离上端定位块只剩 2mm 余量，叠加位置模式落地误差/落地容差后容易贴顶或压上端块。
// 约束另一头：9.05mm 会打到物块（物料标称高 60mm，收拢位必须让爪与料顶留空）。
// 取值区间由这两条夹住：>（抓取点上方留空）且 <（上端定位块余量）。
#define ARM_LIFT_CARRY_MM 4.0f
#define ARM_LIFT_CARRY_PULSES ((int32_t)(ARM_LIFT_CARRY_MM * ARM_LIFT_COUNTS_PER_MM + 0.5f))
// 初赛物料标称总高 60mm（命题 PDF 第6页图5：上段 Ø30×8 + 锥体 44 + 下段 Ø50×8；
// 图右侧那条尺寸线 60 与上下两个 8 的外侧延长线共线 ⇒ 60 贯穿全高，锥体高 = 60−8−8 = 44，
// 图上没有"锥体 60"这个标注）。lower_mm 数值越大越低，第二层释放高度 = 第一层 − 60mm。
// 实机仍须用实物复测。
#define ARM_MATERIAL_HEIGHT_MM 60.0f
#define ARM_LIFT_STACK_STEP_PULSES (-(int32_t)(ARM_MATERIAL_HEIGHT_MM * ARM_LIFT_COUNTS_PER_MM + 0.5f))

// ── 车载物料盘取料/放料姿态（同一姿态同时用于夹取与放下）─────────────
// 车载物料位置固定 ⇒ 取料走开环示教，不做视觉闭环；闭环只服务位置不固定的场地环。
// 实测示教：ψ=40.0°、升降 pos=92340（55.73mm）、伸缩 pos=55360（104.19mm）。
// 升降原点=收拢端限位，取料观察位 z=0 与夹取位 92340 是两回事。
#define ARM_ONBOARD_PSI_DEG 40.0f
#define ARM_ONBOARD_LIFT_MM 55.7339f
#define ARM_ONBOARD_LIFT_PULSES ((int32_t)(ARM_ONBOARD_LIFT_MM * ARM_LIFT_COUNTS_PER_MM + 0.5f))
#define ARM_ONBOARD_EXTEND_MM 104.1874f
#define ARM_ONBOARD_EXTEND_PULSES ((int32_t)(ARM_ONBOARD_EXTEND_MM * ARM_EXTEND_COUNTS_PER_MM + 0.5f))
// 横向转移高度：夹取位上方 50mm（安全位计数 = 夹取位 − 本值）。
#define ARM_ONBOARD_CLEARANCE_MM 50.0f
#define ARM_ONBOARD_CLEARANCE_COUNTS ((int32_t)(ARM_ONBOARD_CLEARANCE_MM * ARM_LIFT_COUNTS_PER_MM + 0.5f))
#define ARM_ONBOARD_TRANSFER_PULSES (ARM_ONBOARD_LIFT_PULSES - ARM_ONBOARD_CLEARANCE_COUNTS)

// 转臂站位角（270° 量程）。
#define ARM_ROT_HOME_DEG 135.0f        // 行程中位（HOME 归位用；不是运输姿态，见 ARM_TRANSIT_*）
#define ARM_ROT_TURNTABLE_DEG 41.0f    // 对准车载物料盘取料位（示教）
#define ARM_ROT_RING_DEG 230.0f        // 对准圆环/码垛位（受软件上限约束）

// ── 运输/停靠姿态（站间行车时的臂姿态，唯一来源）──────────────────────
// 位姿 = 转臂 40° / 伸缩收回读数 100mm / 升降 35mm。夹爪不参与：chain/原料尾步不动夹爪，
// 0x20 action=4 保留历史的第一步松爪（调试通路）。
// 为什么这三个数：ψ40°/d≈104 就是车载物料盘的取放位（ARM_ONBOARD_PSI_DEG、
// ARM_ONBOARD_EXTEND_MM），每一件都要经过该空间 ⇒ 已被实机反复验证不撞料、不撞盘；
// 升降 35mm 比"转臂前的安全高度"45mm（ARM_LIFT_TURNTABLE_SAFE_MM，夹爪正好在盘内物料
// 上方）还高 10mm。平面半径按唯一换算口径 ring_geom.h：R = 282.3 − (0.905×d + 5)
// ⇒ d=100 时 R≈186.8mm，末端落在车体投影区内，行车/转身时不会甩出车外。
// 旧尾步（ψ135°、d=28.23mm）的 d 是 15000 counts 占位值（非标定值），换算后 R≈251.8mm，
// 是全程最外伸的位姿：从回取末位/原料批末位出发还要**向外伸** 73~116mm，站间行车时
// 重心最偏、还白付时间。三个轴的动作顺序固定：先抬到 ≤45mm 横移安全高度 → 伸缩 → 转臂
// → 落回运输深度（包络表只在 lower_mm > 72mm 判，45mm 以内可自由横移）。
#define ARM_TRANSIT_PSI_DEG        40.0f
#define ARM_TRANSIT_RETRACT_MM    100.0f
#define ARM_TRANSIT_LOWER_MM       35.0f
#define ARM_TRANSIT_RETRACT_PULSES ((int32_t)(ARM_TRANSIT_RETRACT_MM * ARM_EXTEND_COUNTS_PER_MM + 0.5f))
#define ARM_TRANSIT_LOWER_PULSES   ((int32_t)(ARM_TRANSIT_LOWER_MM * ARM_LIFT_COUNTS_PER_MM + 0.5f))

// ── 底盘安全地图（ctrl/safe_geometry 的判据常量；实测来源见该文件）────
// 深度一律按"下降深度"读：数值越大 = 更低/更深（零点在上端定位块）。
// 两档上限不可互换：底盘投影区内 72mm 管"压到底盘"；投影区外 170mm 管"底盘外最低工作位"。
#define ARM_SAFE_DEPTH_CHASSIS_MM 72.0f
#define ARM_SAFE_DEPTH_OUTSIDE_MM 170.0f
// 伸缩包络表的适用下限：lower_mm > 本值 ⇒ 末端已降到可能撞底盘的高度，包络才参与判定。
// 臂在底盘上方作业（车载盘取料 lower=62.00mm）时伸缩再远也撞不到底盘。
#define ARM_SAFE_ENVELOPE_MIN_DEPTH_MM 72.0f

// ── 扫描初始入口姿态（实机示教，编码器计数）────────────────────────
// 扫描直接从该位姿开始（转臂入口角 + 升降下降深度 + 伸缩收回读数），不先下探。
#define ARM_SCAN_ENTRY_PSI_DEG 135.0f
#define ARM_SCAN_ENTRY_LIFT_MM 62.5205f      // 下降深度（实测）
#define ARM_SCAN_ENTRY_LIFT_COUNTS ((int32_t)(ARM_SCAN_ENTRY_LIFT_MM * ARM_LIFT_COUNTS_PER_MM + 0.5f))
#define ARM_SCAN_ENTRY_RETRACT_MM 65.6404f   // 收回读数（实测）
#define ARM_SCAN_ENTRY_RETRACT_COUNTS ((int32_t)(ARM_SCAN_ENTRY_RETRACT_MM * ARM_EXTEND_COUNTS_PER_MM + 0.5f))

// ── 原料区电动转盘取料（getRaws；0x20 action=9/10/12）────────────────
// 目标不是地面圆环：物料中心位于命题 φ200 圆上，盘面总高 80~100mm，且间歇旋转、停位带误差。
// 停稳后用观测修正获得可测残余，再由当前位姿与局部增益估计目标位姿。
// 固定的是**三个示教位（入口）与工具轴标定**，不是原料停位；不得恢复固定工位映射，
// 也不要求像素归零。示教值只回答"去哪儿等"，绝不参与抓取位姿。
// 示教位（转臂命令角 / 伸缩收回读数）唯一来源 = task/task.cpp 的 k_raw_slot_*；
// 等待深度 20.00mm 与抓取深度 72.00mm 见下。视觉伺服增益初值见本文件底部
// ARM_RAW_K_*（在线学习侧按物理带采信）；停稳门的推导见本文件 ARM_RAW_STABLE_* 段。
// ── 两种深度，语义不同，禁止混用 ────────────────────────────────────
// 都是 lower_mm（臂系：从升降上端定位块零点往下的**下降深度**，数值越大越深）。
// ① 等待观测深度 20.00mm：臂停在示教位等目标色时的深度。**不存在"观测位姿"**——
//    示教位只是入口（去哪儿），观测深度只是等待时的高度，两者都不参与抓取位姿。
//    20 这个值的取舍：再浅（数值更小）视觉精度下降、修正次数变多，反而更费时间（用户口径）。
// ② 抓取深度 72.00mm：**标定量**，来源 = 用户 2026-11-02 口径（60mm 夹空、65mm 夹住）
//    + 用户 2026-11-05 指令「深度加 7」（65→72，现场多例抓空后加深）。
//    判据性质 = 运行时事实/实机试错，**不是几何推导**。
//    —— 为什么推不出来（防止下一个人再"推"一遍，三条缺项）：
//       (a) lower_mm 是**臂系**量，命题的"物料标称总高 60mm"和"盘面高 80~100mm"是**场地系**量；
//           两者之间缺"臂座相对盘面高度"这个量 —— 命题没有、图纸没有、也没实测过。
//       (b) 80~100mm 本身是 20mm 区间；拿区间"推出"一个精确值即伪推导。
//       (c) 爪片几何只给出"夹持面在物料上的相对位置"，不给出绝对高度。
//    65 成立的前提：**当前盘面高（命题 80~100mm 区间内）+ 当前臂座安装高度**。
//    换场地/换转盘/换盘高 ⇒ 必须重标（方法与判据）：
//       · 用相邻两颗料在两个**已知** lower 各看一次框宽 w1/w2（相机随夹爪升降，框宽 ∝ 1/距离）：
//         Δ = 两次 lower 之差，d1 = Δ·w2/(w2−w1)，d2 = Δ·w1/(w2−w1)（不需要焦距绝对值）；
//         抓取深度 = 观测深度 + 由该距离闭环得到的下降量，物料高 60mm 只用来核对
//         "夹持点落在料顶面下方约半高（30mm）"。
//       · TODO 自适应闭环尚未实现（上一条是它的落点与公式）。
//    另一条**独立的**安全约束（不要和"不撞盘面"混为一谈）：
//       ARM_SAFE_ENVELOPE_MIN_DEPTH_MM = 72mm 是**防撞底盘投影区**的限深判据，与转盘盘面无关；
//       "72 ≤ 72"只说明不触发包络判定，**证明不了**"不撞盘面"。
//       反向的真约束：槽1 交付位姿 d≈127~141mm 已超 ψ=180° 的包络上限 126.09mm
//       ⇒ 末端在底盘投影区内 ⇒ lower>72mm 就进包络判定；**72.00mm 正好用满这条余量**
//       （判据是 `lower > cap`，等于 72 不越界）。再加深 = 必须改底盘安全判据或换示教位，
//       不能只改本宏。这条 7mm 是"不撞底盘"给的，不是"不撞盘面"给的。
#define ARM_RAW_OBSERVE_PSI_DEG       180.0f
#define ARM_RAW_OBSERVE_LOWER_MM      20.0f
#define ARM_RAW_OBSERVE_RETRACT_MM    65.50f
#define ARM_RAW_GRAB_LOWER_MM         72.0f

// 本批 palette 容量 = 协议 0x3F 的定长三色（也是相机三色配对的能力上限）。
// 批次件数 = palette 条数（arm_raws_palette_count），task 侧不再写死 3。
#define ARM_RAW_PALETTE_MAX           3u

// ── 命题给定量：原料转盘盘面高与物料总高（**场地系**，不是臂系）─────────
// 唯一用途：① 打印抓取深度这个标定量"成立前提"时引用的命题区间；② 核对夹持点相对
// 料顶面的位置（见 TODO 自适应闭环：夹持点应落在料顶面下方约半高）。
// **禁止**用它们去"推导" lower_mm：那是臂系量，两者之间缺"臂座相对盘面高度"。
#define ARM_RAW_TABLE_HEIGHT_MIN_MM   80.0f
#define ARM_RAW_TABLE_HEIGHT_MAX_MM   100.0f

// ── 停稳门（判定"这一帧能不能拿来测"）—— 判据全部由命题量推出 ──────────
// 判据口径 = **窗口锚点起 STABLE_MS 内累计位移 ≤ STABLE_PX**（不是帧间位移）。
// 推导（①命题量 + 相机帧率，无任何台架读数）：
//   ① 命题：转盘匀速 6~10s/圈，料在 φ200 圆上 ⇒ 线速度 v = πD/T：
//      T=10s ⇒ 62.8mm/s，T=6s ⇒ 104.7mm/s。
//   ② 图像尺度：kd 实测中位 2.19~2.40 px/mm（模型取 2.4，见 ARM_RAW_K_D_PX_PER_MM）
//      ⇒ 画面速度 ≈ 138~251 px/s。
//   ③ 门 = 6px/150ms = 40px/s = 画面速度下限的 29% ⇒ **转动段任何 150ms 窗口都必然超带**
//      （超带即重锚，窗口重新计时）⇒ 转动永远不会被判成停稳。
//   ④ 停窗 2~3.5s 是 150ms 的 13~23 倍 ⇒ 停稳后 150ms 即可放行，只占用停窗的 4~8%，
//      不必等到"完全静止"（死等只会把可测窗口砍掉）。
//   ⑤ 150ms 还必须装得下 STABLE_MIN_SAMPLES 个独立样本：30fps 下 4 帧 ≈ 133ms < 150ms ✓
//      （丢帧时"时间照走"，样本数门才能挡住"帧稀疏但时间够"的误放行）。
// 残余漂移（40px/s 以内的低速漂）由交付前馈 ARM_RAW_LEAD_MS 补掉，不靠把窗口拉长。
// 关联门 56px：框中心相邻帧位移上限，用于判"还是不是同一颗料"，与停稳门是两个判据。
#define ARM_RAW_ASSOC_PX              56.0f
#define ARM_RAW_STABLE_PX             6.0f
#define ARM_RAW_STABLE_MS             150u
#define ARM_RAW_STABLE_MIN_SAMPLES    4u
// "料从画面消失多久才算它真的走了"（物理停窗的第二条证据，见 getRaws 的 raws_note_motion）：
// 判据来源 ①命题（相机 30fps ⇒ 单帧 33ms）+ ③运行时事实（漏检会短暂丢框）。
// 200ms ≈ 6 个帧周期 ⇒ 单帧/连续两帧漏检不会被当成"料走了"；
// 同时只占命题停窗下限 2000ms 的 10% ⇒ 真走了（转动 2~3.5s）必然被识别。
#define ARM_RAW_LOST_MOTION_MS        200u
// ── 停-转-停周期：运行时实测，宏只给"命题允许区间"与"无样本兜底" ──────────
// 命题：6~10 秒/圈，每圈停 3 次（三颗料 120°）⇒ 每停一次 2~3.5 秒。
// 采样规则（D5）：**首个**落在 [MIN,MAX] 的合格样本即用（不做多样本中位、不取最新）；
// 区间外的 dt 不是转盘的停节拍（可能是我们自己的轮询/退让节奏）⇒ 丢弃。
// 无合格样本时用**命题区间中点**兜底（= (MIN+MAX)/2，由区间派生，不再单列第三个数字）。
#define ARM_RAW_STOP_PERIOD_MIN_MS    2000u
#define ARM_RAW_STOP_PERIOD_MAX_MS    3500u
#define ARM_RAW_STOP_PERIOD_DEF_MS    ((ARM_RAW_STOP_PERIOD_MIN_MS + ARM_RAW_STOP_PERIOD_MAX_MS) / 2u)
// 一圈的停窗数 = ①命题几何量（三颗料相隔 120°、每圈停 3 次）。**不是重试次数**。
// 唯一用途：P1 缺色判据的"转满一圈"= **物理停窗推进 ≥ 本值**（时间不作判据，见 getRaws）。
#define ARM_RAW_STOPS_PER_REV         3u
// ── "命令位姿是否仍在示教位入口"的容差（S1）─────────────────────────────
// 为什么需要：视觉定位会话会把臂从入口带到目标的实测位姿（第三轮实测 ψ180/d125 →
// ψ142/d7.9），会话结束**臂不会自己回入口**；回看色前必须判"还在不在入口"。
// 取值依据 ②机械量 + ③运行时事实：示教位之间最小相隔 ψ 20° / d 120mm，取约 1/10 作容差
// （ψ 2.0° / d 5.0mm）；它远大于实测到位残差（0.34° / 0.36mm）⇒ 不会把正常抖动当偏离，
// 也不会把明显离开当在位。注意 ψ 是**命令角**（转臂无位置反馈）。
#define ARM_RAW_ENTRY_TOL_PSI_DEG     2.0f
#define ARM_RAW_ENTRY_TOL_D_MM        5.0f
// peek 轮询间隔（只看不动，读最近一帧判颜色）。停窗 2~3.5s 内要抓住目标色出现的
// 那一拍，采样必须比停窗细一个量级；40ms ≈ 相机帧周期，且不抢 CPU。
#define ARM_RAW_PEEK_MS               40u
// 看色期间"连续无可用观测"的自愈周期：超过它就重发一次抓帧模式并告警一行。
// **不判失败**——"看不到"不是放弃的理由（看色本来就是在等）；相机侧重连/重启后会掉回
// STANDBY，只发一次模式命令会永久等死，所以这里按周期重发。
#define ARM_RAW_PEEK_LINK_LOSS_MS     3000u
// 交付前馈：观测到闭合夹爪之间还有约 0.35s（一条三轴位姿的下降段 + 落稳），
// 这段里若料还在以 v 漂移，交付位姿必须瞄准 v×LEAD_MS 之后的位置；限幅只防估歪。
#define ARM_RAW_LEAD_MS               350u
#define ARM_RAW_LEAD_MAX_PX           12.0f
#define ARM_RAW_VEL_EMA               0.4f

// 工具轴像素直接引用 ARM_VIS_CX_PX / ARM_VIS_CY_PX（2026-10-30 实测）。
// 相机随夹爪升降，工具轴像素不因升降高度另变一套；禁止新增原料专用副本。

// 局部图像雅可比初值（原料控制步长与位姿反算共用；estimate_pose 优先用**干净**实测割线）。
// 来源：原料站标定库统计（temp/analysis3/calib.md，calib-data 全库）：
//   kψ 中位 7.49 px/°（大步 n=14，P10 3.67 / P90 11.13；会话级 ψ≈200° 为 6.5、ψ≈171° 为 12~15）
//     ⇒ 取 7.0（略保守，落在交付夹持带 [4.2, 11.2] 的中部）。
//   kd 中位 2.19~2.40 px/mm ⇒ 取 2.4。
// ⚠ 转盘在转时学到的割线混进了"料自己走"的位移（实测有会话学出 kψ=2.67，交付 ψ 偏 6°以上
//   ≈12mm 脱靶）⇒ 学习侧只采信"目标自己没动过 + 斜率在夹持带内"的样本（self_epoch），
//   交付侧一律走夹持带。所有原料路径都引用这里，没有第二处副本；重标后只改这两行。
#define ARM_RAW_K_PSI                 7.0f
#define ARM_RAW_K_D_PX_PER_MM         2.4f
// 快速交付带（原料）：已下发 1 次修正、残余落在这条带内 ⇒ 立刻按"当前位姿+残余"交付。
// 依据：交付位姿本来就用残余反算（getRaws estimate_pose），继续迭代只把残余压小、不改变
// 交付结果，却每步多花 250ms 观察窗 + 300ms 停稳窗 + FINE 的 6 帧窗。
// 带宽 30px（转臂）/50px（伸缩）：反算精度由**实测割线**保证（见 ARM_RAW_MODEL_SAFE_*），
// 不由残余大小保证；残余只决定反算量。典型形态 = 1 次耦合移动 + 1 个观察窗即交付。
#define ARM_RAW_QUICK_U_PX 30.0f
#define ARM_RAW_QUICK_V_PX 50.0f
// 粗修单步限幅（原料绝对粗修）：转臂给到 22°（≈170px 视野位移，与下面 MAX_PX 同量级，
// 实际先被 0.7 阻尼封住）；伸缩 25mm。安全边界不在这里放宽：转臂目标仍夹在
// [ARM_ROT_MIN_DEG, ARM_ROT_SOFT_MAX_DEG]，伸缩目标仍夹在行程内并留 ARM_SERVO_VEL_MARGIN_C2
// 余量（夹取发生在 vision_servo_session 的耦合步里，device 层还会再强判一次）。
#define ARM_RAW_COARSE_MAX_PSI_STEP_DEG 22.0f
#define ARM_RAW_COARSE_MAX_D_STEP_MM   25.0f
// 粗修单步的视野位移上限（px）：原料不再按 ARM_VIS_COARSE_MAX_PX(35px) 封顶——那把 140px
// 残余切成 4 步、每步再多付一次停稳窗重锚。160px = 320px 图幅的一半：把目标往工具轴收只会
// 让它更居中，"160px"是"绝不因自己这一摆把目标甩出画"的安全值。
// 实际步长 = min(0.9 × 全残差, 160px)：|err_u| ≤ 178px 时就是"一步走满残差"。
#define ARM_RAW_COARSE_MAX_PX          160.0f
// 原料粗修单步阻尼（转臂/伸缩同用）：模型 kψ 最坏误差 ±30% 时 0.9 步仍单调收敛；
// 而 0.7 步在"每多一步就多一次停稳窗重锚"的现场是纯浪费（每次 ≈0.3s）。
#define ARM_RAW_COARSE_DAMP            0.9f
// 耦合步（转臂+伸缩同一次 ctrl_pose_start）里允许的 Δd 采信上限：必须 ≥ 单步伸缩限幅，
// 否则 arm_vs_learn_coarse 的"伸缩耦合"门会把每一条耦合步样本都丢掉 ⇒ kψ 恒为模型值
// ⇒ 每次会话白打一条转臂测量探针。
#define ARM_RAW_COARSE_COUPLE_MM       30.0f
// 交付位姿拿模型值反算的容差：增益尚未实测时，只有"模型误差 × 残余"可忽略才放行。
// u 侧模型 7.0 对真值 ±30% ⇒ 20px 残余 ≈0.6°（≈1mm）；v 侧 kd 实测 1.76~4.49 对初值 2.4
// 可差近一倍 ⇒ 只放过 6px（≈2.3mm）。超过就让在线割线/测量探针先把增益量出来。
#define ARM_RAW_MODEL_SAFE_U_PX        20.0f
#define ARM_RAW_MODEL_SAFE_V_PX         6.0f

// ═══════════════════════════════════════════════════════════════════
//  四、完整校准（软接触回零；唯一校准入口）
// ═══════════════════════════════════════════════════════════════════
// 判据：电流为主。本机构顶到端部是跳齿/打滑，编码器照转（实测顶住后仍推进
// 5932 counts）⇒ 位置停滞判据永远等不到，只会超时磨齿条。顶住电流远高于行程
// 电流，阈值 + 连续 stall_win 拍去抖。
// 转速上限由"自由行程电流必须明显低于顶住电流"决定，不由驱动能力决定：
// 30rpm 时升降自由行程电流就冲到 2487mA（电机已饱和），与顶住电流重叠 ⇒
// 行程中途假命中、零点静默错位。实测 8rpm 下两带分得开，12rpm 下升降两带
// 几乎重叠（抬阈值后顶住反而达不到、跳齿 23s 撞行程上限）⇒ 两轴共用 8rpm。
#define ARM_CAL_RPM 8
#define ARM_CAL_POLL_MS 25              // 采样周期（ms）；命中滞后 ≈ 25ms × stall_win
#define ARM_CAL_POLL_MS_MAX 1000        // poll_ms 上限：必须显著小于 ARM_HEARTBEAT_MS
#define ARM_CAL_STALL_EPS_COUNTS 50     // 位置停滞判据（无电流遥测时的回退）的位移门
#define ARM_CAL_STALL_WIN 3             // 连续命中拍数（天然去抖：启动涌流/负载波动不连续）

// 电流阈值（mA）：= 8rpm 实测行程峰值与真顶住值的中线偏安全侧。
// 升降：行程峰值实测 1467~1627、真顶住 1855~1888 ⇒ 取 1750（上侧余量 123、
//   下侧余量 105）。该轴两带只隔约 230mA，余量天生 ±110mA 量级，命中打印的
//   "全程峰值"逼近本值就说明负载变了 ⇒ 重测后重定，不要凭感觉调。
// 伸缩：行程峰值随机构状态漂移上升（实测 946→1472），真顶住 1836~2476 ⇒ 取
//   1550（高于最强行程峰值 ~256mA，低于最低真顶住 ~286mA）。不能抬过真顶住值，
//   否则永远不命中、超时磨齿条。
#define ARM_CAL_HIT_MA_LIFT 1750
#define ARM_CAL_HIT_MA_EXT 1550
// 行程硬上限（判据没命中时的最坏情况兜底，防磨齿条）与整段超时。
#define ARM_CAL_LIFT_MAX_TRAVEL 300000
#define ARM_CAL_EXT_MAX_TRAVEL 90000
#define ARM_CAL_LIFT_TIMEOUT_MS 45000
#define ARM_CAL_EXT_TIMEOUT_MS 25000
// 校准第②步：转臂回校准角，并等它物理到位再进下一步（臂端姿态会改变伸缩悬臂
// 负载，不等就会污染伸缩的电流判据）。
#define ARM_CAL_ROT_DEG 0.0f
#define ARM_CAL_ROT_WAIT_MS 5000        // 等舵机物理到位的上限（超时按"未确认"记账，不中止）
#define ARM_CAL_ROT_POLL_MS 10          // 等待期间的轮询周期（ms）
// 单次 0x3A 遥测请求的等待上限（ms）：超时按"遥测无效"处理，不当作命中。
#define ARM_TELEM_WAIT_MS 60

// ── 上电自动完整校准 ────────────────────────────────────────────────
// 为什么必须有：ZDT X42S 硬件无掉电记录 ⇒ 每次上电/烧录零点都失效；不重标时
// 位置只是编码器原始读数，相对零点定义的软限位判据失效。
// 只试一次：离线/忙时跳过，不反复重试（避免总线恢复后突然顶臂）。
// 校准是同步阻塞（最长 ~90s），期间命令任务不转，属预期。
#define ARM_CAL_AUTO_EN 1
#define ARM_CAL_AUTO_DELAY_MS 3000      // 上电后延时（与底盘地图自动标定同量级）

// ═══════════════════════════════════════════════════════════════════
//  五、物 料盘槽位 / 逐槽取料 / 链式取放
// ═══════════════════════════════════════════════════════════════════
// 槽位角（物料盘命令角）：槽1、槽2 都是 0°（转臂固定 41° 取料时盘把目标槽转到
// 同一取料位即可，不需要 120° 偏移）；槽3 取 170°（现场口径，未实测复核）。
#define TRAY_SLOT1_DEG 0.0f
#define TRAY_SLOT2_DEG 0.0f
#define TRAY_SLOT3_DEG 170.0f

// 逐槽取料位姿（2026-11-04 现场重新示教；三槽共用同一运动序列，只差转臂角与伸缩读数）：
//   槽1：伸缩 109mm、升降 62mm、转臂 40°；槽2：伸缩 144mm、升降 62mm、转臂 61°；
//   槽3：与槽1 **同位姿**（109/62/40），"取 3 号料"靠物料盘转到 170° 把料送到该位姿。
//   升降三槽相同 = ARM_LIFT_PICK_MM（62mm），取/放共用。
#define ARM_ROT_TURNTABLE_SLOT1_DEG 40.0f
#define ARM_ROT_TURNTABLE_SLOT2_DEG 61.0f
#define ARM_ROT_TURNTABLE_SLOT3_DEG ARM_ROT_TURNTABLE_SLOT1_DEG   // 槽3 与槽1 同位姿（只引用不复制）
// 槽1/槽2 各自示教（转盘 270° 行程不够把 2 号料转到 1 号位）；槽3 引用槽1。
#define ARM_EXTEND_PICK_SLOT1_MM 109.0f
#define ARM_EXTEND_PICK_SLOT2_MM 144.0f
#define ARM_EXTEND_PICK_SLOT3_MM ARM_EXTEND_PICK_SLOT1_MM
#define ARM_EXTEND_PICK_SLOT1_PULSES ((int32_t)(ARM_EXTEND_PICK_SLOT1_MM * ARM_EXTEND_COUNTS_PER_MM + 0.5f))
#define ARM_EXTEND_PICK_SLOT2_PULSES ((int32_t)(ARM_EXTEND_PICK_SLOT2_MM * ARM_EXTEND_COUNTS_PER_MM + 0.5f))
#define ARM_EXTEND_PICK_SLOT3_PULSES ((int32_t)(ARM_EXTEND_PICK_SLOT3_MM * ARM_EXTEND_COUNTS_PER_MM + 0.5f))

// ── 链式取放（一环：定位 → 取料 → 放料 → 下一环；轨迹连续）────────
// 放料高度偏移（mm，加在该环搜索到的精确深度上）。
#define ARM_CHAIN_PLACE_EXTRA_MM 0.0f
// 放料后抬离量：放料落点=环心平面，爪张开后必须先抬起来再横摆，否则爪指会把
// 刚放好的物料推倒。取 50mm（远高于物料高度）。
#define ARM_CHAIN_LIFT_AFTER_PLACE_MM 50.0f
// 取料前夹爪收窄的开度（与伺服段同一个宏，避免两份口径）。
#define ARM_CHAIN_GRIPPER_APPROACH_DEG SERVO_GRIPPER_APPROACH_DEG
// 夹爪闭合/张开后让机械动作吃住的时间：唯一来源是本文件下方的 ARM_GRIP_SETTLE_MS
// （同一机构、同一语义，chain 与 task 共用一个值，不各留一份）。
// 链式步"已经到位就跳过"的阈值：目标与当前命令位姿之差小于该值 ⇒ 该步不下发（只记账）。
// 为什么需要：位置模式每发一条动作都有 ~450ms 固定开销（实测一条 0.15mm 的修正步 453ms），
// 而两件之间目标常常只差 0.1~0.2mm（上一件抬离停在该位姿、下一件第一步还是同一个位姿）。
// 为什么安全：链内最小的**真实**步是收臂尾步的 36mm、其次是抬到 2.00 的 63mm；
// 转臂每步 ≥ 11°，所以 0.5mm / 0.5° 不会跨过任何真实动作。
#define ARM_CHAIN_STEP_SKIP_MM  0.5f
#define ARM_CHAIN_STEP_SKIP_DEG 0.5f
// 共线等距纠偏是否**写回**环表（1=纠偏，0=只打印自检与纠偏量、保留实测值）。
// 0 是判据实验位：用来分辨"环1/环3 误差是测量带来的，还是纠偏摊出来的"。
#define ARM_RING_REFINE_APPLY 0
// 环↔槽默认映射（占位：1→1、2→2、3→3）；运行时用 0x3A 覆盖。
#define ARM_CHAIN_SLOT_OF_RING1 1
#define ARM_CHAIN_SLOT_OF_RING2 2
#define ARM_CHAIN_SLOT_OF_RING3 3

// 夹爪闭合/张开后让机械动作吃住的时间（ms）：chain 与 task 共用这一个值。
// 依据：同一机构同一语义（张爪/闭爪后料落稳），chain 侧 140ms 已实机 6 批 result=0；
// task 侧原先单列 400ms 无对应实测，2026-11-01 起统一到 140ms。
// 调大只会变慢；调小会让"爪指还搭在料上就抬"——这是接触时序，改动必须实机复核。
#define ARM_GRIP_SETTLE_MS 140
// 车载定位→夹取→放置序列的步数上限（含当前最长 20 步留余量：原料取件 18 步 + 收臂 3 步 - 共用 1 步）。
#define MANIP_MAX_STEPS 24

// ═══════════════════════════════════════════════════════════════════
//  六、臂速度闭环（位置模式与连续速度模式共用；由独立控制拍推进）
// ═══════════════════════════════════════════════════════════════════════
// 两轴只有速度闭环：目标位置由本层维护、每拍用 0x36 回读重算速度；位置模式
// （0xFD）把目标脉冲交给电机内部规划器，本层只回读位置等它停（LIFT 生产路径）。
// 限速用物理量（mm/s），再按各轴 counts/mm 折算——两轴导程差 3 倍，同一个 rpm
// 会让实际线速度差 3 倍。折算后的 rpm 上限：LIFT 212 / EXT 68（120mm/s 时为 182/58）。
// 本值同时是心跳兜底的最坏冲程上限（140mm/s × 0.5s = 70mm）。
// 台架实测：位置模式 50mm 位移在 rpm=182 与 rpm=300 下同为 ~715ms ⇒ 位置模式的速度
// 不由 rpm 决定，由本值 clamp。接近段的规划速度 v=√(2·DECEL·s) 与 VMAX 无关，
// 每次动作的最后 7.95mm(LIFT)/2.52mm(EXT) 指令序列与 120mm/s 时相同 ⇒ 末端常量
// （DECEL / VMIN / STOP_MARGIN / DEAD / HOLD_TOL）保持原值，不随本值放大。
#define ARM_SERVO_TICK_MS 20              // 闭环周期（ms，50Hz）
// 运动帧周期重发：ZDT 速度模式"保持最后速度"，闭环只在 rpm 变化时发帧；丢一帧或
// 驱动器自身停到 0 后固件不会再发，速度就再也写不回去（实测：0x20 预置③ 下降中
// 回读失联 139ms 异常收尾后，泵一直跑到机械底 290266 counts 并锁死）。
// 重发幂等、100ms 远快于 ARM_HEARTBEAT_MS(500)，不引入任何状态/恢复网。
#define ARM_SERVO_RESEND_MS 100
#define ARM_SERVO_ACCEL 0                 // ZDT 加速度档：0=直接启动（速度曲线由本层规划）
// 单轴线速度上限（两轴能力不同，必须分开定，不共用一个宏）：
//   · 升降走位置模式（0xFD，驱动器内部规划），上限 180mm/s（273rpm）实测正常；
//   · 伸缩走速度闭环，上限**只能到 140mm/s（68rpm）**：180mm/s（87rpm）实测出现
//     "走不动/来回蹭"（一次 52mm 到位 143 拍 / 2843ms，驱动器堵转位置位），退回
//     140mm/s 后同一序列最长 82 拍 / 1639ms。
// 一个宏管两根能力不同的轴 ⇒ 提一根必须同时提另一根，是这个设计缺陷的成因。
#define ARM_LIFT_VMAX_MM_S 180.0f
#define ARM_EXTEND_VMAX_MM_S 140.0f
#define ARM_SERVO_DECEL_C2 1500000.0f     // 规划减速度（counts/s²）：满速停住 ≈8mm(LIFT)
// 起步最小速度（counts/s），防死区外爬不动。生效值经 rpm 整数化：
// 请求 4000 实兑 3rpm=3277 counts/s（6000→5rpm=5461、8000→7rpm=7646）。
// 爬行段时长 = (死区 + 停止余量) ÷ 实兑 VMIN。
// 实测否决过"抬 VMIN / 收 MARGIN"：整轮倒退 +10.2s（EXT 每步多付 681ms，
// 因为 MARGIN 相对本轴死区太小，触发"进死区→残差超容差→重新给速度"循环）。
#define ARM_SERVO_VMIN_C2 4000
// 到位死区（counts）：|目标−实测| ≤ 此值即判到位。LIFT 0.16mm / EXT 0.49mm。
#define ARM_SERVO_DEAD_COUNTS 260
// 位置模式"落地容差"（mm，按轴换算成 counts）：电机内部规划器自己停住时，实际落点
// 与目标的偏差是驱动器精度给的，不是本层能收的（本层没法再让它往死区里挤）。
// 2026-11-05 实测：升降 62→2.00mm 抬起步停在残差 -335 counts（0.20mm），**反馈龄仅 19ms**
// （不是回读问题），死区 260 counts 只差 75 counts 就判"停住但未到目标" ⇒ 整段 ARM_ERR。
// 判据口径：位置模式停住后 |残差| ≤ 本容差 ⇒ 如实按"到位"收尾并在日志里标"落地容差"；
// 超过才判异常。本值只用于**停住之后**的验收，不参与运动中的收敛（收敛仍按死区）。
// 按轴换算：LIFT 0.5mm=828 counts（比死区宽 0.34mm），EXT 0.5mm=266 counts（≈死区）。
#define ARM_SERVO_SETTLE_MM 0.5f
// 位置回读新鲜度（ms）：闭环每次推进都依赖 0x36 回读；收不到就无法推进本条动作。
// **阈值必须由回读节拍推导**：采样是 device_tick 每 ARM_POLL_MS(200ms) 一轮（本文件
// 上面那条），所以 300ms 只容得下**一次**丢帧（余量 100ms）——一次 CAN 仲裁丢失/总线
// 抖动就判"失联"，把整段任务打成 ARM_ERR（2026-11-05 实测：升降 62→2.00mm 抬起步骤
// 误停，日志只剩"序列失败"）。旧注释"闭环每 20ms 读一次"是 20ms 一拍时代的数，已废。
//   软阈值 STALE：本拍没有新鲜样本 ⇒ **不作为判据**（不据此判堵转/无进展）。
//   硬阈值 TIMEOUT：连续丢掉 3 个轮询周期才判真失联 ⇒ 结束本条动作并如实报告
//   （不是锁存，下一条命令照常受理）。700ms 仍远小于离线判定 ARM_OFFLINE_MS(3000)。
// ⚠ 改 ARM_POLL_MS 必须同批复核这两个派生值。
#define ARM_SERVO_FB_STALE_MS   (ARM_POLL_MS + 100)       // 300ms：本拍无新鲜样本
#define ARM_SERVO_FB_TIMEOUT_MS (3 * ARM_POLL_MS + 100)   // 700ms：真失联，终止本条动作
// "无进展"判据（速度模式与位置模式共用，900ms / 60 counts）：
// 给了非零速度却连续这么久位置没有进展 ⇒ 末端顶住（障碍/底盘投影区/机械限位）。
// 为什么必须有：速度闭环压进障碍时末端堵转相电流实测 1692~1860mA，而电机自身
// 并不在这个电流下跳保护——没有这条判据就是持续顶死，直到电机/结构损坏。它抓到过
// 一次真实碰撞：收回读数超出该转臂角实测包络 42.33mm、末端压进底盘投影区。
// 语义：**本条动作的异常终止判据**（不是放弃判据）：结束本条动作 + 置"上一条动作
// 异常收尾"结果位 + 如实打印；不锁存、不设次数/时长配额、不影响后续命令受理。
// 只在"本拍确实给了非零速度"时成立：速度给 0 时"没动"是正常，不能当堵转。
// 位置模式同样需要它：目标脉冲交给电机内部规划器后，电机停住但没到目标时
// 这条判据是唯一能结束动作的依据（否则 active 永远不落）。
#define ARM_SERVO_STALL_MS 900
#define ARM_SERVO_PROGRESS_C2 60          // 判"位置有进展"的最小位移（counts）
// 软限位前的停止余量（counts）：连续速度模式逼近软限位时强制 0 速度。
#define ARM_SERVO_VEL_MARGIN_C2 3000
// 软限位"允许越界带"（counts）：减速滞后必然在硬端多冲几十~几百 counts（实测
// LIFT 停在 -276）。零点本身就是硬端，这点过冲是机械正常的，不能当故障。
#define ARM_SERVO_LIMIT_SLACK_C2 3000
// 减速提前量（counts）：把规划减速度起点往前挪，减少撞硬端过冲。
// 它同时就是减速曲线落到 VMIN 后的爬行距离（VMIN=4000 下 800 counts ≈ 0.20s/步）。
// 800 对 EXT 是必要余量（400 时单步多付 681ms，见 VMIN 段）；继续下压实测倒退。
#define ARM_SERVO_STOP_MARGIN_C2 800
// 进死区后的零速保持拍数：到位不能立刻摘闭环——rpm=0 后电机仍按内部斜坡滑行
// （实测目标 3314 counts，报到位 3412，摘闭环后冲到 1562，过冲 1.06mm）。
// 4 拍 = 80ms；保持段逐拍比 |pos−hold_pos|，超过 HOLD_TOL 就重新数拍，
// 所以还在滑的轴不会被误判到位。这是速度闭环的"到位定义"，不是稳定窗护栏。
#define ARM_SERVO_HOLD_TICKS 4
#define ARM_SERVO_HOLD_TOL_C2 40          // 保持期间允许的位置抖动（counts）
// 连续速度模式越出几何包络时（末端已在底盘投影区内且收回读数还在增大）的限速
// （mm/s，= 正常 120mm/s 的 1/8）。实测正常对中收敛本身就会短时越包络，故只按
// "违规量是否还在增长"限速，不禁方向、不禁运动。
#define ARM_SERVO_ENVELOPE_LIMIT_MM_S 15.0f

// ── 独立控制拍任务（20ms 闭环 + 巡检由独立 FreeRTOS 任务推进）────────
// 基础节拍取 5ms：device_servo_tick 内部按 ARM_SERVO_TICK_MS 节流，5ms 粒度
// 使实际闭环周期抖动 ≤5ms。优先级与底盘控制任务同级（低于 CAN RX）。
#define ARM_CTRL_TASK_PERIOD_MS 5
#define ARM_CTRL_TASK_STACK_BYTES 4096
#define ARM_CTRL_TASK_PRIORITY 6
#define ARM_CTRL_TASK_CORE 1

// ═══════════════════════════════════════════════════════════════════
//  七、视觉伺服对中（getring / align；增益与判据的实测来源见各注释）
// ═══════════════════════════════════════════════════════════════════

// 圆环对齐参考点 = 工具轴（相机与夹爪同轴）在画面里的落点（px）。
// 实测来源：2026-10-30 抓取位姿夹住红色原料，320×320 模型输入帧上原料圆心 3 帧均值
//   (164.38, 156.48)，重复性 std ≤0.05 px，原料视径 153.2 px；即工具轴比画面中心
//   (160, 160) 偏右 +4.38 px、偏上 −3.52 px（同轴装配的机械残差，裁切平移抵不掉）。
// 口径 = 320×320 模型输入帧 = 448×320 请求帧裁 (34,0,320,320)。
// ⚠ 与 firmware/maixcam-detect/app/params.py 的 CAM_REQ_WIDTH/CAM_CROP 是同一口径，
//   改裁切窗口必须同批改这里（裁切平移量会整体搬动本参考点）。
// 相机/夹爪装配变化后须重标：抓取位姿下量原料圆心 vs 画面中心即可。
// 2026-11-04 环框实测口径：观测位姿下臂端相机最近 50 帧环框中心均值
// （cu=160.27±1.35px、cv=147.58±1.14px，框 w≈254/h≈257 已贴近 u8 上限）。
#define ARM_VIS_CX_PX      160.27f
#define ARM_VIS_CY_PX      147.58f

// 实测增益（B01 实机，ψ=180°、z=5.1mm、d=0；三轴近解耦 ⇒ 三条独立比例律）。
#define ARM_VIS_K_PSI      4.66f    // ∂cu/∂ψ = +4.66 px/°
#define ARM_VIS_K_D        0.65f    // 收回 1mm ⇒ cv 减 0.65px（∂v/∂d = −0.65）
#define ARM_VIS_K_Z_PCT    0.467f   // 下降 1mm ⇒ 框宽 +0.467%（像素尺度↔高度，相机模型用）

// 预置位（S2）：直接到示教位姿（转臂 172.2° / 升降 239924 / 伸缩 54012），
// 不绕观察高度——圆环在该位姿 w≈254px，检测条件本来就成立。
// 预置分两步：先到示教角 +3°（高侧）再减角回到示教角，复现放料示教当时的
// 逼近方向；否则转臂回差会让 v 偏出 7..8px。
#define ARM_VIS_PSI_PRESET_DEG  175.2f
#define ARM_VIS_PSI_TARGET_DEG  172.2f
#define ARM_VIS_PSI_SMALL_DEG    15.0f // 离目标角这么近就免"抬离+大摆"
#define ARM_VIS_COARSE_DAMP        0.70f // 粗段转臂步长阻尼（斜率模型 ±30% 内仍单调收敛）
#define ARM_VIS_COARSE_EXIT_PX      6.0f // 粗段退出带（收到 3px 会让粗段自己 churn）
#define ARM_VIS_MULTI_HOLD_MS      400   // 多环持续这么久才退回下降；瞬时闪烁只停轴等帧
#define ARM_VIS_DROP_SMALL_PX       15   // 低位剔除小环：宽高都比本帧最大框小这么多像素
#define ARM_VIS_D_PRESET_COUNTS 38072    // 示教伸缩位再伸长 30mm（54012 − 30×531.35）；
                                         // 原 54012 在斜角位形下随动板贴底盘（实机撞过）
// 伸缩预置=行程中点：零点在伸长端硬限位，取中才换来 ±62.5mm 双向行程。
#define ARM_VIS_D_MID_COUNTS  33209

// 目标与判据（当前场景）。
#define ARM_VIS_TARGET_W_PX   220.0f
#define ARM_VIS_RANGE_TOL_PX  1.0f    // 尺度下限的像素量化余量
#define ARM_VIS_DZ_PX         6.0f    // |u|、|v| 同时 ≤6px 即进最终稳态
#define ARM_VIS_COARSE_V_PX   20.0f   // 下降前纵向保视带
#define ARM_VIS_COARSE_PX     40.0f   // 粗定位→精定位切换阈值
#define ARM_VIS_N_HOLD        3       // 连续 N 帧落在死区内才算稳
// 「无目标」事实出口：**已经锁过目标**之后，连续 N 个**独立新帧**里一个合格候选都没有
// ⇒ 目标确实不在视野里（空白视野 / 车沿环线偏了一格）。判据是"新帧 + 零候选"，
// 不是累计时长/次数配额；断流（没有新帧）另有 stream watchdog，两条互不替代。
#define ARM_VIS_NO_TARGET_FRAMES 10
// scan 的同一事实判据：连续 N 个独立新帧都没有可信环框 ⇒ 该位置无稳定环检出（SCAN_R_NO_RING）。
// scan 的取帧段原本没有失败门（无限等下一帧），这条是它唯一的出口；不是计时/次数配额。
#define ARM_SCAN_NO_RING_FRAMES  10
#define ARM_VIS_MIN_SCORE     25      // 有效环最低置信度（0..100）
#define ARM_VIS_BOX_ASPECT_MAX   1.15f // 完整圆环长宽比上限（半环约 2 被拒）
#define ARM_VIS_BOX_MIN_FRAC     0.90f // 锁高度后两边仍 ≥ 目标尺度的 90%，防小残框
#define ARM_VIS_DZ_V_PX          50.0f // 纵向停准带；纵向残余由结果位姿反算补掉

// ── 三环路径停准带（唯一来源这里；只被 align.cpp 的 ring 会话消费）──────────────
// 历史口径：2026-10-17 的验收带是 2px（b5ccebb，"终止判据对齐±2px验收"）；2026-10-18
// 为省时放宽成 6/50px（29752af），代价是交付位姿更多依赖"残余反算"：v≤50px ≈ 21mm 外推，
// kd 误差 20% 即 ~4mm 级系统偏差（2026-11-04 台架三环间距/共线残差 5mm 量级与之同阶）。
// 恢复紧带 ⇒ 外推量回到 ~1mm。横向受转臂量化地板限制（0.17°≈2~4px @ R≈205~250）取 4px；
// 纵向伸缩分辨率 ≈0.25mm（0.6px）取 3px。原料路径（getRaws）保持自己的宽带宽交付不动。
#define ARM_VIS_RING_DZ_U_PX        4.0f   // 横向停准带（px）
#define ARM_VIS_RING_DZ_V_PX        3.0f   // 纵向停准带（px；残余反算量 ≈ v/kd）
#define ARM_VIS_RING_FINE_SETTLE_PX 4.0f   // 交 SETTLE 前窗口均值上限
#define ARM_VIS_RING_FINE_V_ACT_PX  3.0f   // 纵向动作门（与停准带对齐）
#define ARM_VIS_IMAGE_W_PX       320
#define ARM_VIS_IMAGE_H_PX       320
#define ARM_VIS_EDGE_MARGIN_PX   8.0f // 近边预警/下降保视，不直接判截断
#define ARM_VIS_CLIP_MARGIN_PX   0.0f // 框边越出/贴到画面边界才算截断
#define ARM_VIS_BOX_MAX_PX       255.0f // u8 最大可表达尺寸（源框饱和到 255）
#define ARM_VIS_EDGE_D_MM_S      8.0f  // 方向恢复伸缩速度（限位/闭环照常生效）

// 时序。
#define ARM_VIS_TICK_MS       10      // 100Hz：相机 58.9FPS，10ms 拍每帧都能被及时消费
#define ARM_VIS_CMD_HOLD_MS    60     // 下发动作后的最小静默
#define ARM_VIS_ACQUIRE_FULL_MS 500   // 首批残框不立即锁定，先等完整可信目标
#define ARM_VIS_ACQUIRE_MIN_PX  64    // 首选完整框两边至少 64px
#define ARM_VIS_SETTLE_MS     250     // 终态稳定观察窗（按新帧数保证，不靠时长）

// 同一目标的帧间最近邻门；失配停车、不换环。
#define ARM_VIS_TRACK_GATE_PX     80.0f
// 交接入口（0x2E sub=3）锁定首个可信框：连续扫描时上一环残框与刚发现的邻环
// 可能同帧（窗口 50° > 环间距 37.25°），不锁定会反复改选、不收敛。
#define ARM_VIS_HANDOFF_LOCK       1
#define ARM_VIS_PSI_COARSE_MAX_DEG 30.0f // 粗保视单条上限，不拆成软件斜坡
// 命令后观察窗：相机侧管线（曝光+检出≈17ms、UART≈4ms）+ **舵机小步的机械响应**。
// 实测（2026-10-22）：压到"伺服空闲 + 命令后 3 个新帧"(≈51ms) 后，粗修循环会在同一批新帧上
// 重复下发同向步长（帧到即算一步）⇒ 过冲跳环、粗修步数 8→82、整轮 40.1s→51.8s、甚至不收尾。
// 本窗是机械响应时间，不能用帧数替代；要压它必须先实测舵机阶跃响应曲线。
#define ARM_VIS_PSI_OBSERVE_MS    250
#define ARM_VIS_PSI_SETTLE_CAP_MS  900    // 观察窗硬上限：结构余振时也放行
#define ARM_VIS_CAL_W_PX         148.0f // B01 增益对应尺度（模型 k_psi 的参考框宽）
// 预置在低位有害（1.2° 预置摆动会让落点挪 13~14px），故预置量取 0：步进直接
// 下发目标角，靠"每步同向小步"保持落点一致。
#define ARM_VIS_PSI_APPROACH_DEG  0.0f
#define ARM_VIS_PSI_RESPONSE_TIMEOUT_MS 1200
#define ARM_VIS_PSI_WINDOW_MS      320    // 真实响应后整个水平窗口
#define ARM_VIS_PSI_DRIFT_PX_S      0.5f  // 窗口两半中心均值的最大漂移速度
#define ARM_VIS_PSI_STABLE_SD_PX    0.8f  // 静止水平噪声实测约 0.2..0.5px

// 低位精修：先伸缩做出纵向余量，再固定伸缩用转臂逼近；终止判据与验收带一致。
// 静止判据用"独立新帧数"，不用墙钟时长。
#define ARM_VIS_FINE_WINDOW_MS      60
#define ARM_VIS_FINE_SAMPLES         6   // 窗口独立新帧数（6 帧@58.9FPS ≈ 100ms）
#define ARM_VIS_PSI_MIN_SAMPLES     9    // 水平稳定窗最少样本
#define ARM_VIS_FINE_SETTLE_PX     6.0f  // 交 SETTLE 前窗口均值上限（位姿由残余偏差反算）
#define ARM_VIS_FINE_SIGMA_MAX_PX  2.0f  // 窗口样本 σ 上限（留转臂量化/停稳抖动余量）
#define ARM_VIS_FINE_V_ACT_PX      50.0f // 纵向动作门（与 DZ_V 对齐；够不着的残余由反算补）
#define ARM_VIS_FINE_IMPROVE_PX    0.4f  // 一次逼近把|u|改善不到这么多算"没改善"
// 三环精定位的**机械分辨率终止**：上一条转臂修正步长 ≤ 该值、且本次观测无改善（< IMPROVE_PX）
// ⇒ 判"转臂已到机械可分辨极限"，按当前残余交付（只对三环生效，原料不参与）。
// 依据（2026-11-01 实机 7 次到站）：修正序列收敛到 0.34° 后连续 3~4 次 u 一模一样、每次 ~650ms
// 空转；0.34° × 375°/s = 0.9ms 的舵机动作低于机械可分辨量，机构根本没有位移。
// 与精修最小步长（1.02°，见 vision_servo.h 的 ARM_VS_FINE_MIN_STEP_PWM）一致：
// 2026-11-04 脉宽微步实测转臂死区 0.5~1.0°、同脉宽往返回差 0.5~0.9°，0.34° 步无位移。
#define ARM_VIS_PSI_RES_DEG        1.1f
// 到机械分辨率时允许"按当前残余交付"的最大 |u|（px）。超过它说明不是到极限、而是真的还偏，
// 不许借此放过（防止把一次真偏判成"机械极限"）。
#define ARM_VIS_PSI_RES_MAX_PX    20.0f
#define ARM_VIS_FINE_D_PULSE_MS    150   // 伸缩脉冲下限（太短电机不动）
#define ARM_VIS_FINE_D_PULSE_MAX_MS 320
#define ARM_VIS_FINE_D_SLACK_MM    0.6f  // 伸缩轴换向空程（实测 0.62mm）
#define ARM_VIS_FINE_D_DAMP        0.7f  // 低位伸缩脉冲阻尼（kd 实测 2.6..3.9px/mm 会跳）
#define ARM_VIS_FINE_V_BIG_PX      (2.0f * ARM_VIS_FINE_V_ACT_PX) // 大残差=2倍动作门；保证小残差阻尼分支可达
#define ARM_VIS_FINE_D_DAMP_BIG    1.0f  // 大残差阻尼
// 粗修单步的视野位移上限：有界才保证相邻帧检出框可比，不会把"自己摆出的新画面"
// 当成新目标再折回去。
#define ARM_VIS_COARSE_MAX_PX       35.0f
// 为什么这里**没有**“下降折回的偏心上限”：那是把“某一帧框宽下刚好还在画内”冻成了常量；
// 框宽随下降增长，真实边界是 w 的函数。折回判据 = vision_servo_frame_u/v_limit_px（与粗修
// 退出带同一个几何函数），因此“折回”必然让粗修判“需要动”，不存在两者互相推诿的缝隙。
#define ARM_VIS_COARSE_JUMP_PX      8.0f  // 无对应命令时认为"测量跳变需先确认"的门限
// 相机断流看门狗与恢复：超过它没有新帧就重发抓帧模式；恢复要先停 STANDBY
// 一段时间（700ms 级快速来回实测几乎无效，相机要停一会儿才重新上行）。
#define ARM_VIS_STREAM_WD_MS        700
#define ARM_VIS_STREAM_DWELL_MS    1500
#define ARM_VIS_COARSE_GAIN_LO      0.6f  // 割线斜率采信区间下限
#define ARM_VIS_COARSE_GAIN_HI      1.6f
#define ARM_VIS_ASSOC_SIZE_W       0.0f   // 关联里尺寸差相对位置差的权重
#define ARM_VIS_SETTLE_KICK_MS     400    // 终态持续出带这么久才退回精修
#define ARM_VIS_FINE_CONT_STEP_MAX_DEG 2.0f // 同向续步上限（续步不付回差）
// 速度随残差缩放：底层速度量化到整数 RPM（1RPM=2.05mm/s），固定 8mm/s 的最小
// 一段就有 0.93mm≈2.2px，会把 ±1px 的残差推过目标 ⇒ 小残差用小速度。
#define ARM_VIS_FINE_V_D_PER_PX    2.0f
#define ARM_VIS_FINE_D_MM_S_MIN    2.0f
#define ARM_VIS_FINE_D_MM_S        8.0f
#define ARM_VIS_K_D_CAL_W_PX     133.0f   // B01 ∂v/∂d=−0.65px/mm 的观测框宽
// 低位（w≈220）实测 ∂v/∂d：八次脉冲反算 2.50..2.92px/mm；该增益强依赖高度，
// 起步给实测值，运行中按真实位移更新。
#define ARM_VIS_K_D_LOW_PX_PER_MM  2.70f
#define ARM_VIS_PSI_MIN_STEP_DEG   0.17f  // 一个 PWM 步（14 位/50Hz、0..270° 量程）
#define ARM_VIS_PSI_EDGE_MIN_DEG    0.7f  // 贴边回收最小步（必须高过舵机死区 ≈0.3°）
// 环计数只排除明显不是环的细长条（背景/边缘伪框实测长短边比 9.4）；
// 半环≈2.0 仍计数，贴边/低分也仍计数——不是"过滤凑单环"。
#define ARM_VIS_COUNT_ASPECT_MAX    2.5f
// 精修水平：阻尼比例步（每窗只走 damp·|mu|/g，不补回差、不做越零特判）。
// 模型增益偏低（实测 gt≈9.6~22 vs 模型 7.65 @w=243）⇒ 取大步长侧。
#define ARM_VIS_FINE_G_SCALE       2.00f
#define ARM_VIS_FINE_PROP_DAMP     0.6f   // 每步只走六成残差，避免过冲

// ── 环间几何（三环共线等距）────────────────────────────────────────
// 三环共线等距，环心距 150mm（环外径 95 + 间隙 55）。
#define ARM_RING_PITCH_MM          150.0f
#define ARM_RING_OD_MM             95.0f
// 物料外径（最宽处 Ø50）：暂存区"环被上一批物料盖住"时允许用物料框替代环的检出，
// 此时尺度换算必须用这个直径而不是环外径（实测观测位姿物料框≈102px ↔ ≈44mm）。
#define ARM_MATERIAL_OD_MM         50.0f
// 物料框在**观测构型**下的实测宽度（2026-11-04 台架：w=h≈101~103px，score 93~97）。
// 替代环时的"目标宽/尺度就绪"门用它：按 OD 比例算会得到 116px，那会让下降排他再往下压 ~20mm
// （进环平面 ⇒ 撞料）。等效外径 = 102 × 95/220 ≈ 44mm，与环的 mm/px 口径一致。
#define ARM_MATERIAL_TARGET_W_PX   102.0f
// 物料框的**等效外径**（mm）：缩放到像素用的"物体真实宽度"。物料压在环上时中心与环心重合，
// 但**尺寸口径不同**——环框量的是 Ø95，物料框量的是 Ø44 量级。用环口径换算会把 mm/px 放大约 2.15 倍，
// 精修的步长全部算错 ⇒ 在带内来回过冲、永不交付（2026-11-05 台架：u=-7.3 v=-10.6 w=115 卡住）。
#define ARM_MATERIAL_SCALE_OD_MM   (ARM_MATERIAL_TARGET_W_PX * ARM_RING_OD_MM / 220.0f)
// 伸缩读数→真实半径的系统性修正：直接用 d 换算时三环共线残差 10.7mm、
// 间距 147/144；按 d_true = 0.905·d + 5.0 修正后残差 3.65mm、间距 146.7/145.0。
// 只用于"位姿↔平面坐标"换算（链条预测/验收日志），不改变运动控制。
#define ARM_RING_D_SCALE           0.905f
#define ARM_RING_D_OFFSET_MM       5.0f
// 臂长：伸缩读数=0（伸长端）时相机轴心距升降轴的半径（mm，三环等距/共线拟合）。
#define ARM_VIS_R0_MM              282.3f
// 为什么这里没有逐环期望半径/半径带宽/环间距/搜索弧常量：
// 绝对半径把标定当时的伸缩零点一并写死，零点/装配漂移后变成假门（正确观测被拒、
// 隔壁环反而通过），且它是"运动后判错再重新定位"这条判据的来源（规范 §一.2 禁项）。
// 选环只按当次观测的相对几何/环序；环1 由 P1 = 2·P2 − P3 递推。

// ── 粗保视速度与尺度（像素→速度比例）──────────────────────────────
// 自动下降尺度上限 230；最终几何验收上限独立为 BOX_MAX=255，不误挡操作高度大框。
#define ARM_VIS_MAX_W_PX         230.0f
#define ARM_VIS_V_D_PER_PX         1.20f
#define ARM_VIS_V_D_MAX           60.0f  // 粗保视纵向回收速度上限：车身偏移时残差可达 30mm+
#define ARM_VIS_V_Z_PER_PX         1.00f
#define ARM_VIS_V_Z_MAX           25.0f
#define ARM_VIS_V_Z_EXCL_MM_S      8.0f
#define ARM_VIS_V_STOP_V_PX        1.0f
#define ARM_VIS_RANGE_TOL_PX       1.0f

#endif // CONFIG_MANIP_H
