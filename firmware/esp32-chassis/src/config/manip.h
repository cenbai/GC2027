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
#define GRIPPER_BOOT_DEG 90.0f        // 夹爪上电默认位 = 张开侧（不要写夹取角：上电就夹紧会堵转）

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

// 舵机角速度（°/s）：把"命令已下发"推算成"物理何时到位"（servo_busy 用）。
// 转臂实测 0.16s/60° = 375°/s；其余三路速度未知，暂用同值——偏保守（多等）
// 比偏乐观（提前动）安全，标定后按路取值。
#define SERVO_SPEED_DPS 375.0f

// 夹爪：180° 量程（500..2500us ↔ 0..180° ⇒ 11.11us/°）。
#define GRIPPER_MIN_US 500
#define GRIPPER_MAX_US 2500
#define GRIPPER_MIN_DEG 0.0f
#define GRIPPER_MAX_DEG 180.0f    // 180° 量程

// 夹爪开度：90° = 张开/安全位（60° 时爪片会入镜干扰圆环识别）；
// 50° = 伸入物料盘时的过渡开度（90° 张太开，会打倒盘内其他物料）；
// 10° = 夹取位。软件角度不等于夹持力，装配/物料变化后必须逐档试夹。
#define SERVO_GRIPPER_APPROACH_DEG 50.0f
#define SERVO_GRIPPER_OPEN_DEG 90.0f
#define SERVO_GRIPPER_CLOSE_DEG 10.0f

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

// 单轴绝对运动转速（rpm）与位置模式加速度档（ZDT 协议参数）。
// 速度模式的实际限速由 ARM_SERVO_VMAX_MM_S 决定，本值只用于位置模式与限速上限折算。
#define ARM_MOVE_RPM 300
#define ARM_MOVE_ACCEL 5

// chain 的 LIFT 步是否走位置模式（0xFD）。位置模式是 LIFT 的生产路径（设 1）：
// 目标脉冲交给电机内部规划器，耗时比本层每拍重算梯形速度短（20mm 单步实测中位
// 479ms vs 716ms）。EXT 保持速度模式（实机整轮反而慢 2.7s）。
#define ARM_CHAIN_LIFT_POS_MODE 1
#define ARM_CHAIN_EXT_POS_MODE 0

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
// 物料盘 270° 行程不足以把物料2 转到物料1 取料位，槽2 需伸缩多伸 38.6mm 补偿
// （实测需要 76094 counts，全行程 77046 ⇒ 只剩 952）；20mm 余量会把槽2 挡在门外。
#define ARM_EXTEND_SAFE_MARGIN_COUNTS 400
#define ARM_EXTEND_MAX_PULSES (ARM_EXTEND_TRAVEL_COUNTS - ARM_EXTEND_SAFE_MARGIN_COUNTS)

// ── 取放示教位（编码器计数，示教真值；mm 只是显示口径）───────────────
// 收拢待机位：零点下方留 15000 counts（≈9.05mm）余量（该处实测电流 85mA，
// 压到 0 就持续堵转）。
#define ARM_LIFT_STOW_PULSES 15000
// 车载物料抓取：转臂前的安全高度（夹爪正好在物料上方、转臂扫过时打不到物料）。
#define ARM_LIFT_TURNTABLE_SAFE_MM 45.0f
#define ARM_LIFT_TURNTABLE_SAFE_PULSES ((int32_t)(ARM_LIFT_TURNTABLE_SAFE_MM * ARM_LIFT_COUNTS_PER_MM + 0.5f))
#define ARM_LIFT_PICK_PULSES 108254        // 抓取高度（示教真值 65.34mm）
#define ARM_EXTEND_PICK_PULSES 55592       // 抓取位伸缩读数（示教真值，从伸长端缩回 104.62mm）
#define ARM_EXTEND_HOME_PULSES 15000       // 占位收拢余量（沿用升降已验证量级，非 #6 标定值）
#define ARM_EXTEND_PLACE_PULSES 120000     // 占位值：新口径下=缩回 120000

// ψ-guard：转臂角不足时禁止深下降（夹爪在底盘正上方，先转臂再下降）。
// 转臂 ψ < 100° 时升降最深只允许到 105mm（≈173964 counts，按 1656.8 counts/mm）。
// 原值 30000（≈18mm）把车载料位（ψ=40°、降 55.73mm）挡死；实测该取料姿态在某
// 下方还有约 49mm 下降余量。要更深/更浅只改本值，不要动角度阈值。
#define ARM_LIFT_PSI_GUARD_DEG 100.0f
#define ARM_LIFT_PSI_GUARD_COUNTS 173964

// 场地物料操作高度（未码垛释放/抓取通用）：示教真值 239924 counts（144.81mm）。
#define ARM_LIFT_GROUND_CONTACT_COUNTS 239924
#define ARM_LIFT_RING_BASE_PULSES ARM_LIFT_GROUND_CONTACT_COUNTS  // 未码垛释放高度，与抓取同源

// 提料后的收拢高度：9.05mm 会打到物块，2mm 是极限（既避开其他物料又不压上端定位块）。
#define ARM_LIFT_CARRY_MM 2.0f
#define ARM_LIFT_CARRY_PULSES ((int32_t)(ARM_LIFT_CARRY_MM * ARM_LIFT_COUNTS_PER_MM + 0.5f))
// 码垛每加一层的高度增量（counts，带符号）。
#define ARM_LIFT_STACK_STEP_PULSES -25000

// ── 车载物料盘取料/放料姿态（同一姿态同时用于夹取与放下）─────────────
// 车载物料位置固定 ⇒ 取料走开环示教，不做视觉闭环；闭环只服务位置不固定的场地环。
// 实测示教：ψ=40.0°、升降 pos=92340（55.73mm）、伸缩 pos=55360（104.19mm）。
// 升降原点=收拢端限位，取料观察位 z=0 与夹取位 92340 是两回事。
#define ARM_ONBOARD_PSI_DEG 40.0f
#define ARM_ONBOARD_LIFT_PULSES 92340
#define ARM_ONBOARD_EXTEND_PULSES 55360
// 横向转移高度：夹取位上方 50mm（安全位计数 = 夹取位 − 本值）。
#define ARM_ONBOARD_CLEARANCE_MM 50.0f
#define ARM_ONBOARD_CLEARANCE_COUNTS ((int32_t)(ARM_ONBOARD_CLEARANCE_MM * ARM_LIFT_COUNTS_PER_MM + 0.5f))
#define ARM_ONBOARD_TRANSFER_PULSES (ARM_ONBOARD_LIFT_PULSES - ARM_ONBOARD_CLEARANCE_COUNTS)

// 转臂站位角（270° 量程）。
#define ARM_ROT_HOME_DEG 135.0f        // 收拢（行程中位）
#define ARM_ROT_TURNTABLE_DEG 41.0f    // 对准车载物料盘取料位（示教）
#define ARM_ROT_RING_DEG 230.0f        // 对准圆环/码垛位（受软件上限约束）

// ── 底盘安全地图（ctrl/safe_geometry 的判据常量；实测来源见该文件）────
// 深度一律按"下降深度"读：数值越大 = 更低/更深（零点在上端定位块）。
// 两档上限不可互换：底盘投影区内 72mm 管"压到底盘"；投影区外 170mm 管"底盘外最低工作位"。
#define ARM_SAFE_DEPTH_CHASSIS_MM 72.0f
#define ARM_SAFE_DEPTH_OUTSIDE_MM 170.0f
// 伸缩包络表的适用下限：lower_mm > 本值 ⇒ 末端已降到可能撞底盘的高度，包络才参与判定。
// 臂在底盘上方作业（车载盘取料 lower=65.34mm）时伸缩再远也撞不到底盘。
#define ARM_SAFE_ENVELOPE_MIN_DEPTH_MM 72.0f

// ── 扫描初始入口姿态（实机示教，编码器计数）────────────────────────
// 扫描直接从该位姿开始（转臂入口角 + 升降下降深度 + 伸缩收回读数），不先下探。
#define ARM_SCAN_ENTRY_PSI_DEG 135.0f
#define ARM_SCAN_ENTRY_LIFT_COUNTS 103584    // 62.52mm 下降深度（实测）
#define ARM_SCAN_ENTRY_RETRACT_COUNTS 34878  // 65.64mm 收回读数（实测）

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

// 逐槽取料位姿（现场示教，桥回读真值）：三槽共用同一运动序列，只差转臂角与伸缩读数。
//   槽1：ψ=41°、伸缩 55592（104.62mm）；槽2：ψ=63°、伸缩 76094（143.21mm）；
//   槽3：未实测，沿用槽1 值（ψ=41°、55592）。
#define ARM_ROT_TURNTABLE_SLOT1_DEG 41.0f
#define ARM_ROT_TURNTABLE_SLOT2_DEG 63.0f
#define ARM_ROT_TURNTABLE_SLOT3_DEG 41.0f
#define ARM_EXTEND_PICK_SLOT1_PULSES 55592
#define ARM_EXTEND_PICK_SLOT2_PULSES 76094
#define ARM_EXTEND_PICK_SLOT3_PULSES 55592

// ── 链式取放（一环：定位 → 取料 → 放料 → 下一环；轨迹连续）────────
// 放料高度偏移（mm，加在该环搜索到的精确深度上）。
#define ARM_CHAIN_PLACE_EXTRA_MM 0.0f
// 放料后抬离量：放料落点=环心平面，爪张开后必须先抬起来再横摆，否则爪指会把
// 刚放好的物料推倒。取 50mm（远高于物料高度）。
#define ARM_CHAIN_LIFT_AFTER_PLACE_MM 50.0f
// 取料前夹爪收窄的开度（与伺服段同一个宏，避免两份口径）。
#define ARM_CHAIN_GRIPPER_APPROACH_DEG SERVO_GRIPPER_APPROACH_DEG
// 夹爪闭合/张开后让机械动作吃住的时间（ms，现场示教节奏）。
#define ARM_CHAIN_GRIP_SETTLE_MS 140
// 环↔槽默认映射（占位：1→1、2→2、3→3）；运行时用 0x3A 覆盖。
#define ARM_CHAIN_SLOT_OF_RING1 1
#define ARM_CHAIN_SLOT_OF_RING2 2
#define ARM_CHAIN_SLOT_OF_RING3 3

// 夹爪闭合后稳定等待（ms）。
#define GRIP_SETTLE_MS 400
// 车载定位→夹取→放置序列的步数上限（含当前 17 步留余量）。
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
#define ARM_SERVO_ACCEL 0                 // ZDT 加速度档：0=直接启动（速度曲线由本层规划）
#define ARM_SERVO_VMAX_MM_S 140.0f        // 单轴线速度上限
#define ARM_SERVO_DECEL_C2 1500000.0f     // 规划减速度（counts/s²）：满速停住 ≈8mm(LIFT)
// 起步最小速度（counts/s），防死区外爬不动。生效值经 rpm 整数化：
// 请求 4000 实兑 3rpm=3277 counts/s（6000→5rpm=5461、8000→7rpm=7646）。
// 爬行段时长 = (死区 + 停止余量) ÷ 实兑 VMIN。
// 实测否决过"抬 VMIN / 收 MARGIN"：整轮倒退 +10.2s（EXT 每步多付 681ms，
// 因为 MARGIN 相对本轴死区太小，触发"进死区→残差超容差→重新给速度"循环）。
#define ARM_SERVO_VMIN_C2 4000
// 到位死区（counts）：|目标−实测| ≤ 此值即判到位。LIFT 0.16mm / EXT 0.49mm。
#define ARM_SERVO_DEAD_COUNTS 260
// 位置回读失联（ms）：闭环每拍依赖 0x36 回读；收不到就无法推进本条动作 ⇒
// 结束本条动作并如实报告（不是锁存，下一条命令照常受理）。
#define ARM_SERVO_FB_TIMEOUT_MS 120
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

// 圆环对齐参考：固定位姿下 50 帧检出框几何中心均值（px），来源
// docs/calibration/arm_ring_center_2026-10-10.json；相机/夹爪装配变化须重标。
#define ARM_VIS_CX_PX      129.65f
#define ARM_VIS_CY_PX      154.53f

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
#define ARM_VIS_MIN_SCORE     25      // 有效环最低置信度（0..100）
#define ARM_VIS_BOX_ASPECT_MAX   1.15f // 完整圆环长宽比上限（半环约 2 被拒）
#define ARM_VIS_BOX_MIN_FRAC     0.90f // 锁高度后两边仍 ≥ 目标尺度的 90%，防小残框
#define ARM_VIS_DZ_V_PX          50.0f // 纵向停准带；纵向残余由结果位姿反算补掉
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
#define ARM_VIS_FINE_D_PULSE_MS    150   // 伸缩脉冲下限（太短电机不动）
#define ARM_VIS_FINE_D_PULSE_MAX_MS 320
#define ARM_VIS_FINE_D_SLACK_MM    0.6f  // 伸缩轴换向空程（实测 0.62mm）
#define ARM_VIS_FINE_D_DAMP        0.7f  // 低位伸缩脉冲阻尼（kd 实测 2.6..3.9px/mm 会跳）
#define ARM_VIS_FINE_V_BIG_PX      3.0f  // 超过它算大残差（必须 > 动作门，否则极限环）
#define ARM_VIS_FINE_D_DAMP_BIG    1.0f  // 大残差阻尼
// 粗修单步的视野位移上限：有界才保证相邻帧检出框可比，不会把"自己摆出的新画面"
// 当成新目标再折回去。
#define ARM_VIS_COARSE_MAX_PX       35.0f
#define ARM_VIS_DESCEND_U_MAX_PX    22.0f // 下降途中允许的偏心（超过才折回粗修）
#define ARM_VIS_COARSE_JUMP_PX      8.0f  // 无对应命令时认为"测量跳变需先确认"的门限
// 相机断流看门狗与恢复：超过它没有新帧就重发抓帧模式；恢复要先停 STANDBY
// 一段时间（700ms 级快速来回实测几乎无效，相机要停一会儿才重新上行）。
#define ARM_VIS_STREAM_WD_MS        700
#define ARM_VIS_STREAM_DWELL_MS    1500
#define ARM_VIS_DESCEND_V_MAX_PX    25.0f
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

// ── 环间几何（环2 搜索弧 / 逐环期望半径）────────────────────────────
// 三环共线等距，环心距 150mm（环外径 95 + 间隙 55）。
#define ARM_RING_PITCH_MM          150.0f
#define ARM_RING_OD_MM             95.0f
// 伸缩读数→真实半径的系统性修正：直接用 d 换算时三环共线残差 10.7mm、
// 间距 147/144；按 d_true = 0.905·d + 5.0 修正后残差 3.65mm、间距 146.7/145.0。
// 只用于"位姿↔平面坐标"换算（链条预测/验收日志），不改变运动控制。
#define ARM_RING_D_SCALE           0.905f
#define ARM_RING_D_OFFSET_MM       5.0f
// 臂长：伸缩读数=0（伸长端）时相机轴心距升降轴的半径（mm，三环等距/共线拟合）。
#define ARM_VIS_R0_MM              282.3f
// 对中的"期望半径带"半宽（mm）：基准是该环期望 R，不是本轮起始读数。
// 约束：入口 R 必须落在环3 带内（B≥19.5）；环3/环2 两带不重叠（B≤25.6）⇒ 取 22。
#define ARM_ALIGN_RADIUS_BAND_MM   22.0f
// 逐环期望平面半径（mm，实测均值）：环3 237.4、环2 186.2，相距 51.2。
// 环1 不在表内：由 P1=2·P2−P3 递推。只用于"选哪个环"，不改变运动标定。
#define ARM_RING3_EXPECT_R_MM      237.4f
#define ARM_RING2_EXPECT_R_MM      186.2f
// 环3 与 环2 的平面半径差（mm，场地几何量）：环2 期望半径改为"本环实测环3 − 本间距"
// 现场推导。绝对值把标定当时的伸缩零点一并写死，零点漂移时会变成"永远差 20mm 的门"。
#define ARM_RING_SPACING_MM        51.2f
// 环2 扫弧：伸缩可达上限取实测缩回极限 117.27mm（收回读数）。
#define ARM_RING2_SWEEP_RETRACT_MAX_MM   117.27f
// 环列方向先验：环2 只会在环3 的同一侧。+1 = 环2 在环3 的 ψ 增大侧。
#define ARM_RING2_ARC_SIDE               1.0f

// ── 原料区电动转盘：停窗判定判据（getring/raw_turn_wait，纯逻辑）─────────
// 命题依据（docs/2027年…命题.pdf 表 2 与 4.1 初赛原文）：
//   「转盘匀速的转动速度 6-10 秒/圈，**每转停留次数和时间以现场为准**」
// ⇒ 只能按"看到它不动了"判断，禁止任何"等固定时长就认为停了"的判据。
// 判据通道：物料相对**盘心**的极角（对车体微动免疫）；盘心不可得时退化为物料像素位移。
// ⚠ 以下全部为**未实机**初值：须按实机帧率与转盘实际停窗实测后修正，并在本段写来源日期。
#define ARM_RAW_TURN_SAMPLE_MIN_MS   120U    // 参与判据的最小采样间隔（ms）；更密的帧不参与判据
#define ARM_RAW_TURN_MOVING_DEG      2.0f    // 两次采样极角差 > 此值 ⇒ 判"在转"（deg）
#define ARM_RAW_TURN_STILL_DEG       0.35f   // 两次采样极角差 ≤ 此值 ⇒ 记为"静止样本"（deg）
#define ARM_RAW_TURN_STILL_SAMPLES   3U      // 连续静止样本数 ⇒ 判停稳（× 采样间隔 = 最短确认时长）
#define ARM_RAW_TURN_MOVING_SAMPLES  2U      // 连续"在转"样本数 ⇒ 确认已开始转
#define ARM_RAW_TURN_MISS_MAX        4U      // 允许的连续无观测次数（只影响"未知"上报，不是失败门）
#define ARM_RAW_TURN_STILL_PX        2.0f    // 退化通道（仅物料像素）的静止门，单位 **px**
// 下爪前要求"已连续停稳"的最短时长（ms）：必须覆盖从判停到夹爪真正咬合的一段机械时间，
// 否则停窗边缘下爪会追着转盘跑。用**时间**而非样本数——命题"停留时间以现场为准"，
// 样本数会随帧率漂移，时间才对齐物理事实。⚠ 未实机：须按实测停窗与动作耗时重定。
#define ARM_RAW_TURN_GRAB_SETTLE_MS  1500U

// ── 原料区电动转盘：取料动作位姿（**全部未标定**，标定前不得启用动作）─────────
// 用途：0x20 action=9 从场上转盘取料、action=10 把料放到车载物料盘槽位。
// 这些位姿与环作业完全不是一套（见 docs/原料区取料与环取放口径分界.md）：
//   · 目标面是转盘面（命题给"总高度 80-100mm"是**区间**，实机必须实测）；
//   · 环作业的 144.81mm 地面接触深、环半径带 186~237mm 在这里一律不适用。
//
// ⚠ 标定前状态：以下一律写成 ARM_RAW_*_UNCALIBRATED 哨兵值。
//   理由（规范 §一.5 / §八）：没有实测来源的数值不许冒充标定值。哨兵值一旦被动作模板
//   读到，编译期 static_assert 直接拦住（见 task.cpp），不可能带着猜的数上电乱动。
// 总开关：0 = 动作 9/10 一律拒绝启动（默认；参数未标定时的安全状态）。
// 置 1 前必须先把下面所有 ARM_RAW_* 换成实测值并写明来源日期，否则编译期断言报错。
#define ARM_RAW_PICK_ENABLE         0

#define ARM_RAW_POSE_UNCALIBRATED   (-1000000)
#define ARM_RAW_LIFT_PICK_PULSES      ARM_RAW_POSE_UNCALIBRATED  // 转盘面上抓取时的下降深度
#define ARM_RAW_EXTEND_PICK_PULSES    ARM_RAW_POSE_UNCALIBRATED  // 抓取时的伸缩收回读数
#define ARM_RAW_ROT_PICK_DEG          ((float)ARM_RAW_POSE_UNCALIBRATED) // 抓取转臂命令角
// 放到车载物料盘槽位：抬升到持料高度后转到槽位角、伸到位、降下、松爪。
#define ARM_RAW_LIFT_PLACE_PULSES     ARM_RAW_POSE_UNCALIBRATED  // 放料下降深度
#define ARM_RAW_EXTEND_PLACE_PULSES   ARM_RAW_POSE_UNCALIBRATED  // 放料伸缩读数
#define ARM_RAW_ROT_PLACE_DEG         ((float)ARM_RAW_POSE_UNCALIBRATED) // 放料转臂命令角
// 转盘上方安全深度：转臂扫过时夹爪必须在盘面之上（不打到盘沿与相邻物料）。
// 与环作业的 ARM_LIFT_TURNTABLE_SAFE_MM=45mm 不是同一件事（那个是"车载料盘上方"），
// 转盘面离地更高，安全深度必须按转盘实测高度重定 ⇒ 同样未标定。
#define ARM_RAW_LIFT_SAFE_PULSES      ARM_RAW_POSE_UNCALIBRATED  // 转盘上方安全深度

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
