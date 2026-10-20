#ifndef CONFIG_NAV_H
#define CONFIG_NAV_H

// ── IMU 数据新鲜度 ─────────────────────────────────────────
#ifndef IMU_DATA_STALE_MS
#define IMU_DATA_STALE_MS 200  // frame_cnt 不增长超过此时长判掉线（mecanum_tick 打印一次）
#endif

// ── 跑图到位确认（map 导航状态机，见 docs/06-跑图方案.md §4.3）─
#ifndef MAP_NAV_SETTLE_MS
#define MAP_NAV_SETTLE_MS 150  // 四轮全部 REACHED 后再静止确认的时间（等机械/惯性停稳）
#endif
// NAV不按累计耗时判失败；无实际进展与场地边界保护仍生效。
#ifndef NAV_STALL_TIMEOUT_MS
#define NAV_STALL_TIMEOUT_MS 2000  // 停滞检测：位置/航向连续无变化超时即停（堵转/odom失效）
#endif
#ifndef NAV_STALL_MOVE_MM2
#define NAV_STALL_MOVE_MM2 16      // MOVE 停滞判定：位置变化 <4mm 视为无变化（4²）
#endif
#ifndef NAV_STALL_YAW_CDEG
#define NAV_STALL_YAW_CDEG 50      // TURN 停滞判定：航向变化 <0.5° 视为无变化（0.01°）
#endif

// ── 导航速度闭环（MOVE_TO/TURN_TO 执行内核，参考 hh169874 轮速PID+位置环）──
// 位置模式（ZDT 闭环步进）无中途航向修正能力，直线偏航只能靠"每段对正"或
// 速度闭环。本组参数控制速度模式执行：位置环（距离→速度）+ 航向环（yaw→ω）。
// 全部需实机标定（docs/06 §七 误差表）。
#ifndef NAV_CTRL_PERIOD_MS
#define NAV_CTRL_PERIOD_MS 50      // 导航控制周期（IMU 25Hz 上报，取 20Hz 控制）
#endif
#ifndef NAV_POS_KP
#define NAV_POS_KP 1.2f             // 位置环比例：速度 = KP × 距离误差（mm/s per mm）
                                    // 【2026-09-30 实测：2.0 在 600mm 腿触发看门狗
                                    // （ZDT 缓加速爬坡慢，平均速度上不来），退回 1.2】
#endif
#ifndef NAV_POS_DEAD_MM
#define NAV_POS_DEAD_MM 5           // 到位死区（mm）：误差进入后停车确认（定量精度核心，实机标定）
#endif
#ifndef NAV_MAX_SPEED_MM_S
#define NAV_MAX_SPEED_MM_S 1800     // 移动速度上限（mm/s）【2026-09-30 提速后实测 2400 过冲出地图，收敛到 1800】
#endif
#ifndef NAV_MIN_SPEED_MM_S
// 近端线性逼近段的最低速度（防 PID 输出过小爬行/失步）。该段速度 = KP_end×
// 距离，在 5mm 死区边界约 20mm/s，会被本条抬到 40mm/s（≈2mm/拍，死区内必被
// 采样触发停车）。
#define NAV_MIN_SPEED_MM_S 40
#endif
#ifndef NAV_END_DIST_MM
// 分段剖面切换距离：远端纯运动学减速（快），近端线性逼近（准）。纯剖面
// v=√(2·a·d) 关于目标对称，越过后对称加速 → 永动振荡（2026-10-01 实测
// reason=2 看门狗误杀 + 残差 40mm）；纯 KP 指数收敛则 600mm 移动 2s 耗在
// <120mm/s 尾巴（一卡一卡）。切换点取剖面速度 √(2·800·60)≈310mm/s。
#define NAV_END_DIST_MM 60
#endif
#ifndef NAV_END_KP
#define NAV_END_KP 4.0f   // 近端线性逼近增益（1/s）：crossing 速度 ≤2mm/拍
#endif
#ifndef NAV_MOVE_DIAG
#define NAV_MOVE_DIAG 0   // MOVE 启动 2s 内 10Hz [MV] 排障行（构建期 -D 开启，常态关）
#endif
#ifndef NAV_LAT_SPEED_CAP_MM_S
// 横向主导移动限速（2026-10-01 蟹移失稳定案）：蟹移速度超过此值时航向保持
// 失稳——[MV] 10Hz 实锤 1000mm/s 蟹移 yaw_err 单调发散到 +25°（滚筒侧滚让渡
// 纵向抓地，ω 通道被控对象改变，KP 环正反馈）；原地转向 vy=0 时同通道完美。
// 比赛构图 = 转向对准行进方向 + 前进（执行策略 B），长距蟹移本不该出现；
// 短距精定位由剖面末段低速覆盖。500 时同现象 ±3° 可收敛（实测），取 500。
#define NAV_LAT_SPEED_CAP_MM_S 500
#endif
#ifndef NAV_LAG_COMP_MM
// 里程计滞后前馈补偿（mm）：0x36 轮询 50ms + CAN 应答 + 运动后积压泄放，
// 实测末端"odom 视图"落后真实位置 ~15-25mm（2026-10-01：触发停车后物理
// 还多滑 25mm）。剖面/近端逼近统一用 dist_eff = max(dist−L, 0)，让命令
// 速度对齐"真实距离"的减速曲线，而不是滞后视图。低估 → 残留部分过冲
// （安全方向）；高估 → 末端稍慢（保守方向）。
#define NAV_LAG_COMP_MM 15.0f
#endif
#ifndef NAV_SLOW_DIST_MM
#define NAV_SLOW_DIST_MM 120        // 减速距离：误差小于此值按比例降速
#endif
#ifndef NAV_DECEL_MM_S2
// 减速剖面减速度（mm/s²，2026-09-30 过冲修复新增）：速度上限 = sqrt(2·a·距离)，
// 与 KP×距离 取小。纯 KP 指数收敛假设速度瞬时跟踪；实测电机减速有斜坡 +
// odom 100ms 滞后（1000mm/s ≈ 100mm），高速接近时命令已小而实际仍快 → 过冲
// （提速后实测冲出地图）。a 的取值 = 电机+地面实测减速能力，迭代标定；
// 仍过冲 → 调大；到位前明显爬行/漂移 → 调小。
#define NAV_DECEL_MM_S2 800.0f
#endif
#ifndef NAV_YAW_KP
#define NAV_YAW_KP 3.0f             // 航向环比例：ω = KP × yaw误差（deg/s per deg）
                                    // 【2026-09-30 提速：1.5→2.5→3.0，转向尾部指数收敛 τ=1/KP】
#endif
#ifndef NAV_YAW_HOLD_CDEG
// 转向停带进带宽（0.01°）【2026-09-30 新增，转向收敛慢根因修复】：
// 电机最低转速 1 RPM = 轮缘 5.24mm/s = 转向 ~1.39°/s，控制环 ω<1.39°/s 的段
// 被钳到最低速 → 车在目标旁以 1.39°/s 转圈停不下来（极限环），到位要等振荡
// 随机进 0.2° 死区（实测 90° 转向 ~5s）。|err|≤本带宽 → 精确停车 + settle 复核
// 同带宽。代价：转向静止误差 ≤0.35°（原 0.2°）——用精度换收敛速度。
#define NAV_YAW_HOLD_CDEG 35        // 0.35°
#endif
#ifndef NAV_YAW_DEAD_CDEG
// 航向到位死区（0.01°）：0.5°(50) 时每次 90° 转向欠转 ~0.65° 停在死区边，
// 每圈累积 2.6°、5 圈 15°（实测跑圈偏航根因，2026-08-16）。
// 收紧到 0.2°(20) 后 8 次 90° 转向欠转均值 0.64° → 0.14°（↓78%），
// 5 圈口字形朝向差 -0.20°（原 15° 级别），位置精度不受影响。
#define NAV_YAW_DEAD_CDEG 20        // 航向到位死区（0.01°，即 0.2°）
#endif
#ifndef NAV_YAW_MAX_DEG_S
#define NAV_YAW_MAX_DEG_S 120       // 转向角速度上限（deg/s）【2026-09-30 提速 3×（原 40），完赛导向】
// 2026-08-16 实测：90°/s 转向时麦轮打滑 ~1.8°/次（编码器 vs 陀螺仪交叉验证），
// 多次转向累积 15°。40°/s 是为减打滑降过的；120°/s 打滑会回升，
// 属用精度换速度的取舍——重标定/回归时若转向残差恶化，先怀疑这里。
#endif
#ifndef NAV_YAW_POS_KP
// 航向环→位置环耦合增益（mm/s per 度航向误差，2026-08-21 走不直修复）：
// 航向误差 ε≠0 时航向环正把车转回目标方向（ω∝ε），旋转中的路径向旋转侧
// 弯曲 → 叠加反向横向修正让全局路径保持直线。
// 【实测结论 2026-08-21】当前置 0（关闭）：1) 稳态收益已被位置环逐轴独立
// 修正覆盖（投影用实时航向，本身就是耦合）；2) 突发扰动时（实测 22° 陀螺
// 尖峰/打滑）ε 骤增会把横向命令放大 +210mm/s 加剧过冲。若实机发现持续性
// 路径弯曲且逐轴修正不足，再从小到大试此系数（正负符号见 map.cpp 注释）。
#define NAV_YAW_POS_KP 0.0f
#endif
#ifndef NAV_POS_AXIS_INDEP
// 位置环结构选择（2026-08-21 A/B 对照）：1=逐轴独立比例（修弓形，
// 但运动轮廓含连续横向修正，待验证是否增加打滑）；0=旧总速按误差比例
// 分配（弓形 ~26mm 但运动轮廓平滑）。当前烧 0 做对照实验（卷尺 1980
// 问题定位），确认后置 1 并复测。
#define NAV_POS_AXIS_INDEP 0
#endif
#ifndef NAV_ARRIVE_SETTLE_MS
#define NAV_ARRIVE_SETTLE_MS 200    // 到位稳定确认时间（位置/航向同时进死区后计时）
#endif

// ── 里程计与状态回报（USB CDC 0xAA 帧）──────────────────────
#ifndef ODOM_PERIOD_MS
#define ODOM_PERIOD_MS 100  // 状态帧发送周期（到桥/上位机）
#endif
#ifndef ODOM_READ_PERIOD_MS
// 编码器 0x36 轮询周期（独立于状态帧）。100ms 时位置反馈滞后 ~100-150ms，
// 末端 240mm/s 下隐藏行程 24-36mm → 冲过目标 ~50mm 再回摆（2026-10-01 实测
// 晃动根因）。50ms 把滞后压到 ~50-80ms，CAN 负载 8→16 帧/100ms 无压力。
#define ODOM_READ_PERIOD_MS 50
#endif
#ifndef ODOM_STATE_EN
#define ODOM_STATE_EN 1  // 状态帧使能（0=关闭，调试时可省 USB 流量）
#endif
#ifndef ODOM_MM_PER_COUNT
#define ODOM_MM_PER_COUNT (3.14159265358979f * MECANUM_WHEEL_DIAMETER_MM / 65536.0f)  // 65536 counts/rev
#endif
// ── 里程计方向标定系数（2026-09-30 清零归 1，待干净重标）──────────
// 编码器读数系统性短报/超报为纯比例误差：物理距离 = 编码器读数 × 系数。
// 纵向（车体系 +X 前后）与横向（车体系 +Y 左右）必须分开标定——麦轮侧向
// 由滚筒滚动实现，等效半径与轮径不同。
// 2026-10-01 双墙缝隙法定案（每轴两腿、各自两端贴墙锚定，起始摆车误差完全
// 抵消；单次贴墙测量会被手摆起点污染 ~2%）：
//   KX：东腿 (2087−98)/2003=0.9701，西腿 (2002−14)/2003=0.9699 → 0.9700
//   KY：北腿 1929/2002=0.9635，南腿 1920/1996=0.9619 → 0.9627
// 换轮子/换地面/换麦轮滚筒后必须重新标定。
#ifndef ODOM_SCALE_KX
#define ODOM_SCALE_KX 0.9790f  // 【2026-10-05 晚单腿卷尺 A/B 定标】
// 2100mm 腿、贴东线起步、终点用"距离+内侧/外侧"无歧义口径，odom 取 ARRIVED 帧 0x09：
//   KX=0.9700（旧值）→ 外侧 44mm（每 2100mm 多走 2.1%）；KX=0.9790（现值）→ 外侧 13/15mm（n=2）；
//   KX=0.9835 → 内侧 23mm；KX=0.9894 → 内侧 19mm。
// 灵敏度 ≈ 8200mm/单位 KX，零过冲 ≈ 0.9807；取 0.9790（残余 +14mm ≈ 0.67%）。
// 未再精调：多腿长回归截距 +35mm 是"到位后残留蠕动"（0xFE 0x98 立即停止不保持），
// 量级大于残余 14mm → 先解决蠕动。闭环看不见该过冲（等长反向腿相消），详见技术债 9.25。
#endif
#ifndef ODOM_SCALE_KY
#define ODOM_SCALE_KY 0.9627f  // 横向系数 = 实测/编码器读数（2026-10-01 双墙法定案）
#endif
// ── 末端逐拍诊断（临时，2026-10-05 排查"快到终点时一次大幅动作"）──────
// 1=MOVE 剩余 400mm 内以 20Hz 打 [NV] 行（约 20 行/腿，rawlog 可容）；0=关。
// 判读：d 出现台阶 ⇒ 反馈跳变；v 上升而 d 未增 ⇒ 命令侧；gap≥80ms ⇒ 主循环被阻塞。
#ifndef NAV_ENDGAME_DIAG
#define NAV_ENDGAME_DIAG 0
#endif
// ── 场地边界保护（2026-10-05 撞墙事故后新增）────────────────────────
// odom 位置越出 [MIN,MAX]（场地 0~2400，各留 100mm 余量）即判反馈失效/假目标：
// 立即停车并上报 reason=2，不再朝假目标追。实测触发场景：CAN ERR_PASSIVE 丢
// 0x36 应答 → 缺轮补均值注入台阶 → 位置信念跑到场外 2900mm → 冲出场地撞墙。
#ifndef NAV_FIELD_MIN_MM
#define NAV_FIELD_MIN_MM (-100)
#endif
#ifndef NAV_FIELD_MAX_MM
#define NAV_FIELD_MAX_MM (2500)
#endif
#ifndef MAP_HEADING_DEG
#define MAP_HEADING_DEG 180  // 启动时车头在场地系（x 右 y 下）的朝向角
// 实机标定（2026-08-15）：本车启动时刻车头恒朝西（暂存区方向，场地系 180°）。
// 此值必须与"上电瞬间的车头朝向"一致，否则地图显示整体镜像（实测显示东=实际西）。
#endif

// ── 启动默认标定（上电自动建立坐标系，docs/06 §2.2 启停区1 发车）──
// 上电后 IMU 稳定（≈2s）且未收到外部 CALIBRATE 时，自动把当前点标定为
// 默认位置（启停区1 中心），配合 MAP_HEADING_DEG 默认发车朝向，无需手动标定。
// 若比赛改从启停区2 发车，改 MAP_DEFAULT_CALIB_Y=2250；外部标定优先（覆盖默认）。
#ifndef MAP_DEFAULT_CALIB_EN
#define MAP_DEFAULT_CALIB_EN 1  // 1=上电自动标定默认位置 0=关闭（保持旧行为：必须外部标定）
#endif
#ifndef MAP_DEFAULT_CALIB_X
#define MAP_DEFAULT_CALIB_X 2250  // 启停区1 中心 x（docs/06 §2.2）
#endif
#ifndef MAP_DEFAULT_CALIB_Y
#define MAP_DEFAULT_CALIB_Y 150   // 启停区1 中心 y
#endif

// ── 路径执行器（nav_path：点位序列 → 时间参数化执行）────────────────
// 桥只发点位；执行序列由 ESP 编译。参数保守起步，实机按打滑/电机能力再调。
#ifndef NAV_PATH_V_MAX_MM_S
#define NAV_PATH_V_MAX_MM_S 600
#endif
#ifndef NAV_PATH_ACC_MM_S2
#define NAV_PATH_ACC_MM_S2 600
#endif
#ifndef NAV_PATH_DEC_MM_S2
#define NAV_PATH_DEC_MM_S2 600
#endif
#ifndef NAV_PATH_A_LAT_MM_S2
#define NAV_PATH_A_LAT_MM_S2 800
#endif
#ifndef NAV_PATH_W_MAX_DEG_S
#define NAV_PATH_W_MAX_DEG_S 120.0f
#endif
#ifndef NAV_PATH_CORNER_R_MM
#define NAV_PATH_CORNER_R_MM 100.0f
#endif
#ifndef NAV_PATH_TURN_THRESH_DEG
#define NAV_PATH_TURN_THRESH_DEG 5.0f
#endif
// 原地转向余量：实测 P 环收尾比 |Δ|/w_max 慢约 0.1~0.3s，不加余量会把后续段截短
#ifndef NAV_PATH_TURN_SETTLE_S
#define NAV_PATH_TURN_SETTLE_S 0.30f
#endif
// 转向 settle 段判定：航向误差超过该带就冻结计划时钟（实测 P 环收尾 0.3~0.5s）
#ifndef NAV_PATH_TURN_HOLD_DEG
#define NAV_PATH_TURN_HOLD_DEG 1.5f
#endif
// 冻结上限：超过则继续推进（仍不判失败，只如实缩短后续段）
#ifndef NAV_PATH_LAG_MAX_S
#define NAV_PATH_LAG_MAX_S 2.0f
#endif

#endif // CONFIG_NAV_H