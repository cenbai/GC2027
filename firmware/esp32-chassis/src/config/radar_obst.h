#ifndef CONFIG_RADAR_OBST_H
#define CONFIG_RADAR_OBST_H

// ═══════════════════════════════════════════════════════════
// 雷达障碍物识别（场地系聚类 + 近场剔除）参数。
// 换算用 map.cpp 的外参（config/lidar.h），本片只管"哪些点算障碍、怎么并簇"。
//
// 为什么在 ESP32 上做：点云的场地系换算与障碍物坐标属于"地图唯一维护者"
// （map.cpp 红线，AGENTS.md），MaixCAM/web 只读结果，绝不自己推算位置。
// ═══════════════════════════════════════════════════════════
#ifndef RADAR_OBST_EN
#define RADAR_OBST_EN 1
#endif

// ── 近场剔除（实测两段式规则）────────────────────────────────
// 实测依据（2026-10-06，车在启停区2，极化剖面 + 上机 [RO]）：
//   雷达自身窗口/支架回波在 **raw 约 265°~385°**（跨 0°）、距离 100~399mm，
//   它随【雷达】走而不随车头朝向变 —— 关键是它只占一个固定 raw 扇区。
//   按 γ = 车头 + β0 − raw 换算，该扇区落在车体系 157°~277°（**正后方**），
//   与"车体/支架就在雷达后方"相符，是这批回波属于车体/窗口的独立旁证。
// 所以剔除规则 = 「该扇区内且足够近」+「绝对超近硬底」两条，而不是一圈 400mm
// 的盲区圆：后者会把该距离上**别的方向的真障碍**一起误杀（首版实测确实发生：
// 标定靶在 raw≈125°/405mm，被 400mm 圆门砍掉大半点，只剩 3~4 个点）。
#ifndef RADAR_OBST_MIN_MM
#define RADAR_OBST_MIN_MM 250        // 绝对硬底：任何方向 <250mm 一律判为自身/结构
#endif
#ifndef RADAR_OBST_SELF_MAX_MM
#define RADAR_OBST_SELF_MAX_MM 450   // 自身扇区内的剔除距离上限
#endif
#ifndef RADAR_OBST_SELF_RAW_FROM_CDEG
#define RADAR_OBST_SELF_RAW_FROM_CDEG 26500   // 扇区起（0.01°，跨 0° 用 from>to 表示）
#endif
#ifndef RADAR_OBST_SELF_RAW_TO_CDEG
#define RADAR_OBST_SELF_RAW_TO_CDEG 2500      // 扇区止 = 25.00°
#endif
// 超远裁掉：场地对角线 3394mm，再远无意义（场地外物体，见技术债 §9.29）
#ifndef RADAR_OBST_MAX_MM
#define RADAR_OBST_MAX_MM 3500
#endif
// 只保留场地内的点（0..RADAR_OBST_FIELD_MM + 余量）；实测场地外物体存在
#ifndef RADAR_OBST_FIELD_ONLY
#define RADAR_OBST_FIELD_ONLY 1
#endif
#ifndef RADAR_OBST_FIELD_MM
#define RADAR_OBST_FIELD_MM 2400
#endif
// 场地边界余量：实测 200mm 会把场外结构（如 (-122,-137)）也报成障碍，收到 50mm
// —— 只给标定误差留一点裕度，不再把场外物体当障碍报。
#ifndef RADAR_OBST_FIELD_MARGIN_MM
#define RADAR_OBST_FIELD_MARGIN_MM 50
#endif

// ── 跳变聚类 ────────────────────────────────────────────────
// 相邻两点 2D 间距 > max(绝对门限, 比例×距离) 即断簇（距离越远点越稀）
#ifndef RADAR_OBST_JUMP_MM
#define RADAR_OBST_JUMP_MM 80
#endif
#ifndef RADAR_OBST_JUMP_RATIO
#define RADAR_OBST_JUMP_RATIO 0.08f
#endif
// 簇内最少点数（滤掉单点噪）。实测标定靶（约 90mm 见方、距雷达 ~410mm）每圈
// 只回 3~4 个点、偶尔只回 2 个 —— 取 3 会让它在 [RO] 里闪断，故取 2。
#ifndef RADAR_OBST_MIN_PTS
#define RADAR_OBST_MIN_PTS 2
#endif
// 包围盒最大边长：超过判为墙/长结构，不作为避障目标
#ifndef RADAR_OBST_MAX_SIZE_MM
#define RADAR_OBST_MAX_SIZE_MM 1200
#endif
// 多圈确认：连续命中次数达到才上报（抗单圈闪点）。设 1 = 单圈也报，
// 此时网页把它们画成虚线（帧里 flags bit1 标 confirmed=false），便于 bring-up 观察。
#ifndef RADAR_OBST_MIN_HITS
#define RADAR_OBST_MIN_HITS 2
#endif
#ifndef RADAR_OBST_MATCH_MM
#define RADAR_OBST_MATCH_MM 150
#endif
#ifndef RADAR_OBST_MAX_CLUSTERS
#define RADAR_OBST_MAX_CLUSTERS 8
#endif
// 单次上报最多几条（按最近距离优先）；每条约一帧 15B
#ifndef RADAR_OBST_MAX_REPORT
#define RADAR_OBST_MAX_REPORT 4
#endif
// 上报周期（ms）：点云 8.9Hz，200ms 即约每两圈一次，够显示又省链路
#ifndef RADAR_OBST_PERIOD_MS
#define RADAR_OBST_PERIOD_MS 200
#endif

// ── 多圈累积（2026-10-06 加；赛时障碍物不动，静止目标可反复叠加）──────────
// 为什么需要：X3 采样率恒定 ~4050 点/s，单圈 0.66°~1.11°/点，0.7m 处 50mm 的
// 柱子每圈只有 2~4 个点 —— 单圈轮廓"认不出形状"，duty 调参的天花板也只有 3.6 点。
// 目标不动 ⇒ 把多圈回波投到**场地系**栅格上叠加，期望轮廓变密。
//
// ⚠ 2026-10-06 实测结论（60s 静态观察，v1 参数）：
//   **凸目标（圆柱）的累积轮廓【不生长】**：稳定停在 1~2 格（10~20mm）。
//   原因判为结构性：X3 每圈采样角靠零位包对齐、**逐圈基本固定**，同一静止物体
//   每圈都被同样的那几束照到 ⇒ 多圈只是把同一批点写进同样的格，不产生新空间信息。
//   旁证：束间距自适应膨胀（让相邻束连起来）开了以后靶仍是 2 格，说明打到靶上的
//   束只有 1~2 束，不是"两束各落一格"。
//   真收益在**场地上断续回波的结构**：它们单圈时有时无，累积后成形并稳定
//   （实测 (1757,21) 340×40mm n=25 这类）。所以累积保留，但**不要指望它解决
//   "障碍物轮廓太粗"**——那个只能靠换更高采样率的雷达或让车/雷达微动。
//
// 为什么不累积"点"而用栅格：30 圈 × 300 点 = 9000 点，存不下也没必要；栅格把
// 空间量化后天然去重/抗噪，还能直接做连通域聚类。
#ifndef RADAR_OBST_ACC_EN
#define RADAR_OBST_ACC_EN 1
#endif
// 栅格边长（mm）：越小轮廓越细，内存 ~ (SPAN/GRID)² 字节 ×3（值表+访问表+栈）。
//   GRID=50 →  50²=2500 格 ≈ 7.5KB，靶(≈50mm)只占 1~2 格
//   GRID=20 → 125²=15625 格 ≈ 46KB，靶占 2 格（10×20mm）—— 实测两者都不生长，
//             取 20mm 是为了别的目标/结构有更细的轮廓（代价 RAM 33.4%）
#ifndef RADAR_OBST_GRID_MM
#define RADAR_OBST_GRID_MM 20
#endif
// 覆盖范围：场地 0..2400（+余量），原点在 (0,0) 网格对齐
#ifndef RADAR_OBST_GRID_SPAN_MM
#define RADAR_OBST_GRID_SPAN_MM 2500
#endif
// 每次命中累加值（u8，封顶 ACC_MAX）
#ifndef RADAR_OBST_ACC_HIT
#define RADAR_OBST_ACC_HIT 6
#endif
#ifndef RADAR_OBST_ACC_MAX
#define RADAR_OBST_ACC_MAX 255
#endif
// 衰减：每 RADAR_OBST_ACC_DECAY_EVERY 个处理帧对所有格减 1（下界 0）。
// 时间常数推导：帧率 5Hz（RADAR_OBST_PERIOD_MS=200）；格每次命中 +ACC_HIT(6)、
// 每 E 帧 -1 ⇒ 判定"该格还能活下来"的条件是 6/k ≥ 1/E（k=该格平均多少帧被命中一次）
// ⇒ k ≤ 6E 帧。E=8 ⇒ k≤48 帧 ≈ 9.6s：**每 10s 内至少被看到一次的格保留**。
// E=1 时只有 1.2s（首版实测：靶恒为 1~2 格、看不出"多圈累积"的价值）。
#ifndef RADAR_OBST_ACC_DECAY_EVERY
#define RADAR_OBST_ACC_DECAY_EVERY 8
#endif
// 车在动时改用"每帧衰减"（时间常数 ~1.2s）：静态长记忆对静止障碍有利，
// 但车一动，旧位置的格必须快速淡出，否则会留下幽灵障碍（对手车/自己刚走过的地方）。
// 阈值 = 每处理帧车位移超过该值即视为"在动"。
#ifndef RADAR_OBST_ACC_MOVE_MM
#define RADAR_OBST_ACC_MOVE_MM 8
#endif
// 报出门限：格值 ≥ 此值才参与聚类（滤掉只擦过一次的噪声）。
// 取 2：远场结构命中稀疏（不是每格每圈都命中），门限再高会把断续结构滤没。
#ifndef RADAR_OBST_ACC_MIN
#define RADAR_OBST_ACC_MIN 2
#endif
// X3 束间距 = 距离 × 角分辨率（10% duty 时 0.66°≈0.0115 rad ⇒ 0.9m 处 10mm、
// 2.2m 处 25mm）。当束间距 > 栅格时，相邻两束落进不同格 ⇒ 累积叠不起来、
// 簇碎成一个个孤格（2026-10-06 实测：远场 2.2m 的簇在 340×40mm 与 10×10mm 间跳）。
// 对策：束间距超栅格时把点"膨胀"投到 3×3 邻域，让相邻束连起来。
#ifndef RADAR_OBST_ANG_STEP_CDEG
#define RADAR_OBST_ANG_STEP_CDEG 66      // 0.66°（10% duty 实测角分辨率，0.01°）
#endif
// 累积域上报的框比单圈大，尺寸上限放宽（墙仍由 MAX_SIZE 挡）
#ifndef RADAR_OBST_ACC_MAX_SIZE_MM
#define RADAR_OBST_ACC_MAX_SIZE_MM 2000
#endif
// 标定/搬车后场地系基准变了：累积栅格必须清零（清零圈数）
#ifndef RADAR_OBST_ACC_CLEAR_MS
#define RADAR_OBST_ACC_CLEAR_MS 300
#endif

#endif // CONFIG_RADAR_OBST_H
