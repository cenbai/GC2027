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

#endif // CONFIG_RADAR_OBST_H
