#ifndef CONFIG_SAFETY_H
#define CONFIG_SAFETY_H

// ── 残留速度防护（2026-09-27 实测事故：A3 丢停止帧 → 该轮永久巡航）────
// ZDT 速度模式会保持最后速度直到收到独立的停止帧，而 can_send 在 TX 超时
// (50ms) 时丢帧不重传 —— 丢一条停止帧就等于该轮一直转，软件却以为已停。
// 三层：L1 电机心跳保护（失联即急停）/ L2 停止帧重试 / L3 空闲编码器自愈。
#ifndef ZDT_HEARTBEAT_MS
#define ZDT_HEARTBEAT_MS 500        // L1：心跳保护时间(ms)，0=关闭（手册 3.8/5.6.25）
#endif
#ifndef ZDT_STOP_RETRY
#define ZDT_STOP_RETRY 3            // L2：停止帧重发次数（最多 3 次）
#endif
#ifndef ZDT_RESIDUAL_COUNT_TH
#define ZDT_RESIDUAL_COUNT_TH 20    // L3：空闲时 100ms 内该轮编码器增量判残留阈值(counts)
#endif
#ifndef ZDT_RESIDUAL_CYCLES
#define ZDT_RESIDUAL_CYCLES 5       // L3：连续 N 个 100ms 周期都在动 → 判残留并补停
#endif
#ifndef ZDT_RESIDUAL_GRACE_MS
#define ZDT_RESIDUAL_GRACE_MS 1000  // L3：停车后宽限时间(ms)，避开正常减速尾段误判
#endif

#endif // CONFIG_SAFETY_H
