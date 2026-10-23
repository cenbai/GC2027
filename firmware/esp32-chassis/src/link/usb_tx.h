#ifndef USB_TX_H
#define USB_TX_H

// ── USB 文本出口兼容层（底盘重写后不再有 core0 单写者队列）────────────
// 背景：arm_next 曾用 core0 的 usbtx 任务做"协议帧+文本统一入队、单写者发送"。
// 底盘重写（chassis_plus）改为**命令任务直接 Serial 写**并删除了该队列；
// 臂模块仍沿用 `LOG.printf/println` 这套出口，故这里只保留一个宏：
//   · 文本日志 → 直接 Serial（与底盘各模块同一口径，全部发生在 loop/命令任务上下文）；
//   · 二进制协议帧 → 由 link/link.cpp 组完整帧后一次性写（不再经队列）。
// 若将来重新引入"非 loop 上下文也要打印"的实时任务，必须整体规划单写者出口，
// 不能只把臂这一路塞回队列——两个写者并发会插断协议帧。
#define LOG Serial

#endif // USB_TX_H
