#ifndef CONFIG_LINK_H
#define CONFIG_LINK_H

// ── CAN 帧转发 UART1（备用链路镜像）───────────────────────────
// 默认关闭：每帧应答都转发 UART1 + Serial1.flush() 会在 UART1 无接收者时
// FIFO 满阻塞 can_rx_task，0x36/3A 应答丢失 → odom 永不积分 → 位置环开环
// 冲出（实测 200mm 目标冲出 2m+）。需要 UART1 看 CAN 原始帧时开。
#ifndef UART_CAN_FWD
#define UART_CAN_FWD 0
#endif

#endif // CONFIG_LINK_H
