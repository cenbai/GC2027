#ifndef USB_TX_H
#define USB_TX_H

// ── USB 文本出口：固件对 USB CDC 打印文本的唯一出口宏 ────────────────
// 契约：
//   · `LOG.printf/println` 直接写 Serial，只在命令任务（loop）上下文调用；
//   · 二进制协议帧由 link/link.cpp 组完整帧后整帧单次写，不排队、不拆帧；
//   · 文本与协议帧共用同一条 USB CDC，任何一次写入都必须是完整帧/整行，
//     不得在两个写者之间交错——这靠"全部发生在 loop 上下文"保证，不靠队列。
#define LOG Serial

#endif // USB_TX_H
