#ifndef LINK_CRC8_H
#define LINK_CRC8_H

#include <stddef.h>
#include <stdint.h>

// ── CRC-8/ATM：两条链路的唯一实现 ────────────────────────────────────────
// 参数（桥侧 firmware/maixcam-chassis/app/protocol.py 的 crc8() 必须逐位一致）：
//   poly = 0x07, init = 0x00, refin = false, refout = false, xorout = 0x00
//
// 谁在用：
//   · USB 上位机链路（link/link.cpp）：CRC 覆盖「len 字节 + 整个 payload」；
//   · 臂端 UART0 链路（link/arm_link.cpp）：CRC 覆盖「payload」（其 len 不含 CRC）。
//   两条链路的**帧格式不同**（见 link.h / arm_link.h），只共用这一个 CRC 原语：
//   参数写在一处，避免"一条链路改了、另一条没改"的静默不一致。
//
// 为什么需要它（2026-10-28 实测）：桥侧 /status 出现过 (2250,43533)、
// (2250,11144702)、heading −4.5/156.2 这类垃圾值，而 ESP 侧标定值一直是
// (2250,2250,180) —— 0x05 状态帧在串口上被错位/丢字节，旧协议没有任何校验，
// 错帧被当成有效数据。CRC 的作用不是帧同步（那是 0xAA 重入 + 半帧超时的事），
// 而是消灭"静默接受了错数据"。

static inline uint8_t link_crc8_update(uint8_t crc, uint8_t b) {
    crc ^= b;
    for (uint8_t i = 0; i < 8; ++i) {
        crc = (crc & 0x80u) ? (uint8_t)((crc << 1) ^ 0x07u) : (uint8_t)(crc << 1);
    }
    return crc;
}

// 连续字节的 CRC-8/ATM（init=0x00）。data=NULL 或 len=0 时返回 0。
static inline uint8_t link_crc8_calc(const uint8_t *data, uint16_t len) {
    uint8_t crc = 0x00;
    if (data == NULL) return crc;
    for (uint16_t i = 0; i < len; ++i) crc = link_crc8_update(crc, data[i]);
    return crc;
}

#endif // LINK_CRC8_H
