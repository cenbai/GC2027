#ifndef LINK_ARM_LINK_H
#define LINK_ARM_LINK_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// ── 臂端 MaixCAM 链路：UART0（GPIO43=TX → 相机RX / GPIO44=RX ← 相机TX）──────
// 设计落点：docs/操纵子系统设计.md §二「臂端 MaixCAM #2：俯视视觉 → 偏差回传」；
// 引脚登记见 app/pins.h（ARM_CAM_TX_PIN/ARM_CAM_RX_PIN，UART0 原生脚位）。
//
// 与 link/（USB CDC 上位机链路）刻意分离，不复用其层：
//   · link/ 的契约是"USB CDC 单通道，UART1 已让给 IMU，勿再加回 UART 通道"；
//   · 两条链路消费方/容错面不同（USB=底盘决策核，UART0=臂端视觉），分开后
//     任一侧改动不牵动另一侧既有接缝（设计原则 1：不动已验证域）。
//
// 成帧与 USB 链路同构：0xAA <len 1B> <payload len B>，payload[0]=0xFE。
// 帧头前允许任意噪声字节（ESP32 ROM 上电日志、相机启动日志），半帧超时复位。
//
// 【当前阶段：链路 bring-up】载荷为 ASCII 文本，不含任何运动语义——只验证
// 收发通断与帧完整性。视觉偏差量的机器可读载荷与上层消费方待机械臂模块
// 设计要求给定后再定。

#define ARM_LINK_BAUD             115200
#define ARM_LINK_MAX_PAYLOAD      128   // 大于 USB 链路 32：文本诊断 + 后续结构化载荷
#define ARM_LINK_FRAME_TIMEOUT_MS 50

// 完整帧回调：payload（首字节 0xFE）、payload 长度。
typedef void (*arm_link_frame_cb_t)(const uint8_t *payload, uint8_t len);

typedef struct {
    uint32_t rx_bytes;     // UART0 收到的原始字节
    uint32_t rx_frames;    // 校验通过的完整帧
    uint32_t rx_drops;     // 帧长非法 / 半帧超时被丢弃
    uint32_t tx_frames;    // 已发往相机的帧
    uint16_t last_rx_len;  // 最近一帧长度
    uint32_t last_rx_ms;   // 最近一帧时刻（0=从未收到）
    bool     inited;
} arm_link_stats_t;

// 初始化 UART0（引脚显式指定，不依赖内核默认脚位）。返回 false = 资源失败。
bool arm_link_init(void);

// 主循环周期入口：排空 UART0 收缓冲 → 喂解析器 → 半帧超时复位。
void arm_link_tick(void);

void arm_link_set_handler(arm_link_frame_cb_t cb);

// 0xAA 成帧发送到 UART0（len 上限 ARM_LINK_MAX_PAYLOAD）。
void arm_link_send(const uint8_t *payload, uint8_t len);

// 便捷：payload = 0xFE + 文本（ASCII/UTF-8，NUL 结尾，超长截断）。
void arm_link_send_text(const char *text);

const arm_link_stats_t *arm_link_stats(void);

#ifdef __cplusplus
}
#endif

#endif // LINK_ARM_LINK_H
