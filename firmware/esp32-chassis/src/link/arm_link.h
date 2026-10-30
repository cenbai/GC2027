#ifndef LINK_ARM_LINK_H
#define LINK_ARM_LINK_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// ── 臂端 MaixCAM 链路：UART0（GPIO43=TX → 相机RX / GPIO44=RX ← 相机TX）──────
// 设计落点：docs/机械臂模块设计.md §7.3（像素观测；换算只在 ESP32 align）；
// 协议全文：docs/机械臂模块设计.md §7（帧格式 §7.1 / 消息全集 §7.2 / VISION_RESULT §7.3）；
// 引脚登记见 app/pins.h（ARM_CAM_TX_PIN/ARM_CAM_RX_PIN，UART0 原生脚位）。
//
// 与 link/（USB CDC 上位机链路）刻意分离，不复用其层：
//   · link/ 的契约是"USB CDC 单通道，UART1 已让给 IMU，勿再加回 UART 通道"；
//   · 两条链路消费方/容错面不同（USB=底盘决策核，UART0=臂端视觉），分开后
//     任一侧改动不牵动另一侧既有接缝（设计原则 1：不动已验证域）。
//
// 帧格式（§7.1）：
//   0xAA | len(1B) | payload[len] | crc8(1B)
//   payload[0]=0xFE，payload[1]=msg_type（一律 < 0x20）；len 范围 1..127
//   CRC-8/ATM：poly=0x07, init=0x00, refin/refout=false, xorout=0x00
//   覆盖 payload[0..len-1]（含 0xFE；不含 0xAA/len/crc）
//   ⚠ 与 USB 链路（link/link.h）的**帧格式不同**：USB 帧的 len 含 CRC 且 CRC 覆盖
//     len 字节本身；本链路 len 只数 payload、CRC 只覆盖 payload。两条链路互不共用
//     成帧代码，只共用 CRC 原语（link/crc8.h）。
//   帧前允许任意噪声字节（ESP32 ROM 上电日志、相机启动日志），半帧超时复位。
//
// ⚠ CRC 的目标不是帧同步（那是 0xAA 重入 + 半帧超时的活），而是
//   **消灭"静默接受了错数据"**：len 被噪声改一位会让解析器多吞字节、
//   把下一帧 0xAA 当数据吃掉，错误扩散到后续帧；纳入 CRC 后约束在单帧内。

#define ARM_LINK_BAUD             115200
#define ARM_LINK_MAX_PAYLOAD      127   // len 是 1 字节，且 §7.1 规定 1..127
#define ARM_LINK_FRAME_TIMEOUT_MS 50

// ── 消息类型（§7.2；一律 < 0x20，二进制/文本分流靠 payload[1] < 0x20）──────
typedef enum {
    ARM_MSG_HELLO            = 0x01,   // 相机→ESP32 上线握手（要求 ACK）
    ARM_MSG_VERIFY_REQ       = 0x02,   // ESP32→相机 请求一次测量
    ARM_MSG_VISION_RESULT    = 0x03,   // 相机→ESP32 检测结果（主数据）
    ARM_MSG_CMD_ARM_STATE    = 0x04,   // ESP32→相机 告知臂位姿/相位
    ARM_MSG_CMD_CAPTURE_MODE = 0x05,   // ESP32→相机 抓帧模式
    ARM_MSG_VSYNC            = 0x06,   // 相机→ESP32 1Hz 心跳
    ARM_MSG_CMD_DIAG         = 0x07,   // ESP32→相机 诊断
    ARM_MSG_CMD_EXPECTED_COLOR = 0x08, // ESP32→相机 原料目标颜色 0=任意/1..6=任务码颜色
    ARM_MSG_CMD_EXPECTED_PALETTE = 0x09, // ESP32→相机 本批三种任务码颜色
    ARM_MSG_EVENT            = 0x0A,   // 相机→ESP32 离散事件
    ARM_MSG_ERROR            = 0x0E,   // 相机→ESP32 相机侧错误
    ARM_MSG_LOG              = 0x0F,   // 相机→ESP32 诊断文本（仅 bring-up，默认关）
    ARM_MSG_HELLO_ACK        = 0x1E,   // ESP32→相机 对 HELLO 的应答
    ARM_MSG_ACK              = 0x1F,   // ESP32→相机 通用确认
} arm_msg_type_t;

#define ARM_MSG_SRC_ESP32   0
#define ARM_MSG_SRC_CAMERA  1

// 定长头 13 字节：0xFE|type|seq(2)|ts(4)|src|dst|flags(2)|body_len
#define ARM_MSG_HDR_LEN     13
#define ARM_MSG_MAX_BODY    (ARM_LINK_MAX_PAYLOAD - ARM_MSG_HDR_LEN)   // = 114

// 抓帧模式（0x05 CMD_CAPTURE_MODE 的 body[0]），语义见公理 A5 / §7.8
typedef enum {
    ARM_CAP_STANDBY   = 0,   // 不取帧、不检测、不上行（默认）
    ARM_CAP_PERIODIC  = 1,   // 周期上行（本地闭环窗口）
    ARM_CAP_ON_DEMAND = 2,   // 只在收到 0x02 VERIFY_REQ 时回一帧
} arm_cap_mode_t;

typedef struct {
    uint8_t  type;
    uint8_t  src;
    uint8_t  dst;
    uint8_t  body_len;
    uint16_t seq;
    uint16_t flags;
    uint32_t ts_ms;
    const uint8_t *body;   // 指向解析缓冲内部，仅在回调内有效
} arm_msg_t;

// 解析结构化帧：false = 非结构化（文本诊断帧）或长度非法。
// 注意：真值语义判定（src/dst/len 一致性）由消费方 arm_cam 负责，本层只解头。
bool arm_msg_parse(const uint8_t *payload, uint8_t len, arm_msg_t *out);

// ── 成帧层 ────────────────────────────────────────────────────────────
// 完整帧回调：payload（首字节 0xFE）、payload 长度。**已通过 CRC 校验**。
typedef void (*arm_link_frame_cb_t)(const uint8_t *payload, uint8_t len);

typedef struct {
    uint32_t rx_bytes;     // UART0 收到的原始字节
    uint32_t rx_frames;    // CRC 通过的完整帧
    uint32_t rx_drops;     // 帧长非法 / 半帧超时被丢弃
    uint32_t rx_crc_err;   // CRC 校验失败（§7.7 的 rx_crc_err）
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

// CRC-8/ATM（§7.1）。data=NULL 或 len=0 时返回 0（空载荷 CRC 初值）。
uint8_t arm_link_crc8(const uint8_t *data, uint16_t len);

// 0xAA 成帧 + CRC 发送到 UART0（len 上限 ARM_LINK_MAX_PAYLOAD）。
void arm_link_send(const uint8_t *payload, uint8_t len);

// 发结构化消息：自动组 13 字节头（src=ESP32、ts=millis()）+ CRC。
void arm_link_send_msg(uint8_t dst, uint8_t type, uint16_t flags,
                       const uint8_t *body, uint8_t body_len);

// 便捷：发 LOG 文本（结构化 0x0F，body=文本；仅 bring-up/诊断用）。
void arm_link_send_text(const char *text);

const arm_link_stats_t *arm_link_stats(void);

#ifdef __cplusplus
}
#endif

#endif // LINK_ARM_LINK_H
