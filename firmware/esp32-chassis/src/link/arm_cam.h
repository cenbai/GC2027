#ifndef LINK_ARM_CAM_H
#define LINK_ARM_CAM_H

#include <stdbool.h>
#include <stdint.h>

#include "arm_link.h"   // 抓帧模式枚举 arm_cap_mode_t 归链路层

#ifdef __cplusplus
extern "C" {
#endif

// ── 臂端相机消息层：arm_link（成帧/CRC）之上的 VISION_RESULT 消费与模式控制 ──
// 协议：docs/机械臂模块设计.md §7.2（消息全集）/ §7.3（VISION_RESULT）/ §7.8（按需接入）。
// 本模块只做"收下来 + 判能不能用"，不做任何运动；闭环消费方是 manip/arm（后续阶段）。

// 单帧最多项数：每项 20 字节（w/h 为 u16），6 项 + 2 字节头 = 122B，len u8 上限 254B 有余量
#define ARM_CAM_MAX_ITEMS   6
#define ARM_CAM_ITEM_LEN    20   // 每项 20B：w/h 为 u16（u8 会压缩>255 的框，丢掉"太近"这一事实）

// VISION_RESULT body 布局（帧长 = 13 + 2 + n*18 [+4]）
//   [0]     n_items   u8
//   [1]     flags     u8   bit0 = 末尾带 arm_pose_echo(4B)
//   [2..]   items[n]  × 18
//   末尾    [lift_div16 u16][extend_div16 u16]  （仅 flags.bit0=1）
#define ARM_CAM_BODY_F_POSE_ECHO  0x01
#define ARM_CAM_BODY_F_CENTER_Q4  0x02 // 中心字段以1/16像素编码，解码为浮点；无标志的旧帧仍为整数像素

// item.flags 位（§7.3）
#define ARM_CAM_IF_VALID        0x01   // bit0
#define ARM_CAM_IF_RING_NO_CLS  0x02   // bit1 ring_no 来自分类器
#define ARM_CAM_IF_IS_BALL      0x04   // bit2 该项是物料球不是环
#define ARM_CAM_IF_BOX_AT_EDGE  0x08   // bit3 8px近边预警；结合边距/形状判截断，不单独拒绝验收
#define ARM_CAM_IF_EDGE_LEFT    0x10
#define ARM_CAM_IF_EDGE_RIGHT   0x20
#define ARM_CAM_IF_EDGE_TOP     0x40
#define ARM_CAM_IF_EDGE_BOTTOM  0x80
#define ARM_CAM_IF_EDGE_MASK    0xF0   // 触边方向掩码（相机侧把方向编码在 bit4..7；bit3 是近边预警，不属于方向）

typedef struct {
    int16_t dx_0p1mm;   // 臂系 x 偏差（0.1mm）
    int16_t dy_0p1mm;   // 臂系 y 偏差（0.1mm）
    int16_t x_0p1mm;    // 目标臂系绝对位置（0.1mm）
    int16_t y_0p1mm;
    float cu_px;        // 解码后的像素环心，保留Q4精度，不来自整数显示框
    float cv_px;
    uint16_t w_px;      // 外接框宽（原样像素，u16）
    uint16_t h_px;
    uint8_t score_pct;  // 0..100
    uint8_t target_slot;// 物料=任务码颜色ID 1..6；未知=0（环项恒0）
    uint8_t ring_no;    // 读出数字 1..3，读不出=0
    uint8_t flags;      // ARM_CAM_IF_*
} arm_cam_item_t;

typedef struct {
    uint32_t rx_frames;      // 链路层 CRC 通过的帧总数
    uint32_t not_structured; // 非结构化（文本）帧
    uint32_t unknown_type;
    uint32_t bad_len;        // 结构化但 body_len 与类型不符
    uint32_t hello;
    uint32_t vsync;
    uint32_t vision;         // VISION_RESULT 帧数
    uint32_t vision_items;   // 累计项数
    uint32_t event;
    uint32_t err;
    uint32_t log;
    uint32_t ack;            // 相机回执（ARM_MSG_ACK）帧数：body[0]=被确认的 cmd
    uint32_t palette_ack_ms; // 最近一次"EXPECTED_PALETTE 回执"的到达时刻（0=从未）
    uint8_t  palette_ack[3]; // 该回执回显的三色（相机说它实际记下了什么）
    uint32_t color_ack_ms;   // 最近一次"EXPECTED_COLOR 回执"的到达时刻（0=从未）
    uint8_t  color_ack;      // 该回执回显的目标色（0=任意）
    uint32_t last_vision_ms; // 最近一帧 VISION_RESULT 时刻（0=从未）
    uint32_t last_hello_ms;
    uint32_t pose_echo_bad;  // 位姿回显与本地不符的次数（消费方判定，见 §7.4）
    uint32_t stale_drop;     // 消费时丢弃的过期积压帧数（只取最新帧，见 arm_cam_pop）
    uint16_t last_seq;
    uint8_t  n_items;        // 最近一帧的项数
    uint8_t  last_cap_mode;  // 最近一次下发的抓帧模式（0/1/2）
    arm_cam_item_t items[ARM_CAM_MAX_ITEMS];
} arm_cam_stats_t;

// 注册链路回调 + 复位统计。返回 false = 链路未初始化。
bool arm_cam_init(void);

// 周期入口（内部转 arm_link_tick 的统计打印，1Hz 限流）。由主循环调用。
void arm_cam_tick(void);

// 下发 0x05 CMD_CAPTURE_MODE（§7.8 按需接入：默认 STANDBY）。
bool arm_cam_set_capture_mode(uint8_t mode);

// 下发 0x08 CMD_EXPECTED_COLOR：原料任务目标颜色 0=任意/1..6=任务码颜色。
// 相机用该期望色做 LAB 排列配对，VISION_RESULT.target_slot 回填实际颜色 ID。
bool arm_cam_set_expected_color(uint8_t color_id);

// 下发 0x09 CMD_EXPECTED_PALETTE：本批三种任务码颜色（各 1..6，互不相同）。
bool arm_cam_set_expected_palette(const uint8_t colors[3]);

// 回执校验（D7）：相机收到 EXPECTED_PALETTE 后会回 ARM_MSG_ACK 并回显三色。
// 判定 = 回执到达时刻 ≥ since_ms（这次下发之后）**且**回显与下发一致。
// 相机 side 的 palette 在 RAM 里，相机进程重启即丢 ⇒ 回执缺失/不一致就是"丢了"，
// 调用方必须重发并打印，**不许静默退化**成单帧判色（单帧判色会抖：只看到一颗时
// 只能配 palette 里最像的一个，颜色会周期性地自相矛盾）。
bool arm_cam_expected_palette_acked(const uint8_t colors[3], uint32_t since_ms);

// 是否"能用"：链路在 + 近期收到过 VISION_RESULT（§7.7 红线的 fail-safe 入口）。
// ttl_ms=0 时取默认 ARM_CAM_FRAME_TTL_MS。
bool arm_cam_vision_ready(uint32_t ttl_ms);

// 取最近一帧（拷贝）。返回 false = 还没收到过。
bool arm_cam_latest(arm_cam_item_t *out, uint8_t *n_items, uint32_t *age_ms);

// 取最新一帧并出队（实现只消费最新帧，积压旧帧被丢弃；latest 仍供只读快照）。
bool arm_cam_pop(arm_cam_item_t *out, uint8_t *n_items, uint32_t *age_ms, uint32_t *frame_id);
void arm_cam_clear_queue(void);

const arm_cam_stats_t *arm_cam_stats(void);

// 帧龄上限（§7.7「帧过期」判据；初值 200ms，见视觉伺服设计 §八·1）
#ifndef ARM_CAM_FRAME_TTL_MS
#define ARM_CAM_FRAME_TTL_MS 200
#endif

#ifdef __cplusplus
}
#endif

#endif // LINK_ARM_CAM_H
