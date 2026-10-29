#ifndef APP_CMD_H
#define APP_CMD_H

#include <stdbool.h>
#include <stdint.h>

#include "link/link.h"   // LINK_MAX_PAYLOAD

// ══ 命令域：唯一命令入口 + 排队 + 流水账（app 层，组合根只注入"怎么执行一条"）════════
// 为什么要有这个模块（2026-10-29 现场事故的教训）：
//   1) 上电后的臂自动校准跑在命令任务里、同步阻塞 25~90s。这段时间**桥发来的命令只排队不执行**，
//      而队列满 16 会静默丢最旧的 ⇒ 表现为"ESP 收不到命令/地图没被锚定"，而且现场完全看不见。
//   2) 更长隐患：任何"一次性动作"被塞进 loop 的空闲分支，都会变成隐藏的阻塞源，出事无从归因。
// 本模块把三件事做成结构：
//   · **所有命令（含内部一次性动作）同一条串行通道** —— 不并发碰运动/臂，顺序确定；
//   · **流水账**：入队记时刻，执行时打 [Q] exec cmd=.. wait=..ms q=..，长等待一眼可见；
//   · **内部动作排队**：启动动作 = 一条排队项（Cmd_PushInternal），不再藏在 idle 分支里。
// 禁止：在本模块里写任何控制逻辑/判据/重试；它只管排队、记账、按序交给注入的执行回调。

#define CMD_QUEUE_DEPTH   16

typedef enum { CMD_SRC_USB = 0, CMD_SRC_INTERNAL = 1 } cmd_src_t;

// 内部动作的私有载荷（不进 USB 协议表）：payload = {0xFE, 0xF0}
#define CMD_INTERNAL_ARM_BOOT  0xF0u

typedef struct {
    uint8_t  len;
    uint8_t  src;                  // cmd_src_t
    uint8_t  data[LINK_MAX_PAYLOAD];
    uint32_t t_enq_ms;             // 入队时刻（millis）
} cmd_item_t;

typedef struct {
    uint32_t rx;                   // 入队成功总数
    uint32_t exec;                 // 执行总数
    uint32_t dropped;              // 队列满被丢的最旧条数
    uint32_t max_wait_ms;          // 入队→执行 的最大等待（阻塞源证据）
    uint32_t last_wait_ms;         // 上一条的等待
    uint8_t  depth;                // 当前排队深度
} cmd_stats_t;

// 注入"执行一条命令"的回调并清空队列（组合根在 setup 里调用一次）。
void Cmd_Init(void (*handler)(const cmd_item_t *cmd));

// 入队（USB RX 任务调用）；false = 入参非法。
bool Cmd_Push(const uint8_t *payload, uint8_t len);

// 内部一次性动作入场（组合根/自身调用）：先延迟 delay_ms 再执行。
// 与 USB 命令同一条串行通道；延迟未到的内部动作不占队首（由 Cmd_Poll 跳过）。
void Cmd_PushInternal(uint8_t internal_code, uint32_t delay_ms);

// 出队并执行一条（命令任务 loop 调用）。返回 true = 本次执行了一条。
bool Cmd_Poll(void);

const cmd_stats_t *Cmd_Stats(void);

#endif // APP_CMD_H
