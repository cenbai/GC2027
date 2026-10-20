#ifndef CAN_H
#define CAN_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// ── CAN 总线驱动（TWAI） ────────────────────────────────────
// 职责：初始化、单帧发送、单帧接收与回调；不包含设备或协议知识。
typedef void (*can_rx_cb_t)(uint32_t can_id, const uint8_t *data, uint8_t len,
                            bool extended);

// ── RX 事件队列 ────────────────────────────────────────────
// CAN RX 任务只把收到的帧放进定长环；寄存器/状态更新、日志、回发统一由 loop 的
// can_rx_drain() 按到达顺序执行——odom/臂跟踪等共享状态只有 loop 一个写者，prio10
// 的 RX 任务不再抢 loop 的 CPU。环满丢最旧（旧反馈无意义、新帧才是最新状态）并计数。
typedef struct {
    uint32_t can_id;
    uint8_t  data[8];
    uint8_t  len;          // 0..8
    bool     extended;
} can_rx_evt_t;

// 在调用者任务上下文派发已缓存的 RX 帧（按到达顺序，单次派发有上限）。
// 返回本次派发帧数；未注册回调时返回 0。
//
// ⚠ 调用契约：只允许在 loop 线程内**顺序**调用（不可并发、不可在回调内重入）；
// 当前调用点：loop 顶部、setup 末尾、以及阻塞等应答时的 zdt_pump_rx()。任何
// "发请求后阻塞等应答"的循环都必须周期调用，否则应答永远进不来（等的是自己
// 没派发的环）——例如遥测等待（0x43）与位置回读（0x36）。正常每拍只取几帧。
// 时间戳口径：下游的 received_ms/反馈龄期在**派发时**打点；pump 保持环浅时偏差
// ≤1 拍，只有 loop 长阻塞且未 pump 时积压才会让旧帧"看起来新鲜"。
uint32_t can_rx_drain(void);

// RX 事件环累计丢弃的最旧帧数（诊断用；volatile 32 位对齐读，不取锁）。
uint32_t can_rx_drop_count(void);

bool can_init(int tx_pin, int rx_pin, int baud_kbps);

// 返回 true 仅表示帧已进入 TWAI 发送队列。
bool can_send(uint32_t can_id, const uint8_t *data, uint8_t len, bool extended);

// 回调在 can_rx_drain() 的调用者上下文执行（不再在 CAN RX 任务里直接跑）。
void can_set_rx_callback(can_rx_cb_t cb);
void can_start_rx_task(void);

// 检查 TWAI 总线状态：若处于 BUS-OFF（总线扰动后 ESP-IDF 不会自动
// 恢复），按状态非阻塞initiate_recovery/start，RECOVERING返回false。
bool can_check_and_recover(void);

#ifdef __cplusplus
}
#endif

#endif // CAN_H
