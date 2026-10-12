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

bool can_init(int tx_pin, int rx_pin, int baud_kbps);

// 返回 true 仅表示帧已进入 TWAI 发送队列。
bool can_send(uint32_t can_id, const uint8_t *data, uint8_t len, bool extended);

void can_set_rx_callback(can_rx_cb_t cb);
void can_start_rx_task(void);

// 检查 TWAI 总线状态：若处于 BUS-OFF（总线扰动后 ESP-IDF 不会自动
// 恢复），按状态非阻塞initiate_recovery/start，RECOVERING返回false。
bool can_check_and_recover(void);

#ifdef __cplusplus
}
#endif

#endif // CAN_H
