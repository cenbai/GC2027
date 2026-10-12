#pragma once
#include <stdint.h>
// RX可在控制拍采时后更新；晚1ms不是数十亿ms失联，兼容millis回绕。
static inline uint32_t arm_feedback_age_ms(uint32_t now,uint32_t received_ms) {
    const int32_t delta=(int32_t)(now-received_ms);
    return delta>0 ? (uint32_t)delta : 0;
}
