#ifndef MANIP_ARM_NEXT_SCAN_H
#define MANIP_ARM_NEXT_SCAN_H

#include <stdbool.h>
#include <stdint.h>
#include "manip/arm/arm_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float rotate_start_deg;
    float rotate_end_deg;
    float step_deg;
    // 扫描期间固定的机构绝对位置；扫描只改变转臂命令角。
    float lower_mm;
    float retract_mm;
    uint8_t expected_ring_count;
    uint32_t max_hints;
} arm_next_scan_config_t;

typedef enum {
    SCAN_IDLE = 0,
    SCAN_MOVING,
    SCAN_OBSERVING,
    SCAN_DONE,
    SCAN_FAILED,
} arm_next_scan_state_t;

typedef struct {
    arm_next_scan_state_t state;
    uint8_t reason;
    uint8_t hint_count;
    uint8_t confirmed_count;
    float current_rotate_cmd_deg;
    uint32_t steps;
    uint32_t elapsed_ms;
} arm_next_scan_status_t;

bool arm_next_scan_init(void);
void arm_next_scan_tick(void);
bool arm_next_scan_start(const arm_next_scan_config_t *config);
void arm_next_scan_abort(void);
bool arm_next_scan_busy(void);
bool arm_next_scan_get_status(arm_next_scan_status_t *out);
bool arm_next_scan_hint_available(void);
bool arm_next_scan_pop_hint(arm_ring_hint_t *out);

#ifdef __cplusplus
}
#endif

#endif