#ifndef MANIP_ARM_NEXT_GETRING_H
#define MANIP_ARM_NEXT_GETRING_H

#include <stdbool.h>
#include <stdint.h>
#include "manip/arm/arm_types.h"
#include "manip/arm/getring/scan/scan.h"
#include "manip/arm/getring/align/align.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint8_t requested_ring_no;
    uint8_t expected_count;
    arm_next_scan_config_t scan;
} arm_next_getring_request_t;

typedef enum {
    GETRING_IDLE = 0,
    GETRING_SCANNING,
    GETRING_ALIGNING,
    GETRING_RESULT_READY,
    GETRING_DONE,
    GETRING_FAILED,
} arm_next_getring_state_t;

typedef struct {
    arm_next_getring_state_t state;
    uint8_t reason;
    uint8_t hints_found;
    uint8_t poses_verified;
    uint32_t elapsed_ms;
} arm_next_getring_status_t;

bool arm_next_getring_init(void);
void arm_next_getring_tick(void);
bool arm_next_getring_start(const arm_next_getring_request_t *request);
void arm_next_getring_abort(void);
bool arm_next_getring_busy(void);
bool arm_next_getring_get_status(arm_next_getring_status_t *out);
bool arm_next_getring_result_available(void);
bool arm_next_getring_take_result(arm_ring_pose_result_t *out);

#ifdef __cplusplus
}
#endif

#endif