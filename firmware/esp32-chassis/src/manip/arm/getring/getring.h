#ifndef MANIP_ARM_NEXT_GETRING_H
#define MANIP_ARM_NEXT_GETRING_H

// ── getring：把"找到环"组织成一轮定位流程（只定位，不抓取）──────────
// 流程（新设计，见 docs/new/机械臂模块重构设计_arm_next.md §四）：
//     扫描一次（scan）→ 按需要逐个精确对齐（align）→ 交付可执行位姿结果
// 与旧"边扫边对中"路径的差别：扫描不再被对中打断，也不在扫描过程中
// 反复回到扫描半径；这样扫描的耗时与"有几个环"解耦。
//
// getring 不负责闭爪、抬升、放置，也不碰车载物料盘——那些是 task 的职责。
// 交付物是 arm_ring_pose_result_t（可执行绝对位姿），不是像素、不是 bearing。

#include <stdbool.h>
#include <stdint.h>
#include "manip/arm/arm_types.h"
#include "manip/arm/getring/scan/scan.h"
#include "manip/arm/getring/align/align.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint8_t      requested_ring_no;   // 0 = 由扫描结果决定；1..3 = 指定环号
    uint8_t      expected_count;      // 期望定位的环数（供上层进度判断）
    arm_next_scan_config_t scan;      // 本轮扫描配置（区间/步长/固定位姿）
} arm_next_getring_request_t;

typedef enum {
    GETRING_IDLE = 0,
    GETRING_SCANNING,        // 扫描进行中
    GETRING_ALIGNING,        // 逐个精确对齐（当前迁移期未推进到此状态）
    GETRING_RESULT_READY,    // 有结果可取
    GETRING_DONE,            // 本轮结束（结果已交付或被上层取走）
    GETRING_FAILED,          // 本轮失败（reason 给出原因）
} arm_next_getring_state_t;

typedef struct {
    arm_next_getring_state_t state;
    uint8_t  reason;              // 0=OK 1=扫描未发现候选 2=被中止
    uint8_t  hints_found;         // 本轮收集到的粗略目标数
    uint8_t  poses_verified;      // 已完成精确对齐的数量（迁移期恒为 0）
    uint32_t elapsed_ms;          // 真实耗时（只作统计，不作失败判据）
} arm_next_getring_status_t;

bool arm_next_getring_init(void);
void arm_next_getring_tick(void);          // 由 arm 顶层在需要时推进

bool arm_next_getring_start(const arm_next_getring_request_t *request);
void arm_next_getring_abort(void);
bool arm_next_getring_busy(void);
bool arm_next_getring_get_status(arm_next_getring_status_t *out);

// 结果查询与取走。take 成功后该结果不再重复交付。
bool arm_next_getring_result_available(void);
bool arm_next_getring_take_result(arm_ring_pose_result_t *out);

#ifdef __cplusplus
}
#endif

#endif
