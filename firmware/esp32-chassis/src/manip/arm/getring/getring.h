#ifndef MANIP_ARM_GETRING_H
#define MANIP_ARM_GETRING_H

// ── getring：把"找到环"组织成一轮定位流程（只定位，不抓取）──────────
// 流程：单轮扫描（scan）→ 把每个候选逐个交给 align 精确对齐 → 交付可执行位姿。
// 一轮无可信结果时重新扫描；临时看不到不是终止条件。
// 与旧"边扫边对中"路径的差别：扫描不再被对中打断，也不在扫描过程中反复回到
// 扫描半径；这样扫描耗时与"有几个环"解耦（旧路径每发现一个环就付一次完整对中）。
//
// getring 不负责闭爪、抬升、放置，也不碰车载物料盘——那些是 task 的职责。
// 交付物是 arm_ring_pose_result_t（可执行绝对位姿），不是像素、不是 bearing。
//
// 结果可**逐个交付**：不要求三个环全部对中完成才返回，task 按需要消费一个走一个；
// 这既缩短等待，也允许"只要一个环"的任务只对那一个。

#include <stdbool.h>
#include <stdint.h>

#include "manip/arm/arm_types.h"
#include "manip/arm/getring/align/align.h"
#include "manip/arm/getring/scan/scan.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint8_t  requested_ring_no;   // 0 = 由扫描结果决定；1..3 = 指定环号
    uint8_t  expected_count;      // 期望定位的环数（供上层进度判断）
    uint8_t  max_align;           // 本轮最多精确对齐几个目标（0 = 不限，按候选数）
    scan_config_t scan;           // 本轮扫描配置（区间/步长/固定位姿）
} getring_request_t;

typedef enum {
    GETRING_IDLE = 0,
    GETRING_SCANNING,        // 扫描进行中（无可信候选时持续恢复扫描）
    GETRING_ALIGNING,        // 逐个精确对齐
    GETRING_RESULT_READY,    // 有结果可取
    GETRING_DONE,            // 本轮结束（所有候选处理完或被上层取完）
    GETRING_FAILED,          // 本轮失败（reason 给出原因）
} getring_state_t;

typedef struct {
    getring_state_t state;
    uint8_t  reason;         // 0=OK 2=被中止 3=轴/运动故障或命令拒绝
    uint8_t  hints_found;    // 扫描收集到的候选数
    uint8_t  poses_verified; // 已交付的精确位姿数
    uint8_t  next_hint;      // 下一个待对齐的候选序号
    uint32_t elapsed_ms;     // 真实耗时（只作统计，不作失败判据）
} getring_status_t;

bool getring_init(void);
void getring_tick(void);

// 构建生产扫描请求；0=任一环，1..3=指定环。构型在实机校验前是候选值。
bool getring_make_pick_request(uint8_t requested_ring_no, getring_request_t *out);
bool getring_start(const getring_request_t *request);
void getring_abort(void);
bool getring_busy(void);
bool getring_get_status(getring_status_t *out);

// 结果查询与取走（取走后该结果不再重复交付）。
// take 成功返回 true 且 out 填好；无结果时返回 false（不是错误）。
bool getring_result_available(void);
bool getring_take_result(arm_ring_pose_result_t *out);

// ── 对单个已获提示直接定位（调试/有可靠粗提示时用）───────────────────
// 语义：不重新扫描，直接把给定的粗观测交给 align，并在完成后交付一个
// 已验证的可执行位姿。适用于"我已知道目标大概在哪，只需要精确定位它"。
// 返回值 = 是否成功受理；结果通过 getring_result_available/take_result 取。
bool getring_locate_hint(const arm_ring_hint_t *hint);

// 是否正在对单个候选定位（与整轮 getring 流程互斥）。
bool getring_locate_busy(void);

#ifdef __cplusplus
}
#endif

#endif
