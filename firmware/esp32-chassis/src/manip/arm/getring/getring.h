#ifndef MANIP_ARM_GETRING_H
#define MANIP_ARM_GETRING_H

// ── getring：定位协调骨架（发现 → 精对齐 → 交付可执行位姿）──────────────
// 旧策略（全窗口扫描 → 列出所有候选逐个对齐 → 按环号筛选 / 空结果反复扫描）
// 已删除。本模块只保留两个可复用原语，供新策略（几何链式定位）组合：
//   · getring_start()：在请求给定窗口内"发现 → 取第一条观测 → 精对齐 → 交付一个位姿"；
//   · getring_locate_hint()：对一个已给定的观测（可由新策略的几何预测合成）直接精对齐。
// 交付物是 arm_ring_pose_result_t（已验证可执行位姿；像素/bearing→位姿只在 align 发生一次）。
// 新策略接入点：在 getring_tick 的状态机里，把"取第一条观测"替换为
//   "查已定位环表 → 几何预测下一个目标 → 精对齐 → 入表/交付"，并扩展为链式交付。
// 已定位环表（见下）只存本轮结果，用于几何递推、等距共线自检与多环交付；
// 不跨轮次持久化（每轮 start 清空）。

#include <stdbool.h>
#include <stdint.h>

#include "manip/arm/arm_types.h"
#include "manip/arm/getring/align/align.h"
#include "manip/arm/getring/scan/scan.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    // 保留占位：请求环号（0=不限，1..3=指定）。
    uint8_t  requested_ring_no;
    // 链式交付模式：1 = 每定位出一环就交一个结果（环3→环2→环1 的顺序），
    // 交完暂停等上层调 getring_next() 继续找下一环；0 = 一次流程走完三环
    // 只在最后交一个结果（旧的搜索/验收口径）。
    // 上层（task/chain）每取走一环就要真正去取放，所以必须逐环交付。
    uint8_t  chain_mode;
    scan_config_t scan;            // 本轮"发现"窗口配置（区间/步长/固定位姿）
} getring_request_t;

typedef enum {
    GETRING_IDLE = 0,
    GETRING_SCANNING,        // 发现中（无观测时持续恢复扫描）
    GETRING_ALIGNING,        // 把一条观测交给 align 精对齐
    GETRING_SWEEPING,        // 环3 定位完成后：沿环2 可能出现弧扫掠寻找环2
    GETRING_PRED_MOVE,       // 环1 预测后移动到预测位（到位后结束）
    GETRING_RESULT_READY,    // 有已验证结果可取
    GETRING_PAUSED,          // 链式：一环已交付，暂停等 getring_next() 继续
    GETRING_DONE,            // 本轮结束
    GETRING_FAILED,          // 真实故障/中止
} getring_state_t;

typedef struct {
    getring_state_t state;
    uint8_t  reason;         // 0=OK 2=被中止 3=轴/运动故障或命令拒绝
    uint8_t  hints_found;    // 本轮取到的观测数（骨架：0/1）
    uint8_t  poses_verified; // 已交付的精确位姿数（骨架：0/1）
    uint32_t elapsed_ms;     // 真实耗时（只作统计，不作失败判据）
} getring_status_t;

// ── 已定位环表（链式定位的最小状态）─────────────────────────────────
// 一轮定位中记录的精确位姿（按定位先后），用途：
//   · 几何递推：用上一条/上上条预测下一条（P₁ = 2P₂ − P₃）；
//   · 等距共线自检与环号/物理顺序映射；
//   · 多环交付时按表取用。
// 表项只来自"已通过最终视觉确认"的结果；每轮 start 清空，不跨轮次持久化。
#define GETRING_RING_SLOTS 3
typedef struct {
    uint8_t    ring_no;   // 环号 1..3；未知=0
    arm_pose_t pose;      // 已验证可执行位姿（定位完成瞬间的绝对位姿快照）
    bool       verified;  // 已到位并通过最终视觉确认
} getring_ring_t;

uint8_t getring_ring_count(void);                        // 本轮已定位环数（0..GETRING_RING_SLOTS）
bool getring_ring_get(uint8_t idx, getring_ring_t *out); // 只读访问，idx 从 0 起；false=越界/空
// 伸缩读数 → 真实平面半径（mm，相对升降轴）。三环定位/几何递推的唯一换算，
// 模块外要环心平面坐标时经 arm 门面来取，不得自己复制这条公式（口径单一来源）。
float getring_ring_radius_mm(float retract_mm);

bool getring_init(void);
void getring_tick(void);

// 构建默认发现窗口请求；0=任一环，1..3=指定环（当前骨架不参与筛选，见上）。
bool getring_make_pick_request(uint8_t requested_ring_no, getring_request_t *out);
bool getring_start(const getring_request_t *request);
// 链式模式专用：一环已交付并取走后，接着找下一环。
// 语义：从**当前臂位姿**继续（不回入口姿态），按几何链推进：
//   环3 交付后 → 沿环2 可能出现弧扫掠找环2；
//   环2 交付后 → 由 P1 = 2P2 − P3 预测环1 并移动到预测位后对中；
//   环1 交付后 → false（链已走完）。
// 返回 false = 链已结束或无法继续（上层据此如实上报，不空转）。
bool getring_next(void);
void getring_abort(void);
bool getring_busy(void);
bool getring_get_status(getring_status_t *out);

// 结果查询与取走（取走后该结果不再重复交付）。
bool getring_result_available(void);
bool getring_take_result(arm_ring_pose_result_t *out);

// 对单个已给观测直接精对齐（新策略"几何预测 → 直接精对齐"的接入点）。
// 语义：不重新扫描，直接把该观测交给 align，完成后交付一个已验证位姿。
bool getring_locate_hint(const arm_ring_hint_t *hint);
bool getring_locate_busy(void);

#ifdef __cplusplus
}
#endif

#endif
