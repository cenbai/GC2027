#ifndef MANIP_ARM_GETRING_H
#define MANIP_ARM_GETRING_H

// ── getring：定位协调（发现 → 精对齐 → 逐环交付）───────────────────────
// 职责：编排定位策略——入口扫描发现目标环、沿环2 可能出现弧扫掠、环1 几何预测，
//       把 align 交付的"已验证可执行位姿"按定位顺序交给 task/chain。
// 单位：请求/状态只用 mm / 度 / px / ms；像素与方位角→位姿只在 align 换算一次。
// 依赖：ctrl.h（唯一运动入口）、scan.h、align.h、link/arm_cam.h、ring_geom.h。
// 禁止：模块外不得据此重算位姿；本模块不做安全判定，也不设累计时间/次数放弃判据。
//
// 两种交付模式：
//   · 普通（chain_mode=0）：一次流程定位完所需环后交付一个结果（取走即结束）；
//   · 链式（chain_mode=1）：每定位出一环交一个结果并暂停（GETRING_PAUSED），
//     上层取走做完该环取放后调 getring_next() 从当前臂位姿继续下一环。

#include <stdbool.h>
#include <stdint.h>

#include "manip/arm/arm_types.h"
#include "manip/arm/getring/align/align.h"
#include "manip/arm/getring/scan/scan.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    // 请求环号（0=不限，1..3=指定）；链式模式下由定位顺序决定目标环，本字段不参与。
    uint8_t  requested_ring_no;
    // 链式交付模式：1 = 逐环交付（定位顺序 环3→环2→环1），交完暂停等 getring_next()；
    // 0 = 一次流程走完所需环，只在最后交一个结果。
    // 上层（task/chain）每取走一环就要真正去取放，所以链式必须逐环交付。
    uint8_t  chain_mode;
    scan_config_t scan;            // 本轮"发现"窗口配置（入口位姿/步长/期望半径）
} getring_request_t;

// 本模块内部状态（只经 getring_status_t 读出，不进协议帧；值不得重排）。
typedef enum {
    GETRING_IDLE = 0,
    GETRING_SCANNING,        // 入口扫描发现中
    GETRING_ALIGNING,        // 把一条观测交给 align 精对齐
    GETRING_SWEEPING,        // 环3 定位完成后：沿环2 可能出现弧扫掠寻找环2
    GETRING_PRED_MOVE,       // 环1 预测后移动到预测位（到位后起对中）
    GETRING_RESULT_READY,    // 有已验证结果可取
    GETRING_PAUSED,          // 链式：一环已交付，暂停等 getring_next()
    GETRING_DONE,            // 本轮结束
    GETRING_FAILED,          // 真实故障/被中止
} getring_state_t;

typedef struct {
    getring_state_t state;
    uint8_t  reason;         // 0=OK 2=被中止 3=轴/运动故障或命令拒绝
    uint8_t  hints_found;    // 本轮取到的观测数
    uint8_t  poses_verified; // 已交付的精确位姿数
    uint32_t elapsed_ms;     // 真实耗时（只作统计，不作失败判据）
} getring_status_t;

// ── 已定位环表（本轮状态，不跨轮持久化）────────────────────────────────
// 用途：几何递推（P₁ = 2P₂ − P₃）、等距/共线自检、多环交付时按表取用。
// 表项只来自"已通过最终视觉确认"的结果；每轮 start 清空。
#define GETRING_RING_SLOTS 3
typedef struct {
    uint8_t    ring_no;   // 环号 1..3；未知=0
    arm_pose_t pose;      // 已验证可执行位姿（定位完成瞬间的绝对位姿快照）
    bool       verified;  // 已到位并通过最终视觉确认
} getring_ring_t;

uint8_t getring_ring_count(void);                        // 本轮已定位环数（0..GETRING_RING_SLOTS）
bool getring_ring_get(uint8_t idx, getring_ring_t *out); // 只读访问，idx 从 0 起；false=越界/空
// 伸缩收回读数 → 真实平面半径（mm，相对升降轴）。三环定位/几何递推的唯一换算，
// 模块外要环心平面坐标时经 arm 门面来取，不得自己复制这条公式（口径单一来源）。
float getring_ring_radius_mm(float retract_mm);

bool getring_init(void);
void getring_tick(void);   // 非阻塞推进一拍（由 arm 的门面按主循环节拍调用）

// 构造默认发现窗口请求（入口姿态 + 环3 半径择优）；0=任一环，1..3=指定环。
bool getring_make_pick_request(uint8_t requested_ring_no, getring_request_t *out);
// 非阻塞启动：false = 参数非法 / 已在运行 / 扫描或对中在跑 / 启动即被拒。
bool getring_start(const getring_request_t *request);
// 链式模式专用：一环已交付并取走后，接着找下一环（从**当前臂位姿**继续，不回入口姿态）。
//   环3 交付后 → 沿环2 可能出现弧扫掠找环2；
//   环2 交付后 → 由 P1 = 2P2 − P3 预测环1 并移动到预测位后对中；
//   环1 交付后 → false（链已走完）。
// 返回 false = 链已结束或无法继续（上层据此如实上报，不空转）。
bool getring_next(void);
void getring_abort(void);
bool getring_busy(void);
bool getring_get_status(getring_status_t *out);

// 结果查询与取走（取走后同一结果不再重复交付）。
bool getring_result_available(void);
bool getring_take_result(arm_ring_pose_result_t *out);

// 对单个已给观测直接精对齐（"几何预测 → 直接精对齐"接入点）：
// 不重新扫描，直接把该观测交给 align，完成后交付一个已验证位姿。
bool getring_locate_hint(const arm_ring_hint_t *hint);
bool getring_locate_busy(void);

#ifdef __cplusplus
}
#endif

#endif
