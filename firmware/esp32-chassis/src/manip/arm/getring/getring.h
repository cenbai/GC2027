#ifndef MANIP_ARM_GETRING_H
#define MANIP_ARM_GETRING_H

// ── getring：本站三环位姿获取（到站事务内一次建立）────────────────────────
// 职责：编排"环2 实测 → 环3 实测 → 环1 递推"，把可执行位姿写进环表；环表是
//       0x20 action=7/11（三环放置/回取）与航向量测（0x17/到站离站）的唯一来源。
// 为什么顺序是 2→3→1：
//   · 环2 紧跟 0x16 位置矫正：那一刻臂就在 0x16 的观测构型上（J/参考像素只在该
//     构型成立），环2 就在参考像素附近 ⇒ 就地起对中，最小粗修位移；
//   · 环3 是本站唯一"额外"的一环：入口位姿用累计平均（没有就用环2 + 环心距推），
//     把大部分粗修位移省掉，直接进精修；
//   · 环1 由 P1 = 2·P2 − P3 递推，**不测**（三环共线等距；精度按用户裁决接受）。
// 位姿复用（唯一允许的形式）= **下一次定位的入口**，不替代结果：见 getring_entry_pose。
// 单位：请求/状态只用 mm / 度 / px / ms；像素与方位角→位姿只在 align 换算一次。
// 依赖：ctrl.h（唯一运动入口）、scan.h、align.h、link/arm_cam.h、ring_geom.h。
// 禁止：模块外不得据此重算位姿；不做安全判定；不设累计时间/次数放弃判据；
//       不设"重试配额"——观测类失败按"丢弃观测重新发现"继续，器件故障/STOP 才终止。

#include <stdbool.h>
#include <stdint.h>

#include "manip/arm/arm_types.h"
#include "manip/arm/getring/align/align.h"
#include "manip/arm/getring/scan/scan.h"

#ifdef __cplusplus
extern "C" {
#endif

// ── 本站三环位姿请求 ─────────────────────────────────────────────────────
// 入口位姿 = "上一次定位的入口复用"的落点：调用方给就用调用方的，没给就用累计平均，
// 都没有才退回默认/几何推算。入口只影响粗修起点，精度始终由 align 的最终视觉确认给。
typedef struct {
    // 环2 入口位姿：到站事务给 0x16 观测构型（位置矫正刚完成时臂就在那里）。
    uint8_t       have_ring2_entry;
    scan_config_t ring2_entry;
    // 环3 入口位姿：不给 ⇒ 累计平均；再没有 ⇒ 由环2 实测位姿 + 环心距推。
    uint8_t       have_ring3_entry;
    scan_config_t ring3_entry;
    // 环线方向（臂系，车按站点摆正时"环3→环1"的方位，度）。
    // 只用于由环2 推环3 的入口；非有限值 ⇒ 退化为"沿环2 自身方位推"。
    float         line_ref_psi_deg;
} getring_station_request_t;

// 本模块内部状态（只经 getring_status_t 读出，不进协议帧；值不得重排）。
typedef enum {
    GETRING_IDLE = 0,
    GETRING_SCANNING,        // 正在去入口位姿/取帧/一次开环粗定位
    GETRING_ALIGNING,        // 已把观测交给 align 精对齐
    GETRING_DONE,            // 环表 3/3（环2/环3 实测 + 环1 递推）
    GETRING_FAILED,          // 真实故障/被中止
} getring_state_t;

typedef struct {
    getring_state_t state;
    uint8_t  reason;         // 0=OK 2=被中止 3=轴/运动故障或命令拒绝
    uint8_t  poses_verified; // 已入表环数（0..3）
    uint32_t elapsed_ms;     // 真实耗时（只作统计，不作失败判据）
} getring_status_t;

// ── 环表（本站；到站事务写、chain/航向量测读）────────────────────────────
#define GETRING_RING_SLOTS 3
typedef struct {
    uint8_t    ring_no;   // 物理环号 1..3
    arm_pose_t pose;      // 可执行位姿（定位完成瞬间的绝对位姿快照）
    bool       verified;  // true = 视觉实测；false = 递推值（环1）
} getring_ring_t;

bool getring_init(void);
void getring_tick(void);   // 非阻塞推进一拍（由 arm 门面按主循环节拍调用）

// 启动本站三环位姿获取（非阻塞）。false = 参数非法 / 已在跑 / 轴忙 / 未校准离线。
bool getring_station_start(const getring_station_request_t *req);
bool getring_busy(void);
void getring_abort(void);
bool getring_get_status(getring_status_t *out);

uint8_t getring_ring_count(void);                          // 已入表环数 0..3
bool    getring_ring_get(uint8_t idx, getring_ring_t *out); // 按入表顺序只读（idx 从 0 起）
// 按物理环号读环表：链式动作与航向量测都按环号取，不依赖入表顺序。
bool    getring_ring_by_no(uint8_t ring_no, getring_ring_t *out);

// 伸缩收回读数 → 真实平面半径（mm，相对升降轴）。换算本体在 ring_geom.h；
// 这里只是给模块外的口径出口（不得在别处另抄一份公式）。
float getring_ring_radius_mm(float retract_mm);

// 入口位姿累计平均（**只作下一次定位的入口，不参与结果**）。
// 每次实测成功即更新；仅本次上电内累计（RAM），复位清零。false = 还没有样本。
bool getring_entry_pose(uint8_t ring_no, float *psi_deg, float *d_mm);

#ifdef __cplusplus
}
#endif

#endif // MANIP_ARM_GETRING_H
