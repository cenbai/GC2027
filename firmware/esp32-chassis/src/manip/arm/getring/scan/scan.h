#ifndef MANIP_ARM_GETRING_SCAN_H
#define MANIP_ARM_GETRING_SCAN_H

// ── scan：扫描入口姿态 + 一次开环粗定位 ─────────────────────────────────
// 职责：把臂摆到调用方给定的入口姿态；取一帧观测，把"给定框"中心移到画面中心
//       （或按期望半径择优选中一个框再居中）。只动伸缩 + 转臂，不扫掠、不改升降。
// 单位：接口只出现 mm / 度 / px / ms；编码器计数不越过 ctrl 边界。
// 依赖：ctrl.h（唯一运动入口）、link/arm_cam.h（观测）、config/manip.h（参数）。
// 禁止：任何安全限制侵入本模块 —— 轴离线/故障检查、校准门、行程与限幅、几何包络/深度
//       分档、超时/重试/次数门一律归 ctrl/device/exec；本模块也不做半径/环号校验
//       （校验归 align；在 scan 里加否决 = 让搜索失去恢复路径，是坏设计）。

#include <stdbool.h>
#include <stdint.h>

#include "link/arm_cam.h"        // arm_cam_item_t（粗定位入参）
#include "manip/arm/arm_types.h"

#ifdef __cplusplus
extern "C" {
#endif

// 状态字节值 = 0x39 上报布局（定值，不得重排）。
typedef enum {
    SCAN_IDLE = 0,          // 空闲
    SCAN_DONE = 3,          // 已到入口姿态且已完成一次开环粗定位
    SCAN_FAIL = 4,          // 失败/被中止（原因见 reason）
    SCAN_POSITION = 5,      // 正在去入口姿态
} scan_state_t;

// 原因码 = 0x39 reason 字节。当前只产生 OK / MOVE_FAIL / ABORTED；其余为协议码位保留，
// 不得删改数值（否则已有码值整体位移，桥的解码表就错了）。
typedef enum {
    SCAN_R_OK = 0,          // 正常完成
    SCAN_R_BOUNDARY,        // 协议码位保留
    SCAN_R_NOT_CALIBRATED,  // 协议码位保留
    SCAN_R_BUSY,            // 协议码位保留
    SCAN_R_BAD_RANGE,       // 协议码位保留
    SCAN_R_OFFLINE,         // 协议码位保留
    SCAN_R_MOVE_FAIL,       // 入口姿态下发被 ctrl 拒绝
    SCAN_R_ABORTED,         // 被 scan_abort（0x02 STOP / 上层中止）
    SCAN_R_NO_RING          // 该位置连续新帧都没有可信环框 = 无稳定环检出（事实判据，不是计时/配额）
} scan_reason_t;

typedef struct {
    // 入口姿态：转臂命令角 + 升降下降深度 + 伸缩收回读数（绝对目标，一次提交）。
    float    rotate_start_deg;      // 入口转臂命令角（度）
    float    rotate_end_deg;        // 0x38 参数位：本模块不扫掠，不消费
    float    step_deg;              // 0x38 参数位：本模块不扫掠，不消费
    float    lower_mm;              // 入口升降下降深度（mm；增大 = 下降）
    float    retract_mm;            // 入口伸缩收回读数（mm；增大 = 回缩）
    // 选框倾向（相对几何，不是期望半径）：1 = 取观测半径最大的可信框（环列外端 = 环3）；
    // 0 = 取观测半径最小的可信框（外侧环的内侧邻环 = 环2）。算不出半径时退回面积最大。
    // 绝对期望半径会把标定时的伸缩零点写死（零点漂移后变成假门，且属于事后判错重试），
    // 所以这里只表达"内外端倾向"，不表达"期望是多少"。
    uint8_t  select_outer;
} scan_config_t;

// 0x39 上报快照（只读）。psi_lo/psi_hi/step_deg/steps/rings_seen/hints_pending 是
// 0x39 帧内的字段位：本模块不扫掠、不产观测 ⇒ 恒为固定值，保留仅为不改变上报布局。
typedef struct {
    uint8_t  state;         // scan_state_t
    uint8_t  reason;        // scan_reason_t
    float    psi_cmd;       // 入口/最近一次转臂命令角（度）
    float    psi_lo, psi_hi;   // 0x39 字段位保留（等于 psi_cmd）
    float    step_deg;         // 0x39 字段位保留（恒 0）
    uint8_t  steps;         // 0x39 字段位保留（恒 0）
    uint8_t  rings_seen;    // 0x39 字段位保留（恒 0）
    uint8_t  hints_pending; // 0x39 字段位保留（恒 0）
    int32_t  z_counts, d_counts;   // 只读遥测：升降/伸缩编码器计数（非公共位姿口径）
    uint32_t elapsed_ms;
} scan_status_t;

bool scan_init(void);
// 非阻塞状态机推进（内部 20ms 自节流）：去入口姿态 → 静置 → 取一帧 → 一次开环居中 → 完成。
void scan_tick(void);

// 非阻塞启动：false = 参数非法 / 已在运行 / ctrl 忙或拒绝入口姿态。
bool scan_begin(const scan_config_t *config);
// 中止：停轴（ctrl_stop），状态置 SCAN_FAIL/ABORTED。
void scan_abort(void);
bool scan_busy(void);
// 暂存区适配：1 = 没有环类候选时允许物料框参与扫描选目标。
void scan_allow_material(bool on);
// 1 = 只认物料框（暂存区码垛批次）：环类检出框一律不参与选框。
void scan_allow_material_only(bool on);
bool scan_get_status(scan_status_t *out);

// 观测队列接口保留为空骨架：设计 §5.5 规定 scan 只做入口姿态 + 一次开环粗定位，
// 观测/多目标跟踪策略尚未接入。恒 false 是刻意行为（getring 已按"取一帧选框"工作），
// 新观测策略接入时在此实现；不要因为"恒 false"就当死代码删除。
bool scan_pop_hint(arm_ring_hint_t *out);

// 一次开环居中（非阻塞）：把给定框中心移到画面中心，只动伸缩 + 转臂。
// getring 的扫弧在站点看到环2 时先调它把环2 拉进画面中心，再交给 align 精修。
// 不做半径/环号校验（校验归 align）；目标先夹到机构行程内再下发，避免命令被拒后停在旧位。
void scan_center_box(const arm_cam_item_t *box);

#ifdef __cplusplus
}
#endif

#endif
