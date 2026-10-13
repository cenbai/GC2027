#ifndef MANIP_ARM_SCAN_H
#define MANIP_ARM_SCAN_H

#include <stdbool.h>
#include <stdint.h>

// ── 连续扫描状态机：单向步进 + 逐帧记录剔除 + 三环几何判据 ──────────────
// 设计全文 docs/机械臂连续扫描设计.md。定位：**发现器**，不做任何 u/v 收敛；
// 每步只有“转一步 / 看一眼 / 记一笔”，精度全部交给对中。
//
// 实测依据（2026-10-13，z≈238236、d≈36834，998 帧真实相机帧）：
//   · 单向 ψ220→145 记录剔除后得 3 个不同环；含回程会数成 4 个 ⇒ **方向必须单调**；
//   · 同一命令角重复经过时，同一环回到同一像素位置（205° 两次都是 (76,175)+(287,273)）。
//
// 安全约束（不从视觉推断）：只允许在调用方给定的 [psi_lo, psi_hi] 内单向步进，
// 区间外一律不发转臂命令；任一步轴 failed/离线即保护性停止并如实上报剩余步骤。

typedef enum {
    ARM_SCAN_IDLE = 0,
    ARM_SCAN_STEP,     // 下发一步转臂
    ARM_SCAN_SETTLE,   // 等舵机走完 + 取若干帧
    ARM_SCAN_DONE,     // 三环齐（reason=0）或走到边界（reason=1）
    ARM_SCAN_FAIL,
    // 发现一个环就地交给对中（“一趟走完”）。只在 arm_scan_start_center 下进入：
    // 扫到确认+方位角跨姿态一致的环就停下对中它，锁存位姿后回扫描半径与扫描角续扫。
    ARM_SCAN_CENTER
} arm_scan_state_t;

typedef enum {
    ARM_SCAN_R_OK = 0,
    ARM_SCAN_R_BOUNDARY,        // 扫到区间端点，未凑齐三环
    ARM_SCAN_R_NOT_CALIBRATED,
    ARM_SCAN_R_BUSY,
    ARM_SCAN_R_BAD_RANGE,       // 区间/步长非法
    ARM_SCAN_R_OFFLINE,
    ARM_SCAN_R_MOVE_FAIL,       // 转臂命令被拒/轴故障
    ARM_SCAN_R_ABORTED
} arm_scan_reason_t;

typedef struct {
    uint8_t  state;
    uint8_t  reason;
    float    psi_cmd;      // 当前命令角
    float    psi_lo, psi_hi;
    float    step_deg;
    uint8_t  steps;        // 已走步数
    uint8_t  rings_seen;   // 记录到的不同环数
    uint8_t  rings_ok;     // 通过近似共线等间距判据的环数（0 或 3）
    float    rel_dev;      // 相对对称残差（判据输出）
    float    ring_psi[3];  // 三个环确认时的命令角
    int32_t  z_counts, d_counts;
    uint32_t elapsed_ms;
    // ── “一趟走完”结果（0x39 帧字节数已满，这几个字段只走 arm_scan_status()/日志）──
    uint8_t  n_centered;         // 已就地完成对中的环数
    uint8_t  n_center_rejected;  // 交给对中但没对上的候选数（不是环，继续扫）
    float    centered_psi[3];    // 对中收敛后的转臂命令角
    int32_t  centered_d[3];      // 对中收敛后的伸缩位置
} arm_scan_status_t;

// 启动（非阻塞）。false = 当场拒绝（未校准/轴忙/区间或步长非法）。
// dir>0 表示 psi 递增方向；扫描区间由调用方按已实测安全区间给出。
bool arm_scan_start(float psi_lo, float psi_hi, float step_deg, int8_t dir);

// “一趟走完”：边扫边对中。扫到**方位角跨姿态一致**的环就地 arm_vis_start_at(B, d_scan)，
// 收敛后锁存 (ψ,d) 并回扫描半径/扫描角续扫。
//   d_scan   >0 固定半径；==0 等价 arm_scan_start()（普通扫描，不对中）；
//            <0 **自动半径**（省掉人工入口对中）：命令从任意位姿自启 —— 先把臂摆到
//               入口角/工作高度/示教半径，扫到首个“强观测或跨姿态一致”的环就地保半径
//               对中，用它收敛出的 d 定扫描半径 = d + ARM_SCAN_RADIUS_MARGIN_COUNTS，
//               之后的环都在该半径上对中。
//   seed_psi 入口角已经对过的那个环的方位角（避免重复对中）；<0 表示没有。
bool arm_scan_start_center(float psi_lo, float psi_hi, float step_deg, int8_t dir,
                           int32_t d_scan, float seed_psi);
void arm_scan_abort(void);
void arm_scan_tick(void);          // 由 arm_tick() 调用
bool arm_scan_active(void);
const arm_scan_status_t *arm_scan_status(void);

#endif
