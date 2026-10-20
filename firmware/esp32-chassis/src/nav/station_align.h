#ifndef NAV_STATION_ALIGN_H
#define NAV_STATION_ALIGN_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// ── 站点精定位闭环（视觉环心 → 底盘位移；0x16 STATION_ALIGN）──────────────
// 场景：到站停稳后、机械臂保持标准观测位姿不动，用臂端相机检出的环心像素误差
//       微调底盘，使环心回到参考像素（est/station_kf 的 u0/v0 ⇒ du=dv=0）。
// 闭环：KF 给 e=(du,dv) → J⁻¹ 得车体系修正(mm) → 按当前航向旋到场地系
//       → nav_move_to → 到位后再测 → 直到剩余修正 ≤ tol（默认 8mm，验收 1cm）。
// 与既有模块的接缝：
//   · 量测：link/arm_cam 把 VISION_RESULT 喂 est/station_kf，本模块只读滤波结果；
//   · 运动：复用 nav 速度闭环，不新增执行链；
//   · 互锁：运行期 station_align_busy() 为真 ⇒ exec 层拒绝其它运动/操纵命令；
//   · 上行：本模块自己按 A5 在动作窗口内开/关臂端相机（窗口外必须 STANDBY）。
// 结果：0x3B 事件帧（app/chassis_events），桥侧落 /status.station_align。

bool station_align_start(void);   // 启动；false = 条件不允许（未标定/车在动/臂域忙/已在跑）
void station_align_abort(void);   // 中止（0x02 STOP 用；不发结果帧）
void station_align_tick(void);    // 主循环入口（map_tick 之后调用）
bool station_align_busy(void);    // 互锁查询
// 0x06 重播种后调用：坐标系重锚 ⇒ 旧的像素残差（KF 状态）作废，清掉。
void station_align_on_calibrate(void);

// 结果码（0x3B 事件帧 code；桥侧 protocol.py 的 RPT_STATION_ALIGN 同批维护）
#define SA_CODE_OK           0   // 已进精度带（剩余修正 ≤ tol，验收 1cm）
#define SA_CODE_NO_PROGRESS  1   // 连续两步没变好（执行器/量测不响应），附最终误差
#define SA_CODE_NO_VISION    2   // 上行无帧 / 帧数不足 / 帧过期
#define SA_CODE_NAV_FAULT    3   // nav 未到目标 / 提交失败
#define SA_CODE_ABORT        4   // 中止（0x02 STOP 时按纪律不发结果帧，保留码位）
#define SA_CODE_BAD_J        5   // J 奇异/退化（参数被改坏）
#define SA_CODE_BAD_TARGET   6   // 入站误差或累计修正超上限（不在这站/环认错）
#define SA_CODE_KF_UNHEALTHY 7   // 滤波器数值不健康
#define SA_CODE_MAX_ITER     8   // 迭代上限（安全界）

// 0x16 op=1 运行时调参（只存 RAM，复位回 config/align.h 的宏）：
//   0..3 = J0..J3（车体系 px/mm）  4 = tol_mm  5 = speed_mm_s
//   6 = max_corr_mm  7 = min_updates  8 = max_iter  9 = 恢复默认
bool station_align_set_param(uint8_t id, float value);

#ifdef __cplusplus
}
#endif
#endif // NAV_STATION_ALIGN_H