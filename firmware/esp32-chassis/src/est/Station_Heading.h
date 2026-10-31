#ifndef EST_STATION_HEADING_H
#define EST_STATION_HEADING_H

#include <stdbool.h>

// ── 站点环线航向测量（纯逻辑；可在主机编译）────────────────────────────
// 输入：环2、环3 在臂系的平面坐标（mm；臂系原点=升降轴、x=转臂命令角 0° 方向）。
// 输出：环线方向角（psi，deg，臂系）与环心距（量测质量），以及相对站点标称朝向的
//       **绝对**航向误差。
// 为什么只要两点：三环共线，方向由相邻两环的连线给出；环1 是 P1=2·P2−P3 的递推点，
//       拿它定线只是给同一方向补一个恒真判据（形式主义，用户 2026-10-31 裁决用两点）。
// 方向口径与参考线角一致：psi = atan2(环2 − 环3)，即"环3→环1"的方位。
// 参考角 = **固化常量** STATION_HEADING_REF_PSI_DEG（车头与环线平行时的臂系线角）：
// 转臂命令角没有机械位置反馈，臂系相对车体的旋转是个安装常数，只能标定一次；
// 标定后每次测量都给绝对航向误差，重锚因此能把物理航向纠回站点标称朝向。

typedef struct {
    float ref_psi_deg;   // 参考线角（初始化 = STATION_HEADING_REF_PSI_DEG，可由 0x17 len==6 改）
} station_heading_t;

// 初始化：装入参考线角常量。
void Station_Heading_Init(station_heading_t *st);

// 标定参考线角（车按站点摆正时测得的 psi）。写 RAM；复位回 STATION_HEADING_REF_PSI_DEG。
void Station_Heading_SetRef(station_heading_t *st, float psi_deg);

// 两点定线：x/y[0]=环2、[1]=环3（mm）。psi = 环2 − 环3 的方位角（度）。
// 返回 false = 两点重合/NaN（点集退化）。
bool Station_Heading_Line2(const float x_mm[2], const float y_mm[2],
                           float *psi_deg, float *pitch_mm);

// 线角 → 航向误差（deg，wrap 到 (-180,180]）：e = SIGN*(参考常量 − 实测 psi)。
// 参考常量在任何情况下都不被本函数改写（不存在"自建立"路径）。
float Station_Heading_Error(station_heading_t *st, float psi_deg);

#endif // EST_STATION_HEADING_H
