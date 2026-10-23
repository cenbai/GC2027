#ifndef EST_STATION_HEADING_H
#define EST_STATION_HEADING_H

#include <stdbool.h>

// ── 站点三环线航向测量（纯逻辑；可在主机编译）────────────────────────
// 输入：三环在臂系的平面坐标（mm；臂系原点=升降轴、固定于小车），由 arm 门面
//       arm_locate_ring_get() 按定位顺序给出（0=环3 1=环2 2=环1）。
// 输出：环线方向角（psi，deg，臂系）、相邻环心距、共线残差（量测质量），以及相对
//       站点标称朝向的**绝对**航向误差。
// 依据：arm 模块三环定位的实机口径（环心距 150mm；修正后共线残差 3.65mm、
//       间距 146.7/145.0，见 config/manip.h 的 ARM_RING_D_* 注释）。
//
// 参考角 = **固化常量** STATION_HEADING_REF_PSI_DEG（车头与环线平行时的臂系线角）：
// 转臂命令角没有机械位置反馈（arm_types.h），臂系相对车体的旋转是个安装常数，只能标定一次；
// 标定后每次测量都给绝对航向误差，重锚因此能把物理航向纠回站点标称朝向。
// 参考角不存在"测量自建立"路径：报 0 就等于把复位瞬间的朝向当成标称朝向，物理偏移被留存。
typedef struct {
    float ref_psi_deg;   // 参考线角（初始化 = STATION_HEADING_REF_PSI_DEG，可由 0x17 len==6 改）
} station_heading_t;

void Station_Heading_Init(station_heading_t *st);

// 标定参考线角（车按站点摆正时测得的 psi）。写 RAM；复位回 STATION_HEADING_REF_PSI_DEG。
// 只在"车确实摆正"时调用——它是所有后续重锚的绝对航向基准。
void Station_Heading_SetRef(station_heading_t *st, float psi_deg);

// 三点定线：两端点定方向，中点算共线残差；pitch 为相邻环心距（mm）。
// 返回 false = 三点退化（重合/NaN），调用方如实上报不量测。
bool Station_Heading_Line(const float x_mm[3], const float y_mm[3],
                          float *psi_deg, float *pitch_32_mm, float *pitch_21_mm,
                          float *collinear_mm);

// 线角 → 航向误差（deg，wrap 到 (-180,180]）：e = SIGN*(参考常量 − 实测 psi)。
// 参考常量在任何情况下都不被本函数改写（不存在"自建立"路径）。
float Station_Heading_Error(station_heading_t *st, float psi_deg);

#endif // EST_STATION_HEADING_H
