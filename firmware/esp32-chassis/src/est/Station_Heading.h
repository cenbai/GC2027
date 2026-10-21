#ifndef EST_STATION_HEADING_H
#define EST_STATION_HEADING_H

#include <stdbool.h>

// ── 站点三环线航向测量（纯逻辑；可在主机编译）────────────────────────
// 输入：三环在臂系的平面坐标（mm；臂系原点=升降轴、固定于小车），由 arm 门面
//       arm_locate_ring_get() 按定位顺序给出（0=环3 1=环2 2=环1）。
// 输出：环线方向角（deg，臂系）、相邻环心距、共线残差（量测质量），以及相对
//       “车头与环线平行”参考的航向误差。
// 依据：arm 模块三环定位的实机口径（环心距 150mm；修正后共线残差 3.65mm、
//       间距 146.7/145.0，见 config/manip.h 的 ARM_RING_D_* 注释）。
//
// 为什么参考角在首次测量时建立：转臂命令角没有机械位置反馈（arm_types.h），
// 臂系相对车体的旋转是一个未记录的安装常数；首次测量（车已按站位摆正）把它
// 连同初始摆位误差一起吸收为参考，之后只纠“多轮累积”的航向漂移。
typedef struct {
    bool  ref_valid;
    float ref_psi_deg;   // 车头与环线平行时的环线方向角（臂系）
} station_heading_t;

void Station_Heading_Init(station_heading_t *st);

// 三点定线：两端点定方向，中点算共线残差；pitch 为相邻环心距（mm）。
// 返回 false = 三点退化（重合/NaN），调用方如实上报不订正。
bool Station_Heading_Line(const float x_mm[3], const float y_mm[3],
                          float *psi_deg, float *pitch_32_mm, float *pitch_21_mm,
                          float *collinear_mm);

// 线角 → 航向误差（deg，wrap 到 (-180,180]）：
//   首次调用写参考并返回 0；之后 e = H_true − target（符号由 STATION_HEADING_SIGN 定）。
float Station_Heading_Error(station_heading_t *st, float psi_deg);

#endif // EST_STATION_HEADING_H
