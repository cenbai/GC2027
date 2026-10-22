#ifndef EST_STATION_ERROR_H
#define EST_STATION_ERROR_H

#include <stdbool.h>
#include <stdint.h>

// ══ 站点点集刚体拟合（0x18 转向误差标定的真值通道）════════════════════
// 三环是场地固定物：车动一次，同一组环在臂系里的坐标就变一次。三点 2D 刚体拟合
//   b = R(φ)·a + t
// 给出这一段的**相对**变换：转角 φ（车体逆时针为正，与 Imu_YawRad 同号）与平移。
// 只用相对量：臂基座相对车体中心的常数偏移在相对变换里自动抵消，无需先标定它。
// 绝对场地位姿不在本模块职责内（那需要未标定的臂轴↔车体轴旋转，本模块不猜）。

typedef struct {
    bool  valid;      // 已建立参考点集
    float x[3];       // 参考点集（臂系平面 mm）
    float y[3];
} station_err_ref_t;

void Station_Error_Init(station_err_ref_t *ref);

// 建立参考点集：三点互异（任两点间距 < 1mm 视为同点，拒绝）。点的顺序不重要。
bool Station_Error_Capture(station_err_ref_t *ref, const float *x, const float *y);

// 量测相对参考的刚体变换。未建参考/点数不足/退化 ⇒ false，输出不写。
//   dpsi_deg：车体逆时针转角（deg，mod 360；与 Imu_YawRad 同号）
//   dx_mm,dy_mm：**车体**在臂系中的位移（点集平移取反：点集移 u ⇒ 车移 −u）
//   rmse_mm：三点拟合残差（拟合质量，不是量测误差）
bool Station_Error_Delta(const station_err_ref_t *ref,
                         const float *x, const float *y,
                         float *dpsi_deg, float *dx_mm, float *dy_mm, float *rmse_mm);

#endif // EST_STATION_ERROR_H
