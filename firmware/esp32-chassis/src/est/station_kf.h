#ifndef EST_STATION_KF_H
#define EST_STATION_KF_H

// ── 站点环心像素误差滤波器（KF 框架的第一个子类）──────────────────────────
// 状态 x=[du,dv]：环心相对参考点 (u0,v0) 的像素偏差（px）。
// 量测 z=[cu,cv]：臂端相机 VISION_RESULT 的环心像素；H=I，量测参考偏移=u0/v0。
// 过程模型：随机游走（F=I，P += Q*dt）——环心在站内近似静止，像素抖动是主要误差源。
// 状态为什么存"相对参考的偏差"而不是绝对像素：后续闭环控制的是偏差量，参考点又
// 必须能免烧录改（换站/相机安装后重标），绝对像素会把参考点焊死在代码里。
//
// 运行时参数（0x15 KF_PARAM 的 param_id，全部只存 RAM，复位回默认）：
//   0=u0(px) 1=v0(px) 2=R_u(px²) 3=R_v(px²) 4=Q(px²/s) 5=reset(写1复位) 6=gate(px)
// Q 按各向同性处理（两轴同值）：环心像素抖动在两个方向近似同分布，只给一个
// 参数是为了少一个现场要调的旋钮；某轴明显更差时再拆成两个 id。

#include "kf.h"

// 参数 id（协议字段；改动必须同批改桥侧映射）
enum {
    STATION_KF_P_U0 = 0,
    STATION_KF_P_V0 = 1,
    STATION_KF_P_R_U = 2,
    STATION_KF_P_R_V = 3,
    STATION_KF_P_Q = 4,
    STATION_KF_P_RESET = 5,
    STATION_KF_P_GATE = 6,
};

// 默认值 = 现场标定值（u0=133/v0=174 为当前相机安装下环心参考像素）
#define STATION_KF_DEFAULT_U0 133.0f
#define STATION_KF_DEFAULT_V0 174.0f
#define STATION_KF_DEFAULT_R 1.0f       // px²
#define STATION_KF_DEFAULT_Q 0.05f      // px²/s
#define STATION_KF_DEFAULT_GATE 200.0f  // px；<=0 关闭门控
// 初始协方差：上电时偏差未知，先给 20px 标准差；首帧量测（R=1）就会把 P 拉到 ~1。
#define STATION_KF_INIT_P 400.0f        // px²

class StationPixelKF : public LinearKalmanFilter {
public:
    StationPixelKF();
    const char *name() const override { return "station_align"; }
    void reset() override;                          // 复位状态/协方差，保留运行时参数
    bool set_param(uint8_t id, float val) override;
    bool get_param(uint8_t id, float *val) const override;
    // 量测入口：由 arm_cam 的 VISION_RESULT 对每个 VALID 且非 IS_BALL 的项调用。
    // 只做 update；时间推进统一由 kf_registry 的 kf_tick 负责（见 kf_registry.cpp）。
    void update_px(float cu, float cv);

private:
    void reset_state();
};

// 全局唯一实例：注册表 kf_find(1)、0x15 调参、[KF] 日志共用同一份状态。
KalmanFilter *station_kf_filter(void);
// 量测入口（自由函数形式供 link 层调用，不必知道实例）
void station_kf_update_px(float cu, float cv);

#endif // EST_STATION_KF_H
