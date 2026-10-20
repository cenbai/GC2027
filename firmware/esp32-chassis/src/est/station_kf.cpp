#include "station_kf.h"

// ── 站点环心像素误差滤波器实现 ────────────────────────────────────────────
// 参数不另存一份：u0/v0 就是量测参考偏移 z_ref，R/Q 就是内核对角，gate 就是内核
// 门限。set/get_param 直接读写内核矩阵，运行时调参后模型立即生效、回读也一致。

StationPixelKF::StationPixelKF() : LinearKalmanFilter(2, 2) {
    // 模型只在这里配一次：H=I（z=[u,v]，pred=[u0+du, v0+dv]），F=I（随机游走）。
    set_F(0, 0, 1.0f);
    set_F(1, 1, 1.0f);
    set_H(0, 0, 1.0f);
    set_H(1, 1, 1.0f);
    set_R(0, 0, STATION_KF_DEFAULT_R);
    set_R(1, 1, STATION_KF_DEFAULT_R);
    set_Q(0, 0, STATION_KF_DEFAULT_Q);
    set_Q(1, 1, STATION_KF_DEFAULT_Q);
    set_z_ref(0, STATION_KF_DEFAULT_U0);
    set_z_ref(1, STATION_KF_DEFAULT_V0);
    set_gate(STATION_KF_DEFAULT_GATE);
    reset_state();
}

void StationPixelKF::reset_state() {
    reset_core();                              // 清 x/P/新息/统计，模型与参数保持
    set_cov(0, 0, STATION_KF_INIT_P);
    set_cov(1, 1, STATION_KF_INIT_P);
}

void StationPixelKF::reset() { reset_state(); }

bool StationPixelKF::set_param(uint8_t id, float val) {
    if (!kf_detail::finite(val)) return false;  // 桥侧解包错误（NaN/Inf）不污染滤波器
    switch (id) {
    case STATION_KF_P_U0: z_ref_[0] = val; return true;   // 参考点可任意像素坐标
    case STATION_KF_P_V0: z_ref_[1] = val; return true;
    case STATION_KF_P_R_U:
        if (val <= 0.0f) return false;                    // 方差必须 >0，否则 S 不可逆
        R_[0][0] = val;
        return true;
    case STATION_KF_P_R_V:
        if (val <= 0.0f) return false;
        R_[1][1] = val;
        return true;
    case STATION_KF_P_Q:
        if (val < 0.0f) return false;                     // 谱密度非负
        Q_[0][0] = val;
        Q_[1][1] = val;
        return true;
    case STATION_KF_P_RESET:
        // 写 1 复位：只清状态/协方差，不清参数（否则每次复位都要重下整套调参值）
        if (val >= 0.5f) { reset(); return true; }
        return false;
    case STATION_KF_P_GATE:
        if (val < 0.0f) return false;
        gate_ = val;                                      // 0 = 关闭门控
        return true;
    default:
        return false;
    }
}

bool StationPixelKF::get_param(uint8_t id, float *val) const {
    if (val == NULL) return false;
    switch (id) {
    case STATION_KF_P_U0: *val = z_ref_[0]; return true;
    case STATION_KF_P_V0: *val = z_ref_[1]; return true;
    case STATION_KF_P_R_U: *val = R_[0][0]; return true;
    case STATION_KF_P_R_V: *val = R_[1][1]; return true;
    case STATION_KF_P_Q: *val = Q_[0][0]; return true;   // 各向同性：回读任一轴都是同值
    case STATION_KF_P_RESET: *val = 0.0f; return true;   // 复位是动作，没有可读值
    case STATION_KF_P_GATE: *val = gate_; return true;
    default: return false;
    }
}

void StationPixelKF::update_px(float cu, float cv) {
    const float z[2] = {cu, cv};
    update(z);   // 门控/野值/数值健康统一在内核处理
}

// 全局实例：静态构造在 setup() 之前完成（纯 C++，不碰外设），主循环直接可用。
static StationPixelKF s_station;

KalmanFilter *station_kf_filter(void) { return &s_station; }
void station_kf_update_px(float cu, float cv) { s_station.update_px(cu, cv); }
