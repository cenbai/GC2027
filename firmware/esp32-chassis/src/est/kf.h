#ifndef EST_KF_H
#define EST_KF_H

// ── 卡尔曼滤波器框架（第一版）：抽象接口 + 可复用线性 KF 内核 ──────────────
// 为什么单独一层：站点像素误差只是第一个估计器，后续航向/里程计融合等也要被同一套
// 注册表与运行时调参协议（0x15 KF_PARAM）驱动。父类只锁"统一接口"，模型与参数
// 含义留在子类，命令层/桥侧不需要认识每个滤波器。
// 维度上界 N<=8、M<=4：定长数组让静态内存与单次耗时上界可见，控制环里不做动态
// 分配；需要更大维度的估计请另立框架，不要悄悄放大这两个宏。
// 纯 C++（不碰 Arduino/millis），主机可用 g++ 直接编译做逻辑回归。
//
// 重入假设：同一个滤波器只在主循环上下文使用（量测入口在 arm_cam 回调，回调由主
// 循环的 arm_link_tick 驱动；kf_tick 也在主循环）。故 update/predict 的临时矩阵放
// 静态区：Arduino loop 任务栈只有 8KB，这里不再占 1KB+ 栈。

#include <math.h>
#include <stdint.h>
#include <string.h>

#define KF_MAX_N 8   // 状态维上界
#define KF_MAX_M 4   // 量测维上界

// 单次 predict 允许的最大 dt：主循环会被同步阻塞（如 0x25 臂校准最长 ~90s），
// 不截断则一次 Q*dt 把协方差冲爆。截断的代价是少计一段过程噪声——宁可偏保守，
// 也不让滤波器进入"过度自信"（P 偏小会把后续真实量测压死）。
#ifndef KF_MAX_PREDICT_DT
#define KF_MAX_PREDICT_DT 5.0f
#endif

class KalmanFilter {
public:
    virtual ~KalmanFilter() {}
    // ── 统一接口：注册表、0x15 调参、[KF] 日志只依赖这些 ──
    virtual const char *name() const = 0;
    virtual void reset() = 0;
    virtual void predict(float dt) = 0;                     // 时间推进（dt 秒）
    virtual bool set_param(uint8_t id, float val) = 0;      // 运行时改参数（仅 RAM）
    virtual bool get_param(uint8_t id, float *val) const = 0;
    virtual uint8_t state_dim() const = 0;
    virtual float state(uint8_t i) const = 0;
    virtual uint8_t meas_dim() const = 0;
    virtual float innovation(uint8_t i) const = 0;          // 最近残差（含被门控拒绝的）
    virtual float cov(uint8_t i, uint8_t j) const = 0;
    virtual uint32_t updates() const = 0;
    virtual bool healthy() const = 0;                       // 数值健康（NaN/奇异等）
};

namespace kf_detail {

// 有限性判定：不用 std::isfinite（Arduino 下名字空间/宏不统一），手写更可控。
static inline bool finite(float v) { return (v == v) && (v > -3.0e38f) && (v < 3.0e38f); }

// m×m 行主元高斯-约当求逆（m<=4）。返回 false = 奇异/近奇异。
static inline bool invert(const float a[KF_MAX_M][KF_MAX_M], uint8_t m,
                          float out[KF_MAX_M][KF_MAX_M]) {
    float aug[KF_MAX_M][2 * KF_MAX_M];
    for (uint8_t i = 0; i < m; ++i) {
        for (uint8_t j = 0; j < m; ++j) {
            aug[i][j] = a[i][j];
            aug[i][m + j] = (i == j) ? 1.0f : 0.0f;
        }
    }
    for (uint8_t col = 0; col < m; ++col) {
        uint8_t piv = col;
        for (uint8_t r = (uint8_t)(col + 1); r < m; ++r)
            if (fabsf(aug[r][col]) > fabsf(aug[piv][col])) piv = r;
        if (fabsf(aug[piv][col]) < 1e-12f) return false;
        if (piv != col) {
            for (uint8_t j = 0; j < 2 * m; ++j) {
                const float t = aug[col][j];
                aug[col][j] = aug[piv][j];
                aug[piv][j] = t;
            }
        }
        const float invp = 1.0f / aug[col][col];
        for (uint8_t j = 0; j < 2 * m; ++j) aug[col][j] *= invp;
        for (uint8_t r = 0; r < m; ++r) {
            if (r == col) continue;
            const float f = aug[r][col];
            if (f == 0.0f) continue;
            for (uint8_t j = 0; j < 2 * m; ++j) aug[r][j] -= f * aug[col][j];
        }
    }
    for (uint8_t i = 0; i < m; ++i)
        for (uint8_t j = 0; j < m; ++j) out[i][j] = aug[i][m + j];
    return true;
}

} // namespace kf_detail

// ── 可复用线性 KF 内核：固定维（N<=8, M<=4）、float、F/Q/H/R/K 更新 ─────
// 子类只负责：配置模型矩阵、参数 id 的语义（set_param/get_param/reset）、
// 把量测送进 update()。x = F x；P = F P Fᵀ + Q dt；量测 z = H x + z_ref + 噪声。
// Q 按连续谱密度矩阵理解（单位如 px²/s），离散化即 Q*dt；F=I 时退化为随机游走
// P += Q*dt，正是站点像素滤波器的过程模型。
class LinearKalmanFilter : public KalmanFilter {
public:
    // 与模型无关的统一接口在这里实现；name/params/reset 交给子类（参数 id 是各域协议）
    void predict(float dt) override;
    uint8_t state_dim() const override { return n_; }
    float state(uint8_t i) const override { return (i < n_) ? x_[i] : 0.0f; }
    uint8_t meas_dim() const override { return m_; }
    float innovation(uint8_t i) const override { return (i < m_) ? innov_[i] : 0.0f; }
    float cov(uint8_t i, uint8_t j) const override {
        return (i < n_ && j < n_) ? P_[i][j] : 0.0f;
    }
    uint32_t updates() const override { return updates_; }
    bool healthy() const override { return healthy_; }

protected:
    LinearKalmanFilter(uint8_t n, uint8_t m);

    // 模型配置：参数只存在这些矩阵里，get_param 直接回读，不在子类再存一份，
    // 避免"两处真值"在运行时调参后对不上。
    void set_F(uint8_t i, uint8_t j, float v) { if (i < n_ && j < n_) F_[i][j] = v; }
    void set_Q(uint8_t i, uint8_t j, float v) { if (i < n_ && j < n_) Q_[i][j] = v; }
    void set_H(uint8_t i, uint8_t j, float v) { if (i < m_ && j < n_) H_[i][j] = v; }
    void set_R(uint8_t i, uint8_t j, float v) { if (i < m_ && j < m_) R_[i][j] = v; }
    void set_z_ref(uint8_t i, float v) { if (i < m_) z_ref_[i] = v; }
    void set_gate(float v) { gate_ = v; }              // <=0 关闭门控
    void set_state(uint8_t i, float v) { if (i < n_) x_[i] = v; }
    void set_cov(uint8_t i, uint8_t j, float v) { if (i < n_ && j < n_) P_[i][j] = v; }

    void reset_core();                       // 只清状态/协方差/统计，保留模型与运行时参数
    bool update(const float *z);             // 量测更新；门控拒绝/奇异 ⇒ false 且不改状态

    uint8_t n_, m_;
    float x_[KF_MAX_N];
    float P_[KF_MAX_N][KF_MAX_N];
    float F_[KF_MAX_N][KF_MAX_N];
    float Q_[KF_MAX_N][KF_MAX_N];
    float H_[KF_MAX_M][KF_MAX_N];
    float R_[KF_MAX_M][KF_MAX_M];
    float K_[KF_MAX_N][KF_MAX_M];
    float z_ref_[KF_MAX_M];                  // 量测参考偏移：pred = H x + z_ref
    float innov_[KF_MAX_M];
    float gate_;                             // >0 时启用标量门限（量测量纲，如 px）
    uint32_t updates_;
    bool healthy_;
};

inline LinearKalmanFilter::LinearKalmanFilter(uint8_t n, uint8_t m)
    : n_(n), m_(m), gate_(0.0f), updates_(0), healthy_(true) {
    if (n_ < 1) n_ = 1;
    if (n_ > KF_MAX_N) n_ = KF_MAX_N;
    if (m_ < 1) m_ = 1;
    if (m_ > KF_MAX_M) m_ = KF_MAX_M;
    memset(x_, 0, sizeof x_);
    memset(P_, 0, sizeof P_);
    memset(F_, 0, sizeof F_);
    memset(Q_, 0, sizeof Q_);
    memset(H_, 0, sizeof H_);
    memset(R_, 0, sizeof R_);
    memset(K_, 0, sizeof K_);
    memset(z_ref_, 0, sizeof z_ref_);
    memset(innov_, 0, sizeof innov_);
}

inline void LinearKalmanFilter::reset_core() {
    memset(x_, 0, sizeof x_);
    memset(P_, 0, sizeof P_);
    memset(K_, 0, sizeof K_);
    memset(innov_, 0, sizeof innov_);
    updates_ = 0;
    healthy_ = true;
}

inline void LinearKalmanFilter::predict(float dt) {
    if (!kf_detail::finite(dt) || dt <= 0.0f) return;    // 时钟异常：本拍不推进
    if (dt > KF_MAX_PREDICT_DT) dt = KF_MAX_PREDICT_DT;

    // x = F·x
    float nx[KF_MAX_N];
    for (uint8_t i = 0; i < n_; ++i) {
        float s = 0.0f;
        for (uint8_t j = 0; j < n_; ++j) s += F_[i][j] * x_[j];
        nx[i] = s;
    }
    for (uint8_t i = 0; i < n_; ++i) x_[i] = nx[i];

    // P = F·P·Fᵀ + Q·dt
    static float t[KF_MAX_N][KF_MAX_N];
    for (uint8_t i = 0; i < n_; ++i)
        for (uint8_t j = 0; j < n_; ++j) {
            float s = 0.0f;
            for (uint8_t k = 0; k < n_; ++k) s += P_[i][k] * F_[j][k];
            t[i][j] = s;                                  // t = P·Fᵀ
        }
    for (uint8_t i = 0; i < n_; ++i)
        for (uint8_t j = 0; j < n_; ++j) {
            float s = 0.0f;
            for (uint8_t k = 0; k < n_; ++k) s += F_[i][k] * t[k][j];
            P_[i][j] = s + Q_[i][j] * dt;
        }

    // 对称化：float 累加留的微小不对称会在求逆/日志里被当成真差异
    for (uint8_t i = 0; i < n_; ++i)
        for (uint8_t j = 0; j < i; ++j) {
            const float a = 0.5f * (P_[i][j] + P_[j][i]);
            P_[i][j] = P_[j][i] = a;
        }
    // 数值体检：发现 NaN/Inf 只标记不健康、不私自杀值掩盖问题，由调用方 reset 恢复
    for (uint8_t i = 0; i < n_; ++i) {
        if (!kf_detail::finite(x_[i])) healthy_ = false;
        for (uint8_t j = 0; j < n_; ++j)
            if (!kf_detail::finite(P_[i][j])) healthy_ = false;
    }
}

inline bool LinearKalmanFilter::update(const float *z) {
    if (z == NULL) return false;
    for (uint8_t a = 0; a < m_; ++a)
        if (!kf_detail::finite(z[a])) return false;   // 上游解析出的野值：本帧不用，滤波器自身仍健康

    // y = z − (H·x + z_ref)；z_ref 承载参考点平移（站点滤波器的 u0/v0）
    for (uint8_t a = 0; a < m_; ++a) {
        float pred = z_ref_[a];
        for (uint8_t j = 0; j < n_; ++j) pred += H_[a][j] * x_[j];
        innov_[a] = z[a] - pred;
    }
    // 门控：任一维超限整帧丢弃。一个环心是一次整体观测，单轴野值就说明整帧不可信。
    if (gate_ > 0.0f) {
        for (uint8_t a = 0; a < m_; ++a)
            if (fabsf(innov_[a]) > gate_) return false;
    }

    static float PHt[KF_MAX_N][KF_MAX_M];
    static float S[KF_MAX_M][KF_MAX_M];
    static float Sinv[KF_MAX_M][KF_MAX_M];
    static float HP[KF_MAX_M][KF_MAX_N];

    // PHt = P·Hᵀ
    for (uint8_t i = 0; i < n_; ++i)
        for (uint8_t a = 0; a < m_; ++a) {
            float s = 0.0f;
            for (uint8_t j = 0; j < n_; ++j) s += P_[i][j] * H_[a][j];
            PHt[i][a] = s;
        }
    // S = H·P·Hᵀ + R（新息协方差，m×m）
    for (uint8_t a = 0; a < m_; ++a)
        for (uint8_t b = 0; b < m_; ++b) {
            float s = 0.0f;
            for (uint8_t j = 0; j < n_; ++j) s += H_[a][j] * PHt[j][b];
            S[a][b] = s + R_[a][b];
        }
    if (!kf_detail::invert(S, m_, Sinv)) { healthy_ = false; return false; }
    // K = PHt·S⁻¹（增益；同时缓存到 K_ 供诊断/后续扩展）
    for (uint8_t i = 0; i < n_; ++i)
        for (uint8_t a = 0; a < m_; ++a) {
            float s = 0.0f;
            for (uint8_t b = 0; b < m_; ++b) s += PHt[i][b] * Sinv[b][a];
            K_[i][a] = s;
        }
    // x += K·y
    for (uint8_t i = 0; i < n_; ++i) {
        float s = 0.0f;
        for (uint8_t a = 0; a < m_; ++a) s += K_[i][a] * innov_[a];
        x_[i] += s;
    }
    // P −= K·(H·P)：先用旧 P 算 H·P，再整体减，避免边算边改
    for (uint8_t a = 0; a < m_; ++a)
        for (uint8_t j = 0; j < n_; ++j) {
            float s = 0.0f;
            for (uint8_t k = 0; k < n_; ++k) s += H_[a][k] * P_[k][j];
            HP[a][j] = s;
        }
    for (uint8_t i = 0; i < n_; ++i)
        for (uint8_t j = 0; j < n_; ++j) {
            float s = 0.0f;
            for (uint8_t a = 0; a < m_; ++a) s += K_[i][a] * HP[a][j];
            P_[i][j] -= s;
        }
    for (uint8_t i = 0; i < n_; ++i)
        for (uint8_t j = 0; j < i; ++j) {
            const float a = 0.5f * (P_[i][j] + P_[j][i]);
            P_[i][j] = P_[j][i] = a;
        }

    ++updates_;
    for (uint8_t i = 0; i < n_; ++i) {
        if (!kf_detail::finite(x_[i])) { healthy_ = false; return false; }
        for (uint8_t j = 0; j < n_; ++j)
            if (!kf_detail::finite(P_[i][j])) { healthy_ = false; return false; }
    }
    return true;
}

#endif // EST_KF_H
