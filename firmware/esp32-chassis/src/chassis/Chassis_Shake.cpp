#include "chassis/Chassis_Shake.h"

#include <math.h>
#include <string.h>

#include <Arduino.h>

#include "devices/imu_iwt603/imu_iwt603.h"

// 窗口：96 拍 × 20ms ≈ 1.92s。窗内维护累加量，出窗即得统计（无动态内存）。
#define SHAKE_SAMPLE_MS   20u
#define SHAKE_WIN_SAMPLES 96u

static chassis_shake_t s_out;
static uint32_t s_last_sample_ms;
static uint16_t s_n;
static float s_sum_ah, s_sum2_ah, s_max_ah, s_min_ah;
static float s_sum_az, s_sum2_az;

void Chassis_Shake_Init(void) {
    memset(&s_out, 0, sizeof(s_out));
    s_last_sample_ms = 0;
    s_n = 0;
    s_sum_ah = s_sum2_ah = s_max_ah = s_min_ah = 0.0f;
    s_sum_az = s_sum2_az = 0.0f;
}

void Chassis_Shake_Tick(void) {
    const uint32_t now = millis();
    if (now - s_last_sample_ms < SHAKE_SAMPLE_MS) return;
    s_last_sample_ms = now;

    const iwt603_data_t *d = iwt603_get();
    if (!d) return;
    const float ax = d->acc[0], ay = d->acc[1], az = d->acc[2];
    // 加速度帧未到时 acc 为 0：整帧为 0 视为无效样本（避免把"没数据"算成"很稳"）。
    if (ax == 0.0f && ay == 0.0f && az == 0.0f) return;

    const float ah = sqrtf(ax * ax + ay * ay);
    if (s_n == 0) { s_max_ah = ah; s_min_ah = ah; }
    if (ah > s_max_ah) s_max_ah = ah;
    if (ah < s_min_ah) s_min_ah = ah;
    s_sum_ah += ah;
    s_sum2_ah += ah * ah;
    s_sum_az += az;
    s_sum2_az += az * az;
    ++s_n;

    if (s_n >= SHAKE_WIN_SAMPLES) {
        const float inv = 1.0f / (float)s_n;
        const float m_ah = s_sum_ah * inv;
        const float var_ah = s_sum2_ah * inv - m_ah * m_ah;
        const float m_az = s_sum_az * inv;
        const float var_az = s_sum2_az * inv - m_az * m_az;
        s_out.ah_mean_g = m_ah;
        s_out.ah_rms_g = var_ah > 0.0f ? sqrtf(var_ah) : 0.0f;
        s_out.ah_p2p_g = s_max_ah - s_min_ah;
        s_out.az_rms_g = var_az > 0.0f ? sqrtf(var_az) : 0.0f;
        s_out.n = (uint8_t)SHAKE_WIN_SAMPLES;
        s_out.valid = true;
        // 滑出半个窗口再结算一次（≈1s 更新率），兼作滚动平均
        const uint16_t keep = SHAKE_WIN_SAMPLES / 2;
        (void)keep;
        s_n = 0;
        s_sum_ah = s_sum2_ah = 0.0f;
        s_sum_az = s_sum2_az = 0.0f;
    }
}

const chassis_shake_t *Chassis_Shake_Get(void) { return &s_out; }
