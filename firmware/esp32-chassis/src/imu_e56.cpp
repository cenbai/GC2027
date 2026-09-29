// ── E56 后端（Yahboom E56，I2C）：实现 imu_backend_t ────────────────────
// 硬件面职责（策略层在 src/imu.cpp，见 imu_backend.h 分层说明）：
//   I2C 轮询调度（快通道 77Hz 陀螺 / 慢通道 25Hz 全量）、E56 模块行为补偿
//   （陀螺读 0=无新样本的采样保持、euler 间歇回零过滤）、官方校准 0x70。
// 本文件由旧 src/imu.cpp（E56 版）的硬件段原样搬移，模块行为补偿逻辑逐段保留。

#include <Arduino.h>
#include <string.h>
#include <math.h>
#include "imu_backend.h"

extern "C" {
#include "devices/imu_e56_i2c/i2c_module.h"
#include "devices/imu_e56_i2c/imu_e56_i2c.h"
}

// 轮询周期 = 快通道 13ms(~77Hz 陀螺)/ 慢通道 40ms(全量)。模块 I2C 陀螺寄存器按
// 内部 ~100Hz 更新，两次更新之间读返回 0（"无新样本"非"速度为 0"）；轮询保持
// <100Hz 即每读皆新样本。完整机理与实验数据见 docs/07 第八节（2026-09-28 定案）。
#define E56_GYRO_POLL_MS 13     // 快通道：陀螺 ~77Hz（必须 < 模块 100Hz 更新率）
#define E56_HOLD_TIMEOUT_MS 30  // 采样保持超时(ms)：超过则判静止归零
// 【2026-09-28 车机实测】采样保持会放大漂移（×4），正解=轮询 <100Hz，保持停用。
#define E56_HOLD_EN 0           // 采样保持开关（0=停用）
#define E56_FULL_POLL_MS 40     // 慢通道：全量 acc/mag/quat/euler/baro

// 低频诊断输出（默认关；排障时 -DIMU_DEBUG=1 打开）
#ifndef IMU_DEBUG
#define IMU_DEBUG 0
#endif
#define E56_RAD2DEG 57.2957795f

// 一次性：上电清掉模块用户数据（清坏掉的校准）。确认恢复后保持 0。
#define IMU_RESET_USER_DATA_ONCE 0
// 临时诊断开关（默认关；排查"摇车/运动航向漂"时置 1）：[IG] 每秒陀螺统计
#define IMU_DIAG 0

static uint32_t last_full_ms = 0, last_fast_ms = 0;
static bool imu_ok = false;
static uint32_t bad_total = 0;

// E56 模块行为补偿状态
static float  gyr_hold[3] = {0.0f, 0.0f, 0.0f};
static uint32_t gyr_hold_ms = 0;
static float  euler_cache[3] = {0.0f, 0.0f, 0.0f};   // euler 间歇回零过滤后的缓存
// 【临时诊断】模块行为表征（读到全 0 比例 = 无新样本比例；晃动静直流 = 整流签名）
static uint32_t gz_reads = 0, gz_zero = 0;
static float    gyr_raw_pre[3] = {0.0f, 0.0f, 0.0f};
static double   shk_gx=0, shk_gy=0, shk_gz=0, shk_agx=0, shk_agy=0, shk_agz=0;
static uint32_t shk_n=0;

static bool e56_init(void)
{
    last_full_ms = 0; last_fast_ms = 0; imu_ok = false; bad_total = 0;
    memset(euler_cache, 0, sizeof euler_cache);

    esp_err_t err = i2c_module_init();
    if (err != ESP_OK) {
        Serial.printf("[I] IMU I2C init FAILED: %s\n", esp_err_to_name(err));
        return false;
    }

    if (IMU_RESET_USER_DATA_ONCE) {
        if (IMU_I2C_ResetUserData() == 0) {
            delay(200);
            Serial.println("[I] IMU user data RESET -> factory default");
        } else {
            Serial.println("[I] IMU user data reset FAILED");
        }
    }

    // 算法模式复原成厂商默认 9 轴（寄存器 0x61 ALGO_TYPE）。实测本模块 euler yaw
    // 在 6/9 轴下都不跟随车体转动 → 融合 yaw 不可用，航向走软件陀螺积分；
    // 这里把模块恢复默认，不留非默认配置（0x61 必须按手册 2 字节格式写）。
    {
        const int cur = IMU_I2C_GetAlgoType();
        if (cur != 9) {
            if (IMU_I2C_SetAlgoType(9) == 0) {
                delay(60);
                Serial.printf("[I] IMU algo -> 9-axis default (was %d, readback=%d)\n",
                              cur, IMU_I2C_GetAlgoType());
            } else {
                Serial.printf("[I] IMU algo restore FAILED (was %d)\n", cur);
            }
        }
    }

    // 上电自检：探地址 + 读版本（掉线/接反一眼可见）
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (0x23 << 1) | I2C_MASTER_WRITE, true);
    i2c_master_stop(cmd);
    esp_err_t ack = i2c_master_cmd_begin(I2C_MASTER_NUM, cmd, pdMS_TO_TICKS(100));
    i2c_cmd_link_delete(cmd);

    if (ack != ESP_OK) {
        Serial.printf("[I] IMU not ACK on I2C (SCL=%d SDA=%d addr=0x23) -> check wiring\n",
                      (int)I2C_MASTER_SCL_IO, (int)I2C_MASTER_SDA_IO);
        return false;
    }

    int ver = IMU_I2C_ReadVersion();
    Serial.printf("[I] E56 online: I2C SCL=%d SDA=%d addr=0x23, ReadVersion ret=%d, "
                  "fast %dms / full %dms\n",
                  (int)I2C_MASTER_SCL_IO, (int)I2C_MASTER_SDA_IO, ver,
                  E56_GYRO_POLL_MS, E56_FULL_POLL_MS);
    imu_ok = true;
    return true;
}

static bool e56_poll(imu_sample_t *s)
{
    memset(s, 0, sizeof *s);
    const uint32_t now = millis();
    const bool full_due = (last_full_ms == 0) || ((now - last_full_ms) >= E56_FULL_POLL_MS);
    const bool fast_due = (last_fast_ms == 0) || ((now - last_fast_ms) >= E56_GYRO_POLL_MS);
    if (!full_due && !fast_due) { s->bad_cnt = bad_total; return false; }

    if (full_due) {
        // ── 慢通道：全量读取 ─────────────────────────────────
        last_full_ms = now;
        imu_measurement_t m;
        if (IMU_I2C_ReadAll(&m) != 0) {
            bad_total++; s->bad_cnt = bad_total; imu_ok = false; return false;
        }
        imu_ok = true;

        memcpy(s->acc, m.accel, sizeof s->acc);
        // euler 间歇回零过滤：模块高速连读会偶发回 (0,0,0)，非全零才接受更新
        if (m.euler[0] != 0.0f || m.euler[1] != 0.0f || m.euler[2] != 0.0f)
            memcpy(euler_cache, m.euler, sizeof euler_cache);
        memcpy(s->euler, euler_cache, sizeof s->euler);
        s->acc_new = true; s->euler_new = true;
        // 陀螺单位换算：I2C 驱动给 rad/s，契约是 °/s
        for (int i = 0; i < 3; i++) s->gyr[i] = m.gyro[i] * E56_RAD2DEG;
        s->gyr_new = true;
    } else {
        // ── 快通道：只读陀螺 ─────────────────────────────────
        last_fast_ms = now;
        float g[3];
        if (IMU_I2C_ReadGyroscope(g) != 0) {
            bad_total++; s->bad_cnt = bad_total; imu_ok = false; return false;
        }
        imu_ok = true;
        gz_reads++;
        if (g[0] == 0.0f && g[1] == 0.0f && g[2] == 0.0f) gz_zero++;
        for (int i = 0; i < 3; i++) s->gyr[i] = g[i] * E56_RAD2DEG;
        s->gyr_new = true;
    }
    s->bad_cnt = bad_total;

    // ── 陀螺采样保持（E56 特有模块行为补偿，默认停用）─────────
    // 模块 I2C 在两次内部更新(~100Hz)之间读陀螺返回 0，那 0 是"无新样本"。
    // 开启后全零→保持上一有效样本；持续超时→判静止归零。【2026-09-28 实证】
    // 保持会放大漂移（×4），轮询 <100Hz 后必须停用，勿开。
    memcpy(gyr_raw_pre, s->gyr, sizeof gyr_raw_pre);
#if E56_HOLD_EN
    if (s->gyr[0] != 0.0f || s->gyr[1] != 0.0f || s->gyr[2] != 0.0f) {
        memcpy(gyr_hold, s->gyr, sizeof gyr_hold);
        gyr_hold_ms = now;
    } else if ((now - gyr_hold_ms) > E56_HOLD_TIMEOUT_MS) {
        memset(gyr_hold, 0, sizeof gyr_hold);
    }
    memcpy(s->gyr, gyr_hold, sizeof s->gyr);
#endif

    // 【临时诊断】50Hz 原始数据 dump（车机真实数据，回桌面重放用）
    {
        static uint32_t rd_ms = 0;
        if ((now - rd_ms) >= 20) {
            rd_ms = now;
            Serial.printf("[RAW] %u %.2f %.2f %.2f | %.2f %.2f %.2f | %.3f %.3f %.3f | %.1f %.1f\n",
                (unsigned)now,
                gyr_raw_pre[0], gyr_raw_pre[1], gyr_raw_pre[2],
                s->gyr[0], s->gyr[1], s->gyr[2],
                s->acc[0], s->acc[1], s->acc[2],
                s->euler[0]*E56_RAD2DEG, s->euler[1]*E56_RAD2DEG);
        }
    }

    // 1Hz 模块行为诊断：读到全 0 比例（无新样本比例）+ 晃动静直流（整流签名）
    {
        static uint32_t acc_ms = 0;
        if ((now - acc_ms) >= 1000) {
            acc_ms = now;
            Serial.printf("[ACC] reads=%u zero=%u (%.1f%% zero)\n",
                          (unsigned)gz_reads, (unsigned)gz_zero,
                          gz_reads?100.0*(double)gz_zero/(double)gz_reads:0.0);
            gz_reads = 0; gz_zero = 0;
            if (shk_n) {
                Serial.printf("[SHK] n=%u gxM=%+.2f gyM=%+.2f gzM=%+.3f | gxA=%.2f gyA=%.2f gzA=%.2f\n",
                    (unsigned)shk_n, (float)(shk_gx/shk_n), (float)(shk_gy/shk_n),
                    (float)(shk_gz/shk_n), (float)(shk_agx/shk_n),
                    (float)(shk_agy/shk_n), (float)(shk_agz/shk_n));
                shk_gx=shk_gy=shk_gz=shk_agx=shk_agy=shk_agz=0; shk_n=0;
            }
        }
    }
#if IMU_DIAG
    // 每秒陀螺统计（[IG] 原样保留，定位"摇车/运动时航向漂"用）
    {
        static uint32_t dsm_ms = 0;
        static double gz_sum = 0.0, gz_abs = 0.0;
        static uint32_t gz_n = 0;
        static float gz_min = 0.0f, gz_max = 0.0f;
        static uint32_t gz_seq = 0;
        if (s->gyr_new) {
            const float gz = s->gyr[2];
            if (gz_n == 0) { gz_min = gz_max = gz; }
            else { if (gz < gz_min) gz_min = gz; if (gz > gz_max) gz_max = gz; }
            gz_sum += gz; gz_abs += fabsf(gz); gz_n++;
        }
        if (now - dsm_ms >= 1000) {
            dsm_ms = now;
            Serial.printf("[IG%u] n=%u gz=%+.3f |gz|=%.3f [%+.2f,%+.2f]\n",
                          (unsigned)gz_seq++, (unsigned)gz_n,
                          (float)(gz_sum / (double)gz_n), (float)(gz_abs / (double)gz_n),
                          gz_min, gz_max);
            gz_sum = 0; gz_abs = 0; gz_n = 0;
        }
    }
#endif
    return true;
}

static bool e56_calibrate_gyro(float vert_bias_dps)
{
    (void)vert_bias_dps;   // E56 0x70 为模块自采样校准，无需外部数值
    const int r = IMU_I2C_CalibrationImu();
    Serial.printf("[I] E56 gyro calib cmd (I2C 0x70) -> %s (ret=%d)\n",
                  r == 0 ? "OK" : "FAIL", r);
    return r == 0;
}

static const imu_backend_t s_e56_backend = {
    .name = "E56(I2C)",
    .init = e56_init,
    .poll = e56_poll,
    .calibrate_gyro = e56_calibrate_gyro,
};

const imu_backend_t *imu_backend_get(void) { return &s_e56_backend; }
