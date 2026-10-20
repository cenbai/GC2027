// ── IMU 策略层（唯一一份）：后端无关的航向算法 ─────────────────────────
// 分层（见 imu_backend.h）：本文件只含"策略"——零偏采样、安装方向、垂直轴投影、
// 航向积分、运行时可调标度、frame_cnt 语义、诊断；总线/协议/模块行为补偿在
// 后端（src/imu_iwt603.cpp，换模块时由 platformio.ini src_filter 更换）。
// mecanum/map 只依赖本文件的 imu.h 契约，对后端零感知。
//
// 算法谱系：原样继承自 E56 时代实机标定的版本（2026-08~09 多轮物理整定，
// E56 硬件已移除、算法留用，git 历史可查）：
//   · 开机静止零偏采样 2s + 非静止重采（span/jump 双判据，2026-09-28 定案）
//   · 安装方向自适应：acc.z 判正/反装，只影响显示航向取反（2026-09-28）
//   · 垂直轴投影 ω_v = −gx·sinθ + gy·sinφ·cosθ + gz·cosφ·cosθ（2026-09-27 根治，
//     摇车时俯仰/横滚不漏进航向）；符号由 IMU_VERT_SIGN 显式定（8.6 教训：
//     不信 euler/acc 判方向，按实测手转验证后写死）
//   · 积分统一标度 1.0：cw/ccw 方向标度只存不用——非对称逐样本标度会把
//     振动整流成航向漂（2026-09-28 实证关闭，见 docs/07 7.3）
//   · 异常大 dt（≥0.5s）丢弃（掉帧/阻塞段不积分）
//
// ⚠️ 帧率语义：后端的 gyr_new 节拍就是本层积分/采样节拍（IWT603 100Hz 推送），
//    dt 用 micros 实测间隔；frame_cnt 仍按 40ms 节流递增，
//    保持 mecanum "frame_cnt>50≈2s" 的契约不变。

#include <Arduino.h>
#include "link/usb_tx.h"
#include <string.h>
#include <math.h>
#include "imu.h"
#include "imu_backend.h"

#include "chassis_config.h"     // IMU_PUMP_*（config/imu.h）

#if IMU_PUMP_EN
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#endif

#ifndef IMU_DEBUG
#define IMU_DEBUG 0
#endif

#define IMU_RAD2DEG 57.2957795f
#define IMU_DEG2RAD 0.01745329252f

// ── 垂直轴符号【按所用模块实测显式定死，勿信 euler/acc 判方向】──────────
// IWT603 = +1（2026-09-30 带轮实测定案）：模块 bringup 后被重新固定，绕竖直轴
// 翻转了 180°，bringup 的 -1 结论随之失效（教训：bringup 结论在模块重新固定后
// 必须复验符号）。验证：俯视顺时针手转车 90°，0x05 航向 +91.5°（单调增）；
// 带 CW 标度 vert = sign·(投影主项 gz·cosφ·cosθ)，与 gz 同号即取 +1。
// 勿回 -1（那是 bringup 时模块朝向的实测，不是现在的安装朝向）。
#ifndef IMU_VERT_SIGN
#define IMU_VERT_SIGN (+1)
#endif

// ── 开机零偏采样 ─────────────────────────────────────────────
#define IMU_BIAS_MS     2000    // 静止采样窗口
#define IMU_BIAS_MIN_N  100     // 窗口内至少样本数（后端节拍 ≥50Hz 时 2s 必有 ~200+）
#define IMU_BIAS_STILL_SPAN_DPS  0.8f   // gyrZ 极差上限
#define IMU_BIAS_STILL_JUMP_DPS  0.5f   // 相邻样本跳变上限

// ── 安装方向自适应（acc.z 判正/反装）─────────────────────────
#define IMU_MOUNT_MS    1000
#define IMU_MOUNT_MIN_N 50
#define IMU_MOUNT_G     0.5f

#define IMU_FRAME_TICK_MS 40    // frame_cnt 节流节拍（保持 25Hz 语义）

// 标度初值（宏只是初值，运行时 0x12 可改、复位回宏；真值以 /status.gyro_scale 为准）
// IWT603 尚无实测标度，从 1.0 起步；实机转向标定（0x12 在线通道）收敛后写回此处。
#ifndef GYRO_COARSE_SCALE
#define GYRO_COARSE_SCALE 1.0f   // 全局量程补偿：IWT603 量程固定 ±2000°/s 不可设，预期恒 1.0
#endif
#ifndef GYRO_SCALE_CW
#define GYRO_SCALE_CW  1.0f
#endif
#ifndef GYRO_SCALE_CCW
#define GYRO_SCALE_CCW 1.0f
#endif

static imu_data_t imu;
static float  yaw_gyro_rad = 0.0f;
static float  gyr_bias = 0.0f;
static double drift_sum = 0, drift_sq = 0;      // 静止漂移诊断窗（10s）
static float  drift_min = 0, drift_max = 0, drift_roll_sum = 0, drift_pitch_sum = 0;
static uint32_t drift_n = 0, drift_win_ms = 0;

// ── 振动分桶统计（诊断；见 imu.h 声明处注释）──────────────────────────
#define IMU_VIB_BUCKETS   80    // 80 桶 × 250ms = 最长 20s
#define IMU_VIB_BUCKET_MS 250
static uint32_t s_vib_end = 0;      // 0 = 未启动
static uint32_t s_vib_t0 = 0;
static uint16_t s_vib_n[IMU_VIB_BUCKETS];
static float    s_vib_sum[IMU_VIB_BUCKETS];
static float    s_vib_sq[IMU_VIB_BUCKETS];
static float    s_vib_pk = 0.0f;

void imu_vib_start(uint16_t ms) {
    for (int i = 0; i < IMU_VIB_BUCKETS; i++) { s_vib_n[i] = 0; s_vib_sum[i] = 0; s_vib_sq[i] = 0; }
    s_vib_pk = 0.0f;
    s_vib_t0 = millis();
    s_vib_end = s_vib_t0 + (ms == 0 ? 1000 : ms);
}

static void vib_sample(float rate, uint32_t now) {
    if (s_vib_end == 0) return;
    if (now >= s_vib_end) {
        s_vib_end = 0;
        double gsq = 0; uint32_t gn = 0; uint8_t used = 0;
        LOG.print("[IV] 振动 rms(dps,250ms桶):");
        for (int i = 0; i < IMU_VIB_BUCKETS; i++) {
            if (s_vib_n[i] == 0) break;
            LOG.printf(" %.2f", (double)sqrtf(s_vib_sq[i] / (float)s_vib_n[i]));
            gsq += s_vib_sq[i]; gn += s_vib_n[i]; used++;
        }
        LOG.printf("\n[IV] 全程 rms=%.2f dps  峰值=%.2f dps  桶数=%u  样本=%lu\n",
                      gn ? (double)sqrtf((float)(gsq / gn)) : 0.0,
                      (double)s_vib_pk, (unsigned)used, (unsigned long)gn);
        return;
    }
    uint8_t b = (uint8_t)((now - s_vib_t0) / IMU_VIB_BUCKET_MS);
    if (b >= IMU_VIB_BUCKETS) b = IMU_VIB_BUCKETS - 1;
    s_vib_sum[b] += rate; s_vib_sq[b] += rate * rate; s_vib_n[b]++;
    const float a = fabsf(rate);
    if (a > s_vib_pk) s_vib_pk = a;
}
static double bias_sum = 0.0;
static float  bias_min = 0.0f, bias_max = 0.0f, bias_last = 0.0f, bias_jump = 0.0f;
static bool   bias_last_valid = false;
static uint32_t bias_n = 0, bias_t0_ms = 0, bias_retry = 0;
static bool   gyr_bias_done = false;
static bool   mount_upside_down = false, mount_done = false;
static double mount_acc_z_sum = 0.0;
static uint32_t mount_n = 0, mount_t0_ms = 0;
static uint32_t last_frame_tick_ms = 0;      // frame_cnt 节流节拍
static uint32_t last_gyro_us = 0;            // 陀螺样本实测间隔（积分 dt）
static uint32_t gyro_dt_max_ms = 0, gyro_drop_cnt = 0, gyro_drop_ms = 0;
static bool   backend_ok = false;

#if IMU_PUMP_EN
static_assert(IMU_PUMP_CORE >= 0 && IMU_PUMP_CORE < 2,
              "IMU_PUMP_CORE 只能是 0 或 1（ESP32-S3 双核；越界会 configASSERT 重启）");

// ── core0 IMU 泵 + core1 快照消费（跨核单向快照，双向单写者）────────────
// init 完成之后，core0 泵任务独占后端 poll（UART1 字节泵 + WIT 帧解析），把后端
// 原始样本写进 seqlock 快照；core1 的 imu_update 只读快照来做零偏/安装方向/投影/
// 积分——航向仍只有 core1 一个写者。快照字段复制出临界区，读侧有界重试、不阻塞。
// 读/写两侧各插 __sync_synchronize()（与 map/radar 的 seqlock 同一契约）。
typedef struct {
    volatile uint32_t seq;    // 奇=写入中（seqlock）
    imu_sample_t      s;      // 后端原始样本（未乘任何标度）
    uint32_t          n;      // 样本序号（core1 据此判断"有新样本"）
} imu_snap_t;

static imu_snap_t s_snap;
static TaskHandle_t s_pump_task = NULL;
static volatile bool s_pump_ok = false;
static volatile uint32_t s_pub_cnt = 0;   // 已发布样本数（诊断）
static uint32_t s_snap_seen = 0;          // core1 已消费到的样本序号

static void imu_pump_task(void *arg)
{
    (void)arg;
    const imu_backend_t *bk = imu_backend_get();
    imu_sample_t s;
    memset(&s, 0, sizeof s);
    for (;;) {
        if (bk->poll(&s)) {
            s_snap.seq++;                    // 开始写：奇
            __sync_synchronize();
            memcpy(&s_snap.s, &s, sizeof s);
            s_snap.n++;
            s_pub_cnt++;
            __sync_synchronize();
            s_snap.seq++;                    // 写完：偶
        }
        // A/B 可观测性（EN=1 才编译）：5s 一行，看泵是否在跑、栈余量、坏帧计数。
        static uint32_t rep_ms = 0;
        if (rep_ms == 0 || millis() - rep_ms >= 5000) {
            rep_ms = millis();
            LOG.printf("[IP] pump pub=%lu bad=%lu stackfree=%luB period=%dms\n",
                          (unsigned long)s_pub_cnt, (unsigned long)s.bad_cnt,
                          (unsigned long)uxTaskGetStackHighWaterMark(NULL),
                          (int)IMU_PUMP_PERIOD_MS);
        }
        const TickType_t tick = pdMS_TO_TICKS(IMU_PUMP_PERIOD_MS);
        vTaskDelay(tick ? tick : 1);         // 防 period=0 在 prio6 变忙让（tick=1000Hz 时 1ms=1tick）
    }
}

// 读一次快照：true=有新样本；false=无新样本（重试耗尽按无新样本处理，不阻塞）。
static bool imu_pump_read(imu_sample_t *out)
{
    for (int tries = 0; tries < 4; tries++) {
        const uint32_t seq1 = s_snap.seq;
        if (seq1 & 1u) continue;
        __sync_synchronize();                // acquire：先看到偶数 seq，再读数据
        imu_sample_t s;
        memcpy(&s, (const void *)&s_snap.s, sizeof s);
        const uint32_t n = s_snap.n;
        __sync_synchronize();
        if (s_snap.seq != seq1) continue;    // 写者插进来了，重读
        if (n == s_snap_seen) return false;  // 没有新样本
        s_snap_seen = n;
        *out = s;
        return true;
    }
    return false;
}
#endif // IMU_PUMP_EN

static float gyro_scale_cw     = GYRO_SCALE_CW;
static float gyro_scale_ccw    = GYRO_SCALE_CCW;
static float gyro_scale_coarse = GYRO_COARSE_SCALE;

void imu_set_gyro_scale(float cw, float ccw, float coarse) {
    if (cw     >= 0.50f && cw     <= 1.50f) gyro_scale_cw     = cw;
    if (ccw    >= 0.50f && ccw    <= 1.50f) gyro_scale_ccw    = ccw;
    if (coarse >= 1.00f && coarse <= 4.00f) gyro_scale_coarse = coarse;
}

void imu_get_gyro_scale(float *cw, float *ccw, float *coarse) {
    if (cw)     *cw     = gyro_scale_cw;
    if (ccw)    *ccw    = gyro_scale_ccw;
    if (coarse) *coarse = gyro_scale_coarse;
}

// ── 安装方向判定结算（窗口结束，|acc.z| 足够大才认）────────────
static void mount_settle(void)
{
    if (mount_done) return;
    if (mount_n >= IMU_MOUNT_MIN_N) {
        const float az = (float)(mount_acc_z_sum / (double)mount_n);
        if (fabsf(az) >= IMU_MOUNT_G) {
            mount_upside_down = (az < 0.0f);
            mount_done = true;
            LOG.printf("[I] IMU mount: %s (mean acc.z=%+.3fg, n=%u) -> gyroZ sign %s\n",
                          mount_upside_down ? "UPSIDE-DOWN" : "NORMAL",
                          az, (unsigned)mount_n,
                          mount_upside_down ? "INVERTED" : "kept");
            return;
        }
        LOG.printf("[I] IMU mount undecided (mean acc.z=%+.3fg, n=%u), retrying\n",
                      az, (unsigned)mount_n);
    }
    mount_acc_z_sum = 0.0; mount_n = 0; mount_t0_ms = millis();
}

// ── 零偏窗口结算（非静止则丢弃重采）──────────────────────────
static void bias_finish(void)
{
    const float span = bias_max - bias_min;
    if (bias_n >= IMU_BIAS_MIN_N &&
        span <= IMU_BIAS_STILL_SPAN_DPS && bias_jump <= IMU_BIAS_STILL_JUMP_DPS) {
        gyr_bias = (float)(bias_sum / (double)bias_n);
        gyr_bias_done = true;
        LOG.printf("[I] gyro bias = %.4f deg/s (%u samples, %.1fs, span=%.3f jump=%.3f)\n",
                      gyr_bias, (unsigned)bias_n,
                      (millis() - bias_t0_ms) * 0.001f, span, bias_jump);
    } else if (bias_n >= IMU_BIAS_MIN_N) {
        bias_retry++;
        LOG.printf("[I] gyro bias re-sample #%u: board was NOT still "
                      "(span=%.3f jump=%.3f) -> discarded\n",
                      (unsigned)bias_retry, span, bias_jump);
        bias_sum = 0.0; bias_n = 0;
        bias_min = bias_max = bias_last = 0.0f;
        bias_jump = 0.0f; bias_last_valid = false;
        bias_t0_ms = millis();
    } else {
        bias_sum = 0.0; bias_n = 0; bias_t0_ms = millis();
    }
}

static void bias_restart(void)   // 官方校准后重采软件零偏
{
    gyr_bias_done = false; gyr_bias = 0.0f;
    bias_sum = 0.0; bias_n = 0;
    bias_min = bias_max = bias_last = 0.0f;
    bias_jump = 0.0f; bias_last_valid = false;
    bias_t0_ms = millis();
}

// ── 投影到重力垂直轴的角速度（公式与论证见文件头注释）──────────
static float vert_axis_rate_dps(void)
{
    const float roll = imu.euler[0], pitch = imu.euler[1];   // 弧度
    const float sr = sinf(roll), cr = cosf(roll);
    const float sp = sinf(pitch), cp = cosf(pitch);
    const float v = -imu.gyr[0] * sp + imu.gyr[1] * sr * cp + imu.gyr[2] * cr * cp;
    return IMU_VERT_SIGN * v;
}

// 取下一个新样本：IMU_PUMP_EN=1 走 core0 快照；默认直接 poll 后端（当前行为）。
static bool imu_next_sample(imu_sample_t *s)
{
#if IMU_PUMP_EN
    if (s_pump_ok) {
        if (!imu_pump_read(s)) return false;
        imu.bad_cnt = s->bad_cnt;    // 快照携带后端失败计数
        return true;
    }
#endif
    const imu_backend_t *bk = imu_backend_get();
    if (!bk) return false;
    bk->poll(s);
    imu.bad_cnt = s->bad_cnt;        // 后端失败计数镜像（诊断用）
    return s->acc_new || s->gyr_new || s->euler_new;
}

void imu_update(void)
{
    const uint32_t now = millis();

    imu_sample_t s;
    if (!imu_next_sample(&s)) return;   // 无新样本（与直接 poll 的早退语义一致）

    // acc → 数据缓存 + 安装方向判定
    if (s.acc_new) {
        memcpy(imu.acc, s.acc, sizeof imu.acc);
        if (!mount_done) {
            if (mount_t0_ms == 0) mount_t0_ms = now;
            mount_acc_z_sum += imu.acc[2];
            mount_n++;
            if ((now - mount_t0_ms) >= IMU_MOUNT_MS) mount_settle();
        }
    }
    // euler → 缓存（反装仅"显示用航向"取反；投影的符号由 IMU_VERT_SIGN 定）
    if (s.euler_new) {
        memcpy(imu.euler, s.euler, sizeof imu.euler);
        if (mount_upside_down) imu.euler[2] = -imu.euler[2];
    }
    if (!s.gyr_new) return;    // 无新陀螺样本：积分/零偏不推进

    // 新陀螺样本：换算 °/s（乘 coarse，标度语义与旧实现一致）
    for (int i = 0; i < 3; i++) imu.gyr[i] = s.gyr[i] * gyro_scale_coarse;

    const float vert = vert_axis_rate_dps();

    // ── 开机零偏窗口（用投影后的垂直轴采）──────────────────────
    if (!gyr_bias_done) {
        if (bias_t0_ms == 0) bias_t0_ms = now;
        if (bias_n == 0) bias_min = bias_max = vert;
        else {
            if (vert < bias_min) bias_min = vert;
            if (vert > bias_max) bias_max = vert;
            if (bias_last_valid) {
                const float j = fabsf(vert - bias_last);
                if (j > bias_jump) bias_jump = j;
            }
        }
        bias_last = vert; bias_last_valid = true;
        bias_sum += vert; bias_n++;
        if ((now - bias_t0_ms) >= IMU_BIAS_MS) bias_finish();
        last_gyro_us = micros();
        return;
    }

    // ── 航向积分：陀螺样本实测间隔 dt；异常大间隔丢弃 ──────────
    {
        const uint32_t us = micros();
        if (last_gyro_us != 0) {
            const uint32_t dt_us = us - last_gyro_us;
            if (dt_us / 1000 > gyro_dt_max_ms) gyro_dt_max_ms = dt_us / 1000;
            const float dt = (float)dt_us * 1e-6f;
            if (dt > 0.0f && dt < 0.5f) {
                const float rate = vert - gyr_bias;
                yaw_gyro_rad += rate * dt * IMU_DEG2RAD;   // 统一标度 1.0（防振动整流）
                // ── 静止漂移诊断窗：对【实际积分的速率】做 10s 统计 ──
                // mean×窗长=航向漂移量；rms/min/max 看量化与投影泄漏形态。
                vib_sample(rate, millis());
                drift_sum += rate; drift_sq += (double)rate * rate;
                if (drift_n == 0 || rate < drift_min) drift_min = rate;
                if (drift_n == 0 || rate > drift_max) drift_max = rate;
                drift_n++;
                drift_roll_sum += imu.euler[0];
                drift_pitch_sum += imu.euler[1];
            } else if (dt >= 0.5f) {
                gyro_drop_cnt++; gyro_drop_ms += (uint32_t)(dt * 1000.0f);
            }
        }
        last_gyro_us = us;
    }

    // 10s 打印一次诊断行（定位静止漂移：零偏残差/量化/投影泄漏）
    if (gyr_bias_done && (drift_win_ms == 0 || now - drift_win_ms >= 10000)) {
        if (drift_win_ms != 0 && drift_n > 0) {
            const float mean = (float)(drift_sum / drift_n);
            const float rms = (float)sqrtf(drift_sq / drift_n);
            // 静止在线精调 0 偏（2026-10-01）：开机 2s 窗只给初值，残差靠这里收敛。
            // 判据=窗内仍（rms/极差小），行驶/转向窗必被巨大量级拒绝；k=0.05/窗
            // （10s 窗）→ τ≈200s，静止 10min 收敛 ~95%。原始速率曲线=本行
            // mean+bias。只改 gyr_bias（软件减），不碰模块 GZOFFSET。
            const float span = drift_max - drift_min;
            if (rms <= 0.15f && span <= 0.8f)
                gyr_bias += 0.05f * mean;
            LOG.printf("[I] resid10s: mean=%+0.4f rms=%0.4f min=%+0.3f max=%+0.3f dps"
                          " n=%lu | pitch=%+0.2f roll=%+0.2f deg | bias=%+0.4f\n",
                          mean, rms, drift_min, drift_max,
                          (unsigned long)drift_n,
                          drift_pitch_sum / drift_n * IMU_RAD2DEG,
                          drift_roll_sum / drift_n * IMU_RAD2DEG,
                          gyr_bias);
        }
        drift_win_ms = now;
        drift_sum = 0; drift_sq = 0; drift_n = 0;
        drift_min = drift_max = 0; drift_roll_sum = drift_pitch_sum = 0;
    }

    // frame_cnt 按 40ms 节流递增（保持 25Hz 语义；mecanum frame_cnt>50≈2s 契约不变）
    if (last_frame_tick_ms == 0 || (now - last_frame_tick_ms) >= IMU_FRAME_TICK_MS) {
        last_frame_tick_ms = now;
        imu.frame_cnt++;
    }

#if IMU_DEBUG
    {
        static uint32_t dbg_ms = 0;
        if (dbg_ms == 0 || (now - dbg_ms) >= 1000) {
            dbg_ms = now;
            LOG.printf("[IDBG] gyrZ=%8.3f dps  yaw=%9.3f deg  eulerZ=%8.3f  frame=%lu bad=%lu\n",
                          imu.gyr[2], yaw_gyro_rad * IMU_RAD2DEG, imu.euler[2],
                          (unsigned long)imu.frame_cnt, (unsigned long)imu.bad_cnt);
        }
    }
#endif

    // 1Hz 积分诊断（安全网，只在异常时打印）：主循环阻塞/掉帧导致的大间隔
    {
        static uint32_t idbg_ms = 0;
        static uint32_t p_drop = 0, p_bad = 0;
        if ((now - idbg_ms) >= 1000) {
            idbg_ms = now;
            if (gyro_drop_cnt != p_drop || imu.bad_cnt != p_bad) {
                p_drop = gyro_drop_cnt; p_bad = imu.bad_cnt;
                LOG.printf("[ID] gyro dt: max=%ums drop=%u(%ums) rx_bad=%u yaw=%.2f\n",
                              (unsigned)gyro_dt_max_ms, (unsigned)gyro_drop_cnt,
                              (unsigned)gyro_drop_ms, (unsigned)imu.bad_cnt,
                              yaw_gyro_rad * IMU_RAD2DEG);
            }
        }
    }
}

const imu_data_t *imu_get(void) { return &imu; }

float imu_yaw_gyro_rad(void) { return yaw_gyro_rad; }

// ── 官方陀螺校准（0x11）：先校验静止（零偏窗口已完成），再交后端执行 ──
// 后端执行后软件零偏重新采一轮（模块零偏变了，残差需要重测）。
bool imu_calibrate_gyro(void)
{
    const imu_backend_t *bk = imu_backend_get();
    if (!bk || !backend_ok) return false;
    if (!gyr_bias_done) {
        LOG.println("[I] gyro calib rejected: bias window not done (car not still?)");
        return false;
    }
    if (!bk->calibrate_gyro(gyr_bias)) return false;
    LOG.println("[I] software bias re-sampling after module calib");
    bias_restart();
    return true;
}

bool imu_init(void)
{
    const imu_backend_t *bk = imu_backend_get();
    memset(&imu, 0, sizeof imu);
    yaw_gyro_rad = 0.0f;
    bias_restart();
    mount_upside_down = false; mount_done = false;
    mount_acc_z_sum = 0.0; mount_n = 0; mount_t0_ms = 0;
    last_frame_tick_ms = 0; last_gyro_us = 0;
    gyro_dt_max_ms = 0; gyro_drop_cnt = 0; gyro_drop_ms = 0;

    if (!bk || !bk->init()) { backend_ok = false; return false; }
    backend_ok = true;

#if IMU_PUMP_EN
    // 泵任务在 backend init 完成之后创建：init 里的寄存器读回会自己泵串口，
    // 提前起任务会与之抢同一份 UART 解析状态（见 devices/imu_iwt603）。
    if (!s_pump_ok &&
        xTaskCreatePinnedToCore(imu_pump_task, "imu_pump", IMU_PUMP_STACK, NULL,
                                IMU_PUMP_PRIO, &s_pump_task, IMU_PUMP_CORE) == pdPASS) {
        s_pump_ok = true;
        LOG.printf("[I] IMU pump -> core%d prio%d period %dms（core1 只消费样本快照）\n",
                      (int)IMU_PUMP_CORE, (int)IMU_PUMP_PRIO, (int)IMU_PUMP_PERIOD_MS);
    } else if (!s_pump_ok) {
        LOG.println("[I!] IMU pump 任务创建失败 -> 回退 core1 直接 poll");
    }
#endif

    LOG.printf("[I] IMU strategy init ok (backend=%s, bias window %dms, "
                  "sign=%+d, coarse=%.4f)\n",
                  bk->name, IMU_BIAS_MS, (int)IMU_VERT_SIGN, GYRO_COARSE_SCALE);
    return true;
}
