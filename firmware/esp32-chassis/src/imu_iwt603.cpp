// ── IWT603 策略层：实现 src/imu.h 对外契约（维特智能 IWT603，UART/WIT 私有协议）──
// 与 E56 版（imu.cpp，I2C）同契约、同策略，换数据源：
//   · imu_data_t 字段与单位不变（gyr °/s、acc g、euler rad、frame_cnt 25Hz 语义）
//   · 纯陀螺垂直轴投影 + 开机静止零偏采样（含非静止重采）不变
//   · 运行时可调标度（0x12/0x0B 契约）不变；cw/ccw 只存不用（统一 1.0 积分，
//     防非对称标度把振动整流成航向漂——E56 2026-09-28 实证，机制见 imu.cpp 注释）
//   · frame_cnt 仍按 40ms 节拍递增（mecanum 的 frame_cnt>50≈2s 契约不变）
//
// 与 E56 版的差异（IWT603 模块行为不同，均为 WIT 协议文档+实测依据）：
//   · 数据是 UART 推送流（100Hz），不是 I2C 轮询 → 无"读到全 0=无新样本"坑，
//     采样保持/hold 整段不需要
//   · 陀螺量程固定 ±2000°/s 不可设 → 无 E56 量程写坏坑
//   · 模块有 WZSTATIC 静默归零（<0.3°/s 持续 500ms 输出强清 0）→ imu_init 里
//     必须配 0，读回验证；这是本驱动头号配置项（详见 temp/wit_iwt603/PROTOCOL_NOTES.md）
//   · 官方校准路径 = 静止均值写 GZOFFSET 寄存器（等效 E56 0x70 写 EEPROM），
//     OFFSET 符号【待实机验证】
//
// ⚠️ 骨架状态（2026-09-29，IMU 在途）：编译验证通过即可，未烧录未实机。
//    到货后按 PROTOCOL_NOTES.md 第六节清单逐项验证，首项是手转定符号。

#include <Arduino.h>
#include <string.h>
#include <math.h>
#include "imu.h"
#include "devices/imu_iwt603/imu_iwt603.h"

#ifndef IMU_DEBUG
#define IMU_DEBUG 0
#endif

#define IMU_RAD2DEG 57.2957795f
#define IMU_DEG2RAD 0.01745329252f

// ── 垂直轴符号【到货首测：已知方向手转验证后定死，勿信 euler/acc 判方向】──
// +1 = 模块原始坐标即场地约定（物理 CW → vert_rate<0）；
// -1 = 需要取反（E56 最终态就是取反，但那是该模块被重置后的特例，不作默认）。
#ifndef IWT603_VERT_SIGN
#define IWT603_VERT_SIGN (+1)
#endif

// ── 开机零偏采样（同 E56 策略）────────────────────────────────
#define IMU_BIAS_MS     2000    // 静止采样窗口
#define IMU_BIAS_MIN_N  200     // 窗口内至少样本数（100Hz 推送 × 2s 应有 ~200）
#define IMU_BIAS_STILL_SPAN_DPS  0.8f   // gyrZ 极差上限
#define IMU_BIAS_STILL_JUMP_DPS  0.5f   // 相邻样本跳变上限

// ── 安装方向自适应（同 E56 策略：acc.z 判正/反装）─────────────
#define IMU_MOUNT_MS    1000
#define IMU_MOUNT_MIN_N 50
#define IMU_MOUNT_G     0.5f

#define IMU_FRAME_TICK_MS 40    // frame_cnt 节拍（保持 25Hz 语义，mecanum 契约不变）

// 标度初值（宏只是初值，运行时 0x12 可改、复位回宏；真值以 /status.gyro_scale 为准）
#ifndef GYRO_COARSE_SCALE
#define GYRO_COARSE_SCALE 1.0f
#endif
#ifndef GYRO_SCALE_CW
#define GYRO_SCALE_CW  1.0f   // IWT603 尚无实测标度，到货后按转向标定流程逐轮整定
#endif
#ifndef GYRO_SCALE_CCW
#define GYRO_SCALE_CCW 1.0f
#endif

static imu_data_t imu;
static float  yaw_gyro_rad = 0.0f;
static float  gyr_bias = 0.0f;
static double bias_sum = 0.0;
static float  bias_min = 0.0f, bias_max = 0.0f, bias_last = 0.0f, bias_jump = 0.0f;
static bool   bias_last_valid = false;
static uint32_t bias_n = 0, bias_t0_ms = 0, bias_retry = 0;
static bool   gyr_bias_done = false;
static bool   mount_upside_down = false, mount_done = false;
static double mount_acc_z_sum = 0.0;
static uint32_t mount_n = 0, mount_t0_ms = 0;
static uint32_t last_frame_tick_ms = 0;      // frame_cnt 节拍
static uint32_t last_gyro_us = 0;            // 陀螺帧实测间隔（积分 dt）
static uint32_t gyro_dt_max_ms = 0, gyro_drop_cnt = 0, gyro_drop_ms = 0;
static bool   imu_ok = false;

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
            Serial.printf("[I] IWT603 mount: %s (mean acc.z=%+.3fg) -> gyroZ sign %s\n",
                          mount_upside_down ? "UPSIDE-DOWN" : "NORMAL", az,
                          mount_upside_down ? "INVERTED" : "kept");
            return;
        }
    }
    mount_acc_z_sum = 0.0; mount_n = 0; mount_t0_ms = millis();
}

// ── 零偏窗口结算（非静止则丢弃重采，同 E56）───────────────────
static void bias_finish(void)
{
    const float span = bias_max - bias_min;
    if (bias_n >= IMU_BIAS_MIN_N &&
        span <= IMU_BIAS_STILL_SPAN_DPS && bias_jump <= IMU_BIAS_STILL_JUMP_DPS) {
        gyr_bias = (float)(bias_sum / (double)bias_n);
        gyr_bias_done = true;
        Serial.printf("[I] IWT603 gyro bias = %.4f deg/s (%u samples, span=%.3f jump=%.3f)\n",
                      gyr_bias, (unsigned)bias_n, span, bias_jump);
    } else if (bias_n >= IMU_BIAS_MIN_N) {
        bias_retry++;
        Serial.printf("[I] IWT603 gyro bias re-sample #%u: NOT still (span=%.3f jump=%.3f)\n",
                      (unsigned)bias_retry, span, bias_jump);
        bias_sum = 0.0; bias_n = 0; bias_min = bias_max = bias_last = 0.0f;
        bias_jump = 0.0f; bias_last_valid = false; bias_t0_ms = millis();
    } else {
        bias_sum = 0.0; bias_n = 0; bias_t0_ms = millis();
    }
}

// ── 投影到重力垂直轴的角速度（同 E56 公式与论证）────────────────
// ω_v = −gx·sinθ + gy·sinφ·cosθ + gz·cosφ·cosθ；姿态只用于倾斜修正项，
// 纯偏航时自动退化为 gz。符号用 IWT603_VERT_SIGN 显式定（到货首测手转验证）。
static float vert_axis_rate_dps(void)
{
    const float roll = imu.euler[0], pitch = imu.euler[1];   // rad
    const float sr = sinf(roll), cr = cosf(roll);
    const float sp = sinf(pitch), cp = cosf(pitch);
    const float v = -imu.gyr[0] * sp + imu.gyr[1] * sr * cp + imu.gyr[2] * cr * cp;
    return IWT603_VERT_SIGN * v;
}

void imu_update(void)
{
    const uint32_t now = millis();
    iwt603_data_t *w = const_cast<iwt603_data_t *>(iwt603_get());

    // ── 泵数据流；acc/angle 帧刷新缓存（euler 转 rad，单位契约不变）──
    const bool new_gyro = iwt603_pump();
    if (w->acc_fresh) {
        memcpy(imu.acc, w->acc, sizeof imu.acc);
        w->acc_fresh = false;
        if (!mount_done) {
            if (mount_t0_ms == 0) mount_t0_ms = now;
            mount_acc_z_sum += imu.acc[2];
            mount_n++;
            if ((now - mount_t0_ms) >= IMU_MOUNT_MS) mount_settle();
        }
    }
    if (w->angle_fresh) {
        for (int i = 0; i < 3; i++) imu.euler[i] = w->euler_deg[i] * IMU_DEG2RAD;
        w->angle_fresh = false;
        if (mount_upside_down) imu.euler[2] = -imu.euler[2];   // 仅显示用航向取反
    }
    if (!new_gyro) {
        // frame_cnt 节拍不依赖新帧（模块掉线时 fresh 检测由 mecanum 负责），
        // 但节拍只在有数据流动时推进，保持"25Hz 语义"。
        return;
    }

    // ── 新陀螺帧：换算 °/s（乘 coarse，同 E56 入口语义）────────
    for (int i = 0; i < 3; i++) imu.gyr[i] = w->gyr[i] * gyro_scale_coarse;

    const float vert = vert_axis_rate_dps();

    // ── 开机零偏窗口（用投影后的垂直轴采，同 E56）──────────────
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

    // ── 航向积分：陀螺帧实测间隔 dt；异常大间隔丢弃（同 E56）──
    {
        const uint32_t us = micros();
        if (last_gyro_us != 0) {
            const uint32_t dt_us = us - last_gyro_us;
            if (dt_us / 1000 > gyro_dt_max_ms) gyro_dt_max_ms = dt_us / 1000;
            const float dt = (float)dt_us * 1e-6f;
            if (dt > 0.0f && dt < 0.5f) {
                const float rate = vert - gyr_bias;
                yaw_gyro_rad += rate * dt * IMU_DEG2RAD;   // 统一标度 1.0（防振动整流）
            } else if (dt >= 0.5f) {
                gyro_drop_cnt++; gyro_drop_ms += (uint32_t)(dt * 1000.0f);
            }
        }
        last_gyro_us = us;
    }

    // frame_cnt 按 40ms 节拍递增（保持 25Hz 语义；mecanum frame_cnt>50≈2s 契约不变）
    if (last_frame_tick_ms == 0 || (now - last_frame_tick_ms) >= IMU_FRAME_TICK_MS) {
        last_frame_tick_ms = now;
        imu.frame_cnt++;
        imu.bad_cnt = w->rx_bad;   // 校验失败计数镜像（诊断用）
    }

#if IMU_DEBUG
    {
        static uint32_t dbg_ms = 0;
        if (dbg_ms == 0 || (now - dbg_ms) >= 1000) {
            dbg_ms = now;
            Serial.printf("[IDBG] gyrZ=%8.3f dps  yaw=%9.3f deg  frame=%lu bad=%lu\n",
                          imu.gyr[2], yaw_gyro_rad * IMU_RAD2DEG,
                          (unsigned long)imu.frame_cnt, (unsigned long)imu.bad_cnt);
        }
    }
#endif
}

const imu_data_t *imu_get(void) { return &imu; }

float imu_yaw_gyro_rad(void) { return yaw_gyro_rad; }

// ── 官方陀螺校准（0x11）：静止均值写 GZOFFSET 寄存器（模块 EEPROM）──
// 等效 E56 的 0x70：软件零偏仍是主路径，本命令清模块侧残差。
// 【待实机验证】OFFSET 符号与是否需要 GX/GY 一起写；写完重新进零偏采样窗口。
bool imu_calibrate_gyro(void)
{
    if (!imu_ok) return false;
    if (!gyr_bias_done) {
        Serial.println("[I] IWT603 calib rejected: bias window not done (car not still?)");
        return false;
    }
    const float bias_dps = gyr_bias;   // 投影轴残差（纯偏航=模块 Z 轴残差）
    int32_t off = (int32_t)lroundf(-bias_dps * 10000.0f);   // 单位 0.0001°/s
    off = constrain(off, -32768, 32767);
    // 一次解锁会话写 GZOFFSET（+GX/GY 暂不动：投影轴以外两轴与我们无关）
    if (!iwt603_write_reg(IWT_REG_GZOFFSET, (uint16_t)(int16_t)off)) {
        Serial.println("[I!] IWT603 GZOFFSET write FAILED");
        return false;
    }
    Serial.printf("[I] IWT603 GZOFFSET <- %ld (%.4f deg/s), software bias re-sampling\n",
                  (long)off, bias_dps);
    // 模块零偏变了，软件零偏重新采一轮
    gyr_bias_done = false; gyr_bias = 0.0f;
    bias_sum = 0.0; bias_n = 0; bias_min = bias_max = bias_last = 0.0f;
    bias_jump = 0.0f; bias_last_valid = false; bias_t0_ms = millis();
    return true;
}

bool imu_init(void)
{
    memset(&imu, 0, sizeof imu);
    yaw_gyro_rad = 0.0f; gyr_bias = 0.0f;
    bias_sum = 0.0; bias_n = 0; gyr_bias_done = false;
    mount_upside_down = false; mount_done = false;
    mount_acc_z_sum = 0.0; mount_n = 0; mount_t0_ms = 0;
    last_frame_tick_ms = 0; last_gyro_us = 0;
    bias_t0_ms = 0;

    if (!iwt603_begin()) { imu_ok = false; return false; }
    imu_ok = true;

    // ── 上电配置（一次解锁会话写完再保存；WZSTATIC=0 是头号项）─────
    //  WZSTATIC 默认 0.3°/s：低于它持续 500ms 模块把输出强清 0 且停积分 →
    //  慢速转向段 yaw 静默丢积分（与 E56 量程坑同型：odom 看不出来）。必须配 0。
    {
        const uint8_t cfg[] = {
            IWT_REG_RSW,      (uint8_t)(IWT603_RSW & 0xFF),      (uint8_t)(IWT603_RSW >> 8),
            IWT_REG_RRATE,    (uint8_t)(IWT603_RRATE & 0xFF),    (uint8_t)(IWT603_RRATE >> 8),
            IWT_REG_WZSTATIC, 0x00, 0x00,
        };
        iwt603_write_regs(cfg, sizeof cfg / 3);
        delay(120);   // 保存生效 + 新输出率稳定
        uint16_t rb[4];
        if (iwt603_read_reg(IWT_REG_WZSTATIC, rb, 300)) {
            Serial.printf("[I] IWT603 WZSTATIC readback=%u (0=zero-gate OFF, 期望 0)\n", rb[0]);
            if (rb[0] != 0)
                Serial.println("[I!] WZSTATIC 写 0 被拒收（待实机验证退路：改 0.05°/s=50）");
        } else {
            Serial.println("[I!] WZSTATIC readback FAILED（读命令无应答，检查协议兼容性）");
        }
        if (iwt603_read_reg(IWT_REG_VERSION, rb, 300))
            Serial.printf("[I] IWT603 version reg = 0x%04X\n", rb[0]);
    }

    Serial.printf("[I] IWT603 init ok: RX=%d TX=%d @%d, RSW=0x%04X RRATE=0x%02X, "
                  "bias window %dms\n",
                  IWT603_RX_PIN, IWT603_TX_PIN, IWT603_BAUD,
                  IWT603_RSW, IWT603_RRATE, IMU_BIAS_MS);
    return true;
}
