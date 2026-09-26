#include <Arduino.h>
#include <string.h>
#include "imu.h"

// ── 接口：I2C（GC2027PCB-v260921）─────────────────────────────
// 新板 IMU 走 I2C，不再是 UART：
//   SCL-IMU = GPIO5、SDA-IMU = GPIO4，7 位地址 0x23，400kHz（见 lib/imu_e56_i2c/）
// 迁移自旧 UART 版（git 历史可查），**刻意保持以下语义完全不变**：
//   · imu_data_t 结构体字段与单位（gyr 单位为 °/s，与旧 UART 版一致）
//   · 纯陀螺 Z 轴积分、零偏采样、方向相关标度 GYRO_SCALE_CW/CCW（实测标定值，勿改）
//   · frame_cnt 语义（供 mecanum.cpp 做 IMU 新鲜度/掉线检测）
// 变化点只有来源与节奏：
//   · 数据来自 IMU_I2C_ReadAll()，**主动轮询**（旧版是 UART 自动上报的被动解析）
//   · 轮询周期 IMU_POLL_MS（25Hz，与旧固件自动上报率一致）
//   · 零偏采样窗口由"50 帧"改为 2 秒（帧率变了，按时间更稳）

extern "C" {
#include "i2c_module.h"
#include "imu_e56_i2c.h"
}

// 低频诊断输出（默认关；排障时 -DIMU_DEBUG=1 打开，1Hz 打印陀螺Z/积分航向）
#ifndef IMU_DEBUG
#define IMU_DEBUG 0
#endif

#define IMU_POLL_MS     40      // 轮询周期：40ms=25Hz，与旧 UART 自动上报率一致
#define IMU_RAD2DEG     57.2957795f
#define IMU_BIAS_MS     2000    // 开机静止零偏采样窗口
#define IMU_BIAS_MIN_N  5       // 窗口内至少这么多有效样本才算数

// ── 安装方向自适应（正装/反装混用）────────────────────────────
// 正装：模组 Z 轴朝上，静止时 acc.z ≈ +1g；反装（绕水平轴翻 180°）：acc.z ≈ -1g。
// 反装会让"绕垂直轴的角速度"在机体 Z 轴上反号 → 陀螺积分方向反转 → 行车左右相反。
// 这里在开机静止窗口内自动判定，并对陀螺 Z 与欧拉角做符号纠正，
// 使两种安装方式对下游（航向积分/标定）完全等价。
#define IMU_MOUNT_MS    1000    // 方向判定窗口（须小于等于零偏窗口）
#define IMU_MOUNT_MIN_N 5
#define IMU_MOUNT_G     0.5f    // |acc.z| 超过该值才判定，否则视为姿态不明确

// 零偏窗口的"静止性"校验：采样期间若被碰动，零偏会被污染成假值，
// 之后航向会匀速漂移（实测：脏零偏导致 ~14°/s 的假角速度）。
// 判据：窗口内 gyrZ 的极差 + 相邻跳变最大值，任一超限即视为"非静止"并重采。
#define IMU_BIAS_STILL_SPAN_DPS  0.8f   // gyrZ 极差上限
#define IMU_BIAS_STILL_JUMP_DPS  0.5f   // 相邻样本跳变上限

static imu_data_t imu;

// ── 纯陀螺仪 Z 轴积分航向（软件 HWT101，见 imu.h 注释）────────
static float    yaw_gyro_rad = 0.0f;   // 积分航向（弧度，相对积分起点）
static float    gyr_bias = 0.0f;       // Z 轴零偏（开机静止采样均值，单位 °/s）
static double   bias_sum = 0.0;        // 零偏累加（double 防长窗口精度损失）
static float    bias_min = 0.0f;       // 窗口内 gyrZ 最小/最大值
static float    bias_max = 0.0f;
static float    bias_last = 0.0f;      // 上一采样值（算跳变）
static bool     bias_last_valid = false;
static float    bias_jump = 0.0f;      // 窗口内最大相邻跳变
static uint32_t bias_retry = 0;        // 重采次数（诊断用）
static uint32_t bias_n = 0;            // 零偏样本数
static uint32_t bias_t0_ms = 0;        // 零偏窗口起点
static bool     gyr_bias_done = false;
static uint32_t last_poll_ms = 0;      // 上次轮询时刻
static uint32_t last_gyro_ms = 0;      // 上次积分时刻（积分 dt 用实测间隔）
static bool     imu_ok = false;        // I2C 通信是否正常
static bool     mount_upside_down = false;  // true=反装（Z 轴朝下）
static bool     mount_done = false;         // 方向是否已判定
static double   mount_acc_z_sum = 0.0;      // 判定窗口内 acc.z 累加
static uint32_t mount_n = 0;
static uint32_t mount_t0_ms = 0;

// 陀螺仪 Z 轴标度校正系数（实测标定，勿回退 1.0；完整迭代记录见 docs/07 与 git 历史）
//  标定过程摘要（2026-08-16 ~ 08-18，胶带参考线实测 ±0.5°）：
//   1.00   → 90°×4 超转 7°
//   1.0083 → CW 5 圈稳定欠转 ~2.7°（陀螺少报 0.83%）
//   1.0068 → CW 5 圈 ~0°，但 CCW 每转超转 ~0.9°（方向不对称）
//   0.9984 → CCW 也收敛（满补偿 0.9962×(1+4/1800)）
//  机理：旋转时运动诱发零偏（~0.09°/s，热/振动整流，静止消失）→ 单标度无法同时修正两方向，
//        故按角速度符号选标度。
//  【符号】E56 gyr[2] 与视觉角相反：物理顺时针(用户CW)时 gyr[2]<0 → 用 CW 标度；
//  物理逆时针(用户CCW)时 gyr[2]>0 → 用 CCW 标度。
#define GYRO_SCALE_CW  1.0068f   // 用户 CW（物理顺时针，gyr[2]<0）已实测回归 ~0°
#define GYRO_SCALE_CCW 0.9984f   // 用户 CCW（物理逆时针，gyr[2]>0）

// ── 内部：读一次全部数据 ─────────────────────────────────────
static bool imu_read_once(imu_measurement_t *m)
{
    return IMU_I2C_ReadAll(m) == 0;
}

// ── 内部：零偏窗口结束，结算均值 ─────────────────────────────
static void bias_finish(void)
{
    const float span = bias_max - bias_min;
    if (bias_n >= IMU_BIAS_MIN_N &&
        span <= IMU_BIAS_STILL_SPAN_DPS && bias_jump <= IMU_BIAS_STILL_JUMP_DPS) {
        gyr_bias = (float)(bias_sum / (double)bias_n);
        gyr_bias_done = true;
        Serial.printf("[I] gyro bias = %.4f deg/s (%u samples, %.1fs, span=%.3f jump=%.3f)\n",
                      gyr_bias, (unsigned)bias_n,
                      (millis() - bias_t0_ms) * 0.001f, span, bias_jump);
    } else if (bias_n >= IMU_BIAS_MIN_N) {
        bias_retry++;
        Serial.printf("[I] gyro bias re-sample #%u: board was NOT still "
                      "(span=%.3f jump=%.3f) -> discarded\n",
                      (unsigned)bias_retry, span, bias_jump);
        bias_sum = 0.0; bias_n = 0;
        bias_min = bias_max = bias_last = 0.0f;
        bias_jump = 0.0f; bias_last_valid = false;
        bias_t0_ms = millis();
    } else {
        // 窗口内样本太少（I2C 异常）→ 重新采一轮，不带着坏零偏上路
        Serial.printf("[I] gyro bias retry: only %u samples in window\n", (unsigned)bias_n);
        bias_sum = 0.0;
        bias_n = 0;
        bias_t0_ms = millis();
    }
}

// 安装方向判定：窗口结束结算，|均值| 足够大才认（避免运动/倾斜误判）
static void mount_settle(void)
{
    if (mount_done) return;
    if (mount_n >= IMU_MOUNT_MIN_N) {
        const float az = (float)(mount_acc_z_sum / (double)mount_n);
        if (fabsf(az) >= IMU_MOUNT_G) {
            mount_upside_down = (az < 0.0f);
            mount_done = true;
            Serial.printf("[I] IMU mount: %s (mean acc.z=%+.3fg, n=%u) -> gyroZ sign %s\n",
                          mount_upside_down ? "UPSIDE-DOWN" : "NORMAL",
                          az, (unsigned)mount_n,
                          mount_upside_down ? "INVERTED" : "kept");
            return;
        }
        Serial.printf("[I] IMU mount undecided (mean acc.z=%+.3fg, n=%u), retrying\n",
                      az, (unsigned)mount_n);
    }
    mount_acc_z_sum = 0.0;
    mount_n = 0;
    mount_t0_ms = millis();
}

void imu_update(void)
{
    const uint32_t now = millis();
    if (last_poll_ms != 0 && (now - last_poll_ms) < IMU_POLL_MS) return;
    last_poll_ms = now;

    imu_measurement_t m;
    if (!imu_read_once(&m)) {
        imu.bad_cnt++;      // I2C 读失败：不计入 frame_cnt → mecanum 的掉线检测会触发
        imu_ok = false;
        return;
    }
    imu_ok = true;

    // 加速度/磁场/四元数/欧拉角单位与旧 UART 版一致，直接搬
    memcpy(imu.acc,  m.accel, sizeof imu.acc);
    memcpy(imu.mag,  m.mag,   sizeof imu.mag);
    memcpy(imu.quat, m.quat,  sizeof imu.quat);
    memcpy(imu.euler, m.euler, sizeof imu.euler);
    memcpy(imu.baro, m.baro,  sizeof imu.baro);
    // 陀螺单位换算：I2C 驱动给的是 rad/s，旧 UART 协议是 °/s，
    // 下游（零偏/标度/积分）全部按 °/s 标定，这里换算回来保持完全一致。
    for (int i = 0; i < 3; i++) imu.gyr[i] = m.gyro[i] * IMU_RAD2DEG;

    // ── 安装方向判定（开机窗口内）────────────────────────────
    if (!mount_done) {
        if (mount_t0_ms == 0) mount_t0_ms = now;
        mount_acc_z_sum += imu.acc[2];
        mount_n++;
        if ((now - mount_t0_ms) >= IMU_MOUNT_MS) mount_settle();
    }

    // ── 反装纠正：机体 Z 轴朝下 → 陀螺 Z 与欧拉角 Z/roll 反号 ──
    // 只纠正与"绕垂直轴旋转"和"姿态显示"相关的量；acc/quat 保持原始，不做加工。
    if (mount_upside_down) {
        imu.gyr[2] = -imu.gyr[2];
        imu.euler[2] = -imu.euler[2];
    }

    // 陀螺仪航向积分：开机静止采样 2 秒做零偏，之后按实测间隔积分 Z 轴角速度
    if (!gyr_bias_done) {
        if (bias_t0_ms == 0) bias_t0_ms = now;
        const float gz = imu.gyr[2];
        if (bias_n == 0) {
            bias_min = bias_max = gz;
        } else {
            if (gz < bias_min) bias_min = gz;
            if (gz > bias_max) bias_max = gz;
            if (bias_last_valid) {
                const float j = fabsf(gz - bias_last);
                if (j > bias_jump) bias_jump = j;
            }
        }
        bias_last = gz;
        bias_last_valid = true;
        bias_sum += gz;
        bias_n++;
        if ((now - bias_t0_ms) >= IMU_BIAS_MS) {
            bias_finish();
            last_gyro_ms = now;
        }
    } else {
        if (last_gyro_ms != 0) {
            const float dt = (float)(now - last_gyro_ms) * 0.001f;
            if (dt > 0.0f && dt < 0.5f) {   // 丢弃异常大间隔（掉帧/阻塞）
                const float rate = imu.gyr[2] - gyr_bias;
                const float gs = (rate >= 0.0f) ? GYRO_SCALE_CCW : GYRO_SCALE_CW;
                yaw_gyro_rad += rate * dt * 0.01745329252f * gs;
            }
        }
        last_gyro_ms = now;
    }

#if IMU_DEBUG
    {
        static uint32_t dbg_ms = 0;
        if (dbg_ms == 0 || (now - dbg_ms) >= 1000) {
            dbg_ms = now;
            Serial.printf("[IDBG] gyrZ=%8.3f dps  yaw=%9.3f deg  eulerZ=%8.3f  frame=%lu bad=%lu\n",
                          imu.gyr[2], yaw_gyro_rad * IMU_RAD2DEG, imu.euler[2],
                          (unsigned long)imu.frame_cnt, (unsigned long)imu.bad_cnt);
        }
    }
#endif
    imu.frame_cnt++;
}

const imu_data_t *imu_get(void) { return &imu; }

float imu_yaw_gyro_rad(void) { return yaw_gyro_rad; }

// ── E56 官方校准（I2C 版，协议 0x70）─────────────────────────
// 发送校准命令后 IMU 内部采样，**校准期间车必须完全静止**（数秒）。
// 旧 UART 版是发帧+等串口应答；I2C 版由驱动发送并轮询状态位（超时 7s）。
bool imu_calibrate_gyro(void)
{
    int r = IMU_I2C_CalibrationImu();
    Serial.printf("[I] gyro calib cmd (I2C 0x70) -> %s (ret=%d)\n", r == 0 ? "OK" : "FAIL", r);
    return r == 0;
}

bool imu_init(void)
{
    memset(&imu, 0, sizeof imu);
    yaw_gyro_rad = 0.0f;
    gyr_bias = 0.0f;
    bias_sum = 0.0;
    bias_n = 0;
    gyr_bias_done = false;
    last_poll_ms = 0;
    last_gyro_ms = 0;
    bias_t0_ms = millis();

    esp_err_t err = i2c_module_init();
    if (err != ESP_OK) {
        Serial.printf("[I] IMU I2C init FAILED: %s\n", esp_err_to_name(err));
        return false;
    }

    // 上电自检：探地址 + 读版本，结果打到串口（掉线/接反一眼可见）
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
    Serial.printf("[I] IMU online: I2C SCL=%d SDA=%d addr=0x23, ReadVersion ret=%d, "
                  "poll %dms, bias window %dms\n",
                  (int)I2C_MASTER_SCL_IO, (int)I2C_MASTER_SDA_IO, ver, IMU_POLL_MS, IMU_BIAS_MS);
    return true;
}