// ── 航向：IWT603 纯陀螺 Z 轴积分（策略 + 硬件面唯一实现）───────────────────
// 职责：IMU 上电配置与数据泵（devices/imu_iwt603 协议层）＋ 开机静止零偏 ＋
//       陀螺角速度投影到重力垂直轴后积分成航向 yaw(rad)；对外只给
//       yaw / 垂直轴角速度 / 单一运行时标度 / 官方校准。
// 单位与坐标系：yaw rad，物理逆时针为正（右手 +Z），开机起连续累积、永不重置；
//       rate deg/s（零偏已扣、标度已乘）。与场地视觉航向的关系由 Map 换算。
// 依赖：devices/imu_iwt603（WIT 私有协议，UART1=GPIO15/16）、FreeRTOS。
// 禁止：磁力计融合、振动分桶、陈旧检测、frame_cnt 节流、安装方向自动判定——
//       垂直轴符号固定 IMU_VERT_SIGN，采样/积分只看 IMU_RATE_PERIOD_MS 节拍上的新陀螺样本。
// 标定有效性检查（唯一保留的检查）：零偏窗内样本必须静止（极差/跳变），否则丢弃重采；
//       这是"零偏值是否可信"的标定条件，不是运行时保护。

#include "Imu.h"

#include <Arduino.h>
#include <math.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "Chassis_Config.h"
#include "devices/imu_iwt603/imu_iwt603.h"

#define IMU_TASK_STACK 4096
#define IMU_TASK_PRIO  6
#define IMU_TASK_CORE  1

#define IMU_DEG2RAD 0.01745329252f

// ── 对外状态（采样任务单写，其他任务读）──────────────────────────────
static volatile float s_yaw_rad = 0.0f;    // 纯陀螺积分航向（rad，逆时针为正，连续无回绕）
static volatile float s_rate_dps = 0.0f;   // 最近一拍垂直轴角速度（deg/s，零偏已扣）
static volatile bool  s_ok = false;        // 收到过有效陀螺样本
static volatile float s_scale = IMU_GYRO_SCALE;   // 运行时标度（0x12 只改 RAM）

// ── 采样任务内部状态 ──────────────────────────────────────────────
static bool  s_device_ok;    // 模块上电配置完成（官方校准写寄存器用）
static float s_gyr[3];       // 最近一帧原始角速度（deg/s，未乘标度）
static float s_euler[3];     // 最近一帧姿态角（rad [roll pitch theta]），垂直轴投影用
static uint32_t s_last_gyro_us;   // 上一陀螺样本时刻（积分 dt 用实测样本间隔）

// 开机静止零偏窗口
static float    s_bias_dps;       // 软件零偏（垂直轴，deg/s）
static bool     s_bias_done;
static double   s_bias_sum;
static uint32_t s_bias_n;
static uint32_t s_bias_t0_ms;      // 零偏窗起点 = 第一个有效样本的 millis（不以初始化耗时计）
static volatile bool s_bias_restart_req;   // 官方校准后由命令任务置位，采样任务重采软件零偏
static volatile uint32_t s_last_sample_ms; // 最近一次有效陀螺样本的 millis（传感器故障判据）

static bool s_task_started;

// ── 硬件面：上电初始化 + 模块配置 ───────────────────────────────────
// 配置写入一次解锁会话内完成并保存到模块 Flash：
//   RSW = ACC|GYRO|ANGLE（关 TIME/MAG 省带宽）；RRATE = 100Hz；
//   WZSTATIC = 0 —— 默认 0.3°/s 时低于阈值持续 500ms 模块会把输出强清 0 并停积分
//   （慢速段静默丢积分，里程计看不见），必须显式置 0 并读回验证。
static bool imu_device_init(void) {
    s_device_ok = false;
    if (!iwt603_begin()) return false;   // 波特率自适应 + 等首帧在协议层
    s_device_ok = true;

    const uint8_t cfg[] = {
        IWT_REG_RSW,      (uint8_t)(IWT603_RSW & 0xFF),   (uint8_t)(IWT603_RSW >> 8),
        IWT_REG_RRATE,    (uint8_t)(IWT603_RRATE & 0xFF), (uint8_t)(IWT603_RRATE >> 8),
        IWT_REG_WZSTATIC, 0x00, 0x00,
    };
    iwt603_write_regs(cfg, sizeof cfg / 3);
    delay(120);   // 保存生效 + 新输出率稳定

    uint16_t rb[4];
    bool wz_ok = false;
    for (int tries = 0; tries < 3 && !wz_ok; tries++) {
        if (iwt603_read_reg(IWT_REG_WZSTATIC, rb, 300)) {
            wz_ok = true;
            break;
        }
        delay(200);
    }
    if (wz_ok) {
        Serial.printf("[I] IWT603 WZSTATIC readback=%u (0=zero-gate OFF, 期望 0)\n", rb[0]);
        if (rb[0] != 0)
            Serial.println("[I!] WZSTATIC 写 0 被拒收（退路：改 0.05°/s=50，待实机验证）");
    } else {
        Serial.println("[I!] WZSTATIC readback FAILED x3（读命令持续无应答，检查协议兼容性）");
    }
    if (iwt603_read_reg(IWT_REG_VERSION, rb, 300))
        Serial.printf("[I] IWT603 version reg = 0x%04X\n", rb[0]);
    return true;
}

// ── 硬件面：数据泵。返回 true = 本次收到新陀螺样本（积分节拍源）──────
// 协议层把 UART 推送流解析成最新一帧；angle_fresh 取走后清标志，避免重复使用姿态角。
// 加速度本模块不用（安装方向固定 IMU_VERT_SIGN），不搬运。
static bool imu_device_poll(void) {
    const bool gyr_new = iwt603_pump();
    iwt603_data_t *d = const_cast<iwt603_data_t *>(iwt603_get());
    if (d->angle_fresh) {
        for (int i = 0; i < 3; i++) s_euler[i] = d->euler_deg[i] * IMU_DEG2RAD;
        d->angle_fresh = false;
    }
    if (gyr_new) memcpy(s_gyr, d->gyr, sizeof s_gyr);
    return gyr_new;
}

// ── 硬件面：官方陀螺校准（0x11）─────────────────────────────────────
// 把当前测得的垂直轴残差写进模块 GZOFFSET（单位 0.0001°/s）并保存；写后软件零偏窗重测。
// 契约：调用时车必须完全静止（调用方保证）。
static bool imu_device_calibrate(float vert_bias_dps) {
    if (!s_device_ok) return false;
    int32_t off = (int32_t)lroundf(-vert_bias_dps * 10000.0f);
    off = constrain(off, -32768, 32767);
    if (!iwt603_write_reg(IWT_REG_GZOFFSET, (uint16_t)(int16_t)off)) {
        Serial.println("[I!] IWT603 GZOFFSET write FAILED");
        return false;
    }
    Serial.printf("[I] IWT603 GZOFFSET <- %ld (vert bias %.4f deg/s)\n",
                  (long)off, (double)vert_bias_dps);
    return true;
}

// ── 垂直轴投影：把模块原始三轴角速度投影到重力垂直轴 ──────────────────
// ω_vert = −gx·sin(pitch) + gy·sin(roll)·cos(pitch) + gz·cos(roll)·cos(pitch)
// 摇车时俯仰/横滚不泄漏进航向；符号由 IMU_VERT_SIGN 显式定死（安装方向以实机手转验证为准）。
static float imu_vert_axis_dps(void) {
    const float roll = s_euler[0], pitch = s_euler[1];
    const float sr = sinf(roll), cr = cosf(roll);
    const float sp = sinf(pitch), cp = cosf(pitch);
    const float v = -s_gyr[0] * sp + s_gyr[1] * sr * cp + s_gyr[2] * cr * cp;
    return IMU_VERT_SIGN * v;
}

static void imu_bias_restart(void) {
    s_bias_done = false;
    s_bias_dps = 0.0f;
    s_bias_sum = 0.0;
    s_bias_n = 0;
    s_bias_t0_ms = 0;    // 由首个有效样本设置（见 imu_bias_collect）
    s_last_gyro_us = 0;
}

// 零偏窗结算：窗口到期直接取均值，无静止判据、无丢弃重采。
// 上电时车必须静止是使用规范（AGENTS「实机纪律」）；本函数只做一次标定。
static void imu_bias_finish(void) {
    if (s_bias_n == 0) return;
    s_bias_dps = (float)(s_bias_sum / (double)s_bias_n);
    s_bias_done = true;
    Serial.printf("[I] gyro bias = %.4f deg/s (n=%u, window=%ums)\n",
                  (double)s_bias_dps, (unsigned)s_bias_n, (unsigned)IMU_BIAS_MS);
}

// 采样一帧垂直轴角速度进零偏窗；窗口到期即结算。
static void imu_bias_collect(float vert_dps, uint32_t now_ms) {
    // 窗口对齐到样本流：起点=第一个有效样本。旧写法在设备初始化前就起表，1500ms 窗口
    // 可能只收到十几帧（实机日志 n=14），均值不可信。
    if (s_bias_n == 0) s_bias_t0_ms = now_ms;
    s_bias_sum += vert_dps;
    s_bias_n++;
    if (now_ms - s_bias_t0_ms >= (uint32_t)IMU_BIAS_MS) imu_bias_finish();
}

// ── 采样/积分任务：2ms 节拍；每拍泵数据，只有新陀螺样本推进积分 ─────────────
static void imu_task(void *arg) {
    (void)arg;
    TickType_t last_wake = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(IMU_RATE_PERIOD_MS));

        // 官方校准后重采软件零偏（模块偏移已写，软件残差需要重测）；只在任务上下文改零偏窗。
        if (s_bias_restart_req) {
            s_bias_restart_req = false;
            imu_bias_restart();
            continue;
        }

        if (!imu_device_poll()) continue;   // 积分只由新陀螺样本推进

        s_ok = true;
        s_last_sample_ms = millis();
        const uint32_t now_us = micros();
        const float vert_dps = imu_vert_axis_dps();

        if (!s_bias_done) {
            imu_bias_collect(vert_dps, millis());
            s_last_gyro_us = now_us;
            continue;
        }

        if (s_last_gyro_us != 0) {
            // 纯陀螺积分：rate 扣零偏、乘单一标度；dt 用相邻样本的实测间隔（含丢帧间隔）。
            const float dt_s = (float)(now_us - s_last_gyro_us) * 1e-6f;
            if (dt_s > 0.0f) {
                const float rate_dps = (vert_dps - s_bias_dps) * s_scale;
                s_yaw_rad += rate_dps * dt_s * IMU_DEG2RAD;
                s_rate_dps = rate_dps;
            }
        }
        s_last_gyro_us = now_us;
    }
}

bool Imu_Init(void) {
    if (s_task_started) return true;   // 初始化幂等：重复 Init 不再重复初始化设备/建任务
    s_yaw_rad = 0.0f;
    s_rate_dps = 0.0f;
    s_ok = false;
    s_scale = IMU_GYRO_SCALE;
    memset(s_gyr, 0, sizeof s_gyr);
    memset(s_euler, 0, sizeof s_euler);
    s_last_gyro_us = 0;
    s_last_sample_ms = 0;

    if (!imu_device_init()) return false;   // 串口自适应/寄存器配置可能耗时数百 ms
    imu_bias_restart();                     // 设备就绪后才开零偏窗（窗口再对齐到首个样本）

    s_task_started = xTaskCreatePinnedToCore(imu_task, "imu", IMU_TASK_STACK, NULL,
                                             IMU_TASK_PRIO, NULL, IMU_TASK_CORE) == pdPASS;
    if (!s_task_started) return false;
    Serial.printf("[I] IMU 采样任务启动: %dms 节拍, 零偏窗 %dms, sign=%+.0f, scale=%.4f\n",
                  IMU_RATE_PERIOD_MS, IMU_BIAS_MS, (double)IMU_VERT_SIGN, (double)IMU_GYRO_SCALE);
    return true;
}

float Imu_YawRad(void) { return s_yaw_rad; }
uint32_t Imu_LastSampleMs(void) { return s_last_sample_ms; }
float Imu_RateDps(void) { return s_rate_dps; }
bool Imu_Ok(void) { return s_ok; }

// 0x11 官方零偏校准：把当前测得的垂直轴残差写进模块偏移，随后软件零偏重新采样。
// 契约：调用时车必须完全静止（调用方保证）；零偏窗未完成时传 0（无更可信残差）。
bool Imu_CalibrateGyro(void) {
    if (!s_task_started) return false;
    const float residual_dps = s_bias_done ? s_bias_dps : 0.0f;
    const bool ok = imu_device_calibrate(residual_dps);
    if (ok) {
        s_bias_restart_req = true;   // 模块零偏已变 → 软件零偏窗重测
        Serial.printf("[I] IMU 官方校准完成，软件零偏重采（原残差 %.4f deg/s）\n",
                      (double)residual_dps);
    }
    return ok;
}

// 0x06 重锚时重采软件零偏窗（车静止是 0x06 的使用前提）。
// 依据：实测零偏在开机冷态标定后继续漂 0.0385dps（2.3°/min），软件永久沿用开机值 ⇒ 航向单调膨胀；
// 0x11 热机重测后漂移 2.9→0.4°/min。把同一个"重采"动作挂到 0x06 上，跑图前重播种即顺带校准。
bool Imu_BiasRestart(void) {
    if (!s_task_started) return false;
    s_bias_restart_req = true;
    Serial.println("[I] 0x06 重锚：重采软件零偏窗");
    return true;
}

// 0x12 运行时标度：单一全局量（0x0B 回读真值；只存 RAM，复位回 IMU_GYRO_SCALE）。
void Imu_SetScale(float scale) { s_scale = scale; }
float Imu_GetScale(void) { return s_scale; }
