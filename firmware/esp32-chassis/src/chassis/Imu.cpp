// ── 航向：IWT603 纯陀螺 Z 轴积分（策略 + 硬件面唯一实现）───────────────────
// 职责：IMU 上电配置与数据泵（devices/imu_iwt603 协议层）＋ 开机静止零偏 ＋
//       陀螺角速度投影到重力垂直轴后积分成航向 yaw(rad)；对外只给
//       yaw / 垂直轴角速度 / 单一运行时标度 / 官方校准。
// 单位与坐标系：yaw rad，物理逆时针为正（右手 +Z），开机起连续累积、永不重置；
//       rate deg/s（零偏已扣、标度已乘）。与场地视觉航向的关系由 Map 换算。
// 依赖：devices/imu_iwt603（WIT 私有协议，UART1=GPIO15/16）、FreeRTOS。
// 禁止：磁力计融合、振动分桶、陈旧检测、frame_cnt 节流、安装方向自动判定——
//       垂直轴符号固定 IMU_VERT_SIGN，采样/积分只看 IMU_RATE_PERIOD_MS 节拍上的新陀螺样本。
// 零偏链（唯一权威 = 软件侧；模块 GZOFFSET 只在 0x11 显式流程里读-改-写）：
//   ① 开机窗/重采窗给初值：窗必须通过"有效窗"判据（样本数 + 窗内极差）才结算，否则作废重开；
//   ② 结算后**继续在线微调**：每 IMU_BIAS_TRACK_MS 用同一判据的残差窗把零偏朝真实零点推 K 步。
// 只有①没有②时，零偏被冻结在一个 1.5s 窗均值上，而该均值的次间散布可达 1 个模块 LSB
// （0.061 dps = 3.66°/min）⇒ 静止 yaw 以恒定速率单调膨胀（2026-10-23 实机复现并定位）。
// 判据只看陀螺信号（样本数/极差/残差均值），不看车辆状态，不是运行时保护。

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

// 静止零偏窗（唯一零偏权威 = 软件侧；模块 GZOFFSET 只在 0x11 显式流程里被读-改-写）
static float    s_bias_dps;        // 当前生效的软件零偏（垂直轴，deg/s）
static bool     s_bias_valid;      // 已有可用零偏（首个窗完成后置位；积分用）
static bool     s_bias_collecting; // 窗进行中（重采期间用旧零偏继续积分，窗满才切换）
static uint32_t s_bias_window_ms;  // 本窗长度（开机窗 IMU_BIAS_MS / 重采窗 IMU_BIAS_RECAL_MS）
static double   s_bias_sum;
static uint32_t s_bias_n;
static uint32_t s_bias_t0_ms;      // 零偏窗起点 = 第一个有效样本的 millis（不以初始化耗时计）
static float    s_bias_min;        // 窗内样本极值（有效窗判据：极差 = max − min）
static float    s_bias_max;
static volatile uint32_t s_bias_gen;       // 窗结算/在线微调换值 +1（KF 残差状态据此归零）
static volatile bool s_bias_restart_req;   // 命令任务置位 → 采样任务开重采窗

// 在线微调窗（残差口径，与积分同源；窗永远在跑，结算后原地重开）
static double   s_trk_sum;
static uint32_t s_trk_n;
static float    s_trk_min;
static float    s_trk_max;
static uint32_t s_trk_t0_ms;
static uint32_t s_trk_rej;         // 连续被拒次数（诊断：环境变吵时微调会静默失效）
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
// 模块 GZOFFSET（0x0A）按"读回旧值 → 增量写 → 回读校验"处理：该寄存器是**绝对**偏移量，
// 旧写法写 -残差（隐含"旧值=0"）会把上一次的 trim 换成另一个值；读不回就拒绝写。
// 契约：调用时车必须完全静止（调用方保证）；残差来自已结算的软件零偏窗（调用方保证）。
static bool imu_device_calibrate(float vert_bias_dps) {
    if (!s_device_ok) return false;

    uint16_t rb[4];
    if (!iwt603_read_reg(IWT_REG_GZOFFSET, rb, 300)) {
        Serial.println("[I!] IWT603 GZOFFSET 回读失败：拒绝写入（黑箱不可验证）");
        return false;
    }
    const int32_t off_cur = (int16_t)rb[0];
    int32_t off_new = off_cur - (int32_t)lroundf(vert_bias_dps * 10000.0f);
    off_new = constrain(off_new, -32768, 32767);
    if (off_new == off_cur) {
        Serial.printf("[I] IWT603 GZOFFSET 无需改（残差 %.4f dps 不足 1 个寄存器单位）\n",
                      (double)vert_bias_dps);
        return true;
    }
    if (!iwt603_write_reg(IWT_REG_GZOFFSET, (uint16_t)(int16_t)off_new)) {
        Serial.println("[I!] IWT603 GZOFFSET write FAILED");
        return false;
    }
    uint16_t rb2[4];
    const bool rb_ok = iwt603_read_reg(IWT_REG_GZOFFSET, rb2, 300);
    const int32_t off_rb = rb_ok ? (int32_t)(int16_t)rb2[0] : -99999;
    Serial.printf("[I] IWT603 GZOFFSET %ld -> %ld (残差 %.4f dps) 回读=%ld 校验=%s\n",
                  (long)off_cur, (long)off_new, (double)vert_bias_dps,
                  (long)off_rb, (off_rb == off_new) ? "OK" : "MISMATCH");
    return rb_ok && off_rb == off_new;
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

// 微调窗清零。零偏窗开/结算都是"零偏权威换值"：微调窗里积累的残差是相对**旧零偏**算的，
// 跨代使用就等于把旧代残差加到新零偏上（实机跨代一次 +0.0038 dps = 0.23°/min，理论上限
// K·IMU_BIAS_STILL_MEAN_DPS = 0.075 dps = 4.5°/min）。换值即清零。
static void imu_bias_track_reset(void) {
    s_trk_sum = 0.0;
    s_trk_n = 0;
    s_trk_t0_ms = 0;
}

// 开一个零偏窗（window_ms = IMU_BIAS_MS 开机 / IMU_BIAS_RECAL_MS 重采）。
// 不动 s_last_gyro_us：重采期间积分继续用旧零偏，样本间隔连续，不产生 dt 空洞。
static void imu_bias_begin(uint32_t window_ms) {
    imu_bias_track_reset();
    s_bias_sum = 0.0;
    s_bias_n = 0;
    s_bias_t0_ms = 0;    // 由首个有效样本设置（见 imu_bias_collect）
    s_bias_min = 0.0f;
    s_bias_max = 0.0f;
    s_bias_window_ms = window_ms;
    s_bias_collecting = true;
}

// 零偏窗结算：窗到期取均值，但**必须先通过"有效窗"判据**（样本数 + 窗内极差）。
// 没通过的窗一律作废重开（沿用旧零偏继续积分），绝不把含转动/扰动/上电瞬态的均值冻成零偏。
// 结算即换值：s_bias_dps 是单个 float 写，读侧只看到旧值或新值，不需要锁。
static void imu_bias_finish(void) {
    const float span = s_bias_max - s_bias_min;
    if (s_bias_n < IMU_BIAS_MIN_N || span > IMU_BIAS_STILL_SPAN_DPS) {
        Serial.printf("[I!] 零偏窗作废（n=%u, 极差 %.3f dps）⇒ 重开窗；沿用零偏 %.4f\n",
                      (unsigned)s_bias_n, (double)span, (double)s_bias_dps);
        imu_bias_begin(s_bias_window_ms);
        return;
    }
    s_bias_dps = (float)(s_bias_sum / (double)s_bias_n);
    s_bias_valid = true;
    s_bias_collecting = false;
    imu_bias_track_reset();   // 零偏换值 ⇒ 微调窗作废重开（不跨代用残差）
    ++s_bias_gen;
    Serial.printf("[I] gyro bias = %.4f deg/s (n=%u, window=%ums, gen=%lu, span=%.3f)\n",
                  (double)s_bias_dps, (unsigned)s_bias_n, (unsigned)s_bias_window_ms,
                  (unsigned long)s_bias_gen, (double)span);
}

// 采样一帧垂直轴角速度进零偏窗；窗口到期即结算。
static void imu_bias_collect(float vert_dps, uint32_t now_ms) {
    // 窗口对齐到样本流：起点=第一个有效样本。旧写法在设备初始化前就起表，1500ms 窗口
    // 可能只收到十几帧（实机日志 n=14），均值不可信。
    if (s_bias_n == 0) { s_bias_t0_ms = now_ms; s_bias_min = vert_dps; s_bias_max = vert_dps; }
    if (vert_dps < s_bias_min) s_bias_min = vert_dps;
    if (vert_dps > s_bias_max) s_bias_max = vert_dps;
    s_bias_sum += vert_dps;
    s_bias_n++;
    if (now_ms - s_bias_t0_ms >= s_bias_window_ms) imu_bias_finish();
}

// ── 在线零偏微调（零偏是慢变量，不是常量）────────────────────────────
// 窗口内累积"已扣零偏"的原始残差（与积分同源）。窗满且窗仍是静止窗（样本数/极差/|残差均值|
// 三项）时，零偏朝真实零点推 K 步：bias ← bias + K·mean。
// 这是"模块零点会变"这一物理事实的唯一正确表达：它让零偏脱离模块 1 LSB 量化栅格（冻结常量
// 永远落在栅格上，实测同版固件两次上电冻出 −0.0339/−0.1051 dps、漂移 −1.54/+2.60 °/min），
// 并跟随模块暖机/状态相关的慢漂。判据与零偏窗同源，只处理传感器信号，不做车辆状态判断。
static void imu_bias_track(float resid_dps, uint32_t now_ms) {
    if (s_trk_n == 0) { s_trk_t0_ms = now_ms; s_trk_min = resid_dps; s_trk_max = resid_dps; }
    if (resid_dps < s_trk_min) s_trk_min = resid_dps;
    if (resid_dps > s_trk_max) s_trk_max = resid_dps;
    s_trk_sum += resid_dps;
    s_trk_n++;
    if (now_ms - s_trk_t0_ms < (uint32_t)IMU_BIAS_TRACK_MS) return;

    const uint32_t n = s_trk_n;
    const float mean = (float)(s_trk_sum / (double)n);
    const float span = s_trk_max - s_trk_min;
    s_trk_sum = 0.0;
    s_trk_n = 0;

    // |mean| ≤ IMU_BIAS_STILL_MEAN_DPS：真实转动（起步即几十 dps）不可能落进来，
    // 只有零偏残差才在这个量级；极差上限挡住振动/被撞的窗。
    if (n >= IMU_BIAS_MIN_N && span <= IMU_BIAS_TRACK_SPAN_DPS &&
        fabsf(mean) <= IMU_BIAS_STILL_MEAN_DPS) {
        s_trk_rej = 0;
        const float step = IMU_BIAS_TRACK_K * mean;
        if (fabsf(step) >= IMU_BIAS_TRACK_STEP_MIN_DPS) {
            s_bias_dps += step;
            ++s_bias_gen;   // 零偏换值 ⇒ KF 的残差零偏归零（同一物理量只允许一个权威）
            // 限流（2026-10-29）：微调每 ~3s 一次，逐条打印会把日志环冲满，导致臂/事务等
            // 真正的事件行被挤掉、现场无法定位。改为"零偏变化 >0.02 dps 或每 60s"才打。
            static uint32_t s_bias_log_ms = 0;
            static float    s_bias_log_dps = 0.0f;
            const bool log_now = (millis() - s_bias_log_ms >= 60000u) ||
                                 (fabsf(s_bias_dps - s_bias_log_dps) >= 0.02f);
            if (log_now) {
                s_bias_log_ms = millis();
                s_bias_log_dps = s_bias_dps;
                Serial.printf("[I] 零偏在线微调 %+.4f ⇒ %.4f dps (残差均值 %+.4f, n=%u, span=%.3f, gen=%lu)\n",
                              (double)step, (double)s_bias_dps, (double)mean,
                              (unsigned)n, (double)span, (unsigned long)s_bias_gen);
            }
        }
    } else {
        // 被拒 = "这一段不是静止"（转动/振动/被撞）。长期被拒 ⇒ 零偏退化成冻结常量，
        // 而日志上原本看不出来；所以首次被拒 + 每 15 次记一行（限流，跑动期不刷屏）。
        if (s_trk_rej == 0 || (s_trk_rej % 15) == 0)
            Serial.printf("[I!] 微调窗被拒（n=%u, |残差均值| %.3f, 极差 %.3f dps, 连续第 %lu 次）：本窗不动零偏\n",
                          (unsigned)n, (double)fabsf(mean), (double)span,
                          (unsigned long)(s_trk_rej + 1));
        ++s_trk_rej;
    }
}

// ── 采样/积分任务：2ms 节拍；每拍泵数据，只有新陀螺样本推进积分 ─────────────
static void imu_task(void *arg) {
    (void)arg;
    TickType_t last_wake = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(IMU_RATE_PERIOD_MS));

        // 重采请求：开一个重采窗；期间用旧零偏继续积分（旧写法窗内不积分 ⇒ 0x06 后丢首步转角）。
        if (s_bias_restart_req) {
            s_bias_restart_req = false;
            imu_bias_begin(IMU_BIAS_RECAL_MS);
        }

        if (!imu_device_poll()) continue;   // 积分只由新陀螺样本推进

        s_ok = true;
        s_last_sample_ms = millis();
        const uint32_t now_us = micros();
        const float vert_dps = imu_vert_axis_dps();

        const uint32_t now_ms = millis();
        if (s_bias_collecting) imu_bias_collect(vert_dps, now_ms);

        // 只有"首个零偏窗完成前"才不积分：那时没有旧零偏可用（重采不会走到这里）。
        if (!s_bias_valid) {
            s_last_gyro_us = now_us;
            continue;
        }

        const float resid_dps = vert_dps - s_bias_dps;
        // 在线微调窗只在没有标定窗在跑时推进：同一段样本不被两个窗重复消费。
        if (!s_bias_collecting) imu_bias_track(resid_dps, now_ms);

        if (s_last_gyro_us != 0) {
            // 纯陀螺积分：rate = 残差 × 单一标度；dt 用相邻样本的实测间隔（含丢帧间隔）。
            const float dt_s = (float)(now_us - s_last_gyro_us) * 1e-6f;
            if (dt_s > 0.0f) {
                const float rate_dps = resid_dps * s_scale;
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

    s_bias_dps = 0.0f;
    s_bias_valid = false;
    s_bias_collecting = false;
    s_bias_gen = 0;
    s_bias_min = 0.0f;
    s_bias_max = 0.0f;
    s_trk_sum = 0.0;
    s_trk_n = 0;
    s_trk_t0_ms = 0;
    s_trk_rej = 0;

    if (!imu_device_init()) return false;   // 串口自适应/寄存器配置可能耗时数百 ms
    imu_bias_begin(IMU_BIAS_MS);            // 设备就绪后才开零偏窗（窗口再对齐到首个样本）

    s_task_started = xTaskCreatePinnedToCore(imu_task, "imu", IMU_TASK_STACK, NULL,
                                             IMU_TASK_PRIO, NULL, IMU_TASK_CORE) == pdPASS;
    if (!s_task_started) return false;
    Serial.printf("[I] IMU 采样任务启动: %dms 节拍, 零偏窗 %dms, 在线微调 %dms×K=%.2f, sign=%+.0f, scale=%.4f\n",
                  IMU_RATE_PERIOD_MS, IMU_BIAS_MS, IMU_BIAS_TRACK_MS, (double)IMU_BIAS_TRACK_K,
                  (double)IMU_VERT_SIGN, (double)IMU_GYRO_SCALE);
    return true;
}

float Imu_YawRad(void) { return s_yaw_rad; }
uint32_t Imu_LastSampleMs(void) { return s_last_sample_ms; }
float Imu_RateDps(void) { return s_rate_dps; }
bool Imu_Ok(void) { return s_ok; }

// 0x11 官方陀螺校准：模块寄存器走"读回 → 增量写 → 回读校验"，随后软件零偏窗重采。
// 契约：调用时车必须完全静止（调用方保证）。
// 无可用残差（首个零偏窗还没结算）时拒绝写入 —— 旧写法此时写 0，会把模块里已有的 trim 抹平。
bool Imu_CalibrateGyro(void) {
    if (!s_task_started) return false;
    if (!s_bias_valid) {
        Serial.println("[I!] 零偏窗未结算：拒绝写模块 GZOFFSET（不拿 0 当残差）");
        return false;
    }
    const float residual_dps = s_bias_dps;
    const bool ok = imu_device_calibrate(residual_dps);
    if (ok) {
        delay(300);                  // 寄存器写入落定后再开窗（不把写入瞬态采进新零偏）
        s_bias_restart_req = true;   // 模块零偏已变 → 软件零偏窗重采（长窗）
        Serial.printf("[I] IMU 官方校准完成，软件零偏重采（写入残差 %.4f deg/s）\n",
                      (double)residual_dps);
    }
    return ok;
}

// 重采软件零偏窗（IMU_BIAS_RECAL_MS）：0x03/0x06 这类"操作者声明静止"的手势上调用。
// 只重采软件零偏（唯一权威），不写模块寄存器；重采期间积分不中断，窗满原子切换。
// 依据（2026-10-23 实机 + 只读审计）：单次 1500ms 窗（n≈123）的均值噪声极限 ≈±0.5°/min；
// 且开机窗的现场（模块刚上电/四轮使能前后/未热机）与运行态可差 1 LSB=3.66°/min ⇒
// "冻结一个开机窗的值"就是静止漂移在 0.05~3.5°/min 之间抽签的来源。
bool Imu_BiasRestart(void) {
    if (!s_task_started) return false;
    s_bias_restart_req = true;
    Serial.printf("[I] 重采软件零偏窗 %dms（不写模块寄存器）\n", (int)IMU_BIAS_RECAL_MS);
    return true;
}

uint32_t Imu_BiasGeneration(void) { return s_bias_gen; }
float Imu_BiasDps(void) { return s_bias_dps; }

// 0x12 运行时标度：单一全局量（0x0B 回读真值；只存 RAM，复位回 IMU_GYRO_SCALE）。
void Imu_SetScale(float scale) { s_scale = scale; }
float Imu_GetScale(void) { return s_scale; }
