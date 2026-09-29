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
#include "devices/imu_e56_i2c/i2c_module.h"
#include "devices/imu_e56_i2c/imu_e56_i2c.h"
}

// 低频诊断输出（默认关；排障时 -DIMU_DEBUG=1 打开，1Hz 打印陀螺Z/积分航向）
#ifndef IMU_DEBUG
#define IMU_DEBUG 0
#endif

// 轮询周期 = 4ms(250Hz)。快通道只读陀螺、慢通道读全量。
// 【2026-09-28 双读对照实验定案 + 采样保持修复】本模块 I2C 陀螺寄存器按内部 ~100Hz
// 更新，**两次更新之间读它返回 0（不是保持上一值）**。同一颗 IMU 同时接 I2C 与 UART 实测：
//   250Hz 直接积分 → 转动期仅 ~40% 读到非零 → 只积到真实角度的 36%（旧固件实机手转
//     90° 只出 35°；GYRO_COARSE_SCALE=2.62 当年就是补这个——采样的遮羞布，随工况漂）；
//   100Hz 轮询 → 与 UART 逐样本相同，但等于模块更新率，相位漂移会偶发读 0
//     （车机实测 90°手转只积 75.9°）。
// 【正解】读取率保持高频（航向反馈不掉速、不拖慢控制环致振荡），把"读到的 0"按上面
//   euler 同一套处理：**视为"无新样本"，保持上一有效样本**；连续 IMU_HOLD_TIMEOUT_MS
//   无新样本才判静止归零。实现在 imu_update 的陀螺采样保持段。
#define IMU_GYRO_POLL_MS 13     // 快通道：陀螺 ~77Hz（必须 < 模块 100Hz 更新率，否则读到 0）
#define IMU_HOLD_TIMEOUT_MS 30  // 陀螺采样保持超时(ms)：超过则判静止归零
// 【2026-09-28 车机实测】采样保持会放大漂移：全速率积分 裸-2.20° vs 保持-8.95°（×4）。
// 根因：250Hz 轮询 100Hz 模块 → 2/3 读数是 0，只能靠"保持"填，填法不保真。
// 正解=轮询降到 <100Hz（每读皆新样本），保持整段停用。
#define IMU_HOLD_EN 0           // 采样保持开关（0=停用，配合 IMU_GYRO_POLL_MS<10ms 时勿开）
// 【2026-09-28】振动整流抑制：平移/晃动时陀螺有 ~-0.08dps(≈-5°/min) 的净直流（同号=整流签名，
// AGENTS.md 亦记过）。低通后仍是直流、而真转向是几十 dps → 用低通幅度门控：低于门限判"无净旋转"、
// 冻结航向积分。纯软件、只用陀螺（不依赖 euler/acc）。
#define IMU_RATE_LPF_A    0.02f  // 低通系数（250Hz 采样 ≈0.2s 时间常数）
#define IMU_RATE_GATE_DPS 1.0f   // 低通转速门限(dps)：低于此冻结积分
#define IMU_POLL_MS     40      // 慢通道：全量 acc/mag/quat/baro（25Hz）
#define IMU_RAD2DEG     57.2957795f

// ── 陀螺标度 = 1.0（标度本就正确，勿再加大）──────────────────
// 【2026-09-28 双读对照实验定案】I2C 与 UART 同一时刻读到**逐样本完全相同**的陀螺值；
// 100Hz 轮询下两路积分一致(手转90°：i2c 89.4° vs uart 90.9°，比值 0.98)。
// → 标度本来就对；2.62 从来不是标度修正，而是补偿 250Hz 轮询丢掉的 60% 样本。
// 采样修好后必须回 1.0；残余 ~1% 交实机转向标定(0x12 在线通道)精修。
#define GYRO_COARSE_SCALE 1.0f
// 一次性：上电清掉模块用户数据（清坏掉的校准）。确认恢复后改回 0。
#define IMU_RESET_USER_DATA_ONCE 0
// 临时诊断开关（默认关；排查"摇车/运动航向漂、积分间隔异常"时置 1）：
//   [IG] 每秒陀螺/姿态/航向统计、[ID] 积分间隔异常、快慢通道读耗时、rawYaw 对照
// 注意 [ID] 保留常开（只在异常时打印，属于安全网）。
#define IMU_DIAG 0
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
#if IMU_DIAG
static float    yaw_raw_rad = 0.0f;    // 【诊断对照】直接用 gyr[2] 的积分（不投影）
#endif
static float    gyr_bias = 0.0f;       // Z 轴零偏（开机静止采样均值，单位 °/s）
static float    rate_lpf_dps = 0.0f;   // 低通角速度（判"真旋转"用，抗振荡整流）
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
static uint32_t last_poll_ms = 0;      // 上次【全量】轮询时刻
static uint32_t last_fast_ms = 0;      // 上次【快通道：陀螺+欧拉】轮询时刻
#if IMU_DIAG
// 读耗时诊断（定位"轮询把主循环吃满"）
static uint32_t read_fast_us_max = 0, read_full_us_max = 0;
#endif
static uint32_t last_gyro_ms = 0;      // 上次积分时刻（积分 dt 用实测间隔）
// 积分间隔诊断（2026-09-27）：dt 拉长说明主循环被阻塞（CAN tx 超时/I2C 失败/
// Serial 阻塞）。dt>=0.5s 的那段旋转旧代码直接丢弃 → 陀螺少算转角 → 闭环让车
// 物理多转 → 后续平移方向偏，且 odom 看不出来。这里只统计+打印，先不打行为。
static uint32_t gyro_dt_max_ms = 0;    // 最大积分间隔
static uint32_t gyro_gap_cnt = 0;      // dt > 1.5×轮询周期 的次数
static uint32_t gyro_drop_cnt = 0;     // dt >= 500ms 被丢弃的次数
static uint32_t gyro_drop_ms = 0;      // 被丢弃的总时长
static float    gyr_hold[3] = {0.0f, 0.0f, 0.0f};  // 陀螺采样保持（0 视为无新样本）
static uint32_t gyr_hold_ms = 0;
static float    gyr_raw_pre[3] = {0.0f,0.0f,0.0f};  // 【临时诊断】保持前的裸陀螺(dps)
static double   acc_raw_gz = 0.0, acc_held_gz = 0.0;  // 【临时诊断】全速率累加积分(dps*s)
static uint32_t acc_last_us = 0;
static uint32_t gz_reads = 0, gz_zero = 0;            // 【临时诊断】陀螺读次数 / 读到全 0 次数
static float    rate_lpf = 0.0f;       // 垂直轴转速低通（门控用）
// 【临时诊断 2026-09-28】晃动漂移成分累计（1s 窗口）
static double   shk_gx=0, shk_gy=0, shk_gz=0, shk_vr=0, shk_agx=0, shk_agy=0, shk_agz=0;
static uint32_t shk_n=0;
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
//  【2026-09-27 定稿】改用调试台在线微调通道（0x12 写 / 0x0B 回读）逐轮物理实测：
//   车头对正 + 每轮只改一个数 + 转完物理量车头。CW 段读数 1.0068→超转1°、
//   1.0096→欠转5°（标度越大越欠转），最终两方向各自收敛到：
#define GYRO_SCALE_CW  0.9904f   // 用户 CW（物理顺时针，gyr[2]<0）
#define GYRO_SCALE_CCW 0.9600f   // 用户 CCW（物理逆时针，gyr[2]>0）

// ── 【2026-09-27 根治】方向相关标度只能对"真旋转"生效 ─────────────
// 原实现按【瞬时 rate 的符号】逐样本选标度。两个标度不对称
// (1.0068 vs 0.9984 = +0.68% / −0.16%)，等价于叠加了一项 −0.0042×|rate|：
// 任何零均值振荡（手摇车、轮子振动、陀螺噪声）都会被【整流】成净航向漂移
//   实测：手摇车前后晃、车体朝向没变，航向却持续变；平移时恒有 ~−0.03°/s
//   （四个平移方向同号 → 是整流，不是标度、不是方向）。
// 修法：用低通后的角速度判方向，且 |低通转速| 达到门限才认作"真旋转"；
// 静止/振动/噪声段用中性标度（两标度均值），不再整流。
#define IMU_DIR_LPF_A     0.05f    // 低通系数（按 25Hz 标定，仅补偿开启时用）
#define IMU_DIR_MIN_DPS   4.0f     // |低通转速| ≥ 该值才用方向相关标度
#define GYRO_SCALE_MID    0.9752f  // 非旋转段中性标度 = (0.9904+0.9600)/2（补偿开启时未用）

// ── 运行时可调标度（0x12 SET_GYRO_SCALE）──────────────────────────
// 微调时不想每改一个数就烧一次固件：初值取上面的宏，运行时从串口改。
// 只存 RAM（复位回宏值），且由固件主动上报 0x0B 回读——"桥里缓存的值"
// 一定会被 ESP32 复位坑到，所以真值只认固件报回来的。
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

// ── 方向相关标度补偿：已关闭（2026-09-27）────────────────────────
// 它是在旧条件下（25Hz 采样、慢速旋转、静止标定）拟合出来抵消"运动诱发零偏"的。
// 采样率提到 250Hz、双通道轮询后，这套按瞬时符号选标度的补偿匹配不上当前时序，
// 实测导致转向【极度过冲】（原地 360° 用时从 20.5s 涨到 50.6s、且位置漂 26mm）。
// 现改为统一标度 1.0（模块自身已做过官方 0x70 零偏/标度校准），补偿整体关闭。
// 【2026-09-28 实证关闭】PC 直连实测：净转角≈0 的晃动 50s，此补偿开(逐样本按符号
// 选 0.96/0.9904 非对称标度)把整流成 −4.4°；关闭(统一 1.0)只 −0.3°(≈裸陀螺)。
// 晃动整流的病灶就是这套非对称标度，故关闭。真旋转标度残差(~1%)由实机转向标定处理，
// 不在此逐样本乘方向标度(会把振动整流成航向漂)。需复现旧行为再改回 1。
#define IMU_DIR_SCALE_COMP 0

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
    const bool full_due = (last_poll_ms == 0) || ((now - last_poll_ms) >= IMU_POLL_MS);
    const bool fast_due = (last_fast_ms == 0) || ((now - last_fast_ms) >= IMU_GYRO_POLL_MS);
    if (!full_due && !fast_due) return;

    if (full_due) {
        // ── 慢通道：全量读取 ─────────────────────────────────
        last_poll_ms = now;
#if IMU_DIAG
        const uint32_t t_full0 = micros();
#endif
        imu_measurement_t m;
        if (!imu_read_once(&m)) {
            imu.bad_cnt++;  // I2C 读失败：不计入 frame_cnt → mecanum 的掉线检测会触发
            imu_ok = false;
            return;
        }
        imu_ok = true;
#if IMU_DIAG
        { const uint32_t d = micros() - t_full0; if (d > read_full_us_max) read_full_us_max = d; }
#endif

        // 加速度/磁场/四元数/欧拉角单位与旧 UART 版一致，直接搬
        memcpy(imu.acc,  m.accel, sizeof imu.acc);
        memcpy(imu.mag,  m.mag,   sizeof imu.mag);
        memcpy(imu.quat, m.quat,  sizeof imu.quat);
        // 欧拉只用于"垂直轴投影"的姿态，变化很慢；模块在高速连读时会间歇性回全 0
        // （实测 250Hz 连读每几秒出现一次 (0,0,0)），故只在非全零时接受更新。
        if (m.euler[0] != 0.0f || m.euler[1] != 0.0f || m.euler[2] != 0.0f) {
            memcpy(imu.euler, m.euler, sizeof imu.euler);
        }
        memcpy(imu.baro, m.baro,  sizeof imu.baro);
        // 陀螺单位换算：I2C 驱动给的是 rad/s，旧 UART 协议是 °/s，
        // 下游（零偏/标度/积分）全部按 °/s 标定，这里换算回来保持完全一致。
        for (int i = 0; i < 3; i++) imu.gyr[i] = m.gyro[i] * IMU_RAD2DEG * gyro_scale_coarse;

        // ── 安装方向判定（只吃全量通道的 acc.z）──────────────
        if (!mount_done) {
            if (mount_t0_ms == 0) mount_t0_ms = now;
            mount_acc_z_sum += imu.acc[2];
            mount_n++;
            if ((now - mount_t0_ms) >= IMU_MOUNT_MS) mount_settle();
        }
        imu.frame_cnt++;   // frame_cnt 语义仍是 25Hz（下游 frame_cnt>50≈2s 按此标定）
    } else {
        // ── 快通道：只读陀螺（航向积分唯一需要的量）──────────
        // 欧拉不走快通道：姿态变化慢，且模块高速连读会间歇回 0；用慢通道的缓存值。
        last_fast_ms = now;
#if IMU_DIAG
        const uint32_t t_fast0 = micros();
#endif
        float g[3];
        if (IMU_I2C_ReadGyroscope(g) != 0) {
            imu.bad_cnt++;
            imu_ok = false;
            return;
        }
        imu_ok = true;
#if IMU_DIAG
        { const uint32_t d = micros() - t_fast0; if (d > read_fast_us_max) read_fast_us_max = d; }
#endif
        gz_reads++;
        if (g[0] == 0.0f && g[1] == 0.0f && g[2] == 0.0f) gz_zero++;   // 【诊断】无新样本
        for (int i = 0; i < 3; i++) imu.gyr[i] = g[i] * IMU_RAD2DEG * gyro_scale_coarse;
    }

    // 反装时仅"显示用欧拉航向"取反；陀螺改走下面的垂直轴投影（不再单纯反号）。
    if (mount_upside_down) {
        imu.euler[2] = -imu.euler[2];
    }

    gyr_raw_pre[0]=imu.gyr[0]; gyr_raw_pre[1]=imu.gyr[1]; gyr_raw_pre[2]=imu.gyr[2];
    // ── 陀螺采样保持【2026-09-28 根治】────────────────────────────────
    // 模块 I2C 在两次内部更新(~100Hz)之间读陀螺返回 0，**那 0 是"无新样本"不是"速度为 0"**。
    // 直接积分会把 ~60% 转角当 0 丢掉。这里全零→保持上一有效样本；持续超时→判静止归零。
    // 与上面 euler 的"非全零才接受更新"是同一套对模块行为的处理。
#if IMU_HOLD_EN
    if (imu.gyr[0] != 0.0f || imu.gyr[1] != 0.0f || imu.gyr[2] != 0.0f) {
        gyr_hold[0] = imu.gyr[0]; gyr_hold[1] = imu.gyr[1]; gyr_hold[2] = imu.gyr[2];
        gyr_hold_ms = now;
    } else if ((now - gyr_hold_ms) > IMU_HOLD_TIMEOUT_MS) {
        gyr_hold[0] = gyr_hold[1] = gyr_hold[2] = 0.0f;
    }
    imu.gyr[0] = gyr_hold[0]; imu.gyr[1] = gyr_hold[1]; imu.gyr[2] = gyr_hold[2];
#endif

    // 【临时诊断】全速率累加：裸(保持前) gz 与 保持后 gz 各自积分，定量"保持放大"
    {
        const uint32_t us = micros();
        if (acc_last_us) {
            const float dt = (float)(us - acc_last_us) * 1e-6f;
            if (dt > 0.0f && dt < 0.5f) {
                acc_raw_gz  += (double)gyr_raw_pre[2] * dt;
                acc_held_gz += (double)imu.gyr[2]     * dt;
            }
        }
        acc_last_us = us;
    }

    // ── 垂直轴角速度：用姿态投影（取代直接用 gyr[2]）【2026-09-27 根治】──
    // 车体/IMU 的 Z 轴相对重力垂直轴只要歪一点（实测 roll≈176.2°、pitch≈−4.9°，
    // 偏离 ~4~5°），绕【世界水平轴】的俯仰/横滚就会漏进 gyr[2]：实测摇车时
    // gz 出现 ±6°/s、34s 累计 +5.76° 假航向。正确做法是把三轴角速度投影到真正
    // 的垂直轴（重力参考，roll/pitch 不受磁力计污染）：
    //   ω_v = −gx·sinθ + gy·sinφ·cosθ + gz·cosφ·cosθ
    // 水平正装 → gz；反装(φ≈180°) → −gz（原符号约定自动得出）。
    // 纯偏航时 gx≈gy≈0，roll/pitch 的偏置不影响结果，工程上很稳。
    // 符号用【安装方向标志】定（acc.z 判定，稳健；不依赖模块姿态——实测 0x70 校准
    // 会把模块姿态参考清零，roll 从 180° 变 0°，纯靠姿态定符号会翻）。
    // 姿态只用于"倾斜修正"那一项；姿态不可信时（roll/pitch≈0）该项自然退化为 gz。
    float vert_rate_dps = 0.0f;
    {
        const float roll = imu.euler[0], pitch = imu.euler[1];   // 弧度
        const float sr = sinf(roll), cr = cosf(roll);
        const float sp = sinf(pitch), cp = cosf(pitch);
        // 【勿再加安装方向因子】roll≈180° 时 cos(roll) 已经是负值，反装的重力方向
        // 已由投影自动处理；再加一次 m=-1 会双重取反（实测符号反、车倒着转）。
        vert_rate_dps = -imu.gyr[0] * sp + imu.gyr[1] * sr * cp
                        + imu.gyr[2] * cr * cp;
    }

    // ── 陀螺垂直轴符号修正【2026-09-28 实测定案】──────────────────────
    // 约定：物理顺时针(用户CW)应使 heading **增大**（heading=origin−∫vert_rate，故需 vert_rate<0）。
    // 本模块经上位机重置 + 重装后实测符号相反：已知方向手转(物理CW→heading 减小)，
    // 且 TURN 90° 原地跑飞(正反馈)。A/B 证明**原版固件同样跑飞**→与采样修复无关，纯符号问题。
    // 取反以恢复与场地系/控制环一致的符号。根因很可能同 AGENTS.md 所记：重置清零了姿态参考、
    // 使"判反装 + 投影定符号"失效；故此处按实测显式修正，不依赖 euler/acc。
    vert_rate_dps = -vert_rate_dps;

    // 陀螺仪航向积分：开机静止采样 2 秒做零偏，之后按实测间隔积分 Z 轴角速度
    if (!gyr_bias_done) {
        if (bias_t0_ms == 0) bias_t0_ms = now;
        const float gz = vert_rate_dps;   // 用投影后的垂直轴角速度采零偏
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
            const uint32_t dt_ms = now - last_gyro_ms;
            if (dt_ms > gyro_dt_max_ms) gyro_dt_max_ms = dt_ms;
            if (dt_ms > (IMU_POLL_MS * 3u) / 2u) gyro_gap_cnt++;
            const float dt = (float)dt_ms * 0.001f;
            if (dt > 0.0f && dt < 0.5f) {   // 丢弃异常大间隔（掉帧/阻塞）
#if IMU_DIAG
                // 【诊断对照】原始机体系 Z 的积分（用于分辨"投影用错轴"还是"陀螺/标度"）
                yaw_raw_rad += (imu.gyr[2] - gyr_bias) * dt * 0.01745329252f;
#endif
                const float rate = vert_rate_dps - gyr_bias;
#if IMU_DIR_SCALE_COMP
                // 原设计：按机体系 Z 的【瞬时符号】选方向相关标度。整流量 = ∫|rate|，
                // 与采样率无关，故在 250Hz 下与当年 25Hz 标定的效果一致。
                const float gs = (rate >= 0.0f) ? gyro_scale_ccw : gyro_scale_cw;
#else
                const float gs = 1.0f;   // 补偿关闭：统一标度
#endif
                // 【2026-09-28 用户要求】速率门控已删除：直接积分，不再冻结任何转角
                yaw_gyro_rad += rate * dt * 0.01745329252f * gs;
                shk_gx += imu.gyr[0]; shk_gy += imu.gyr[1]; shk_gz += imu.gyr[2];
                shk_vr += vert_rate_dps;
                shk_agx += fabsf(imu.gyr[0]); shk_agy += fabsf(imu.gyr[1]); shk_agz += fabsf(imu.gyr[2]);
                shk_n++;
            } else if (dt >= 0.5f) {
                gyro_drop_cnt++;            // 这段旋转被丢掉了（旧行为，先不动）
                gyro_drop_ms += dt_ms;
            }
        }
        last_gyro_ms = now;
    }

    // 【临时诊断 2026-09-28】50Hz 原始数据 dump（车机真实数据，回桌面重放用）
    {
        static uint32_t rd_ms = 0;
        if ((now - rd_ms) >= 20) {
            rd_ms = now;
            Serial.printf("[RAW] %u %.2f %.2f %.2f | %.2f %.2f %.2f | %.3f %.3f %.3f | %.1f %.1f\n",
                (unsigned)now,
                gyr_raw_pre[0], gyr_raw_pre[1], gyr_raw_pre[2],
                imu.gyr[0], imu.gyr[1], imu.gyr[2],
                imu.acc[0], imu.acc[1], imu.acc[2],
                imu.euler[0]*IMU_RAD2DEG, imu.euler[1]*IMU_RAD2DEG);
        }
    }

    // 1Hz 积分诊断：只在统计发生变化时打印（无异常=不刷屏）
    {
        static uint32_t idbg_ms = 0;
        static uint32_t p_gap = 0, p_drop = 0, p_bad = 0;
        if ((now - idbg_ms) >= 1000) {
            idbg_ms = now;
            Serial.printf("[ACC] raw=%.2f held=%.2f (deg) ratio=%.2f | reads=%u zero=%u (%.1f%% zero)\n",
                          acc_raw_gz, acc_held_gz,
                          (fabs(acc_raw_gz)>1e-6)?(acc_held_gz/acc_raw_gz):0.0,
                          (unsigned)gz_reads, (unsigned)gz_zero,
                          gz_reads?100.0*(double)gz_zero/(double)gz_reads:0.0);
            gz_reads = 0; gz_zero = 0;
            if (shk_n) {   // 【临时诊断】晃动漂移成分：均值(=真角速度/漏) + 绝对均值(=振动强度)
                Serial.printf("[SHK] n=%u gxM=%+.2f gyM=%+.2f gzM=%+.3f vrM=%+.3f | gxA=%.2f gyA=%.2f gzA=%.2f\n",
                    (unsigned)shk_n, (float)(shk_gx/shk_n), (float)(shk_gy/shk_n), (float)(shk_gz/shk_n),
                    (float)(shk_vr/shk_n), (float)(shk_agx/shk_n), (float)(shk_agy/shk_n), (float)(shk_agz/shk_n));
                shk_gx=shk_gy=shk_gz=shk_vr=shk_agx=shk_agy=shk_agz=0; shk_n=0;
            }
            if (gyro_gap_cnt != p_gap || gyro_drop_cnt != p_drop || imu.bad_cnt != p_bad) {
                p_gap = gyro_gap_cnt; p_drop = gyro_drop_cnt; p_bad = imu.bad_cnt;
                Serial.printf("[ID] gyro dt: max=%ums gap=%u drop=%u(%ums) i2c_bad=%u yaw=%.2f\n",
                              (unsigned)gyro_dt_max_ms, (unsigned)gyro_gap_cnt,
                              (unsigned)gyro_drop_cnt, (unsigned)gyro_drop_ms,
                              (unsigned)imu.bad_cnt, yaw_gyro_rad * IMU_RAD2DEG);
            }
        }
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
#if IMU_DIAG
    // ── 临时诊断（2026-09-27）：每秒一行陀螺/姿态/航向统计 ──────────
    // 定位"摇车/运动时航向漂"。看三件事：
    //   gz 均值 = 零偏；|gz| 均值 = 振荡幅度（整流潜力）；
    //   roll/pitch = 是否真的在俯仰；dYaw = 本秒积分航向变化
    {
        static uint32_t dsm_ms = 0;
        static double gz_sum = 0.0, gz_abs = 0.0;
        static uint32_t gz_n = 0;
        static float gz_min = 0.0f, gz_max = 0.0f;
        static float yaw_prev = 0.0f; static bool yaw_prev_ok = false;
        static uint32_t gz_seq = 0;
        const float gz = vert_rate_dps;
        if (gz_n == 0) { gz_min = gz_max = gz; }
        else { if (gz < gz_min) gz_min = gz; if (gz > gz_max) gz_max = gz; }
        gz_sum += gz; gz_abs += fabsf(gz); gz_n++;
        if (now - dsm_ms >= 1000) {
            dsm_ms = now;
            const float yaw_now = yaw_gyro_rad * IMU_RAD2DEG;
            const float dyaw = yaw_prev_ok ? (yaw_now - yaw_prev) : 0.0f;
            Serial.printf("[IG%u] n=%u rfmax=%uus rcmax=%uus rawYaw=%+.2f projYaw=%+.2f gz=%+.3f |gz|=%.3f [%+.2f,%+.2f] rp=(%+.1f,%+.1f) eYaw=%+.2f dYaw=%+.3f\n",
                          (unsigned)gz_seq++, (unsigned)gz_n,
                          (unsigned)read_fast_us_max, (unsigned)read_full_us_max,
                          yaw_raw_rad * IMU_RAD2DEG, yaw_gyro_rad * IMU_RAD2DEG,
                          (float)(gz_sum / (double)gz_n), (float)(gz_abs / (double)gz_n),
                          gz_min, gz_max, imu.euler[0], imu.euler[1], imu.euler[2], dyaw);
            gz_sum = 0.0; gz_abs = 0.0; gz_n = 0;
            yaw_prev = yaw_now; yaw_prev_ok = true;
        }
    }
#endif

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

    if (IMU_RESET_USER_DATA_ONCE) {
        if (IMU_I2C_ResetUserData() == 0) {
            delay(200);
            Serial.println("[I] IMU user data RESET -> factory default");
        } else {
            Serial.println("[I] IMU user data reset FAILED");
        }
    }

    // 算法模式复原成厂商默认 9 轴（寄存器 0x61 ALGO_TYPE：6=六轴、9=九轴）。
    // 实测（2026-09-27）：本模块 euler yaw 在 6 轴和 9 轴下**都不跟随车体转动**
    // （命令原地 360°，eYaw 只在 ±3° 内抖）→ 它的融合 yaw 不可用，航向仍走我们
    // 自己的陀螺积分；这里把模块恢复默认，不留非默认配置。仅在值不同时写。
    // 算法模式保持厂商默认 9 轴（0x61 按手册 2 字节格式写：类型 + 0x5F）。
    // 实测（2026-09-27）：0x61 写坏过模块量程配置，正确格式重写也**不能**修回量程
    // （[IR] R_true 恒为 ~580mm，应为 ~216）→ 量程需厂商上位机恢复；见 GYRO_COARSE_SCALE。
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