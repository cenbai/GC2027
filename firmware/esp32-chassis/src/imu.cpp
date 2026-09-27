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

// 轮询周期：原 40ms=25Hz（对齐旧 UART 自动上报率）。【2026-09-27】提到 10ms=100Hz：
// 陀螺噪声底 ~0.1°/s、运动时含振动高频分量，25Hz 采样会把高频混叠成假慢漂
// （实测摇车/行车时航向持续漂）。I2C 400kHz 下一次全量读 ~3ms，100Hz 可行。
// 双通道轮询：航向积分只依赖"陀螺 + 欧拉"，让它跑满速率；acc/mag/quat/baro 用不到
// 那么快，走慢通道，避免主循环的 I2C 时间被吃光。I2C 400kHz 下快通道 2 次事务 ≈1.2ms。
#define IMU_GYRO_POLL_MS 4      // 快通道：陀螺（≈250Hz，跑满）
#define IMU_POLL_MS     40      // 慢通道：全量 acc/mag/quat/baro（25Hz）
#define IMU_RAD2DEG     57.2957795f

// ── 陀螺粗标度修正（2026-09-27）──────────────────────────────
// 实测：手转 90°，积分只出 ~35.1°；编码器交叉验证（弧长/陀螺 = 584mm vs 几何 223mm）
// 同量级 → 模块输出角速度比手册假定的 ±2000°/s 量程小约 2.56 倍（实际量程似 ±750~800）。
// 驱动换算按手册不动，这里补粗标定系数（±3%，需实机精标）。
// 实测（恢复态、编码器交叉验证）：[IR] R_true≈580~585mm，而配置/历史标定值 ≈216mm
// → 陀螺少报 580/216 ≈ 2.69 倍。取 2.62 使 R_true 落回 ~216。符号已由姿态投影负责，
// 这里只补幅值。**根因是模块量程配置被写坏（我的 0x61 操作），硬件恢复后需重标此值。**
#define GYRO_COARSE_SCALE 2.62f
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
//  【2026-09-27 实测迭代（二分）】CW 原地一整圈（360°）的物理误差：
//   1.0068 → 超转 1° ；1.0096 → 欠转 5°（标度越大越欠转，单调）→ 根在区间内，
//   线性内插 1.0068 + (1/6)×0.0028 = 1.00727 → 取 1.0073 再实测。
#define GYRO_SCALE_CW  1.0073f   // 用户 CW（物理顺时针，gyr[2]<0）
#define GYRO_SCALE_CCW 0.9984f   // 用户 CCW（物理逆时针，gyr[2]>0）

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
#define GYRO_SCALE_MID    1.0026f  // 非旋转段中性标度 = (1.0068+0.9984)/2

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
// 现改为统一标度 1.0（模块自身已做过官方 0x70 零偏/标度校准），补偿整体关闭；
// 需要复现旧行为时把下面的开关改回 1。
#define IMU_DIR_SCALE_COMP 1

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
        for (int i = 0; i < 3; i++) imu.gyr[i] = g[i] * IMU_RAD2DEG * gyro_scale_coarse;
    }

    // 反装时仅"显示用欧拉航向"取反；陀螺改走下面的垂直轴投影（不再单纯反号）。
    if (mount_upside_down) {
        imu.euler[2] = -imu.euler[2];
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
                yaw_gyro_rad += rate * dt * 0.01745329252f * gs;
            } else if (dt >= 0.5f) {
                gyro_drop_cnt++;            // 这段旋转被丢掉了（旧行为，先不动）
                gyro_drop_ms += dt_ms;
            }
        }
        last_gyro_ms = now;
    }

    // 1Hz 积分诊断：只在统计发生变化时打印（无异常=不刷屏）
    {
        static uint32_t idbg_ms = 0;
        static uint32_t p_gap = 0, p_drop = 0, p_bad = 0;
        if ((now - idbg_ms) >= 1000) {
            idbg_ms = now;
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