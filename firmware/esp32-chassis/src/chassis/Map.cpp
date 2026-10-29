#include "Map.h"

#include <Arduino.h>
#include <math.h>

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "Chassis_Config.h"
#include "Imu.h"
#include "Mecanum.h"
#include "../est/Chassis_KF.h"  // 航向误差估计（只估计、不参与控制）
#include "config/lidar.h"   // 雷达外参（车体系安装位姿 / 零位偏角）

// ── 场地系位姿：里程计增量 + 陀螺积分航向 → 场地坐标 ──────────────────
// 坐标系/单位：场地系 x 右(东)正、y 下(南)正，原点左上，2400×2400mm；
//   航向 = 车头方向的场地视觉角（0=东 90=南 180=西 270=北），对外归一 (-180,180]。
// 积分（20ms 一拍）：取车体系位移增量 (dx_f 车头前, dy_l 车体左) 与陀螺积分角 yaw，
//   用当前航向 h 旋到场地系累加：
//     heading = heading_origin_deg - yaw*180/π
//     fx = dx*cos h + dy*sin h,  fy = dx*sin h - dy*cos h
// 标定（0x06）是唯一重锚入口：把"此刻位姿"定义为给定值，不做任何运行时拒绝。
// 本模块只产定位（规划输入 + 0x05 上报），不进入底盘控制环。
//
// 依赖：Mecanum（车体系增量）、Imu（陀螺角）、Chassis_Config（播种值）。
// 禁止：坐标换算散到别处；运行时边界/未标定拦截。

static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

static float s_x_mm = MAP_BOOT_X_MM;                  // 场地系位置
static float s_y_mm = MAP_BOOT_Y_MM;
static float s_heading_origin_deg = MAP_BOOT_HEADING_DEG;  // 航向基准
static bool  s_calibrated = false;                    // 位姿可信（= 已重锚或已播种）

// ── 航向误差估计（KF，规范 §十三）────────────────────────────────────
// 估计层：与位姿积分同一份航向增量同步预测；每站 0x16 精定位成功即站点硬重锚
// （Map_Calibrate：位置/odom 重播种 + KF 只重播航向）；0x17 三环航向量测喂 KF（唯一量测）。
// KF 只保留 [heading, 陀螺零偏残差]：位置由上面的里程计积分唯一维护，不在估计层。
// KF 不进入控制环、不作为到位/失败判据、不写回 Map（只做站间预测与诊断）。
static chassis_kf_t s_kf;
static bool  s_kf_ready = false;
static int   s_station_target = -1;      // 最近一次 0x1A 正常到站站号（-1=无；只命令任务读写）

static float s_last_yaw_rad = 0.0f;            // 上一拍陀螺积分角（只在本任务写）
static uint32_t s_last_kf_ms = 0;              // 上一拍时间（dt 用实际节拍）
static uint32_t s_last_kf_log_ms = 0;          // [KF] 诊断日志限频（5s 一行）
static uint32_t s_last_imu_bias_gen = 0;       // 上一次见到的 IMU 零偏窗结算计数（换值 → KF 残差归零）

static const float DEG_PER_RAD = 180.0f / (float)M_PI;
static const float RAD_PER_DEG = (float)M_PI / 180.0f;

// 角度归一到 (-180, 180]：0x05/0x09 的航向字段是 int16 0.01°，
// 不归一会溢出（359.6° → ×100=35960 > 32767）。
static float wrap180(float d) {
    while (d > 180.0f) d -= 360.0f;
    while (d <= -180.0f) d += 360.0f;
    return d;
}

static float heading_deg_from(const float origin_deg, const float yaw_rad) {
    return wrap180(origin_deg - yaw_rad * DEG_PER_RAD);
}

// KF 诊断（每 5s 一行）：航向/零偏 + 1σ。只打印，不参与任何判据
// （规范 §十三：KF 只估计、不决策）。1Hz 时代实测刷屏：KF 是慢变量，1s 一行看不出
// 趋势却挤占 USB CDC 带宽与 rawlog 行数。
static void log_kf_state(void) {
    float h, b, sh, sb;
    uint32_t n;
    taskENTER_CRITICAL(&s_mux);
    h = s_kf.x[0]; b = s_kf.x[1];
    sh = sqrtf(s_kf.P[0][0]); sb = sqrtf(s_kf.P[1][1]);
    n = s_kf.n_predict;
    taskEXIT_CRITICAL(&s_mux);
    Serial.printf("[KF] h=%.2f b=%.4f sig=(%.2f,%.4f) n=%lu\n",
                  (double)h, (double)b, (double)sh, (double)sb, (unsigned long)n);
}

// ── 20ms 位姿积分任务 ────────────────────────────────────────────────
// 位姿积分与 KF 预测共用同一份陀螺航向增量（KF 只推航向/零偏），逐拍同口径：
// 这是接线第一步的"输入符号/时基对拍"——KF 航向应与 /status 航向同步漂移。
static void pose_task(void *) {
    const TickType_t period = pdMS_TO_TICKS(ODOM_PERIOD_MS);
    static uint32_t odom_cursor = 0;   // 位姿任务是里程增量的消费者之一（执行器持另一 cursor）
    for (;;) {
        float dx_f = 0.0f, dy_l = 0.0f;
        const bool moved = Mecanum_ReadDelta(&odom_cursor, &dx_f, &dy_l);
        const uint32_t now_ms = millis();
        const float yaw_rad = Imu_YawRad();
        // 航向增量与 Map 积分同源：heading = 基准 − yaw ⇒ Δheading = −Δyaw。
        const float dh_deg = -(yaw_rad - s_last_yaw_rad) * DEG_PER_RAD;
        const float dt_s = (float)(now_ms - s_last_kf_ms) * 0.001f;
        s_last_yaw_rad = yaw_rad;
        s_last_kf_ms = now_ms;

        taskENTER_CRITICAL(&s_mux);
        // IMU 软件零偏重采完成（generation 变化）⇒ KF 的零偏残差归零：同一物理量只允许一个权威。
        {
            const uint32_t bias_gen = Imu_BiasGeneration();
            if (bias_gen != s_last_imu_bias_gen) {
                s_last_imu_bias_gen = bias_gen;
                if (s_kf_ready) {
                    Chassis_KF_ResetBias(&s_kf);
                    // 限流（2026-10-29）：IMU 零偏每次微调都会让 gen 变，逐条打印会把日志环冲满。
                    // 只在"距上次打印 ≥60s"时留痕；KF 行为本身不受影响。
                    static uint32_t s_bias_log_ms = 0;
                    if (millis() - s_bias_log_ms >= 60000u) {
                        s_bias_log_ms = millis();
                        Serial.printf("[KF] 零偏残差归零（IMU 零偏换值 gen=%lu, imu_bias=%.4f dps）\n",
                                      (unsigned long)bias_gen, (double)Imu_BiasDps());
                    }
                }
            }
        }
        if (moved) {
            // 航向取"增量发生时"的值（陀螺积分只由 Imu 任务更新，本处只读）。
            const float origin = s_heading_origin_deg;
            const float h = heading_deg_from(origin, yaw_rad) * RAD_PER_DEG;
            const float c = cosf(h), s = sinf(h);
            const float fx = dx_f * c + dy_l * s;
            const float fy = dx_f * s - dy_l * c;
            s_x_mm += fx;
            s_y_mm += fy;
        }
        if (s_kf_ready && dt_s > 0.0f) {
            // rate 必须是 d(heading)/dt（视觉航向口径）；bias 在无航向量测时不可观测，
            // 只如实增大方差（规范 §十三）。KF 只推航向/零偏，位置由上面的积分维护。
            Chassis_KF_Predict(&s_kf, dh_deg / dt_s, dt_s);
        }
        taskEXIT_CRITICAL(&s_mux);

        if ((uint32_t)(now_ms - s_last_kf_log_ms) >= 5000) {
            s_last_kf_log_ms = now_ms;
            if (s_kf_ready) log_kf_state();
        }
        vTaskDelay(period);
    }
}

bool Map_Init(void) {
    // 播种默认位姿（启停区1 / 车头朝西）：复位后坐标系即成立，无需先等上位机标定。
    Mecanum_ResetOdom();   // 里程计基准清零：位姿从这里开始累加
    taskENTER_CRITICAL(&s_mux);
    s_x_mm = MAP_BOOT_X_MM;
    s_y_mm = MAP_BOOT_Y_MM;
    s_heading_origin_deg = MAP_BOOT_HEADING_DEG;
    s_calibrated = true;
    taskEXIT_CRITICAL(&s_mux);

    // KF 与位姿积分的播种航向同源；参数取 Chassis_Config.h 的 KF_*（唯一参数源）。
    s_station_target = -1;
    const chassis_kf_params_t kf_params = Chassis_KF_DefaultParams();
    Chassis_KF_Init(&s_kf, &kf_params);
    Chassis_KF_Reset(&s_kf, MAP_BOOT_HEADING_DEG);
    // 播种航向只是规划默认、不是可信基准：给 KF 如实的大方差（见 KF_P0_HEADING_BOOT_DEG2 注释），
    // 使复位后第一条绝对航向量测只纠正航向，不把 180° 播种差吸收进零偏状态。
    s_kf.P[0][0] = KF_P0_HEADING_BOOT_DEG2;
    s_last_yaw_rad = Imu_YawRad();
    s_last_kf_ms = millis();
    s_kf_ready = true;

    xTaskCreate(pose_task, "pose", 3072, NULL, 3, NULL);
    Serial.printf("[M] Map seeded (%.0f, %.0f) heading %.0f deg\n",
                  (double)MAP_BOOT_X_MM, (double)MAP_BOOT_Y_MM,
                  (double)MAP_BOOT_HEADING_DEG);
    return true;
}

// 0x06 两参数：只重锚位置（航向基准不动），同时重置里程计基准。
// 调用前车应静止（物理操作约定；这是标定纪律，不是运行时判据）。
void Map_Calibrate(float x_mm, float y_mm) {
    Mecanum_ResetOdom();
    taskENTER_CRITICAL(&s_mux);
    s_x_mm = x_mm;
    s_y_mm = y_mm;
    s_calibrated = true;
    taskEXIT_CRITICAL(&s_mux);
    // 重锚同样作用于 KF：航向沿用当前基准（两参数不重定义航向），零偏残差按 Reset 语义保留。
    // 硬重锚清站号：声明值已取代旧量测，旧量测不回放。
    s_station_target = -1;
    const float h = Map_HeadingDeg();
    taskENTER_CRITICAL(&s_mux);
    if (s_kf_ready) Chassis_KF_Reset(&s_kf, h);
    taskEXIT_CRITICAL(&s_mux);
    Serial.printf("[M] Map calibrate pos (%.1f, %.1f)\n", (double)x_mm, (double)y_mm);
}

// 0x06 三参数：位置同上，另把"当前车头方向"定义为 heading_deg：
//   heading = heading_origin - yaw  ⇒  heading_origin = heading_deg + 当前 yaw
// 航向基准的唯一运行时写入点（另一个是 Map_Init 开机播种）：由 0x06 带航向触发，
// 属于"整机 odom 重置"事件（同时重置位置与 odom）。其他路径不得覆写该基准。
void Map_CalibrateHeading(float x_mm, float y_mm, float heading_deg) {
    const float yaw_deg = Imu_YawRad() * DEG_PER_RAD;
    // 0x06 带航向 = 人工硬重锚（信息作废）。站点视觉重锚走 Map_Calibrate（0x16 成功时），
    // 两者都清站号，旧量测不回放。
    s_station_target = -1;

    Mecanum_ResetOdom();
    taskENTER_CRITICAL(&s_mux);
    s_x_mm = x_mm;
    s_y_mm = y_mm;
    s_calibrated = true;
    s_heading_origin_deg = heading_deg + yaw_deg;
    taskEXIT_CRITICAL(&s_mux);
    taskENTER_CRITICAL(&s_mux);
    if (s_kf_ready) Chassis_KF_Reset(&s_kf, heading_deg);
    taskEXIT_CRITICAL(&s_mux);
    Serial.printf("[M] Map calibrate pos+heading (%.1f, %.1f, %.1f deg)\n",
                  (double)x_mm, (double)y_mm, (double)heading_deg);
}

void Map_Pose(float *x_mm, float *y_mm, float *heading_deg) {
    const float yaw_rad = Imu_YawRad();
    taskENTER_CRITICAL(&s_mux);
    const float x = s_x_mm, y = s_y_mm;
    const float h = heading_deg_from(s_heading_origin_deg, yaw_rad);
    taskEXIT_CRITICAL(&s_mux);
    if (x_mm) *x_mm = x;
    if (y_mm) *y_mm = y;
    if (heading_deg) *heading_deg = h;
}

float Map_HeadingDeg(void) {
    float h = 0.0f;
    Map_Pose(NULL, NULL, &h);
    return h;
}

bool Map_Calibrated(void) {
    taskENTER_CRITICAL(&s_mux);
    const bool ok = s_calibrated;
    taskEXIT_CRITICAL(&s_mux);
    return ok;
}

// ── 雷达外参换算（radar_obst 专用；场地坐标换算只在本次实现）──────────
// 车体系点 (bx 车头前, by 车体左) 用航向 h 旋到场地系增量：
//   场地增量 = (bx·cos h + by·sin h,  bx·sin h − by·cos h)
static void body_to_field(float h_deg, float bx, float by, float *fx, float *fy) {
    const float h = h_deg * RAD_PER_DEG;
    const float c = cosf(h), s = sinf(h);
    *fx = bx * c + by * s;
    *fy = bx * s - by * c;
}

bool Map_RadarOrigin(float *x_mm, float *y_mm) {
    float cx, cy, h;
    Map_Pose(&cx, &cy, &h);
    float bx, by;
    body_to_field(h, (float)RADAR_MOUNT_X_MM, (float)RADAR_MOUNT_Y_MM, &bx, &by);
    if (x_mm) *x_mm = cx + bx;
    if (y_mm) *y_mm = cy + by;
    return true;
}

bool Map_RadarToField(int32_t ang_cdeg, int32_t dist_mm, int32_t *fx_mm, int32_t *fy_mm) {
    float cx, cy, h;
    Map_Pose(&cx, &cy, &h);
    float ox, oy;
    body_to_field(h, (float)RADAR_MOUNT_X_MM, (float)RADAR_MOUNT_Y_MM, &ox, &oy);
    ox += cx;
    oy += cy;
    // 回波点在场地系的方位角：γ = h + β0 − 原始角。
    // 是【减】号：X3 原始角递增 = 俯视逆时针，与场地系视觉角（顺时针）相反
    // （2026-10-06 两靶点实测互验定案，见 config/lidar.h）。
    const float gamma = h + ((float)RADAR_ZERO_CW_CDEG - (float)ang_cdeg) / 100.0f;
    const float gr = gamma * RAD_PER_DEG;
    const float d = (float)dist_mm;
    if (fx_mm) *fx_mm = (int32_t)lroundf(ox + d * cosf(gr));
    if (fy_mm) *fy_mm = (int32_t)lroundf(oy + d * sinf(gr));
    return true;
}

// ── 站点视觉重锚（用户 2026-10-26 裁决）────────────────────────────────
// 链路：0x1A 正常到站记录站号 → 0x16 成功且站号有效 ⇒ Map_Calibrate(站点标称)：
//       Map 位姿/odom 重播种到站点标称、KF 航向同步 Reset（等价 0x06 的航向重锚语义）。
// 为什么是硬重锚而不是"KF 量测写回 Map"：后者会把带偏的后验写回，每站残差逐轮累计
//       （实测 194~240mm/站），连续运行不可用；硬重锚每站清零，KF 只在站间做预测。
// 红线：不写 heading_origin（航向基准只属 Map_Init / 0x06 带航向）；KF 不进入控制环。
void Map_NoteStationTarget(uint8_t sid) {
    // 隐式触发（无协议改动）：只由命令任务的 0x1A 正常到站写；0x06 与运动命令清除。
    s_station_target = (int)sid;
}

void Map_ClearStationTarget(void) {
    s_station_target = -1;
}

int Map_StationTarget(void) {
    return s_station_target;
}

// 站点三环航向量测（0x17）：KF 航向更新（唯一量测），不改变位姿/基准。
bool Map_NoteStationHeading(float heading_deg) {
    if (!s_kf_ready) return false;
    bool updated = false;
    float nu = 0.0f, s_h = 0.0f;
    taskENTER_CRITICAL(&s_mux);
    updated = Chassis_KF_UpdateHeading(&s_kf, heading_deg);
    nu = s_kf.innovation;
    s_h = s_kf.S;
    taskEXIT_CRITICAL(&s_mux);
    Serial.printf("[KF] station heading z=%.2f nu=%.2f S=%.2f ok=%d\n",
                  (double)heading_deg, (double)nu, (double)s_h, updated ? 1 : 0);
    return updated;
}

// 只读诊断：KF 后验航向与陀螺零偏残差；供主机测试/孪生/0x18 日志用。
// 位置不在 KF 内（见 Map.h）：需要位置读 Map_Pose。
void Map_KF_HeadingEstimate(float *heading_deg, float *bias_dps) {
    float h = 0.0f, b = 0.0f;
    taskENTER_CRITICAL(&s_mux);
    if (s_kf_ready) {
        h = s_kf.x[0]; b = s_kf.x[1];
    }
    taskEXIT_CRITICAL(&s_mux);
    if (heading_deg) *heading_deg = h;
    if (bias_dps) *bias_dps = b;
}

// ── KF 航向一致性诊断（1 自由度 NEES）────────────────────────────────
// ν = h_true − x[0]（wrap180），NEES = ν²/P_θθ（理论期望 1）。只读：不做判据、不改状态。
// 量测精度标定就看它：NEES 远小于 1 ⇒ P 偏保守（占位参数的典型症状）。
float Map_KF_HeadingNeES(float heading_deg) {
    if (!s_kf_ready) return NAN;
    float nu = 0.0f, p = 0.0f;
    taskENTER_CRITICAL(&s_mux);
    nu = wrap180(heading_deg - s_kf.x[0]);
    p = s_kf.P[0][0];
    taskEXIT_CRITICAL(&s_mux);
    if (!(p > 1e-9f)) return NAN;
    return nu * nu / p;
}

