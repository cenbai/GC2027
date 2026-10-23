#include "Map.h"

#include <Arduino.h>
#include <math.h>

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "Chassis_Config.h"
#include "Imu.h"
#include "Mecanum.h"
#include "../est/Chassis_KF.h"  // 位姿误差估计（只估计、不参与控制）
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

// ── 位姿误差估计（KF，规范 §十三）────────────────────────────────────
// 只做估计层：与位姿积分同一份输入同步预测；0x16 精定位成功后的带航向 0x06 提供
// 一次站点绝对位姿量测。KF 不进入控制环、不作为到位/失败判据、参数未整定。
static chassis_kf_t s_kf;
static bool  s_kf_ready = false;
static bool  s_station_meas_pending = false;   // 0x16 成功 → 下一次带航向 0x06 是一次量测
static float s_last_yaw_rad = 0.0f;            // 上一拍陀螺积分角（只在本任务写）
static uint32_t s_last_kf_ms = 0;              // 上一拍时间（dt 用实际节拍）
static uint32_t s_last_kf_log_ms = 0;          // 1Hz 诊断日志限频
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

// 1Hz KF 诊断：状态 + 1σ。只打印，不参与任何判据（规范 §十三：KF 只估计、不决策）。
static void log_kf_state(void) {
    float x, y, h, b, sx, sy, sh, sb;
    uint32_t n;
    taskENTER_CRITICAL(&s_mux);
    x = s_kf.x[0]; y = s_kf.x[1]; h = s_kf.x[2]; b = s_kf.x[3];
    sx = sqrtf(s_kf.P[0][0]); sy = sqrtf(s_kf.P[1][1]);
    sh = sqrtf(s_kf.P[2][2]); sb = sqrtf(s_kf.P[3][3]);
    n = s_kf.n_predict;
    taskEXIT_CRITICAL(&s_mux);
    Serial.printf("[KF] x=%.1f y=%.1f h=%.2f b=%.4f sig=(%.1f,%.1f,%.2f,%.4f) n=%lu\n",
                  (double)x, (double)y, (double)h, (double)b,
                  (double)sx, (double)sy, (double)sh, (double)sb, (unsigned long)n);
}

// ── 20ms 位姿积分任务 ────────────────────────────────────────────────
// 位姿积分与 KF 预测共用同一份输入（车体系增量 + 陀螺航向增量），逐拍同口径：
// 这是接线第一步的"输入符号/时基对拍"——KF 状态应与 /status 位姿同步漂移。
static void pose_task(void *) {
    const TickType_t period = pdMS_TO_TICKS(ODOM_PERIOD_MS);
    for (;;) {
        float dx_f = 0.0f, dy_l = 0.0f;
        const bool moved = Mecanum_TakeDelta(&dx_f, &dy_l);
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
                    Serial.printf("[KF] 零偏残差归零（IMU 零偏换值 gen=%lu, imu_bias=%.4f dps）\n",
                                  (unsigned long)bias_gen, (double)Imu_BiasDps());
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
            // 只如实增大方差（规范 §十三）。
            Chassis_KF_Predict(&s_kf, moved ? dx_f : 0.0f, moved ? dy_l : 0.0f,
                               dh_deg / dt_s, dt_s);
        }
        taskEXIT_CRITICAL(&s_mux);

        if ((uint32_t)(now_ms - s_last_kf_log_ms) >= 1000) {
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

    // KF 与位姿积分从同一播种位姿起步；参数取 Chassis_Config.h 的 KF_*（占位值，待实机标定）。
    const chassis_kf_params_t kf_params = Chassis_KF_DefaultParams();
    Chassis_KF_Init(&s_kf, &kf_params);
    Chassis_KF_Reset(&s_kf, MAP_BOOT_X_MM, MAP_BOOT_Y_MM, MAP_BOOT_HEADING_DEG);
    // 播种航向只是规划默认、不是可信基准：给 KF 如实的大方差（见 KF_P0_HEADING_BOOT_DEG2 注释），
    // 使复位后第一条绝对航向量测只纠正航向，不把 180° 播种差吸收进零偏状态。
    s_kf.P[2][2] = KF_P0_HEADING_BOOT_DEG2;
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
    // 重锚同样作用于 KF：位置置为给定值，航向沿用当前基准（两参数不重定义航向）。
    // 两参数标定不是站点视觉量测，不消费挂起量测。
    s_station_meas_pending = false;
    const float h = Map_HeadingDeg();
    taskENTER_CRITICAL(&s_mux);
    if (s_kf_ready) Chassis_KF_Reset(&s_kf, x_mm, y_mm, h);
    taskEXIT_CRITICAL(&s_mux);
    Serial.printf("[M] Map calibrate pos (%.1f, %.1f)\n", (double)x_mm, (double)y_mm);
}

// 0x06 三参数：位置同上，另把"当前车头方向"定义为 heading_deg：
//   heading = heading_origin - yaw  ⇒  heading_origin = heading_deg + 当前 yaw
// 航向基准的唯一运行时写入点（另一个是 Map_Init 开机播种）：由 0x06 带航向触发，
// 属于"整机 odom 重置"事件（同时重置位置与 odom）。其他路径不得覆写该基准。
void Map_CalibrateHeading(float x_mm, float y_mm, float heading_deg) {
    const float yaw_deg = Imu_YawRad() * DEG_PER_RAD;
    // 站点绝对位姿量测：0x16 精定位成功后，这次带航向 0x06 的标称位姿就是"车此刻
    // 真实位姿"的一次观测（精定位已把车拉到站点参考位姿）。先更新、再重锚：
    // 创新 ν = 标称 − 预测 = −(本站里程计漂移)，P 收敛后按 P0 重置（规范 §十三 接线点 2）。
    if (s_station_meas_pending && s_kf_ready) {
        float prior_x = 0.0f, prior_y = 0.0f, nu_x = 0.0f, nu_y = 0.0f;
        float s_xx = 0.0f, s_yy = 0.0f, s_xy = 0.0f;
        bool updated = false;
        taskENTER_CRITICAL(&s_mux);
        prior_x = s_kf.x[0];
        prior_y = s_kf.x[1];
        updated = Chassis_KF_UpdateStation(&s_kf, x_mm, y_mm, heading_deg,
                                           CHASSIS_KF_M_X | CHASSIS_KF_M_Y);
        nu_x = s_kf.innovation[0];
        nu_y = s_kf.innovation[1];
        s_xx = s_kf.S[0][0];
        s_yy = s_kf.S[1][1];
        s_xy = s_kf.S[0][1];
        taskEXIT_CRITICAL(&s_mux);
        // NIS = νᵀ·S⁻¹·ν（2 自由度；χ² 期望 ≈ 2）。只作一致性诊断，不作判据。
        const float det_s = s_xx * s_yy - s_xy * s_xy;
        const float nis = (det_s > 1e-9f)
            ? (nu_x * nu_x * s_yy - 2.0f * nu_x * nu_y * s_xy + nu_y * nu_y * s_xx) / det_s
            : -1.0f;
        Serial.printf("[KF] station meas ok=%d z=(%.1f,%.1f) prior=(%.1f,%.1f) "
                      "nu=(%.1f,%.1f) S=(%.1f,%.1f,%.1f) nis=%.1f\n",
                      updated ? 1 : 0, (double)x_mm, (double)y_mm,
                      (double)prior_x, (double)prior_y, (double)nu_x, (double)nu_y,
                      (double)s_xx, (double)s_yy, (double)s_xy, (double)nis);
    }
    s_station_meas_pending = false;

    Mecanum_ResetOdom();
    taskENTER_CRITICAL(&s_mux);
    s_x_mm = x_mm;
    s_y_mm = y_mm;
    s_calibrated = true;
    s_heading_origin_deg = heading_deg + yaw_deg;
    taskEXIT_CRITICAL(&s_mux);
    taskENTER_CRITICAL(&s_mux);
    if (s_kf_ready) Chassis_KF_Reset(&s_kf, x_mm, y_mm, heading_deg);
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

// ── 站点量测挂起（0x16 精定位结果 → KF 量测入口）──────────────────────
// ok=true：下一次带航向 0x06 视为该站点的绝对位姿量测（先更新、再重锚）。
// ok=false：精定位未进精度带，不是有效量测，清除挂起。本函数不改变位姿、不参与控制。
void Map_NoteStationAlign(bool ok) {
    s_station_meas_pending = ok;
}

// ── 站点三环航向量测（0x17）：KF heading 更新（mask H）────────────────
// 只更新估计、不改位姿/基准；随后由 0x06 重播种（站点事务）。bias 在 heading 被
// 观测后才可观测（∂θ/∂bias = −dt），创新量就是这一段陀螺累积的航向漂移。
void Map_NoteStationHeading(float heading_deg) {
    if (!s_kf_ready) return;
    bool updated = false;
    float nu = 0.0f, s_h = 0.0f;
    taskENTER_CRITICAL(&s_mux);
    updated = Chassis_KF_UpdateStation(&s_kf, 0.0f, 0.0f, heading_deg, CHASSIS_KF_M_H);
    nu = s_kf.innovation[2];
    s_h = s_kf.S[2][2];
    taskEXIT_CRITICAL(&s_mux);
    Serial.printf("[KF] station heading z=%.2f nu=%.2f S=%.2f ok=%d\n",
                  (double)heading_deg, (double)nu, (double)s_h, updated ? 1 : 0);
}

// ── KF 航向一致性诊断（1 自由度 NEES）────────────────────────────────
// ν = h_true − x[2]（wrap180），NEES = ν²/P_θθ（理论期望 1）。只读：不做判据、不改状态。
// 量测精度标定就看它：NEES 远小于 1 ⇒ P 偏保守（占位参数的典型症状）。
float Map_KF_HeadingNeES(float heading_deg) {
    if (!s_kf_ready) return NAN;
    float nu = 0.0f, p = 0.0f;
    taskENTER_CRITICAL(&s_mux);
    nu = wrap180(heading_deg - s_kf.x[2]);
    p = s_kf.P[2][2];
    taskEXIT_CRITICAL(&s_mux);
    if (!(p > 1e-9f)) return NAN;
    return nu * nu / p;
}

// ── 0x17 航向订正（中间步）：只重写航向基准，位置保持，站点量测挂起保留 ──
void Map_SetHeadingVision(float heading_deg) {
    const float yaw_deg = Imu_YawRad() * DEG_PER_RAD;
    Mecanum_ResetOdom();
    float x = 0.0f, y = 0.0f;
    taskENTER_CRITICAL(&s_mux);
    x = s_x_mm;
    y = s_y_mm;
    s_heading_origin_deg = heading_deg + yaw_deg;
    s_calibrated = true;
    taskEXIT_CRITICAL(&s_mux);
    taskENTER_CRITICAL(&s_mux);
    if (s_kf_ready) Chassis_KF_Reset(&s_kf, x, y, heading_deg);
    taskEXIT_CRITICAL(&s_mux);
    Serial.printf("[M] Map set heading(vision) %.2f deg（位置保持 %.1f,%.1f）\n",
                  (double)heading_deg, (double)x, (double)y);
}
