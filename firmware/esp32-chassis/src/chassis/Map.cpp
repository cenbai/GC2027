#include "Map.h"

#include <Arduino.h>
#include <math.h>

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "Chassis_Config.h"
#include "Imu.h"
#include "Mecanum.h"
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

// ── 20ms 位姿积分任务 ────────────────────────────────────────────────
static void pose_task(void *) {
    const TickType_t period = pdMS_TO_TICKS(ODOM_PERIOD_MS);
    for (;;) {
        float dx_f = 0.0f, dy_l = 0.0f;
        if (Mecanum_TakeDelta(&dx_f, &dy_l)) {
            // 航向取"增量发生时"的值（陀螺积分只由 Imu 任务更新，本处只读）。
            const float yaw_rad = Imu_YawRad();
            taskENTER_CRITICAL(&s_mux);
            const float origin = s_heading_origin_deg;
            taskEXIT_CRITICAL(&s_mux);
            const float h = heading_deg_from(origin, yaw_rad) * RAD_PER_DEG;
            const float c = cosf(h), s = sinf(h);
            const float fx = dx_f * c + dy_l * s;
            const float fy = dx_f * s - dy_l * c;
            taskENTER_CRITICAL(&s_mux);
            s_x_mm += fx;
            s_y_mm += fy;
            taskEXIT_CRITICAL(&s_mux);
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
    Serial.printf("[M] Map calibrate pos (%.1f, %.1f)\n", (double)x_mm, (double)y_mm);
}

// 0x06 三参数：位置同上，另把"当前车头方向"定义为 heading_deg：
//   heading = heading_origin - yaw  ⇒  heading_origin = heading_deg + 当前 yaw
// 航向基准的唯一运行时写入点（另一个是 Map_Init 开机播种）：由 0x06 带航向触发，
// 属于"整机 odom 重置"事件（同时重置位置与 odom）。其他路径不得覆写该基准。
void Map_CalibrateHeading(float x_mm, float y_mm, float heading_deg) {
    const float yaw_deg = Imu_YawRad() * DEG_PER_RAD;
    Map_Calibrate(x_mm, y_mm);
    taskENTER_CRITICAL(&s_mux);
    s_heading_origin_deg = heading_deg + yaw_deg;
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
