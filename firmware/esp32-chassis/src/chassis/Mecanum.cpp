// ── 麦轮：逆解 + 轮编码器里程计（对标参考队 CarBody/Mecanum.c）──────────────
// 职责：车体系速度 (vx_f, vy_l, ω_ccw) → 四轮目标 RPM（逆解）；
//       四轮绝对位置差 → 车体系位移增量 (dx_f, dy_l)（正运动学，20ms 任务）。
// 坐标系：+X=车头前、+Y=车体左；ω 逆时针为正（右手 +Z）；场地系积分与航向在 Map 模块。
// 逆解公式、电机极性表、里程计正运动学 = 实机方向/标度验证过的定案（2026-08~10），符号勿重推：
//   轮序 LF,RF,LR,RR ↔ CAN 地址 {3,4,1,2}（地址映射在 StepMotor）；命令极性 {-1,-1,+1,-1}
//   是"轮下标 → 电机命令方向"的装配换算系数，换电机/滚筒重装后必须逐轮重新点动标定。
// 依赖：StepMotor（目标写入/编码器轮询）、FreeRTOS。本模块不知道场地坐标。

#include "Mecanum.h"

#include <Arduino.h>
#include <math.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "Chassis_Config.h"
#include "StepMotor.h"

#define WHEEL_COUNT 4

// 命令极性（LF, RF, LR, RR）：电机安装方向 ↔ 车体系轮位移的换算系数。
// 同一侧前后轮异号来自电机镜像安装；实机方向验证以整车平移/自转方向为准。
static const int8_t kWheelPolarity[WHEEL_COUNT] = {-1, -1, 1, -1};

// 逆解（全文件唯一实现）：车体速度 (vx_f, vy_l) mm/s 与旋转 omega_ccw deg/s
// → 四轮线速度 mm/s，顺序 LF, RF, LR, RR。
// 旋转分量 rot_mm_s = ω(rad/s)×等效转向半径：正 ω（逆时针）= 左侧后退、右侧前进。
// 平移项前的整体负号与该装配的滚筒朝向配套（与里程计取反同源），勿按教科书公式重推。
static void mecanum_wheel_speeds(float vx_f, float vy_l, float omega_ccw, float out[WHEEL_COUNT]) {
    const float rot_mm_s = omega_ccw / 360.0f * 2.0f * (float)M_PI * TURN_RADIUS_MM;
    out[0] = -vx_f - vy_l - rot_mm_s;  // 左前
    out[1] = -vx_f + vy_l + rot_mm_s;  // 右前
    out[2] = -vx_f + vy_l - rot_mm_s;  // 左后
    out[3] = -vx_f - vy_l + rot_mm_s;  // 右后
}

void Mecanum_Drive(float vx_f_mm_s, float vy_l_mm_s, float omega_ccw_dps) {
    // 命令预补偿：实测位移/命令位移 = MOVE_GAIN_F/L（卷尺 A/B 定标，见 Chassis_Config.h）。
    // 平移是"按距离开环执行"（无位置环），不除回去会系统性少走 2~4%/段；换轮/重标后
    // 同批更新两个常数（命令与里程计共用一套标度）。
    const float vx_cmd = vx_f_mm_s / MOVE_GAIN_F;
    const float vy_cmd = vy_l_mm_s / MOVE_GAIN_L;
    float wheel_mm_s[WHEEL_COUNT];
    mecanum_wheel_speeds(vx_cmd, vy_cmd, omega_ccw_dps, wheel_mm_s);

    // 轮线速度 → 带安装极性的四轮目标 RPM（ZDT 速度模式单位：转/分）。
    float rpm[WHEEL_COUNT];
    float max_abs_rpm = 0.0f;
    for (int i = 0; i < WHEEL_COUNT; i++) {
        rpm[i] = wheel_mm_s[i] / ((float)M_PI * WHEEL_DIAMETER_MM) * 60.0f *
                 (float)kWheelPolarity[i];
        const float a = fabsf(rpm[i]);
        if (a > max_abs_rpm) max_abs_rpm = a;
    }

    // 超单轮物理上限时四轮等比缩放：保留合成运动方向，只牺牲速度大小。
    if (max_abs_rpm > WHEEL_MAX_RPM) {
        const float scale = WHEEL_MAX_RPM / max_abs_rpm;
        for (int i = 0; i < WHEEL_COUNT; i++) rpm[i] *= scale;
    }

    StepMotor_SetTargets(rpm);   // 四元组一次写入（临界区内），刷新任务下一拍照此下发
}

void Mecanum_Stop(void) { StepMotor_StopNow(); }

// ── 里程计：四轮绝对位置差 → 车体系位移（正运动学，公式与极性同上表）────────
static portMUX_TYPE s_odom_mux = portMUX_INITIALIZER_UNLOCKED;
static float s_pending_dx_mm;
static float s_pending_dy_mm;
static float s_enc_yaw_rad;          // 轮速航向累加（rad，逆时针为正；ResetOdom 清零）
static bool s_delta_ready;
static bool s_odom_valid;            // 四轮基准已锁存（首组读数只作基准，不积分）
static int32_t s_prev_counts[WHEEL_COUNT];

// 多消费者增量环：Map 位姿任务与路径执行器各持一个 cursor，互不吞数据。
// 20ms 一组、保留最新 64 组（1.28s）；消费者每拍读取，正常不会落后。
#define MECANUM_DELTA_RING 64u
static float    s_ring_dx[MECANUM_DELTA_RING];
static float    s_ring_dy[MECANUM_DELTA_RING];
static uint32_t s_ring_seq[MECANUM_DELTA_RING];   // 槽内数据的绝对序号（覆盖校验）
static uint32_t s_delta_seq;                      // 已产生的增量组数（最新序号）

static void mecanum_odom_task(void *arg) {
    (void)arg;
    const float mm_per_count =
        (float)M_PI * WHEEL_DIAMETER_MM / ENCODER_COUNTS_PER_REV;
    TickType_t last_wake = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(ODOM_PERIOD_MS));

        // 发本轮 0x36 请求；取上一轮已到齐的应答（应答在轮询间隔内由 CAN 事件写入缓存）。
        StepMotor_RequestPositions();
        int32_t counts[WHEEL_COUNT];
        if (!StepMotor_GetNewPositions(counts)) continue;

        portENTER_CRITICAL(&s_odom_mux);
        if (!s_odom_valid) {
            memcpy(s_prev_counts, counts, sizeof s_prev_counts);   // 首次/重置后：只锁存基准
            s_odom_valid = true;
            portEXIT_CRITICAL(&s_odom_mux);
            continue;
        }
        float w[WHEEL_COUNT];
        for (int i = 0; i < WHEEL_COUNT; i++) {
            w[i] = (float)(counts[i] - s_prev_counts[i]) * mm_per_count *
                   (float)kWheelPolarity[i];
        }
        memcpy(s_prev_counts, counts, sizeof s_prev_counts);
        // 车体系 +X/+Y 增量：与逆解同一套取反/极性（命令与反馈同源同号）。
        // dx_f 按前进标度 MOVE_GAIN_F、dy_l 按横向标度 MOVE_GAIN_L 修正（卷尺 A/B 定标）。
        const float dx_f = -(w[0] + w[1] + w[2] + w[3]) / 4.0f * MOVE_GAIN_F;
        const float dy_l = -(w[0] - w[1] - w[2] + w[3]) / 4.0f * MOVE_GAIN_L;
        // 物理上限校验：编码器偶发异常读数会让"单组增量"变成天文数字，一拍即可把 Map 位姿打飞。
        // 超限 ⇒ 丢弃该组（不积分、不入环），基准已在上面重新锁存，下一组恢复正常。
        // 这不是运动判据/保护，只是传感器读数合理性过滤。
        if (hypotf(dx_f, dy_l) > (float)MECANUM_ODOM_DELTA_MAX_MM) {
            static uint32_t s_bad_delta_cnt;
            ++s_bad_delta_cnt;
            if ((s_bad_delta_cnt & 0x0Fu) == 1u) {
                Serial.printf("[M!] 里程增量异常丢弃 dx=%.1f dy=%.1f mm（累计 %lu）\n",
                              (double)dx_f, (double)dy_l, (unsigned long)s_bad_delta_cnt);
            }
            portEXIT_CRITICAL(&s_odom_mux);
            continue;
        }
        s_pending_dx_mm += dx_f;
        s_pending_dy_mm += dy_l;
        // 轮速航向：逆解里旋转项是 ±rot_mm_s ⇒ 旋转分量位移 = (−w0+w1−w2+w3)/4。
        // 平移增益 MOVE_GAIN_F/L 只标定平移，旋转通道不套（R 的有效值由实测定，见 docs/实测）。
        s_enc_yaw_rad += ((-w[0] + w[1] - w[2] + w[3]) / 4.0f) / TURN_RADIUS_MM;
        s_delta_ready = true;
        // 多消费者环：每组增量带绝对序号写入（仅供 seq/cursor 接口读取）
        ++s_delta_seq;
        const uint32_t slot = s_delta_seq % MECANUM_DELTA_RING;
        s_ring_dx[slot] = dx_f;
        s_ring_dy[slot] = dy_l;
        s_ring_seq[slot] = s_delta_seq;
        portEXIT_CRITICAL(&s_odom_mux);
    }
}

bool Mecanum_Init(void) {
    static bool s_task_started = false;   // 初始化幂等：重复 Init 不再建任务
    if (s_task_started) return true;
    // 四轮使能属执行器层（StepMotor_Enable 幂等）：保证编码器轮询任务启动时轮子已锁轴。
    StepMotor_Enable(true);

    portENTER_CRITICAL(&s_odom_mux);
    s_pending_dx_mm = 0.0f;
    s_pending_dy_mm = 0.0f;
    s_enc_yaw_rad = 0.0f;
    s_delta_ready = false;
    s_odom_valid = false;
    s_delta_seq = 0;
    memset(s_prev_counts, 0, sizeof s_prev_counts);
    memset(s_ring_seq, 0, sizeof s_ring_seq);
    portEXIT_CRITICAL(&s_odom_mux);

    // 20ms 编码器轮询/积分任务：位置反馈周期决定末端逼近的过冲量（实机 100ms 滞后致 ~50mm 过冲）。
    s_task_started = xTaskCreatePinnedToCore(mecanum_odom_task, "mecanum_odom", 4096,
                                             NULL, 3, NULL, 1) == pdPASS;
    return s_task_started;
}

uint32_t Mecanum_DeltaSeq(void) {
    uint32_t v;
    portENTER_CRITICAL(&s_odom_mux);
    v = s_delta_seq;
    portEXIT_CRITICAL(&s_odom_mux);
    return v;
}

bool Mecanum_ReadDelta(uint32_t *cursor, float *dx_f_mm, float *dy_l_mm) {
    if (cursor == NULL) return false;
    float sx = 0.0f, sy = 0.0f;
    bool any = false;
    portENTER_CRITICAL(&s_odom_mux);
    uint32_t cur = *cursor;
    if (cur > s_delta_seq) cur = s_delta_seq;                  // 重置/回退（cursor 比序列新）
    const uint32_t oldest = (s_delta_seq > MECANUM_DELTA_RING)
                                ? (s_delta_seq - MECANUM_DELTA_RING) : 0u;
    if (cur < oldest) cur = oldest;                            // 落后超容量：如实丢最旧
    for (uint32_t q = cur + 1; q <= s_delta_seq; ++q) {
        const uint32_t slot = q % MECANUM_DELTA_RING;
        if (s_ring_seq[slot] != q) continue;                   // 该槽已被更新的数据覆盖
        sx += s_ring_dx[slot];
        sy += s_ring_dy[slot];
        any = true;
    }
    *cursor = s_delta_seq;
    portEXIT_CRITICAL(&s_odom_mux);
    if (dx_f_mm) *dx_f_mm = sx;
    if (dy_l_mm) *dy_l_mm = sy;
    return any;
}

bool Mecanum_TakeDelta(float *dx_f_mm, float *dy_l_mm) {
    bool ready;
    portENTER_CRITICAL(&s_odom_mux);
    ready = s_delta_ready;
    if (dx_f_mm) *dx_f_mm = s_pending_dx_mm;
    if (dy_l_mm) *dy_l_mm = s_pending_dy_mm;
    s_pending_dx_mm = 0.0f;
    s_pending_dy_mm = 0.0f;
    s_delta_ready = false;
    portEXIT_CRITICAL(&s_odom_mux);
    return ready;
}

float Mecanum_EncYawRad(void) {
    float v;
    portENTER_CRITICAL(&s_odom_mux);
    v = s_enc_yaw_rad;
    portEXIT_CRITICAL(&s_odom_mux);
    return v;
}

void Mecanum_ResetOdom(void) {
    portENTER_CRITICAL(&s_odom_mux);
    s_pending_dx_mm = 0.0f;
    s_pending_dy_mm = 0.0f;
    s_enc_yaw_rad = 0.0f;
    s_delta_ready = false;
    s_odom_valid = false;   // 下一组四轮读数重新锁存为基准（重置时刻的位姿锚点）
    s_delta_seq = 0;        // 重置后序号归零（消费端 cursor 自动回退）
    memset(s_ring_seq, 0, sizeof s_ring_seq);
    portEXIT_CRITICAL(&s_odom_mux);
}