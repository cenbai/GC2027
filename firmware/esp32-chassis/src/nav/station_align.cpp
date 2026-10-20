#include "station_align.h"

#include <Arduino.h>
#include <math.h>

#include "app/chassis_events.h"
#include "config/align.h"
#include "est/station_kf.h"
#include "link/arm_cam.h"
#include "map.h"
#include "nav.h"

// ═══════════════════════════════════════════════════════════════════════
//  站点精定位：视觉环心 → 底盘微调（0x16 启动 / 0x3B 结果）
//  与参考队同形态的最简版：测一次 → 解一次 → 动一次 → 再测，进带即收手。
//  仅三个参数：J（车体系 px/mm）、tol（收手量，默认 8mm ⇒ 验收 1cm 留 2mm 余量）、
//  speed（修正移动限速）。没有四级上限、没有累计量上限、没有迭代配额：
//  那些只是把"没调好"伪装成"保护"，真出问题时看残余误差就够。
// ═══════════════════════════════════════════════════════════════════════
typedef enum { ALIGN_IDLE = 0, ALIGN_MEASURE, ALIGN_MOVE } align_state_t;

static struct {
    align_state_t state;
    uint32_t phase_ms;
    float du, dv;              // 最近一次测量（KF 滤波值，px）
    float df0, dr0;            // 首次修正量（车体系 mm）= 这一程走偏量
    float prev_mag;            // 上一步"还需修正量"（判再也改不动）
    int32_t tx, ty;            // 本步目标
} s_align;

// 运行时参数（RAM；默认见 config/align.h；0x16 op=1 改）
static float sa_j[4] = {STATION_ALIGN_J0, STATION_ALIGN_J1,
                        STATION_ALIGN_J2, STATION_ALIGN_J3};
static float sa_tol_mm     = STATION_ALIGN_TOL_MM;
static float sa_speed_mm_s = STATION_ALIGN_SPEED_MM_S;

// 测量窗口：等够这么多帧再读，噪声才压得住（相机 ~59fps ⇒ 40 帧 ≈ 0.7s）
#define SA_MIN_UPDATES   40
#define SA_WAIT_FRAME_MS 2500   // 开上行后等首帧/等帧数的上限（相机/链路真故障）

bool station_align_busy(void) { return s_align.state != ALIGN_IDLE; }

static void sa_finish(uint8_t code) {
    arm_cam_set_capture_mode(ARM_CAP_STANDBY);
    s_align.state = ALIGN_IDLE;
    app_send_station_align_report(code, 0,
                                  (int16_t)lroundf(s_align.du * 100.0f),
                                  (int16_t)lroundf(s_align.dv * 100.0f),
                                  (int16_t)lroundf(s_align.df0 * 10.0f),
                                  (int16_t)lroundf(s_align.dr0 * 10.0f));
    Serial.printf("[SA] code=%u e=(%.2f,%.2f)px first=(%.1f,%.1f)mm\n",
                  (unsigned)code, (double)s_align.du, (double)s_align.dv,
                  (double)s_align.df0, (double)s_align.dr0);
}

static void sa_measure(void) {
    station_kf_filter()->reset();   // 本阶段重新取平均（清 x/P/updates，保留 u0/v0/R/Q）
    s_align.phase_ms = millis();
    s_align.state = ALIGN_MEASURE;
}

// 解算 → 进带收手 / 不再改善收手 / 否则走一步。
static void sa_evaluate(void) {
    KalmanFilter *f = station_kf_filter();
    s_align.du = f->state(0);
    s_align.dv = f->state(1);

    const float det = sa_j[0] * sa_j[3] - sa_j[1] * sa_j[2];
    if (fabsf(det) < 1e-6f) { sa_finish(1); return; }        // J 被改坏：不动
    const float a = -s_align.du, b = -s_align.dv;
    float df = ( sa_j[3] * a - sa_j[1] * b) / det;
    float dr = (-sa_j[2] * a + sa_j[0] * b) / det;
    const float mag = sqrtf(df * df + dr * dr);
    if (s_align.prev_mag >= 1.0e9f) { s_align.df0 = df; s_align.dr0 = dr; }  // 首次 = 走偏量

    if (mag <= sa_tol_mm) { sa_finish(0); return; }          // 进精度带
    // 改不动了（含来回振荡）：如实上报残余，不再原地磨。
    if (mag >= s_align.prev_mag - 1.0f) { sa_finish(2); return; }
    s_align.prev_mag = mag;

    int32_t mx = 0, my = 0;
    int16_t hc = 0;
    map_get(&mx, &my, &hc);
    // 车体系 (f 前, r 右) → 场地系（车头=(cos h,sin h)，车右=(−sin h,cos h)）
    const float h = (float)hc / 100.0f * 3.14159265f / 180.0f;
    const float s = sinf(h), c = cosf(h);
    s_align.tx = mx + (int32_t)lroundf(df * c - dr * s);
    s_align.ty = my + (int32_t)lroundf(df * s + dr * c);
    if (!nav_move_to(s_align.tx, s_align.ty, (uint16_t)lroundf(sa_speed_mm_s))) {
        sa_finish(2);            // 提交不进去（例如路径执行中）：不动，如实上报
        return;
    }
    Serial.printf("[SA] e=(%.2f,%.2f)px -> (%.1f,%.1f)mm world=(%+ld,%+ld)\n",
                  (double)s_align.du, (double)s_align.dv, (double)df, (double)dr,
                  (long)(s_align.tx - mx), (long)(s_align.ty - my));
    s_align.phase_ms = millis();
    s_align.state = ALIGN_MOVE;
}

bool station_align_start(void) {
    if (s_align.state != ALIGN_IDLE) return false;
    if (nav_is_busy()) return false;   // 车在动/路径在跑：不抢
    arm_cam_set_capture_mode(ARM_CAP_PERIODIC);   // 动作窗口内才开上行（A5）
    s_align.prev_mag = 1.0e9f;
    s_align.df0 = s_align.dr0 = 0.0f;
    s_align.du = s_align.dv = 0.0f;
    sa_measure();
    Serial.printf("[SA] start J=[%.3f %.3f; %.3f %.3f] tol=%.1fmm\n",
                  (double)sa_j[0], (double)sa_j[1], (double)sa_j[2], (double)sa_j[3],
                  (double)sa_tol_mm);
    return true;
}

void station_align_abort(void) {
    if (s_align.state == ALIGN_IDLE) return;
    arm_cam_set_capture_mode(ARM_CAP_STANDBY);
    s_align.state = ALIGN_IDLE;
}

// 0x06 重播种后：坐标系重锚 ⇒ 旧的像素残差作废。
void station_align_on_calibrate(void) {
    if (s_align.state == ALIGN_IDLE) station_kf_filter()->reset();
}

void station_align_tick(void) {
    if (s_align.state == ALIGN_IDLE) return;
    if (s_align.state == ALIGN_MEASURE) {
        if (station_kf_filter()->updates() >= SA_MIN_UPDATES) { sa_evaluate(); return; }
        if (millis() - s_align.phase_ms > SA_WAIT_FRAME_MS) { sa_finish(1); }  // 无视觉
        return;
    }
    // ALIGN_MOVE：等这一小步走完（nav 到位后回 IDLE）再测
    if (nav_is_busy()) return;
    sa_measure();
}

bool station_align_set_param(uint8_t id, float v) {
    if (!(v == v) || v > 3.0e38f || v < -3.0e38f) return false;
    switch (id) {
    case 0: case 1: case 2: case 3: sa_j[id] = v; break;
    case 4: if (v < 0.5f || v > 50.0f) return false; sa_tol_mm = v; break;
    case 5: if (v < 20.0f || v > 600.0f) return false; sa_speed_mm_s = v; break;
    default: return false;
    }
    return true;
}
