// ── 站点精定位闭环实现（视觉环心 → 底盘位移）──────────────────────────
// 设计要点（为什么这么做）：
//  1. 只做"小步闭环"，不改 NAV：每步修正都走 nav_move_to/NAV 速度闭环，
//     到位判据仍由 nav 负责；本模块只决定"下一步往哪走、走多少"。
//  2. 每步测量口径统一：进测量阶段先 reset 站点 KF（随机游走，复位权重归零），
//     等 updates 达到下限再读状态 ⇒ 每次读到的都是"这一步停稳后的平均环心"。
//  3. 收手条件用"还需修正的毫米数 ≤ tol"（默认 8mm，验收 1cm），不是"看着差不多"：
//     硬件地板 = NAV 死区 5mm + 小位移打滑（实测 3~7mm 的修正不可靠），tol 压更小只会抖。
//  4. 终止只有三种：精度达标 / 真实故障（无视觉、nav 故障、J 奇异、野值）/
//     无进展或迭代上限（如实上报最终误差，不假装成功）。累计时长不作为失败判据。

#include "station_align.h"

#include <Arduino.h>
#include <math.h>

#include "app/chassis_events.h"
#include "config/align.h"      // 默认参数（J/tol/speed/...，全部可运行时改）
#include "config/nav.h"        // NAV_POS_DEAD_MM：nav 到位死区，判"这道命令走完没"
#include "est/station_kf.h"
#include "exec/exec.h"
#include "link/arm_cam.h"
#include "map.h"
#include "nav/nav.h"
#include "nav/station_align_math.h"

typedef enum { SA_IDLE = 0, SA_CAM, SA_MEASURE, SA_MOVE } sa_state_t;

// 运行时参数（RAM；默认见 config/align.h；0x16 op=1 改）
static float s_j[4] = {STATION_ALIGN_J0, STATION_ALIGN_J1,
                       STATION_ALIGN_J2, STATION_ALIGN_J3};
static float s_tol_mm      = STATION_ALIGN_TOL_MM;
static float s_speed_mm_s  = STATION_ALIGN_SPEED_MM_S;
static float s_max_corr_mm = STATION_ALIGN_MAX_CORR_MM;
static float s_min_updates = STATION_ALIGN_MIN_UPDATES;
static float s_max_iter    = STATION_ALIGN_MAX_ITER;

static sa_state_t s_state = SA_IDLE;
static uint8_t  s_iters = 0;                  // 已完成的修正移动次数
static uint8_t  s_stall = 0;                  // 连续"没变好"的次数
static float    s_last_mag_mm = 1.0e9f;       // 上一步还需修正量
static float    s_total_mm = 0.0f;            // 本次累计下发的修正量（安全网）
static float    s_du_px = 0.0f, s_dv_px = 0.0f;   // 最近一次测量（结果帧用）
// 首次修正量（车体系 mm）：这是"车到站时偏了多少"的直接量测。
// 收尾残余 du/dv 由闭环自己压到 tol 以内，不能用来评估走偏；跨轮次误差辨识
// （腿间系统漂移/航向偏差）吃的就是这一对数值。
static float    s_df0_mm = 0.0f, s_dr0_mm = 0.0f;
static uint32_t s_phase_ms = 0;
static int32_t  s_move_tx = 0, s_move_ty = 0;

static void sa_defaults(void) {
    s_j[0] = STATION_ALIGN_J0; s_j[1] = STATION_ALIGN_J1;
    s_j[2] = STATION_ALIGN_J2; s_j[3] = STATION_ALIGN_J3;
    s_tol_mm      = STATION_ALIGN_TOL_MM;
    s_speed_mm_s  = STATION_ALIGN_SPEED_MM_S;
    s_max_corr_mm = STATION_ALIGN_MAX_CORR_MM;
    s_min_updates = STATION_ALIGN_MIN_UPDATES;
    s_max_iter    = STATION_ALIGN_MAX_ITER;
}

bool station_align_busy(void) { return s_state != SA_IDLE; }

// 收尾：相机回 STANDBY（A5 红线）+ 上报 0x3B + 回 IDLE。
static void sa_finish(uint8_t code) {
    arm_cam_set_capture_mode(ARM_CAP_STANDBY);
    s_state = SA_IDLE;
    app_send_station_align_report(code, s_iters,
                                  (int16_t)lroundf(s_du_px * 100.0f),
                                  (int16_t)lroundf(s_dv_px * 100.0f),
                                  (int16_t)lroundf(s_df0_mm * 10.0f),
                                  (int16_t)lroundf(s_dr0_mm * 10.0f));
    Serial.printf("[SA] done code=%u iters=%u e=(%.2f,%.2f)px moved=%.1fmm"
                  " first=(%.1f,%.1f)mm\n",
                  (unsigned)code, (unsigned)s_iters, (double)s_du_px,
                  (double)s_dv_px, (double)s_total_mm,
                  (double)s_df0_mm, (double)s_dr0_mm);
}

static void sa_enter_measure(void) {
    station_kf_filter()->reset();   // 本阶段重新取平均：清 x/P/updates，保留 u0/v0/R/Q/gate
    s_phase_ms = millis();
    s_state = SA_MEASURE;
}

// 计算下一步修正并下发；或收尾。
static void sa_evaluate(void) {
    KalmanFilter *f = station_kf_filter();
    s_du_px = f->state(0);
    s_dv_px = f->state(1);

    float df = 0.0f, dr = 0.0f;
    if (!sa_solve_delta(s_j, s_du_px, s_dv_px, &df, &dr)) {
        sa_finish(SA_CODE_BAD_J);
        return;
    }
    float mag = sqrtf(df * df + dr * dr);

    // 首次测量 = 这一程的走偏量（在限幅之前记，记的是真实值不是被砍后的值）
    if (s_iters == 0) { s_df0_mm = df; s_dr0_mm = dr; }

    // 首次测量就超出入站误差上限：不在这站/环认错了。拒绝动，如实上报。
    if (s_iters == 0 && mag > STATION_ALIGN_MAX_ENTER_MM) {
        sa_finish(SA_CODE_BAD_TARGET);
        return;
    }
    if (mag <= s_tol_mm) {          // 达到精度带（默认 8mm，验收 1cm）
        sa_finish(SA_CODE_OK);
        return;
    }
    // 无进展：连续两次修正量都没变小 ⇒ 执行器/量测已经不响应，如实上报（不假装收敛）。
    if (mag >= s_last_mag_mm - STATION_ALIGN_PROGRESS_MM) {
        if (++s_stall >= 2) { sa_finish(SA_CODE_NO_PROGRESS); return; }
    } else {
        s_stall = 0;
    }
    s_last_mag_mm = mag;

    if ((float)s_iters >= s_max_iter) { sa_finish(SA_CODE_MAX_ITER); return; }

    if (mag > s_max_corr_mm) {      // 单次限幅（防野值一脚油门）
        const float k = s_max_corr_mm / mag;
        df *= k; dr *= k; mag = s_max_corr_mm;
    }
    s_total_mm += mag;
    if (s_total_mm > STATION_ALIGN_MAX_TOTAL_MM) {
        sa_finish(SA_CODE_BAD_TARGET);
        return;
    }

    int32_t mx = 0, my = 0;
    int16_t hc = 0;
    map_get(&mx, &my, &hc);
    float dx = 0.0f, dy = 0.0f;
    sa_chassis_to_world(df, dr, (float)hc / 100.0f, &dx, &dy);
    s_move_tx = mx + (int32_t)lroundf(dx);
    s_move_ty = my + (int32_t)lroundf(dy);
    if (!nav_move_to(s_move_tx, s_move_ty, (uint16_t)lroundf(s_speed_mm_s))) {
        sa_finish(SA_CODE_NAV_FAULT);   // 例如路径执行中/排队槽满：如实失败
        return;
    }
    Serial.printf("[SA] iter=%u e=(%.2f,%.2f)px -> (df,dr)=(%.1f,%.1f)mm "
                  "world=(%+ld,%+ld)\n",
                  (unsigned)s_iters, (double)s_du_px, (double)s_dv_px,
                  (double)df, (double)dr,
                  (long)(s_move_tx - mx), (long)(s_move_ty - my));
    s_phase_ms = millis();
    s_state = SA_MOVE;
}

bool station_align_start(void) {
    if (s_state != SA_IDLE) {
        Serial.println("[SA] start 拒绝：已在运行");
        return false;
    }
    if (!map_is_calibrated()) {
        Serial.println("[SA] start 拒绝：未标定（坐标系未建立）");
        return false;
    }
    if (nav_is_busy()) {
        Serial.println("[SA] start 拒绝：nav 忙（车在动/路径执行中）");
        return false;
    }
    if (!exec_nav_allowed()) {
        Serial.println("[SA] start 拒绝：臂域忙（要求机械臂静止在观测位姿）");
        return false;
    }
    // A5：只在动作窗口内开上行；窗口结束（含任何失败路径）都回 STANDBY。
    arm_cam_set_capture_mode(ARM_CAP_PERIODIC);
    station_kf_filter()->reset();
    s_iters = 0; s_stall = 0;
    s_last_mag_mm = 1.0e9f; s_total_mm = 0.0f;
    s_du_px = 0.0f; s_dv_px = 0.0f;
    s_df0_mm = 0.0f; s_dr0_mm = 0.0f;
    s_phase_ms = millis();
    s_state = SA_CAM;
    Serial.printf("[SA] start：J=[%.3f %.3f; %.3f %.3f] tol=%.1fmm speed=%.0fmm/s\n",
                  (double)s_j[0], (double)s_j[1], (double)s_j[2], (double)s_j[3],
                  (double)s_tol_mm, (double)s_speed_mm_s);
    return true;
}

// 0x06 重播种后调用：坐标系被重新锚定，旧的像素残差（KF 状态）随之作废。
// 只在 IDLE 时清：正在测量时清会把这一阶段的平均打断（那时应当先中止再标定）。
void station_align_on_calibrate(void) {
    if (s_state != SA_IDLE) return;
    station_kf_filter()->reset();
}

void station_align_abort(void) {
    if (s_state == SA_IDLE) return;
    arm_cam_set_capture_mode(ARM_CAP_STANDBY);
    Serial.printf("[SA] abort（state=%u；STOP 语义不发结果帧）\n", (unsigned)s_state);
    s_state = SA_IDLE;
}

void station_align_tick(void) {
    switch (s_state) {
    case SA_IDLE:
        return;

    case SA_CAM:   // 等上行首帧（相机切 PERIODIC 后约 17~100ms 就来）
        if (arm_cam_vision_ready(0)) { sa_enter_measure(); return; }
        if ((uint32_t)(millis() - s_phase_ms) > STATION_ALIGN_CAM_TIMEOUT_MS)
            sa_finish(SA_CODE_NO_VISION);
        return;

    case SA_MEASURE: {
        KalmanFilter *f = station_kf_filter();
        if (!f->healthy()) { sa_finish(SA_CODE_KF_UNHEALTHY); return; }
        if ((float)f->updates() >= s_min_updates) { sa_evaluate(); return; }
        if ((uint32_t)(millis() - s_phase_ms) > STATION_ALIGN_MEAS_TIMEOUT_MS)
            sa_finish(SA_CODE_NO_VISION);
        return;
    }

    case SA_MOVE: {
        if (nav_is_busy()) return;
        int32_t mx = 0, my = 0;
        int16_t hc = 0;
        map_get(&mx, &my, &hc);
        const int32_t ex = abs((int)(mx - s_move_tx));
        const int32_t ey = abs((int)(my - s_move_ty));
        if (ex <= NAV_POS_DEAD_MM + 2 && ey <= NAV_POS_DEAD_MM + 2) {
            s_iters++;
            sa_enter_measure();
        } else {
            // nav 结束了却没到目标：停滞/边界保护停车（nav 已上报 0x09 reason=2）
            sa_finish(SA_CODE_NAV_FAULT);
        }
        return;
    }
    }
}

bool station_align_set_param(uint8_t id, float value) {
    if (!(value == value) || value > 3.0e38f || value < -3.0e38f) {   // NaN/Inf 不污染参数
        Serial.printf("[SA] set %u 拒绝：非法值\n", (unsigned)id);
        return false;
    }
    switch (id) {
    case 0: case 1: case 2: case 3:
        s_j[id] = value;
        break;
    case 4:
        if (value < 0.5f || value > 50.0f) return false;   // 精度带 0.5~50mm
        s_tol_mm = value;
        break;
    case 5:
        if (value < 20.0f || value > 600.0f) return false; // 修正移动限速
        s_speed_mm_s = value;
        break;
    case 6:
        if (value < 10.0f || value > 400.0f) return false;
        s_max_corr_mm = value;
        break;
    case 7:
        if (value < 5.0f || value > 600.0f) return false;
        s_min_updates = value;
        break;
    case 8:
        if (value < 1.0f || value > 30.0f) return false;
        s_max_iter = value;
        break;
    case 9:   // 恢复默认（写 >=0.5 生效）
        if (value >= 0.5f) { sa_defaults(); Serial.println("[SA] 参数恢复默认"); return true; }
        return false;
    default:
        return false;
    }
    Serial.printf("[SA] set param=%u val=%g -> ok（J=[%.3f %.3f; %.3f %.3f] tol=%.1f）\n",
                  (unsigned)id, (double)value, (double)s_j[0], (double)s_j[1],
                  (double)s_j[2], (double)s_j[3], (double)s_tol_mm);
    return true;
}