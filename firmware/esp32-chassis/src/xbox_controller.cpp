#include <Arduino.h>
#include <math.h>
#include <XboxSeriesXControllerESP32_asukiaaa.hpp>

#include "mecanum.h"
#include "mecanum_internal.h"
#include "chassis_config.h"
#include "xbox_controller.h"

// ── 可调配置 ─────────────────────────────────────────────────
// 全部参数在 chassis_config.h，可经 platformio.ini build_flags 用 -D 覆盖。

// 固定绑定目标手柄，库负责扫描、重连与订阅 HID 通知。
static XboxSeriesXControllerESP32_asukiaaa::Core xboxController(XBOX_CONTROLLER_MAC);
static uint32_t last_command_ms = 0;
static uint32_t last_status_ms = 0;

// 当前平滑后的速度 (mm/s, deg/s)
static float current_vx = 0;
static float current_vy = 0;
static float current_vtheta = 0;

static bool stopped_for_safety = false;
static bool was_connected = false;

// ── 双模式状态机 ────────────────────────────────────────────
// IDLE：两扳机都不按 → 停止电机
// VELOCITY：RT 按下 → 速度模式，力度决定速度大小
// POSITION：LT 按下 → 位置模式，按住充能位移，松开触发一次 move/turn
enum ControlMode { MODE_IDLE, MODE_VELOCITY, MODE_POSITION };
static ControlMode current_mode = MODE_IDLE;

// LT 位置模式充能状态
static uint32_t lt_press_start_ms = 0;   // LT 开始按下的时刻
static int32_t  lt_translation_mm = 0;   // 当前充能的平移位移(0~1000)

// ── 工具函数 ─────────────────────────────────────────────────
// 死区处理：输出归一化到 [-1000, 1000]。
static int apply_deadzone(uint16_t value) {
    const int center = XboxControllerNotificationParser::maxJoy / 2;
    int offset = (int)value - center;
    if (abs(offset) <= (int)STICK_DEADZONE) return 0;
    const int range = center - (int)STICK_DEADZONE;
    if (offset > 0) return ((offset - (int)STICK_DEADZONE) * 1000) / range;
    return ((offset + (int)STICK_DEADZONE) * 1000) / range;
}

static int scale_axis(int normalized, uint16_t max_value) {
    return (normalized * (int)max_value) / 1000;
}

// 速度斜坡。
static float ramp_axis(float current, float target, float accel, float decel,
                        float dt_s) {
    if (current == target) return current;

    const bool reversing = current != 0 && target != 0 &&
                           ((current > 0) != (target > 0));
    const float rate = (reversing || fabsf(target) < fabsf(current)) ? decel : accel;
    const float step = rate * dt_s;

    if (step < 0.001f) return target;

    if (target > current) {
        current += step;
        return current > target ? target : current;
    }
    current -= step;
    return current < target ? target : current;
}

// 安全停止：清零所有速度并立即停止电机。
static void stop_immediately(void) {
    current_vx = 0;
    current_vy = 0;
    current_vtheta = 0;
    last_command_ms = 0;
    // 断连/故障时把双模式状态一并复位：否则重连后带着旧模式与旧充能
    // （LT 一直按着时 held_ms 从断开前算起，一松手就满充能窜出 1 米）。
    current_mode = MODE_IDLE;
    lt_translation_mm = 0;
    lt_press_start_ms = 0;
    if (!stopped_for_safety) {
        mecanum_stop();
        stopped_for_safety = true;
    }
}

// ── 外部接口 ─────────────────────────────────────────────────
bool xbox_controller_init(void) {
    xboxController.begin();
    Serial.printf("[X] Xbox target %s\n", XBOX_CONTROLLER_MAC);
    return true;
}

bool xbox_controller_connected(void) {
    return xboxController.isConnected() &&
           !xboxController.isWaitingForFirstNotification();
}

void xbox_controller_update(void) {
    xboxController.onLoop();

    const uint32_t now = millis();
    const bool connected = xbox_controller_connected();
    const bool has_input = connected;

    if (connected != was_connected) {
        Serial.println(connected ? "[X] Connected" : "[X] Disconnected");
        was_connected = connected;
    }
    if (!connected && now - last_status_ms >= XBOX_SCAN_STATUS_MS) {
        Serial.printf("[X] Scanning, failed connections: %u\n",
                      xboxController.getCountFailedConnection());
        last_status_ms = now;
    }

    // 连接失败看门狗：该 BLE 库在连接失败后会 deleteBond，导致后续每次都是无绑定
    // 重连而陷入失败循环（见库 README Known issue）。累积失败超过阈值时整机重启，
    // 让 BLE 栈与绑定从干净状态重建。这是库官方 example 推荐的恢复方式。
    if (!connected && xboxController.getCountFailedConnection() >
                          XBOX_FAIL_RESTART_THRESHOLD) {
        Serial.println("[X] Too many failed connections, restarting...");
        Serial.flush();
        delay(50);
        ESP.restart();
    }

    if (!has_input) {
        const bool need_stop_log = !stopped_for_safety;
        stop_immediately();
        if (need_stop_log) {
            Serial.println(connected ? "[X] Waiting for input: STOP"
                           : "[X] Disconnected: STOP");
        }
        return;
    }

    if (now - last_command_ms < COMMAND_PERIOD_MS) return;
    const uint32_t elapsed_ms = last_command_ms == 0 ? COMMAND_PERIOD_MS :
                                now - last_command_ms;
    last_command_ms = now;
    const uint32_t integration_ms = elapsed_ms > MAX_INTEGRATION_MS
                                      ? MAX_INTEGRATION_MS : elapsed_ms;
    const float dt = (float)integration_ms / 1000.0f;

    const XboxControllerNotificationParser &input = xboxController.xboxNotif;

    // 扳机键按下判定（带死区，静止微小读数不算按下）。
    const bool lt_pressed = input.trigLT >= TRIG_THRESHOLD;
    const bool rt_pressed = input.trigRT >= TRIG_THRESHOLD;

    // 决定本周期目标模式。RT 优先于 LT（同时按以 RT 为准）。
    const ControlMode desired_mode = rt_pressed ? MODE_VELOCITY
                                      : (lt_pressed ? MODE_POSITION : MODE_IDLE);

    // 模式切换：先停止电机并清零斜坡速度与 LT 充能，保证切换干净。
    if (desired_mode != current_mode) {
        // 从 POSITION 切出 = LT 松开：优先执行松开触发（发 move/turn），
        // 而不是直接 stop。否则松开触发逻辑永远到不了。
        if (current_mode == MODE_POSITION) {
            const int joy_x = apply_deadzone(input.joyLHori);
            const int joy_y = apply_deadzone(input.joyLVert);
            const float mag = sqrtf((float)joy_x * joy_x + (float)joy_y * joy_y);
            // 移动距离按摇杆幅度缩放（推 30% 走 30%），推满仍是全量充能距离。
            int32_t mx = 0, my = 0;
            if (lt_translation_mm > 0 && mag > 0.5f) {
                float stick_scale = mag / 1000.0f;
                if (stick_scale > 1.0f) stick_scale = 1.0f;  // 对角推满时幅度>1
                const float dir_x = -(float)joy_x / mag;
                const float dir_y = (float)joy_y / mag;
                mx = (int32_t)lroundf(dir_y * lt_translation_mm * stick_scale);
                my = (int32_t)lroundf(dir_x * lt_translation_mm * stick_scale);
            }
            const int turn_stick = apply_deadzone(input.joyRHori);
            const int32_t turn_deg = (int32_t)((int64_t)turn_stick *
                                               MAX_LT_TURN_DEG / 1000);

            if (mx != 0 || my != 0 || turn_deg != 0) {
                // 平移与旋转合成一条相对命令，避免两条命令互相覆盖
                // （先发的 move 还没走完就被 turn 打断）。
                // 总时长 = 两分量各自时长取大，速度上限分别为
                // LT_MOVE_SPEED_MM_S 与 MECANUM_TURN_SPEED_DEG_S，两分量同时完成。
                const float move_time_ms =
                    (fabsf((float)mx) + fabsf((float)my)) /
                    (float)LT_MOVE_SPEED_MM_S * 1000.0f;
                const float turn_time_ms =
                    fabsf((float)turn_deg) / MECANUM_TURN_SPEED_DEG_S * 1000.0f;
                const uint32_t duration_ms =
                    (uint32_t)ceilf(fmaxf(move_time_ms, turn_time_ms));
                Serial.printf("[X] LT move dx=%d dy=%d (%dmm) turn=%d deg\n",
                              mx, my, lt_translation_mm, turn_deg);
                mecanum_move_combined(mx, my, turn_deg, duration_ms);
            }
            lt_translation_mm = 0;
        } else if (current_mode == MODE_VELOCITY) {
            mecanum_drive_velocity(0, 0, 0);  // 速度模式归零停止
        }
        current_vx = current_vy = current_vtheta = 0;
        stopped_for_safety = true;
        Serial.printf("[X] Mode %d -> %d\n", current_mode, desired_mode);
        current_mode = desired_mode;
        if (desired_mode == MODE_POSITION) lt_press_start_ms = now;
        return;
    }

    // ── 各模式处理 ────────────────────────────────────────────
    if (current_mode == MODE_POSITION) {
        // LT 位置模式：按住期间只充能，不下发电机命令（电机保持停止）。
        // 松开触发在上方模式切换分支处理（LT 松开 = POSITION→IDLE 切换）。
        const uint32_t held_ms = now - lt_press_start_ms;
        lt_translation_mm = (int32_t)(held_ms * LT_CHARGE_RATE_MM_S / 1000UL);
        if (lt_translation_mm > (int32_t)LT_CHARGE_MAX_MM)
            lt_translation_mm = (int32_t)LT_CHARGE_MAX_MM;
        return;
    }

    // RT 速度模式 与 IDLE 共用速度斜坡路径。
    // RT 力度决定速度大小（0~500mm/s），摇杆给方向（归一化向量）。
    float target_vx = 0, target_vy = 0, target_vtheta = 0;
    if (current_mode == MODE_VELOCITY) {
        const float rt_scale = (float)input.trigRT / (float)TRIG_MAX;
        const float speed = rt_scale * (float)MAX_VELOCITY_MM_S;
        const int joy_x = apply_deadzone(input.joyLHori);
        const int joy_y = apply_deadzone(input.joyLVert);
        const float mag = sqrtf((float)joy_x * joy_x + (float)joy_y * joy_y);
        if (mag > 0.5f) {
            const float dir_x = -(float)joy_x / mag;
            const float dir_y = (float)joy_y / mag;
            target_vx = dir_y * speed;
            target_vy = dir_x * speed;
        }
        const float turn_scale = (float)apply_deadzone(input.joyRHori) / 1000.0f;
        // 旋转上限由电机物理极限推导（≈6032°/s，见 chassis_config.h）。
        target_vtheta = turn_scale * rt_scale * MECANUM_MAX_TURN_DEG_S;
    }

    current_vx = ramp_axis(current_vx, target_vx,
                           TRANSLATION_ACCEL, TRANSLATION_DECEL, dt);
    current_vy = ramp_axis(current_vy, target_vy,
                           TRANSLATION_ACCEL, TRANSLATION_DECEL, dt);
    current_vtheta = ramp_axis(current_vtheta, target_vtheta,
                               TURN_ACCEL, TURN_DECEL, dt);

    const int32_t vx_i = (int32_t)lroundf(current_vx);
    const int32_t vy_i = (int32_t)lroundf(current_vy);
    const int32_t vtheta_i = (int32_t)lroundf(current_vtheta);

    // 停止判定：摇杆目标与斜坡速度都为 0 时下发电机停止。
    const bool stick_active = target_vx != 0.0f || target_vy != 0.0f ||
                              target_vtheta != 0.0f;
    const bool has_motion = vx_i != 0 || vy_i != 0 || vtheta_i != 0;
    if (!stick_active && !has_motion) {
        if (!stopped_for_safety) {
            if (mecanum_drive_velocity(0, 0, 0)) {
                stopped_for_safety = true;
                Serial.println("[X] Stick centered: STOP");
            }
        }
        return;
    }

    stopped_for_safety = false;
    if (!mecanum_drive_velocity(vx_i, vy_i, vtheta_i)) {
        Serial.println("[X] Chassis command failed: STOP");
        stop_immediately();
    }
}
