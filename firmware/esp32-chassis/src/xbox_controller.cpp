#include <Arduino.h>
#include <XboxSeriesXControllerESP32_asukiaaa.hpp>

#include "mecanum.h"
#include "mecanum_internal.h"
#include "xbox_controller.h"

// ── 可调配置 ─────────────────────────────────────────────────
static const char XBOX_CONTROLLER_MAC[] = "3c:fa:06:22:4a:00";
static const uint16_t STICK_DEADZONE = 4096;
static const uint16_t MAX_TRANSLATION_MM_S = 300;  // 最高平移速度 mm/s
static const uint16_t MAX_TURN_DEG_S = 60;          // 最高旋转速度 deg/s
static const uint16_t MAX_SPEED_MM_S = 300;
static const uint32_t COMMAND_PERIOD_MS = 50;
static const uint32_t MAX_INTEGRATION_MS = 100;

// 速度斜坡；单位 mm/s²、deg/s²。
static const uint16_t TRANSLATION_ACCEL = 600;
static const uint16_t TRANSLATION_DECEL = 1000;
static const uint16_t TURN_ACCEL = 500;
static const uint16_t TURN_DECEL = 800;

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
    if (!connected && now - last_status_ms >= 2000) {
        Serial.printf("[X] Scanning, failed connections: %u\n",
                      xboxController.getCountFailedConnection());
        last_status_ms = now;
    }

    // 连接失败看门狗：该 BLE 库在连接失败后会 deleteBond，导致后续每次都是无绑定
    // 重连而陷入失败循环（见库 README Known issue）。累积失败超过阈值时整机重启，
    // 让 BLE 栈与绑定从干净状态重建。这是库官方 example 推荐的恢复方式。
    if (!connected && xboxController.getCountFailedConnection() > 3) {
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

    // 左摇杆：平移。实机装配下上推对应后退，故不再取反，使上推 = 前进。
    const float target_vx =
        (float)scale_axis(apply_deadzone(input.joyLVert), MAX_TRANSLATION_MM_S);
    const float target_vy =
        -(float)scale_axis(apply_deadzone(input.joyLHori), MAX_TRANSLATION_MM_S);
    // 右摇杆水平：旋转。
    const float target_vtheta =
        (float)scale_axis(apply_deadzone(input.joyRHori), MAX_TURN_DEG_S);

    current_vx = ramp_axis(current_vx, target_vx,
                           TRANSLATION_ACCEL, TRANSLATION_DECEL, dt);
    current_vy = ramp_axis(current_vy, target_vy,
                           TRANSLATION_ACCEL, TRANSLATION_DECEL, dt);
    current_vtheta = ramp_axis(current_vtheta, target_vtheta,
                               TURN_ACCEL, TURN_DECEL, dt);

    // 速度模式：斜坡后的车体速度直接整数化下发电机（ZDT 0xF6 速度命令）。
    // 电机持续匀速旋转，无位置模式"走完一小段就停"的顿挫，旋转/平移都连续。
    const int32_t vx_i = (int32_t)lroundf(current_vx);
    const int32_t vy_i = (int32_t)lroundf(current_vy);
    const int32_t vtheta_i = (int32_t)lroundf(current_vtheta);

    // 停止判定用"摇杆目标"而非斜坡后的速度：只要用户还在推（目标非0），
    // 即使斜坡速度暂时很小也持续下发速度命令，让电机连续转。
    // 只有摇杆目标真正归零（松手）才进入停止。避免 HID 抖动让速度瞬时
    // 跳零触发急停→重新加速的"周期性顿挫"。
    const bool stick_active = target_vx != 0.0f || target_vy != 0.0f ||
                              target_vtheta != 0.0f;
    const bool has_motion = vx_i != 0 || vy_i != 0 || vtheta_i != 0;
    if (!stick_active && !has_motion) {
        // 摇杆松开且斜坡已减速到 0：下发电机停止。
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
