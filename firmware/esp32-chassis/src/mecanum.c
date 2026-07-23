#include "mecanum.h"
#include "mecanum_internal.h"
#include "zdt_motor.h"

#include <math.h>

#define MECANUM_WHEEL_COUNT 4
#define MECANUM_WHEEL_DIAMETER_MM 100.0f
#define MECANUM_TRACK_WIDTH_MM 130.0f
#define MECANUM_WHEELBASE_MM 130.0f
#define MECANUM_PULSES_PER_REV 3200.0f
#define MECANUM_MAX_RPM 3000.0f
#define MECANUM_ACCELERATION 50
#define MECANUM_TURN_SPEED_DEG_S 60.0f

// 轮序固定为：左前、右前、左后、右后。
static const uint8_t motor_addrs[MECANUM_WHEEL_COUNT] = {1, 2, 3, 4};

// 左右电机镜像安装：相同的车轮前进方向对应相反的电机轴转向。
// 运动学结果描述车轮的物理运动方向，安装极性只在下发电机脉冲时补偿。
static const int8_t motor_polarity[MECANUM_WHEEL_COUNT] = {-1, 1, -1, 1};

static int32_t mm_to_pulses(float mm) {
    const float wheel_circumference = (float)M_PI * MECANUM_WHEEL_DIAMETER_MM;
    return (int32_t)lroundf(mm / wheel_circumference * MECANUM_PULSES_PER_REV);
}

static uint16_t mm_s_to_rpm(float speed_mm_s) {
    const float wheel_circumference = (float)M_PI * MECANUM_WHEEL_DIAMETER_MM;
    const float rpm = speed_mm_s / wheel_circumference * 60.0f;

    if (rpm < 1.0f) return 1;
    if (rpm > MECANUM_MAX_RPM) return (uint16_t)MECANUM_MAX_RPM;
    return (uint16_t)lroundf(rpm);
}

static void stop_all_motors(void) {
    for (int i = 0; i < MECANUM_WHEEL_COUNT; i++) {
        zdt_stop(motor_addrs[i], false);
    }
}

bool mecanum_enable(void) {
    bool ok = true;
    for (int i = 0; i < MECANUM_WHEEL_COUNT; i++) {
        ok = zdt_set_enable(motor_addrs[i], true, false) && ok;
    }
    return ok;
}

bool mecanum_stop(void) {
    bool ok = true;
    for (int i = 0; i < MECANUM_WHEEL_COUNT; i++) {
        ok = zdt_stop(motor_addrs[i], false) && ok;
    }
    return ok;
}

static bool submit_position(const int32_t pulses[MECANUM_WHEEL_COUNT],
                            const uint16_t rpms[MECANUM_WHEEL_COUNT]) {
    bool any_motion = false;
    for (int i = 0; i < MECANUM_WHEEL_COUNT; i++) {
        if (pulses[i] != 0) any_motion = true;
    }

    for (int i = 0; i < MECANUM_WHEEL_COUNT; i++) {
        if (!zdt_set_position(motor_addrs[i], pulses[i], rpms[i],
                              MECANUM_ACCELERATION,
                              ZDT_POSITION_RELATIVE_TARGET, any_motion)) {
            stop_all_motors();
            return false;
        }
    }

    if (any_motion && !zdt_sync_trigger()) {
        stop_all_motors();
        return false;
    }
    return true;
}

static bool submit_wheel_distance(const float wheel_mm[MECANUM_WHEEL_COUNT],
                                  float max_speed_mm_s) {
    float max_mm = 0.0f;
    for (int i = 0; i < MECANUM_WHEEL_COUNT; i++) {
        const float abs_mm = fabsf(wheel_mm[i]);
        if (abs_mm > max_mm) max_mm = abs_mm;
    }
    if (max_mm == 0.0f) return true;

    const uint16_t max_rpm = mm_s_to_rpm(max_speed_mm_s);
    int32_t pulses[MECANUM_WHEEL_COUNT];
    uint16_t rpms[MECANUM_WHEEL_COUNT];
    for (int i = 0; i < MECANUM_WHEEL_COUNT; i++) {
        pulses[i] = mm_to_pulses(wheel_mm[i]) * motor_polarity[i];
        rpms[i] = (uint16_t)lroundf((float)max_rpm * fabsf(wheel_mm[i]) / max_mm);
        if (rpms[i] == 0) rpms[i] = 1;
    }

    return submit_position(pulses, rpms);
}

bool mecanum_move(int32_t x_mm, int32_t y_mm, uint16_t speed_mm_s) {
    if (x_mm == 0 && y_mm == 0) return true;
    if (speed_mm_s == 0) return false;

    // X 型麦轮逆解。轮序：左前、右前、左后、右后。
    const float wheel_mm[MECANUM_WHEEL_COUNT] = {
        (float)x_mm + (float)y_mm,
        (float)x_mm - (float)y_mm,
        (float)x_mm - (float)y_mm,
        (float)x_mm + (float)y_mm,
    };
    return submit_wheel_distance(wheel_mm, (float)speed_mm_s);
}

bool mecanum_turn(int32_t omega_deg) {
    if (omega_deg == 0) return true;

    const float turn_radius = (MECANUM_TRACK_WIDTH_MM + MECANUM_WHEELBASE_MM) / 2.0f;
    const float wheel_mm = (float)omega_deg / 360.0f * 2.0f * (float)M_PI * turn_radius;
    const float turn_speed_mm_s = MECANUM_TURN_SPEED_DEG_S / 360.0f *
                                  2.0f * (float)M_PI * turn_radius;
    const float wheel_distances[MECANUM_WHEEL_COUNT] = {
        -wheel_mm, wheel_mm, -wheel_mm, wheel_mm,
    };
    return submit_wheel_distance(wheel_distances, turn_speed_mm_s);
}

bool mecanum_move_combined(int32_t x_mm, int32_t y_mm, int32_t omega_deg,
                           uint32_t duration_ms) {
    if (x_mm == 0 && y_mm == 0 && omega_deg == 0) return true;
    if (duration_ms == 0) return false;

    const float turn_radius = (MECANUM_TRACK_WIDTH_MM + MECANUM_WHEELBASE_MM) / 2.0f;
    const float rotation_mm = (float)omega_deg / 360.0f *
                              2.0f * (float)M_PI * turn_radius;
    const float wheel_mm[MECANUM_WHEEL_COUNT] = {
        (float)x_mm + (float)y_mm - rotation_mm,
        (float)x_mm - (float)y_mm + rotation_mm,
        (float)x_mm - (float)y_mm - rotation_mm,
        (float)x_mm + (float)y_mm + rotation_mm,
    };

    float max_mm = 0.0f;
    for (int i = 0; i < MECANUM_WHEEL_COUNT; i++) {
        const float abs_mm = fabsf(wheel_mm[i]);
        if (abs_mm > max_mm) max_mm = abs_mm;
    }
    if (max_mm == 0.0f) return true;

    const float max_speed_mm_s = max_mm * 1000.0f / (float)duration_ms;
    return submit_wheel_distance(wheel_mm, max_speed_mm_s);
}
