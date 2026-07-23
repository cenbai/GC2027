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

// ── 轮序与安装极性（已实机验证，勿随意改动）──────────────────
// 数组下标与车轮位置一一对应，全文件所有 wheel_mm[] 都按此顺序：
//
//   下标  车位   CAN 地址
//     0   左前 LF    1
//     1   右前 RF    2
//     2   左后 LR    3
//     3   右后 RR    4
//
// 车体坐标系（定义在 mecanum.h）：
//   +X = 车头前方   +Y = 车体左侧   正转 = 逆时针（俯视）
//
// 左右两侧电机镜像安装：同样的"车轮前进"对应相反的电机轴正转向。
// 因此右侧（RF/RR）极性取负，把运动学算出的轮位移换算成电机脉冲时补偿。
// 若整车前后反向，应改输入端（xbox_controller.cpp 的 target_vx 符号），
// 而不是改这里的极性——否则会同时破坏横移/旋转方向。
static const uint8_t motor_addrs[MECANUM_WHEEL_COUNT] = {1, 2, 3, 4};   // LF, RF, LR, RR
static const int8_t motor_polarity[MECANUM_WHEEL_COUNT] = {-1, 1, -1, 1}; // 左正 右负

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

    // X 型麦轮逆解，顺序固定为 LF, RF, LR, RR。
    const float wheel_mm[MECANUM_WHEEL_COUNT] = {
        (float)x_mm + (float)y_mm,  // LF
        (float)x_mm - (float)y_mm,  // RF
        (float)x_mm - (float)y_mm,  // LR
        (float)x_mm + (float)y_mm,  // RR
    };
    return submit_wheel_distance(wheel_mm, (float)speed_mm_s);
}

bool mecanum_turn(int32_t omega_deg) {
    if (omega_deg == 0) return true;

    const float turn_radius = (MECANUM_TRACK_WIDTH_MM + MECANUM_WHEELBASE_MM) / 2.0f;
    const float wheel_mm = (float)omega_deg / 360.0f * 2.0f * (float)M_PI * turn_radius;
    const float turn_speed_mm_s = MECANUM_TURN_SPEED_DEG_S / 360.0f *
                                  2.0f * (float)M_PI * turn_radius;
    // 逆时针（+omega）时左侧后退、右侧前进。顺序 LF, RF, LR, RR。
    const float wheel_distances[MECANUM_WHEEL_COUNT] = {
        -wheel_mm,  // LF
         wheel_mm,  // RF
        -wheel_mm,  // LR
         wheel_mm,  // RR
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
    // 平移与旋转合成，顺序 LF, RF, LR, RR。
    const float wheel_mm[MECANUM_WHEEL_COUNT] = {
        (float)x_mm + (float)y_mm - rotation_mm,  // LF
        (float)x_mm - (float)y_mm + rotation_mm,  // RF
        (float)x_mm - (float)y_mm - rotation_mm,  // LR
        (float)x_mm + (float)y_mm + rotation_mm,  // RR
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
