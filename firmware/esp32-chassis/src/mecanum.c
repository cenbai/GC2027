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

// ── 速度模式（摇杆连续控制）──────────────────────────────────
// 与位置模式共用同一套麦轮逆解，只是把"位移"换成"速度"。
// 速度模式没有"走完一段就停"的固有顿挫，电机持续匀速旋转，适合摇杆连续控制。
bool mecanum_drive_velocity(int32_t vx_mm_s, int32_t vy_mm_s,
                            int32_t omega_deg_s) {
    // 全归零：平滑停止。用 sync=false 逐轮停，避免残留缓存。
    if (vx_mm_s == 0 && vy_mm_s == 0 && omega_deg_s == 0) {
        bool ok = true;
        for (int i = 0; i < MECANUM_WHEEL_COUNT; i++) {
            ok = zdt_stop(motor_addrs[i], false) && ok;
        }
        return ok;
    }

    const float turn_radius = (MECANUM_TRACK_WIDTH_MM + MECANUM_WHEELBASE_MM) / 2.0f;
    // omega 换算成轮缘线速度 mm/s：omega(deg/s) → 弧度/s × 转向半径
    const float rot_mm_s = (float)omega_deg_s / 360.0f * 2.0f * (float)M_PI *
                           turn_radius;
    // 四轮线速度，顺序 LF, RF, LR, RR（与位置模式公式一致）。
    const float wheel_mm_s[MECANUM_WHEEL_COUNT] = {
        (float)vx_mm_s + (float)vy_mm_s - rot_mm_s,  // LF
        (float)vx_mm_s - (float)vy_mm_s + rot_mm_s,  // RF
        (float)vx_mm_s - (float)vy_mm_s - rot_mm_s,  // LR
        (float)vx_mm_s + (float)vy_mm_s + rot_mm_s,  // RR
    };

    // 全部先缓存（sync=true），最后统一触发，保证四轮同步起转。
    bool any_motion = false;
    for (int i = 0; i < MECANUM_WHEEL_COUNT; i++) {
        const float signed_rpm = wheel_mm_s[i] / ((float)M_PI * MECANUM_WHEEL_DIAMETER_MM) *
                                 60.0f * (float)motor_polarity[i];
        const float abs_rpm = fabsf(signed_rpm);
        // 速度模式下，单轮低速不再下发电机停止（停止会造成四轮不同步抖动）。
        // 改为以最低可用转速(1RPM)维持方向，让四轮始终在转。
        const uint16_t rpm = abs_rpm < 1.0f
                             ? 1
                             : (abs_rpm > MECANUM_MAX_RPM
                                ? (uint16_t)MECANUM_MAX_RPM
                                : (uint16_t)lroundf(abs_rpm));
        // 速度为 0 时方向无意义，按正方向处理（rpm 已为 1，实际近似不动）。
        const zdt_direction_t dir = signed_rpm >= 0.0f ? ZDT_CW : ZDT_CCW;
        any_motion = true;
        if (!zdt_set_speed(motor_addrs[i], dir, rpm, MECANUM_ACCELERATION, true)) {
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
