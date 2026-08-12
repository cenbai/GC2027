#include "mecanum.h"
#include "mecanum_internal.h"
#include "chassis_config.h"
#include "zdt_motor.h"

#include <Arduino.h>
#include <math.h>

// 轮数属结构常量，机械/运动学参数在 chassis_config.h（可 -D 覆盖）。
#define MECANUM_WHEEL_COUNT 4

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
//
// 3号(LR) 例外：实测其 CW 命令转向与同侧 1 号(LF) 相反（电机端方向参数与
// 同侧不一致；0x42 配置无差异、0xD4 正方向命令实测无效），故极性取 +1
// 软件补偿。若更换该电机或修复电机参数后，应把此值改回 -1 并实机验证。
static const uint8_t motor_addrs[MECANUM_WHEEL_COUNT] = {1, 2, 3, 4};   // LF, RF, LR, RR
static const int8_t motor_polarity[MECANUM_WHEEL_COUNT] = {-1, 1, 1, 1}; // LF, RF, LR(补偿), RR

static int32_t mm_to_pulses(float mm) {
    const float wheel_circumference = (float)M_PI * MECANUM_WHEEL_DIAMETER_MM;
    return (int32_t)lroundf(mm / wheel_circumference * MECANUM_PULSES_PER_REV);
}

static uint16_t mm_s_to_rpm(float speed_mm_s) {
    const float wheel_circumference = (float)M_PI * MECANUM_WHEEL_DIAMETER_MM;
    const float rpm = speed_mm_s / wheel_circumference * 60.0f;

    if (rpm < MECANUM_MIN_RPM) return (uint16_t)MECANUM_MIN_RPM;
    if (rpm > MECANUM_MAX_RPM) return (uint16_t)MECANUM_MAX_RPM;
    return (uint16_t)lroundf(rpm);
}

// 麦轮逆解（全文件唯一实现）：车体速度 (vx, vy) mm/s 与旋转 omega deg/s
// → 四轮线速度 mm/s。顺序固定 LF, RF, LR, RR（见上方轮序说明）。
// 正 omega = 逆时针（左侧后退、右侧前进）。
static void mecanum_wheel_speeds(float vx, float vy, float omega_deg_s,
                                 float out[MECANUM_WHEEL_COUNT]) {
    const float rot_mm_s = omega_deg_s / 360.0f * 2.0f * (float)M_PI *
                           MECANUM_TURN_RADIUS_MM;
    out[0] = vx + vy - rot_mm_s;  // LF
    out[1] = vx - vy + rot_mm_s;  // RF
    out[2] = vx - vy - rot_mm_s;  // LR
    out[3] = vx + vy + rot_mm_s;  // RR
}

static void stop_all_motors(void) {
    for (int i = 0; i < MECANUM_WHEEL_COUNT; i++) {
        zdt_stop(motor_addrs[i], false);
    }
}

// 初始化：开机使能四台电机并逐台读 3A 状态自检。
// 此前固件只在 Luckfox 发 ENABLE 命令时使能，上电后电机可能一直松轴；
// 统一在开机时使能，自检结果经 [Z] 事件回调打印（使能=0 或堵转保护=1 即故障轮）。
bool mecanum_init(void) {
    bool ok = mecanum_enable();
    for (int i = 0; i < MECANUM_WHEEL_COUNT; i++) {
        zdt_read_motor_status(motor_addrs[i]);
    }
    return ok;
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
        if (rpms[i] == 0) rpms[i] = MECANUM_MIN_RPM;
    }

    return submit_position(pulses, rpms);
}

bool mecanum_move(int32_t x_mm, int32_t y_mm, uint16_t speed_mm_s) {
    if (x_mm == 0 && y_mm == 0) return true;
    if (speed_mm_s == 0) return false;

    float wheel_mm[MECANUM_WHEEL_COUNT];
    mecanum_wheel_speeds((float)x_mm, (float)y_mm, 0.0f, wheel_mm);
    return submit_wheel_distance(wheel_mm, (float)speed_mm_s);
}

bool mecanum_turn(int32_t omega_deg) {
    if (omega_deg == 0) return true;

    const float turn_speed_mm_s = MECANUM_TURN_SPEED_DEG_S / 360.0f *
                                  2.0f * (float)M_PI * MECANUM_TURN_RADIUS_MM;
    float wheel_mm[MECANUM_WHEEL_COUNT];
    mecanum_wheel_speeds(0.0f, 0.0f, (float)omega_deg, wheel_mm);
    return submit_wheel_distance(wheel_mm, turn_speed_mm_s);
}

bool mecanum_move_combined(int32_t x_mm, int32_t y_mm, int32_t omega_deg,
                           uint32_t duration_ms) {
    if (x_mm == 0 && y_mm == 0 && omega_deg == 0) return true;
    if (duration_ms == 0) return false;

    float wheel_mm[MECANUM_WHEEL_COUNT];
    mecanum_wheel_speeds((float)x_mm, (float)y_mm, (float)omega_deg, wheel_mm);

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

    float wheel_mm_s[MECANUM_WHEEL_COUNT];
    mecanum_wheel_speeds((float)vx_mm_s, (float)vy_mm_s, (float)omega_deg_s,
                         wheel_mm_s);

    // 车体速度 → 带极性的四轮 RPM，同时记录最大绝对值。
    float signed_rpm[MECANUM_WHEEL_COUNT];
    float max_abs_rpm = 0.0f;
    for (int i = 0; i < MECANUM_WHEEL_COUNT; i++) {
        signed_rpm[i] = wheel_mm_s[i] / ((float)M_PI * MECANUM_WHEEL_DIAMETER_MM) *
                        60.0f * (float)motor_polarity[i];
        const float abs_rpm = fabsf(signed_rpm[i]);
        if (abs_rpm > max_abs_rpm) max_abs_rpm = abs_rpm;
    }

    // 超过单轮上限时按比例整体缩放，保留车体运动方向。
    // 逐轮独立 clamp 会破坏四轮比例，大速度平移+旋转合成时实际方向偏离指令。
    if (max_abs_rpm > MECANUM_MAX_RPM) {
        const float scale = MECANUM_MAX_RPM / max_abs_rpm;
        for (int i = 0; i < MECANUM_WHEEL_COUNT; i++) signed_rpm[i] *= scale;
    }

    // 全部先缓存（sync=true），最后统一触发，保证四轮同步起转。
    for (int i = 0; i < MECANUM_WHEEL_COUNT; i++) {
        const float abs_rpm = fabsf(signed_rpm[i]);
        // 速度模式下，单轮低速不再下发电机停止（停止会造成四轮不同步抖动）。
        // 改为以最低可用转速维持方向，让四轮始终在转。
        const uint16_t rpm = abs_rpm < (float)MECANUM_MIN_RPM
                             ? (uint16_t)MECANUM_MIN_RPM
                             : (uint16_t)lroundf(abs_rpm);
        // 速度为 0 时方向无意义，按正方向处理（rpm 已为最低，实际近似不动）。
        const zdt_direction_t dir = signed_rpm[i] >= 0.0f ? ZDT_CW : ZDT_CCW;
        // 速度命令用 sync=false 立即执行，不用 FF 广播同步触发。
        // 实测：FF(0x000 最高优先级) 会抢占电机 ACK，导致电机端 tx_err 累积
        // BUS-OFF，级联到 ESP32 也 BUS-OFF（现象：速度模式反复 Chassis command failed）。
        // 速度命令每周期都在更新，同步触发无必要。
        if (!zdt_set_speed(motor_addrs[i], dir, rpm, MECANUM_ACCELERATION, false)) {
            stop_all_motors();
            return false;
        }
    }
    return true;
}
