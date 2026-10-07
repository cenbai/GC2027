// ── LEDC 舵机驱动实现（ESP32-S3，Arduino core 2.x LEDC API）─────────
// 50Hz / 14 位：周期 20000us → 1 步 ≈ 1.22us，优于常见舵机机械死区（>1us）。
// S3 的 LEDC 共 8 通道，本驱动占通道 0-3（与 servo_id_t 一一对应）。
// 排障注意：舵机动作异常先量供电与信号脚（引脚按原理图登记、未电学验证），
// 别先怀疑驱动——本模块只有"脉宽映射 + 斜坡"两件事，没有状态机。

#include "servo.h"
#include "chassis_config.h"   // config/manip.h 经统一入口引入

#include <Arduino.h>

#define SERVO_LEDC_FREQ_HZ   50
#define SERVO_LEDC_RES_BITS  14
#define SERVO_PERIOD_US      (1000000.0f / SERVO_LEDC_FREQ_HZ)  // 20000us
#define SERVO_DUTY_MAX       ((1UL << SERVO_LEDC_RES_BITS) - 1) // 16383

typedef struct {
    const uint8_t pin;
    const uint8_t ch;
    const char   *name;
    bool    active;    // 已出过第一条命令（首条直接写，之后走斜坡）
    float   cur_deg;   // 当前输出角
    float   tgt_deg;   // 目标角
} servo_chan_t;

static servo_chan_t s_ch[SERVO_COUNT] = {
    { SERVO_PIN_ARM_ROTATE, 0, "ARM_ROT", false, 0.0f, 0.0f },
    { SERVO_PIN_MAST,       1, "MAST",    false, 0.0f, 0.0f },
    { SERVO_PIN_TRAY,       2, "TRAY",    false, 0.0f, 0.0f },
    { SERVO_PIN_GRIPPER,    3, "GRIP",    false, 0.0f, 0.0f },
};

// 角度 → 脉宽(us) → LEDC 占空比
static uint32_t deg_to_duty(float deg) {
    const float span = SERVO_MAX_DEG - SERVO_MIN_DEG;
    const float us = SERVO_MIN_US + (deg - SERVO_MIN_DEG) / span
                   * (float)(SERVO_MAX_US - SERVO_MIN_US);
    return (uint32_t)lroundf(us / SERVO_PERIOD_US * (float)SERVO_DUTY_MAX);
}

static void write_deg(servo_chan_t *c, float deg) {
    ledcWrite(c->ch, deg_to_duty(deg));
    c->cur_deg = deg;
}

// 各路上电默认位（顺序与 servo_id_t 一致）。为什么不能留 duty=0：
// 舵机无位置反馈，无脉冲=松轴悬空，位姿变任意值 —— 对雷达那一路会让外参失效、
// 并可能制造稳定假障碍（实机 R7）。详见 config/manip.h 的"上电默认位"说明。
static const float s_boot_deg[SERVO_COUNT] = {
    ARM_ROT_BOOT_DEG, MAST_BOOT_DEG, TRAY_BOOT_DEG, GRIPPER_BOOT_DEG,
};

bool servo_init(void) {
    for (int i = 0; i < SERVO_COUNT; i++) {
        // ledcSetup 返回实际频率（0 = 参数/资源失败）
        if (ledcSetup(s_ch[i].ch, SERVO_LEDC_FREQ_HZ, SERVO_LEDC_RES_BITS) == 0) {
            return false;
        }
        ledcAttachPin(s_ch[i].pin, s_ch[i].ch);
        ledcWrite(s_ch[i].ch, 0);
    }
#if SERVO_BOOT_EN
    // 上电即驱动到确定默认位（不留悬空）。首令直写（无位置反馈，跳变不可避免），
    // 但"有确定位"远好于"任意位"：舵机静止保持位比松轴乱摆安全得多。
    for (int i = 0; i < SERVO_COUNT; i++) {
        s_ch[i].active = true;
        s_ch[i].tgt_deg = s_boot_deg[i];
        write_deg(&s_ch[i], s_boot_deg[i]);
    }
    Serial.println("[S] 四路已驱动到上电默认位（不允许悬空；首令直写）");
#endif
    return true;
}

bool servo_set_deg(servo_id_t id, float deg) {
    if (id < 0 || id >= SERVO_COUNT) return false;
    servo_chan_t *c = &s_ch[id];
    if (deg < SERVO_MIN_DEG) deg = SERVO_MIN_DEG;
    if (deg > SERVO_MAX_DEG) deg = SERVO_MAX_DEG;
    c->tgt_deg = deg;
    if (!c->active) {
        // 首条命令：无位置反馈，只能直接写（跳变）。之后走斜坡。
        c->active = true;
        write_deg(c, deg);
        Serial.printf("[S] %s <- %.1f°（首令直写）\n", c->name, deg);
    } else {
        Serial.printf("[S] %s -> %.1f°（斜坡 %.0f°/s）\n",
                      c->name, deg, (double)SERVO_SLEW_DPS);
    }
    return true;
}

float servo_get_deg(servo_id_t id) {
    if (id < 0 || id >= SERVO_COUNT || !s_ch[id].active) return -1.0f;
    return s_ch[id].cur_deg;
}

bool servo_busy(servo_id_t id) {
    if (id < 0 || id >= SERVO_COUNT) return false;
    return s_ch[id].cur_deg != s_ch[id].tgt_deg;
}

bool servo_known(servo_id_t id) {
    if (id < 0 || id >= SERVO_COUNT) return false;
    const servo_chan_t *c = &s_ch[id];
    return c->active && (c->cur_deg == c->tgt_deg);
}

bool servo_state_known(void) {
    for (int i = 0; i < SERVO_COUNT; i++) {
        if (!servo_known((servo_id_t)i)) return false;
    }
    return true;
}

void servo_tick(void) {
    static uint32_t last_ms = 0;
    const uint32_t now = millis();
    if (now - last_ms < SERVO_TICK_MS) return;
    const float dt = (now - last_ms) / 1000.0f;
    last_ms = now;

    const float max_step = SERVO_SLEW_DPS * dt;
    for (int i = 0; i < SERVO_COUNT; i++) {
        servo_chan_t *c = &s_ch[i];
        if (!c->active || c->cur_deg == c->tgt_deg) continue;
        float d = c->tgt_deg - c->cur_deg;
        if (d > max_step) d = max_step;
        else if (d < -max_step) d = -max_step;
        write_deg(c, c->cur_deg + d);
    }
}
