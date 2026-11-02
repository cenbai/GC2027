// ── LEDC 舵机驱动实现（ESP32-S3，Arduino core 2.x LEDC API）─────────
// 50Hz / 14 位：周期 20000us → 1 步 ≈ 1.22us，优于常见舵机机械死区（>1us）。
// S3 的 LEDC 共 8 通道，本驱动占通道 0-3（与 servo_id_t 一一对应）。
// 排障注意：舵机动作异常先量供电与信号脚（引脚按原理图登记、未电学验证），
// 本模块只做脉宽映射、完整目标直写和到位时间估算，不做软件斜坡或小角度拆步。

#include "servo.h"
#include "chassis_config.h"   // config/manip.h 经统一入口引入

#include <Arduino.h>
#include "link/usb_tx.h"

#define SERVO_LEDC_FREQ_HZ   50
#define SERVO_LEDC_RES_BITS  14
#define SERVO_PERIOD_US      (1000000.0f / SERVO_LEDC_FREQ_HZ)  // 20000us
#define SERVO_DUTY_MAX       ((1UL << SERVO_LEDC_RES_BITS) - 1) // 16383

typedef struct {
    const uint8_t pin;
    const uint8_t ch;
    const char   *name;
    // 按路脉宽/角度区间（2026-10-08：原为全局宏，无法按路标定——设计文档 §六
    // 声称"每路可标定"，实现却四路共用一套，属实现与设计不符）
    uint16_t min_us, max_us;
    float    min_deg, max_deg;
    // 装配补偿（度）：只加在本路的"命令角 → 舵机角"这一步。舵机无位置反馈，
    // 换臂/重新装配的偏差只能是这一处固定偏移；加在映射层，上层仍按真实角建模。
    float    trim_deg;
    bool    active;    // 已出过至少一条命令
    float   cur_deg;   // 当前【命令】角（= 最近一次下发的角，无斜坡后即刻等于目标）
    float   tgt_deg;   // 目标角
    uint16_t raw_us;   // 最近一次"脉宽直控"值（0=从未直控过）
    uint32_t arrive_ms;// 按舵机速度推算的"物理到位时刻"（millis 基准）
} servo_chan_t;

static servo_chan_t s_ch[SERVO_COUNT] = {
    { SERVO_PIN_ARM_ROTATE, 0, "ARM_ROT",
      ARM_ROT_MIN_US, ARM_ROT_MAX_US, ARM_ROT_MIN_DEG, ARM_ROT_MAX_DEG, ARM_ROT_TRIM_DEG,
      false, 0.0f, 0.0f, 0, 0 },
    { SERVO_PIN_MAST,       1, "MAST",
      SERVO_MIN_US, SERVO_MAX_US, SERVO_MIN_DEG, SERVO_MAX_DEG, 0.0f, false, 0.0f, 0.0f, 0, 0 },
    { SERVO_PIN_TRAY,       2, "TRAY",
      TRAY_MIN_US, TRAY_MAX_US, TRAY_MIN_DEG, TRAY_MAX_DEG, 0.0f, false, 0.0f, 0.0f, 0, 0 },
    { SERVO_PIN_GRIPPER,    3, "GRIP",
      // 夹爪独立量程（180°）：与转臂 270° 不同路，不能共用 SERVO_MIN/MAX_*
      GRIPPER_MIN_US, GRIPPER_MAX_US, GRIPPER_MIN_DEG, GRIPPER_MAX_DEG, 0.0f, false, 0.0f, 0.0f, 0, 0 },
};

// 各路是否允许上电驱动（见 config/manip.h 的按路开关说明：转臂默认关）
// 维护态：LEDC 全 0（松轴）+ 命令锁。见 servo.h 说明。
static bool s_released = false;

static const bool s_boot_en[SERVO_COUNT] = {
    SERVO_BOOT_EN_ARM_ROT, SERVO_BOOT_EN_MAST,
    SERVO_BOOT_EN_TRAY, SERVO_BOOT_EN_GRIPPER,
};

// 角度 → 脉宽(us) → LEDC 占空比（按路参数）。
// **装配补偿的唯一生效点**：命令角 + 本路 trim 才是舵机角，之后按脉宽线性映射。
static uint32_t deg_to_duty(const servo_chan_t *c, float deg) {
    const float servo_deg = deg + c->trim_deg;
    const float span = c->max_deg - c->min_deg;
    const float us = (span == 0.0f)
                   ? (float)c->min_us
                   : (float)c->min_us + (servo_deg - c->min_deg) / span
                     * (float)(c->max_us - c->min_us);
    return (uint32_t)lroundf(us / SERVO_PERIOD_US * (float)SERVO_DUTY_MAX);
}

// deg_to_duty 的反函数（回到**命令角**口径：扣掉 trim）
float servo_quantized_deg(servo_id_t id, float deg) {
    if(id<0 || id>=SERVO_COUNT)return deg;
    const servo_chan_t *c=&s_ch[id];
    const float us=(float)deg_to_duty(c,deg)*SERVO_PERIOD_US/(float)SERVO_DUTY_MAX;
    return c->min_deg+(us-c->min_us)*(c->max_deg-c->min_deg)/(c->max_us-c->min_us)
           - c->trim_deg;
}

static void write_deg(servo_chan_t *c, float deg) {
    ledcWrite(c->ch, deg_to_duty(c, deg));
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
    // 按路驱动（见 config/manip.h 按路开关说明）。首令直写（无位置反馈），
    // 固件侧无法限速/中止——所以"哪一路上电允许驱动"必须逐路判定：
    // 雷达那路必须驱动（外参只在确定位成立），转臂那路当前禁止（量程未标定 +
    // 已发生过上电撞毁事故）。
    for (int i = 0; i < SERVO_COUNT; i++) {
        if (!s_boot_en[i]) {
            // 不驱动：duty 保持 0（舵机松轴）。如实打印，不假装已确定。
            LOG.printf("[S] %s 上电【不驱动】(按路开关=0)：松轴，需人工摆到安全位\n",
                          s_ch[i].name);
            continue;
        }
        s_ch[i].active = true;
        s_ch[i].tgt_deg = s_boot_deg[i];
        write_deg(&s_ch[i], s_boot_deg[i]);
        LOG.printf("[S] %s 上电 -> %.1f°（直写）\n", s_ch[i].name, s_boot_deg[i]);
    }
    LOG.println("[S] 上电舵机初始化完成（按路开关；未驱动路=松轴）");
#endif
    return true;
}

bool servo_release(bool released) {
    if (released) {
        for (int i = 0; i < SERVO_COUNT; i++) ledcWrite(s_ch[i].ch, 0);
        s_released = true;
        LOG.println("[S] 维护态：四路舵机失能（脉宽=0，松轴）；恢复用 servo_release(false)");
        return true;
    }
    s_released = false;
    for (int i = 0; i < SERVO_COUNT; i++) {
        // 只恢复"曾出过命令"的路：从未命令过的路（如上电不驱动的转臂）
        // 若在这里被写默认角，就是一次无人预期的直写跳变（历史上撞毁过夹爪）。
        if (!s_ch[i].active) {
            LOG.printf("[S] %s 直接恢复为松轴（从未出过命令，不写默认角）\n", s_ch[i].name);
            continue;
        }
        write_deg(&s_ch[i], s_ch[i].tgt_deg);
        LOG.printf("[S] %s 恢复 -> %.1f°\n", s_ch[i].name, s_ch[i].tgt_deg);
    }
    return true;
}

bool servo_is_released(void) { return s_released; }

bool servo_set_deg(servo_id_t id, float deg) {
    if (s_released) return false;   // 维护态：拒绝任何角度命令（不静默放行）
    if (id < 0 || id >= SERVO_COUNT) return false;
    servo_chan_t *c = &s_ch[id];
    // 【拒绝而非静默钳位】量程的权威在本函数（各路 *_MIN/MAX_DEG）。
    // 桥不做量程校验（避免两端抄两份、改一处漏一处），所以这里越界必须**明确拒绝**
    // 并打印原因；若静默钳位，上层会收到 ok:true 却执行了另一个角度（更危险）。
    if (deg < c->min_deg || deg > c->max_deg) {
        LOG.printf("[S!] %s 命令 %.1f° 越本路量程[%.0f,%.0f]，拒绝\n",
                      c->name, deg, (double)c->min_deg, (double)c->max_deg);
        return false;
    }
    const float from = c->active ? c->tgt_deg : c->cur_deg;
    c->tgt_deg = deg;
    c->active = true;
    // 大动作和对中小修正使用同一路径：完整目标一次直写，不按当前角度/角度差切换斜坡。
    write_deg(c, deg);
    // 以下仅估算到位等待时间，不延迟目标脉宽下发，也不产生中间角度命令。
    // 舵机无位置反馈，角度差/标称速度不是实测到位。
    float d = deg - from;
    if (d < 0) d = -d;
    c->arrive_ms = millis() + (uint32_t)lroundf(d / SERVO_SPEED_DPS * 1000.0f);
    LOG.printf("[S] %s %.1f->%.1f° t=%lums\n", c->name, (double)from, (double)deg,
               (unsigned long)millis());
    return true;
}

bool servo_set_us(servo_id_t id, uint16_t us) {
    if (s_released) return false;   // 维护态：拒绝脉宽直控
    if (id < 0 || id >= SERVO_COUNT) return false;
    servo_chan_t *c = &s_ch[id];
    // 按路护栏（不写死全局宏）：各舵机真实脉宽范围可能不同，标定时需逐路放宽。
    // 例：转臂（无机械限位、铭牌多配置）需试探 2500us 以上的范围。
    if (us < c->min_us || us > c->max_us) return false;
    // 直写脉宽（不经角度映射）。标定探边界用：立即生效，无斜坡。
    ledcWrite(c->ch, (uint32_t)lroundf((float)us / SERVO_PERIOD_US * (float)SERVO_DUTY_MAX));
    c->active = true;
    // cur_deg 失去意义（本路已脱离角度语义），按该路映射反算一个仅供显示的值
    const float span = c->max_deg - c->min_deg;
    const float us_span = (float)(c->max_us - c->min_us);
    c->cur_deg = c->tgt_deg = (us_span == 0.0f) ? c->min_deg
                 : c->min_deg + ((float)us - (float)c->min_us) / us_span * span;
    c->raw_us = us;
    LOG.printf("[S] %s <- %u us（脉宽直控/标定）\n", c->name, (unsigned)us);
    return true;
}

uint16_t servo_get_us(servo_id_t id) {
    if (id < 0 || id >= SERVO_COUNT) return 0;
    return s_ch[id].raw_us;
}

float servo_get_deg(servo_id_t id) {
    if (id < 0 || id >= SERVO_COUNT || !s_ch[id].active) return -1.0f;
    return s_ch[id].cur_deg;
}

// 是否"仍在运动"：舵机无位置反馈，用【按本路速度推算的到位时刻】判定。
// 这不是实测位置，但在"命令已下发 + 到达时间可估算"的前提下，比"立即 false"更接近真值。
bool servo_busy(servo_id_t id) {
    if (id < 0 || id >= SERVO_COUNT) return false;
    const servo_chan_t *c = &s_ch[id];
    if (!c->active) return false;
    return (int32_t)(millis() - c->arrive_ms) < 0;
}

bool servo_known(servo_id_t id) {
    if (id < 0 || id >= SERVO_COUNT) return false;
    const servo_chan_t *c = &s_ch[id];
    return c->active && !servo_busy(id);
}

bool servo_state_known(void) {
    for (int i = 0; i < SERVO_COUNT; i++) {
        if (!servo_known((servo_id_t)i)) return false;
    }
    return true;
}


