// ── arm 主机回归假器件实现（详见 arm_fakes.h）─────────────────────────
// 只编进 tests/host 目标。假 ZDT 是物理模型：计数按虚拟时钟积分、顶住时电流升高。
// 事件回包走真实 device 事件路由（ctrl_handle_zdt_event），所以位置跟踪、离线判定、
// 停止 ACK、软接触电流判据都是被测代码在真实链路上跑。
#include "arm_fakes.h"

#include <math.h>
#include <string.h>

#include "harness.h"
#include "link/usb_tx.h"   // LOG（追踪用）
#include "zdt_motor.h"
#include "chassis_config.h"
#include "devices/servo/servo.h"
#include "chassis/StepMotor.h"        // 真实 C++ 头（提供撤防恢复所需的 StepMotor_* 签名）
#include "manip/mast.h"               // mast_set（0x24 路径）
#include "manip/arm/ctrl/ctrl.h"

// ══ 下发命令流水（断言逐步下发顺序）═════════════════════════════════
static fake_cmd_record_t s_log[FAKE_CMD_LOG_MAX];
static int s_log_n = 0;

static void cmd_log_add(uint8_t kind, uint8_t id, uint8_t aux, float value) {
    if (s_log_n >= FAKE_CMD_LOG_MAX) return;
    fake_cmd_record_t &r = s_log[s_log_n++];
    r.kind = kind; r.id = id; r.aux = aux; r.value = value;
    r.ms = (uint32_t)(host_us / 1000u);
}
void fake_cmd_log_reset(void) { s_log_n = 0; }
int fake_cmd_log_count(void) { return s_log_n; }
const fake_cmd_record_t *fake_cmd_log(void) { return s_log; }

// ══ 定时钩子（模拟另一任务在阻塞动作期间置停止标志）════════════════════
static fake_timed_hook_t s_hook = nullptr;
static uint32_t s_hook_at_ms = 0;
void fake_set_timed_hook(fake_timed_hook_t hook, uint32_t at_ms) {
    s_hook = hook;
    s_hook_at_ms = at_ms;
}
void fake_clear_timed_hook(void) { s_hook = nullptr; }
static void hook_maybe(void) {
    if (!s_hook) return;
    if ((uint32_t)(host_us / 1000u) >= s_hook_at_ms) {
        fake_timed_hook_t fn = s_hook;
        s_hook = nullptr;
        fn();
    }
}

// ══ 假 ZDT 两轴 ═══════════════════════════════════════════════════════
struct FakeAxis {
    int32_t pos = 0;             // 编码器计数（0x36 回读值）
    int32_t target = 0;          // 位置模式绝对目标（计数）
    int32_t lo = 0, hi = 0x7FFFFFFF;   // 机械限位（计数）；顶住即电流升高
    int32_t vel = 0;             // 当前速度（counts/s，带符号；CW/计数增大为正）
    int32_t cmd_rpm_signed = 0;  // 最近速度命令（rpm，带符号）
    int32_t pos_plan_speed = 0;  // 位置模式内部规划速度（counts/s）
    bool    pos_mode = false;
    bool    silent = false;
    uint8_t motor_flags = 0;
    uint64_t last_us = 0;
    uint32_t speed_frames = 0;
    uint32_t zero_frames = 0;
    uint32_t last_zero_ms = 0;
    uint32_t last_move_ms = 0;
    uint32_t pos_frames = 0;
    uint32_t read_frames = 0;
    uint32_t last_read_ms = 0;
    int32_t  last_pulses = 0;
    uint16_t last_pos_rpm = 0;
    uint8_t  last_pos_mode = 0;
    // 顶住时挤出的本次电流（mA）：软接触回零判据用
    uint16_t ma = 0;
};

static FakeAxis s_zdt[2];

static int zdt_index(uint8_t addr) {
    if (addr == FAKE_ZDT_ADDR_LIFT) return 0;
    if (addr == FAKE_ZDT_ADDR_EXT) return 1;
    return -1;
}

static void emit(uint8_t addr, zdt_event_t *ev) {
    ev->addr = addr;
    ctrl_handle_zdt_event(ev);
}

// ── 异步事件队列：0x36 位置应答按"命令后 1ms 到达"派发（真实 CAN 往返）──
// 为什么必须异步：闭环推进在**本拍**读完 0x36 后立刻用"上一拍的反馈时刻"判失联；
// 同步派发会把本拍的读当成已回包，掩盖"从空闲进入闭环未重置新鲜度基准"的真实缺陷。
struct PendingEvent { zdt_event_t ev; uint64_t due_us; bool used; };
static PendingEvent s_pending[8];
static uint32_t s_events_queued = 0;
static uint32_t s_events_delivered = 0;
static uint32_t s_events_pending = 0;

static void queue_event(const zdt_event_t *ev, uint32_t delay_us) {
    for (int i = 0; i < 8; ++i) {
        if (s_pending[i].used) continue;
        s_pending[i].ev = *ev;
        s_pending[i].due_us = host_us + delay_us;
        s_pending[i].used = true;
        ++s_events_queued;
        ++s_events_pending;
        return;
    }
}

static void flush_pending(void) {
    for (;;) {
        int best = -1;
        uint64_t best_due = ~0ULL;
        for (int i = 0; i < 8; ++i) {
            if (!s_pending[i].used) continue;
            if (s_pending[i].due_us > host_us) continue;
            if (s_pending[i].due_us < best_due) { best_due = s_pending[i].due_us; best = i; }
        }
        if (best < 0) return;
        zdt_event_t ev = s_pending[best].ev;
        s_pending[best].used = false;
        --s_events_pending;
        ++s_events_delivered;
        ctrl_handle_zdt_event(&ev);
    }
}

void fake_devices_poll(void) { flush_pending(); }
uint32_t fake_events_queued(void) { return s_events_queued; }
uint32_t fake_events_delivered(void) { return s_events_delivered; }
uint32_t fake_events_pending(void) { return s_events_pending; }

// 速度命令下"该不该被限位挡住"：位置已在限位上且命令还往外推。
static bool pushing_limit(int i) {
    const FakeAxis &a = s_zdt[i];
    const int32_t v = a.vel;
    return (v < 0 && a.pos <= a.lo) || (v > 0 && a.pos >= a.hi);
}

// 按虚拟时钟把速度积分进位置。位置模式到目标后自动停（模拟电机内部梯形规划器）。
static void integrate(int i, uint64_t now_us) {
    FakeAxis &a = s_zdt[i];
    if (now_us <= a.last_us) { a.last_us = now_us; return; }
    const double dt = (double)(now_us - a.last_us) * 1e-6;
    a.last_us = now_us;
    if (a.vel == 0) return;
    double np = (double)a.pos + (double)a.vel * dt;
    if (a.pos_mode && a.pos_plan_speed > 0) {
        const double tgt = (double)a.target;
        if ((a.vel > 0 && np >= tgt) || (a.vel < 0 && np <= tgt)) np = tgt;
    }
    if (np < (double)a.lo) np = (double)a.lo;
    if (np > (double)a.hi) np = (double)a.hi;
    const int32_t new_pos = (int32_t)llround(np);
    if (new_pos != a.pos) a.last_move_ms = (uint32_t)(now_us / 1000u);
    a.pos = new_pos;
    if (a.pos_mode && a.pos == a.target) a.vel = 0;   // 到位：电机内部规划器停止
    // 顶住时电流升高（软接触回零的判据量）；自由行程是低电流。
    a.ma = pushing_limit(i) ? 2100 : 320;
}

// ── zdt_motor 接口（只实现 arm 域实际使用的部分）───────────────────
bool zdt_set_speed(zdt_addr_t addr, zdt_direction_t direction, uint16_t rpm,
                   uint8_t acceleration, bool sync) {
    flush_pending();
    (void)acceleration; (void)sync;
    const int i = zdt_index(addr);
    if (i < 0) return false;
    integrate(i, host_us);
    FakeAxis &a = s_zdt[i];
    a.pos_mode = false;
    const int32_t new_rpm = (direction == ZDT_CW) ? (int32_t)rpm : -(int32_t)rpm;
    if (new_rpm != 0 && new_rpm != a.cmd_rpm_signed)
        cmd_log_add(0, addr, 0, (float)((int64_t)new_rpm * 65536 / 60));
    a.cmd_rpm_signed = new_rpm;
    a.vel = (int32_t)((int64_t)a.cmd_rpm_signed * 65536 / 60);
    if (a.cmd_rpm_signed == 0) {
        ++a.zero_frames;
        a.last_zero_ms = (uint32_t)(host_us / 1000u);
    }
    ++a.speed_frames;
    return true;
}

bool zdt_stop(zdt_addr_t addr, bool sync) {
    flush_pending();
    (void)sync;
    const int i = zdt_index(addr);
    if (i < 0) return false;
    integrate(i, host_us);
    s_zdt[i].vel = 0;
    s_zdt[i].cmd_rpm_signed = 0;
    s_zdt[i].pos_mode = false;
    zdt_event_t ev;
    memset(&ev, 0, sizeof(ev));
    ev.type = ZDT_EVENT_ACK;
    ev.function = 0xFE;
    emit(addr, &ev);
    return true;
}

bool zdt_emm_move(zdt_addr_t addr, zdt_position_t position, uint16_t rpm,
                  uint8_t acceleration, zdt_position_mode_t mode, bool sync) {
    flush_pending();
    (void)acceleration; (void)sync;
    const int i = zdt_index(addr);
    if (i < 0) return false;
    integrate(i, host_us);
    FakeAxis &a = s_zdt[i];
    // 命令方向 → 有符号脉冲：CW = 计数增大（正），CCW = 计数减小（负）。
    const int32_t pulses = (position.direction == ZDT_CCW)
                               ? -(int32_t)position.pulses
                               : (int32_t)position.pulses;
    ++a.pos_frames;
    a.last_pulses = pulses;
    a.last_pos_rpm = rpm;
    a.last_pos_mode = (uint8_t)mode;
    // 电机内部规划：目标 = 当前位置 + 脉冲 × 20.48（编码器计数 = 命令脉冲 × 20.48）。
    a.target = a.pos + (int32_t)lroundf((float)pulses * ZDT_COUNTS_PER_CMD_PULSE);
    cmd_log_add(1, addr, (uint8_t)mode, (float)a.target);
    a.pos_mode = true;
    a.pos_plan_speed = (int32_t)((int64_t)rpm * 65536 / 60);
    if (a.target > a.pos) a.vel = a.pos_plan_speed;
    else if (a.target < a.pos) a.vel = -a.pos_plan_speed;
    else a.vel = 0;
    a.cmd_rpm_signed = 0;
    return true;
}

bool zdt_read_position(zdt_addr_t addr) {
    flush_pending();
    const int i = zdt_index(addr);
    if (i < 0) return false;
    hook_maybe();
    integrate(i, host_us);
    FakeAxis &a = s_zdt[i];
    ++a.read_frames;
    a.last_read_ms = (uint32_t)(host_us / 1000u);
    if (a.silent) return true;   // 静默注入：命令入队但无应答（离线/丢帧）
    zdt_event_t ev;
    memset(&ev, 0, sizeof(ev));
    ev.addr = addr;              // 事件地址必须带上（device_axis_of 靠它路由）
    ev.type = ZDT_EVENT_SIGNED_U32;
    ev.function = 0x36;
    ev.value.signed_u32.negative = a.pos < 0;
    ev.value.signed_u32.magnitude = (uint32_t)(a.pos < 0 ? -a.pos : a.pos);
    queue_event(&ev, 1000);      // 应答 1ms 后到达（CAN 往返）
    return true;
}

bool zdt_read_motor_status(zdt_addr_t addr) {
    flush_pending();
    const int i = zdt_index(addr);
    if (i < 0) return false;
    if (s_zdt[i].silent) return true;
    zdt_event_t ev;
    memset(&ev, 0, sizeof(ev));
    ev.type = ZDT_EVENT_MOTOR_STATUS;
    ev.function = 0x3A;
    ev.value.flags = s_zdt[i].motor_flags;
    s_zdt[i].motor_flags = 0;   // 只回一次（模拟状态位读清）
    emit(addr, &ev);
    return true;
}

bool zdt_read_system_state(zdt_addr_t addr) {
    flush_pending();
    const int i = zdt_index(addr);
    if (i < 0) return false;
    hook_maybe();
    integrate(i, host_us);
    if (s_zdt[i].silent) return true;
    zdt_event_t ev;
    memset(&ev, 0, sizeof(ev));
    ev.type = ZDT_EVENT_SYSTEM_STATE;
    ev.function = 0x3A;
    ev.value.system_state.phase_ma = s_zdt[i].ma;
    ev.value.system_state.actual_rpm = (int16_t)(s_zdt[i].vel / 1092);
    emit(addr, &ev);
    return true;
}

bool zdt_zero_current_position(zdt_addr_t addr) {
    flush_pending();
    const int i = zdt_index(addr);
    if (i < 0) return false;
    integrate(i, host_us);
    FakeAxis &a = s_zdt[i];
    a.pos = 0;
    a.target = 0;
    a.vel = 0;
    a.pos_mode = false;
    a.cmd_rpm_signed = 0;
    return true;
}

bool zdt_read_heartbeat_timeout(zdt_addr_t addr) {
    flush_pending();
    if (zdt_index(addr) < 0) return false;
    zdt_event_t ev;
    memset(&ev, 0, sizeof(ev));
    ev.type = ZDT_EVENT_U32;
    ev.function = 0x16;
    ev.value.u32 = ARM_HEARTBEAT_MS;
    emit(addr, &ev);
    return true;
}

bool zdt_set_heartbeat_timeout(zdt_addr_t addr, uint32_t timeout_ms, bool save) {
    (void)timeout_ms; (void)save;
    return zdt_index(addr) >= 0;
}

bool zdt_clear_fault(zdt_addr_t addr) { return zdt_index(addr) >= 0; }

bool zdt_send_command(zdt_addr_t addr, uint8_t function, const uint8_t *body, uint16_t body_len) {
    flush_pending();
    (void)addr; (void)function; (void)body; (void)body_len;
    return true;
}

// ══ 假舵机（四路）════════════════════════════════════════════════════
struct FakeServo {
    bool active;
    float cur_deg, tgt_deg;
    uint16_t raw_us;
    uint32_t arrive_us;
    uint32_t cmds;
};
static FakeServo s_sv[SERVO_COUNT];
static bool s_sv_released = false;

// 按路脉宽/角度区间（数值来自 config/manip.h；与真实驱动的映射同源）。
struct ServoRange { uint16_t min_us, max_us; float min_deg, max_deg; const char *name; };
static const ServoRange k_sv_range[SERVO_COUNT] = {
    { ARM_ROT_MIN_US, ARM_ROT_MAX_US, ARM_ROT_MIN_DEG, ARM_ROT_MAX_DEG, "ARM_ROT" },
    { SERVO_MIN_US,   SERVO_MAX_US,   SERVO_MIN_DEG,   SERVO_MAX_DEG,   "MAST" },
    { TRAY_MIN_US,    TRAY_MAX_US,    TRAY_MIN_DEG,    TRAY_MAX_DEG,    "TRAY" },
    { GRIPPER_MIN_US, GRIPPER_MAX_US, GRIPPER_MIN_DEG, GRIPPER_MAX_DEG, "GRIP" },
};
static const float k_sv_boot[SERVO_COUNT] = {
    ARM_ROT_BOOT_DEG, MAST_BOOT_DEG, TRAY_BOOT_DEG, GRIPPER_BOOT_DEG,
};
static const bool k_sv_boot_en[SERVO_COUNT] = {
    SERVO_BOOT_EN_ARM_ROT, SERVO_BOOT_EN_MAST, SERVO_BOOT_EN_TRAY, SERVO_BOOT_EN_GRIPPER,
};

static float sv_us_to_deg(const ServoRange &r, float us) {
    const float span = r.max_deg - r.min_deg;
    const float us_span = (float)(r.max_us - r.min_us);
    return (us_span == 0.0f) ? r.min_deg : r.min_deg + (us - (float)r.min_us) / us_span * span;
}

bool servo_init(void) {
    memset(s_sv, 0, sizeof(s_sv));
    s_sv_released = false;
#if SERVO_BOOT_EN
    for (int i = 0; i < SERVO_COUNT; ++i) {
        if (!k_sv_boot_en[i]) continue;          // 转臂上电不驱动（松轴）
        s_sv[i].active = true;
        s_sv[i].cur_deg = s_sv[i].tgt_deg = k_sv_boot[i];
        s_sv[i].arrive_us = (uint32_t)host_us;
    }
#endif
    return true;
}

bool servo_set_deg(servo_id_t id, float deg) {
    if (s_sv_released) return false;
    if (id < 0 || id >= SERVO_COUNT) return false;
    const ServoRange &r = k_sv_range[id];
    if (deg < r.min_deg || deg > r.max_deg) return false;
    const float from = s_sv[id].active ? s_sv[id].tgt_deg : s_sv[id].cur_deg;
    s_sv[id].active = true;
    s_sv[id].cur_deg = s_sv[id].tgt_deg = deg;
    float d = deg - from;
    if (d < 0) d = -d;
    s_sv[id].arrive_us = (uint32_t)(host_us + (uint64_t)llroundf(d / SERVO_SPEED_DPS * 1e6));
    ++s_sv[id].cmds;
    cmd_log_add(2, (uint8_t)id, 0, deg);
    return true;
}

bool servo_set_us(servo_id_t id, uint16_t us) {
    if (s_sv_released) return false;
    if (id < 0 || id >= SERVO_COUNT) return false;
    const ServoRange &r = k_sv_range[id];
    if (us < r.min_us || us > r.max_us) return false;
    s_sv[id].active = true;
    s_sv[id].raw_us = us;
    s_sv[id].cur_deg = s_sv[id].tgt_deg = sv_us_to_deg(r, (float)us);
    s_sv[id].arrive_us = (uint32_t)host_us;
    return true;
}

uint16_t servo_get_us(servo_id_t id) {
    if (id < 0 || id >= SERVO_COUNT) return 0;
    return s_sv[id].raw_us;
}

float servo_get_deg(servo_id_t id) {
    if (id < 0 || id >= SERVO_COUNT || !s_sv[id].active) return -1.0f;
    return s_sv[id].cur_deg;
}

bool servo_busy(servo_id_t id) {
    if (id < 0 || id >= SERVO_COUNT || !s_sv[id].active) return false;
    return (int32_t)((uint32_t)host_us - s_sv[id].arrive_us) < 0;   // 无符号差 → 有符号判"未到"
}

float servo_quantized_deg(servo_id_t id, float deg) {
    if (id < 0 || id >= SERVO_COUNT) return deg;
    // 与真实驱动同一套量化：角度→脉宽→14 位 LEDC 占空比→脉宽→角度（0.1648°/步@270°）。
    const ServoRange &r = k_sv_range[id];
    const float span = r.max_deg - r.min_deg;
    const float us = (span == 0.0f) ? (float)r.min_us
                                    : (float)r.min_us + (deg - r.min_deg) / span * (r.max_us - r.min_us);
    const float duty_max = 16383.0f;
    const uint32_t duty = (uint32_t)lroundf(us / 20000.0f * duty_max);
    const float us2 = (float)duty * 20000.0f / duty_max;
    return sv_us_to_deg(r, us2);
}

bool servo_known(servo_id_t id) {
    if (id < 0 || id >= SERVO_COUNT) return false;
    return s_sv[id].active && !servo_busy(id);
}

bool servo_state_known(void) {
    for (int i = 0; i < SERVO_COUNT; ++i) if (!servo_known((servo_id_t)i)) return false;
    return true;
}

bool servo_release(bool released) {
    s_sv_released = released;
    if (!released) {
        for (int i = 0; i < SERVO_COUNT; ++i) {
            if (!s_sv[i].active) continue;
            s_sv[i].arrive_us = (uint32_t)host_us;
        }
    }
    return true;
}

bool servo_is_released(void) { return s_sv_released; }

// ══ 假臂端相机：由当前真实位姿反算像素 ═══════════════════════════════
// 成像模型与固件使用的标定式同源：
//   框宽 w = W_REF·(1 + K_z/100·(下降深度 − 5.1mm))   （B01 实测点 z=5.1mm, w=133px）
//   水平 u = k_psi·(ψ_cmd − B_ring)，k_psi = ARM_VIS_K_PSI·w/ARM_VIS_CAL_W_PX
//   纵向 v = kd·(d_ring − d_now)，kd = w/ARM_RING_OD_MM（ring_geom 同一口径）
//   d_ring 由环真实半径经 ring_radius_mm 的严格反函数反算（ring_d_of_radius_mm 同式）。
// 因此"对中收敛"等价于"臂真的到了环的可执行位姿"，不是写死永远对齐。
#define FAKE_CAM_MAX_RINGS 6
struct FakeRing { float r_mm, bearing_deg; uint8_t ring_no; };
static FakeRing s_rings[FAKE_CAM_MAX_RINGS];
static uint8_t s_ring_n = 0;
static bool s_cam_enabled = true;
static uint8_t s_cam_mode = 0;
static uint32_t s_cam_frames = 0;
static uint64_t s_cam_last_frame_us = 0;
static arm_cam_item_t s_frame[ARM_CAM_MAX_ITEMS];
static uint8_t s_frame_n = 0;
static bool s_frame_queued = false;
static arm_cam_stats_t s_cam_stats;
static bool s_cam_trace = false;
static bool s_raw_override = false;
static bool s_raw_dynamic = false;
static float s_raw_base_u = 0.0f;
static float s_raw_base_v = 0.0f;
// plant 真值独立于被测 ARM_RAW_K_* 初值；回归可单独扰动，不能由控制律反写。
// 默认 plant = 原料区实测标定值（kψ 中位 7.49、kd 中位 2.19~2.40，见
// temp/analysis3/calib.md），与 config/manip.h 的 ARM_RAW_K_* 同源：这样"控制模型=plant"
// 的用例测的是收敛/交付逻辑，失配用例再由 fake_cam_material_dynamic_gains_set 单独扰动。
#define FAKE_RAW_PLANT_KPSI 7.00f
#define FAKE_RAW_PLANT_KD   2.40f
static float s_raw_plant_kpsi = FAKE_RAW_PLANT_KPSI;
static float s_raw_plant_kd = FAKE_RAW_PLANT_KD;
static arm_cam_item_t s_raw_item;
void fake_cam_set_trace(bool on) { s_cam_trace = on; }

void fake_cam_clear(void) { s_ring_n = 0; s_raw_override = false; s_raw_dynamic = false; }
void fake_cam_add_ring(float radius_mm, float bearing_deg, uint8_t ring_no) {
    if (s_ring_n >= FAKE_CAM_MAX_RINGS) return;
    s_rings[s_ring_n].r_mm = radius_mm;
    s_rings[s_ring_n].bearing_deg = bearing_deg;
    s_rings[s_ring_n].ring_no = ring_no;
    ++s_ring_n;
}

void fake_cam_material_set(float u, float v, float w, float h, int score) {
    memset(&s_raw_item, 0, sizeof(s_raw_item));
    s_raw_item.cu_px = u;
    s_raw_item.cv_px = v;
    s_raw_item.w_px = (uint8_t)w;
    s_raw_item.h_px = (uint8_t)h;
    s_raw_item.score_pct = (uint8_t)score;
    s_raw_item.flags = ARM_CAM_IF_VALID | ARM_CAM_IF_IS_BALL;
    s_raw_override = true;
    s_raw_dynamic = false;
}

void fake_cam_material_dynamic_set(float u, float v, float w, float h, int score) {
    fake_cam_material_set(u, v, w, h, score);
    s_raw_base_u = u;
    s_raw_base_v = v;
    s_raw_plant_kpsi = FAKE_RAW_PLANT_KPSI;
    s_raw_plant_kd = FAKE_RAW_PLANT_KD;
    s_raw_dynamic = true;
}

void fake_cam_material_dynamic_gains_set(float kpsi_px_per_deg, float kd_px_per_mm) {
    if (kpsi_px_per_deg > 0.0f) s_raw_plant_kpsi = kpsi_px_per_deg;
    if (kd_px_per_mm > 0.0f) s_raw_plant_kd = kd_px_per_mm;
}

void fake_cam_set_enabled(bool on) { s_cam_enabled = on; }
bool fake_cam_enabled(void) { return s_cam_enabled; }
uint32_t fake_cam_frame_count(void) { return s_cam_frames; }
uint8_t fake_cam_capture_mode(void) { return s_cam_mode; }

// 生成一帧（周期模式 58.9fps ≈ 17ms 一帧；与真实相机同量级）。
static bool cam_generate(void) {
    if (!s_cam_enabled || s_cam_mode == ARM_CAP_STANDBY) return false;
    if (s_cam_frames > 0 && (host_us - s_cam_last_frame_us) < 17000ULL) return false;
    s_cam_last_frame_us = host_us;
    ++s_cam_frames;
    const float psi_cmd = ctrl_rotate_command_deg();
    const int32_t z_counts = ctrl_axis_counts(0);
    const int32_t d_counts = ctrl_axis_counts(1);
    const float z_mm = (float)z_counts / ARM_LIFT_COUNTS_PER_MM;
    const float d_now = (float)d_counts / ARM_EXTEND_COUNTS_PER_MM;
    // 框宽随下降深度线性增大（k_z 实测 0.467%/mm，参考点 B01：z=5.1mm, w=133px）。
    float w = (float)ARM_VIS_K_D_CAL_W_PX *
              (1.0f + ARM_VIS_K_Z_PCT * 0.01f * (z_mm - 5.1f));
    if (w < 1.0f) w = 1.0f;
    if (w > 255.0f) w = 255.0f;
    const float k_psi = ARM_VIS_K_PSI * w / ARM_VIS_CAL_W_PX;
    const float kd = w / ARM_RING_OD_MM;
    s_frame_n = 0;
    if (s_raw_override) {
        s_frame[0] = s_raw_item;
        if (s_frame[0].target_slot == 0) s_frame[0].target_slot = 1; // 测试原料默认颜色ID=1
        if (s_raw_dynamic) {
            // 世界物料不动：观测构型下为 base；臂运动后按当前局地标定重新成像。
            s_frame[0].cu_px = s_raw_base_u +
                s_raw_plant_kpsi * (psi_cmd - ARM_RAW_OBSERVE_PSI_DEG);
            s_frame[0].cv_px = s_raw_base_v +
                s_raw_plant_kd * (ARM_RAW_OBSERVE_RETRACT_MM - d_now);
        }
        s_frame_n = 1;
    } else for (uint8_t i = 0; i < s_ring_n && s_frame_n < ARM_CAM_MAX_ITEMS; ++i) {
        if (psi_cmd < 0.0f) break;   // 从未命令过转臂角：相机无有效位姿参照
        const float d_ring = (ARM_VIS_R0_MM - ARM_RING_D_OFFSET_MM - s_rings[i].r_mm) /
                             ARM_RING_D_SCALE;
        const float u = k_psi * (psi_cmd - s_rings[i].bearing_deg);
        const float v = kd * (d_ring - d_now);
        const float cu = ARM_VIS_CX_PX + u;
        const float cv = ARM_VIS_CY_PX + v;
        const float l = cu - 0.5f * w, rr = cu + 0.5f * w;
        const float t = cv - 0.5f * w, b = cv + 0.5f * w;
        // 环心不在画面内 ⇒ 本帧看不到（真实检测器的视野边界）。
        if (cu < 0.0f || cu >= (float)ARM_VIS_IMAGE_W_PX ||
            cv < 0.0f || cv >= (float)ARM_VIS_IMAGE_H_PX) continue;
        arm_cam_item_t &it = s_frame[s_frame_n];
        memset(&it, 0, sizeof(it));
        it.cu_px = cu;
        it.cv_px = cv;
        it.w_px = (uint8_t)lroundf(w);
        it.h_px = (uint8_t)lroundf(w);
        it.score_pct = 90;
        it.ring_no = s_rings[i].ring_no;
        it.flags = ARM_CAM_IF_VALID | ARM_CAM_IF_RING_NO_CLS;
        if (l <= ARM_VIS_EDGE_MARGIN_PX) it.flags |= ARM_CAM_IF_EDGE_LEFT;
        if (rr >= (float)ARM_VIS_IMAGE_W_PX - ARM_VIS_EDGE_MARGIN_PX) it.flags |= ARM_CAM_IF_EDGE_RIGHT;
        if (t <= ARM_VIS_EDGE_MARGIN_PX) it.flags |= ARM_CAM_IF_EDGE_TOP;
        if (b >= (float)ARM_VIS_IMAGE_H_PX - ARM_VIS_EDGE_MARGIN_PX) it.flags |= ARM_CAM_IF_EDGE_BOTTOM;
        ++s_frame_n;
    }
    s_cam_stats.vision = s_cam_frames;
    s_cam_stats.n_items = s_frame_n;
    s_cam_stats.last_vision_ms = (uint32_t)(host_us / 1000u);
    s_cam_stats.last_cap_mode = s_cam_mode;
    memcpy(s_cam_stats.items, s_frame, sizeof(s_frame));
    if (s_cam_trace) {
        LOG.printf("[FC] psi=%.2f z=%ld d=%ld w=%.1f n=%u", (double)psi_cmd,
                   (long)z_counts, (long)d_counts, (double)w, (unsigned)s_frame_n);
        for (uint8_t i = 0; i < s_frame_n; ++i) {
            LOG.printf(" (%.1f,%.1f,%u,%u,no%u,f%02x)", (double)s_frame[i].cu_px,
                       (double)s_frame[i].cv_px, s_frame[i].w_px, s_frame[i].h_px,
                       s_frame[i].ring_no, s_frame[i].flags);
        }
        LOG.println();
    }
    return true;
}

bool arm_cam_init(void) {
    memset(&s_cam_stats, 0, sizeof(s_cam_stats));
    s_frame_n = 0;
    s_frame_queued = false;
    return true;
}

void arm_cam_tick(void) {}

bool arm_cam_set_expected_color(uint8_t color_id) { return color_id <= 6; }
// 假相机"立即回执"：下发成功即记录回执时刻与回显（与真机同契约：回执到达时刻
// ≥ since_ms 且回显与下发一致才算这次下发的回执）。
static uint32_t s_palette_ack_ms = 0;
static uint8_t  s_palette_ack[3] = {0, 0, 0};
bool arm_cam_set_expected_palette(const uint8_t colors[3]) {
    const bool ok = colors && colors[0] >= 1 && colors[0] <= 6 &&
                    colors[1] >= 1 && colors[1] <= 6 && colors[2] >= 1 && colors[2] <= 6 &&
                    colors[0] != colors[1] && colors[0] != colors[2] && colors[1] != colors[2];
    if (ok) {
        s_palette_ack_ms = (uint32_t)(host_us / 1000u);
        s_palette_ack[0] = colors[0]; s_palette_ack[1] = colors[1]; s_palette_ack[2] = colors[2];
    }
    return ok;
}
bool arm_cam_expected_palette_acked(const uint8_t colors[3], uint32_t since_ms) {
    if (!colors || s_palette_ack_ms == 0u) return false;
    if ((int32_t)(s_palette_ack_ms - since_ms) < 0) return false;
    return s_palette_ack[0] == colors[0] && s_palette_ack[1] == colors[1] &&
           s_palette_ack[2] == colors[2];
}

bool arm_cam_set_capture_mode(uint8_t mode) {
    s_cam_mode = mode;
    if (mode == ARM_CAP_STANDBY) {
        s_frame_queued = false;
        s_frame_n = 0;
    }
    return true;
}

bool arm_cam_vision_ready(uint32_t ttl_ms) {
    if (!s_cam_enabled || s_cam_mode == ARM_CAP_STANDBY) return false;
    if (s_cam_frames == 0) return false;
    const uint32_t now = (uint32_t)(host_us / 1000u);
    const uint32_t ttl = ttl_ms ? ttl_ms : ARM_CAM_FRAME_TTL_MS;
    return (uint32_t)(now - s_cam_stats.last_vision_ms) <= ttl;
}

bool arm_cam_latest(arm_cam_item_t *out, uint8_t *n_items, uint32_t *age_ms) {
    if (!s_cam_enabled || s_cam_mode == ARM_CAP_STANDBY || s_cam_frames == 0) return false;
    if (out && n_items) {
        memcpy(out, s_cam_stats.items, s_cam_stats.n_items * sizeof(arm_cam_item_t));
        *n_items = s_cam_stats.n_items;
    }
    if (age_ms) *age_ms = (uint32_t)(host_us / 1000u) - s_cam_stats.last_vision_ms;
    return true;
}

bool arm_cam_pop(arm_cam_item_t *out, uint8_t *n_items, uint32_t *age_ms, uint32_t *frame_id) {
    // 真实实现"只消费最新帧"：有积压丢旧的。这里每 17ms 生成一帧，队列在两次 pop
    // 之间最多一帧；拿走后再次 pop 返回 false（不能在同一时刻重复出帧）。
    if (!s_frame_queued && !cam_generate()) return false;
    s_frame_queued = false;
    if (out && n_items) {
        memcpy(out, s_frame, s_frame_n * sizeof(arm_cam_item_t));
        *n_items = s_frame_n;
    }
    if (age_ms) *age_ms = 0;
    if (frame_id) *frame_id = s_cam_frames;
    return true;
}

void arm_cam_clear_queue(void) { s_frame_queued = false; }

const arm_cam_stats_t *arm_cam_stats(void) { return &s_cam_stats; }

// ══ 假 StepMotor / mast（device 撤防恢复与 0x24 路径需要）════════════
static bool s_wheels_enabled = true;
void StepMotor_Init(void) {}
void StepMotor_Enable(bool on) { s_wheels_enabled = on; }
bool StepMotor_IsEnabled(void) { return s_wheels_enabled; }

bool mast_set(bool up) { (void)up; return true; }

// ══ 复位 ════════════════════════════════════════════════════════════
void fake_devices_reset(void) {
    s_log_n = 0;
    s_hook = nullptr;
    for (int i = 0; i < 8; ++i) s_pending[i].used = false;
    s_events_queued = s_events_delivered = s_events_pending = 0;
    for (int i = 0; i < 2; ++i) {
        s_zdt[i] = FakeAxis{};
        s_zdt[i].lo = 0;
        s_zdt[i].hi = 0x7FFFFFFF;
        s_zdt[i].last_us = host_us;
    }
    servo_init();
    s_cam_enabled = true;
    s_cam_mode = ARM_CAP_STANDBY;
    s_cam_frames = 0;
    s_cam_last_frame_us = 0;
    s_ring_n = 0;
    s_raw_override = false;
    s_raw_dynamic = false;
    s_frame_n = 0;
    s_frame_queued = false;
    memset(&s_cam_stats, 0, sizeof(s_cam_stats));
    s_wheels_enabled = true;
}

// ══ 测试只读眼 ═══════════════════════════════════════════════════════
int32_t fake_axis_counts(uint8_t addr) {
    const int i = zdt_index(addr);
    if (i < 0) return 0;
    integrate(i, host_us);
    return s_zdt[i].pos;
}
int32_t fake_axis_target_counts(uint8_t addr) {
    const int i = zdt_index(addr);
    return i < 0 ? 0 : s_zdt[i].target;
}
int8_t fake_axis_cmd_dir(uint8_t addr) {
    const int i = zdt_index(addr);
    if (i < 0) return 0;
    return s_zdt[i].cmd_rpm_signed > 0 ? 1 : (s_zdt[i].cmd_rpm_signed < 0 ? -1 : 0);
}
uint16_t fake_axis_cmd_rpm(uint8_t addr) {
    const int i = zdt_index(addr);
    if (i < 0) return 0;
    const int32_t v = s_zdt[i].cmd_rpm_signed;
    return (uint16_t)(v < 0 ? -v : v);
}
uint32_t fake_axis_speed_frames(uint8_t addr) {
    const int i = zdt_index(addr);
    return i < 0 ? 0 : s_zdt[i].speed_frames;
}
uint32_t fake_axis_zero_speed_frames(uint8_t addr) {
    const int i = zdt_index(addr);
    return i < 0 ? 0 : s_zdt[i].zero_frames;
}
uint32_t fake_axis_last_zero_ms(uint8_t addr) {
    const int i = zdt_index(addr);
    return i < 0 ? 0 : s_zdt[i].last_zero_ms;
}
uint32_t fake_axis_last_move_ms(uint8_t addr) {
    const int i = zdt_index(addr);
    return i < 0 ? 0 : s_zdt[i].last_move_ms;
}
uint32_t fake_axis_read_frames(uint8_t addr) {
    const int i = zdt_index(addr);
    return i < 0 ? 0 : s_zdt[i].read_frames;
}
uint32_t fake_axis_last_read_ms(uint8_t addr) {
    const int i = zdt_index(addr);
    return i < 0 ? 0 : s_zdt[i].last_read_ms;
}
int32_t fake_axis_last_pos_pulses(uint8_t addr) {
    const int i = zdt_index(addr);
    return i < 0 ? 0 : s_zdt[i].last_pulses;
}
uint16_t fake_axis_last_pos_rpm(uint8_t addr) {
    const int i = zdt_index(addr);
    return i < 0 ? 0 : s_zdt[i].last_pos_rpm;
}
uint8_t fake_axis_last_pos_mode(uint8_t addr) {
    const int i = zdt_index(addr);
    return i < 0 ? 0 : s_zdt[i].last_pos_mode;
}
uint32_t fake_axis_pos_cmd_frames(uint8_t addr) {
    const int i = zdt_index(addr);
    return i < 0 ? 0 : s_zdt[i].pos_frames;
}
void fake_axis_set_limits(uint8_t addr, int32_t lo, int32_t hi) {
    const int i = zdt_index(addr);
    if (i < 0) return;
    s_zdt[i].lo = lo;
    s_zdt[i].hi = hi;
}
void fake_axis_set_silent(uint8_t addr, bool silent) {
    const int i = zdt_index(addr);
    if (i >= 0) s_zdt[i].silent = silent;
}
void fake_axis_set_motor_status_flags(uint8_t addr, uint8_t flags) {
    const int i = zdt_index(addr);
    if (i >= 0) s_zdt[i].motor_flags = flags;
}
bool fake_axis_at_limit(uint8_t addr) {
    const int i = zdt_index(addr);
    if (i < 0) return false;
    integrate(i, host_us);
    return pushing_limit(i);
}
float fake_servo_cmd_deg(int id) {
    if (id < 0 || id >= SERVO_COUNT || !s_sv[id].active) return -1.0f;
    return s_sv[id].cur_deg;
}
float fake_servo_target_deg(int id) {
    if (id < 0 || id >= SERVO_COUNT || !s_sv[id].active) return -1.0f;
    return s_sv[id].tgt_deg;
}
uint16_t fake_servo_raw_us(int id) {
    if (id < 0 || id >= SERVO_COUNT) return 0;
    return s_sv[id].raw_us;
}
uint32_t fake_servo_cmd_count(int id) {
    if (id < 0 || id >= SERVO_COUNT) return 0;
    return s_sv[id].cmds;
}
bool fake_servo_channel_active(int id) {
    if (id < 0 || id >= SERVO_COUNT) return false;
    return s_sv[id].active;
}