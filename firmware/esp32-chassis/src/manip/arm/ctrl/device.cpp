// ── device：器件层实现（状态、初始化/巡检、事件路由、舵机与物料盘）──────
// 从旧 arm.cpp 迁入，行为不变，仅按新语义重命名：
//   旧 arm_move(axis, counts)     → 本层 device_servo_begin（内部）
//   旧 arm_get_pos/arm_get_pos_mm → device_axis_counts / device_axis_mm
//   旧 arm_rot_set_deg            → device_rotate_to_deg
// 单位换算（mm ↔ 编码器计数）只在本文件族出现。
//
// 事件流（底盘重写后的口径）：CAN RX 任务收帧 → zdt_handle_can_rx（驱动）
//         → app_zdt_event → device_handle_zdt_event（臂域），无事件环、无 loop 泵。

#include "manip/arm/ctrl/device_internal.h"

#include <Arduino.h>
#include "link/usb_tx.h"
#include <math.h>
#include <string.h>

#include "manip/arm/ctrl/safe_geometry.h"   // 几何安全地图（ctrl 私有，同层可含）

#include "chassis_config.h"              // 全部 ARM_*/SERVO_*/TRAY_* 宏
#include "devices/servo/servo.h"         // 四路舵机驱动
#include "chassis/StepMotor.h"           // 维护态恢复：重新使能四轮（广播失能会一起关掉）

// ── 台架实测：软限位全旁路（RAM 开关；复位即恢复默认=安全）────────────
// 用途：人工把机构开到机械极限做实测。只解除"软件限位"类判据；
// 未校准/维护态/离线/故障/停止未确认等真实故障前置不受影响。
static bool s_limit_bypass = false;

bool device_set_soft_limit_bypass(bool on) {
    s_limit_bypass = on;
    LOG.printf("[A!] 软限位旁路(台架实测)=%s（RAM 开关，复位恢复默认；"
                  "行程/转臂上限/时序护栏/几何地图 %s）\n",
                  on ? "ON" : "OFF", on ? "全部旁路" : "全部恢复");
    return true;
}

bool device_soft_limit_bypassed(void) { return s_limit_bypass; }

// ── 下发预检：器件安全 + 几何地图（台并成一次判完）────────────────────
// 语义与理由见 device.h 声明处注释。本段只判不发，与下面真正的下发路径共用同一批
// 器件快照与软限位常量，因此"预检说能发"与"下发不拒绝"不会互相矛盾。
//
// ⚠⚠ 深度/半径语义（读本段比较式前必读）：
//   · 升降 lower_mm：零点在**上端定位块**，数值增大 = 下降 = 离开零点。
//     ⇒ 判越界写 mm > 上限；"更深/更低" = 数值更大，禁用"高度/上面"表述。
//   · 伸缩 retract_mm：零点在**伸长端机械限位**，数值增大 = 缩回 = 离开零点。
//     ⇒ 地图包络是**上限**：retract_mm > Rm(ψ) 即末端进入底盘投影区。
//   · 转臂 rotate_cmd_deg 是命令角（该路无位置反馈）。
static bool dev_check_base(const arm_state_t *s, arm_safe_error_t *e) {
    if (!s) { if (e) *e = ARM_SAFE_BUSY; return false; }
    if (!s->calibrated) { if (e) *e = ARM_SAFE_NOT_CALIBRATED; return false; }
    if (s->released) { if (e) *e = ARM_SAFE_RELEASED; return false; }
    if (s->stop_pending) { if (e) *e = ARM_SAFE_STOP_PENDING; return false; }
    // ⚠ 故障锁存**不再在这里一刀切**（2026-10-21）：本函数是所有入口的第一道闸门，
    //   而"新命令清除故障锁存"的落点在 device_servo_begin（闸门之后）。放在这里
    //   ⇒ 锁存自己把自己的清除路径挡住了：一次瞬态 BUS_OFF 就让该轴永久拒动，
    //   只能靠顶硬限位重新校准或整机复位（两条都是机械损伤风险动作）。
    //   锁存判定下移到各轴自己的目标处（device_soft_fault_ok_* / device_servo_begin），
    //   那里才知道"目标方向/行程"，才能判"这条动作是否属于安全恢复"。
    //   未校准/维护态/停止未确认/离线四条**原样保留**，一条都没放松。
    if (!s->lower_present || !s->retract_present) { if (e) *e = ARM_SAFE_AXIS_OFFLINE; return false; }
    return true;
}

bool device_check_lower(float lower_mm, arm_safe_error_t *e) {
    arm_state_t st = {};
    if (!device_get_state(&st)) { if (e) *e = ARM_SAFE_BUSY; return false; }
    if (!dev_check_base(&st, e)) return false;
    // 故障锁存：只有"本轴 + 安全方向 + 恢复网内"这一条能过（硬类一律拒）。
    if (!device_soft_fault_ok_mm(ARM_AXIS_LIFT, lower_mm, e)) return false;
    // 上界由"软限位计数 ÷ 标定比"换算，避免公共层出现 counts；NaN 一并挡掉。
    // 范围判据属"软限位"，台架实测可旁路（device_set_soft_limit_bypass）。
    if (!isfinite(lower_mm) ||
        (!s_limit_bypass && (lower_mm < 0.0f ||
                             lower_mm > ARM_LIFT_MAX_PULSES / ARM_LIFT_COUNTS_PER_MM))) {
        if (e) *e = ARM_SAFE_LOWER_RANGE;
        return false;
    }
    return true;
}

bool device_check_retract(float retract_mm, arm_safe_error_t *e) {
    arm_state_t st = {};
    if (!device_get_state(&st)) { if (e) *e = ARM_SAFE_BUSY; return false; }
    if (!dev_check_base(&st, e)) return false;
    if (!device_soft_fault_ok_mm(ARM_AXIS_EXTEND, retract_mm, e)) return false;
    if (!isfinite(retract_mm) ||
        (!s_limit_bypass && (retract_mm < 0.0f ||
                             retract_mm > ARM_EXTEND_MAX_PULSES / ARM_EXTEND_COUNTS_PER_MM))) {
        if (e) *e = ARM_SAFE_RETRACT_RANGE;
        return false;
    }
    return true;
}

bool device_check_rotate(float rotate_cmd_deg, arm_safe_error_t *e) {
    arm_state_t st = {};
    if (!device_get_state(&st)) { if (e) *e = ARM_SAFE_BUSY; return false; }
    if (!dev_check_base(&st, e)) return false;
    // 转臂没有目标行程，恢复网无从判定 ⇒ 只要有锁存就拒（先让两轴退出故障位）。
    if (!device_soft_fault_ok_rotate(e)) return false;
    // 上端用"软件上限"而不是映射量程：量程是 deg_to_duty 的脉宽标度，改它等于改标度。
    if (!isfinite(rotate_cmd_deg) ||
        (!s_limit_bypass && (rotate_cmd_deg < ARM_ROT_MIN_DEG ||
                             rotate_cmd_deg > ARM_ROT_SOFT_MAX_DEG))) {
        if (e) *e = ARM_SAFE_ROTATE_RANGE;
        return false;
    }
    return true;
}

bool device_check_pose(const arm_pose_t *pose, arm_safe_error_t *e) {
    if (!pose) { if (e) *e = ARM_SAFE_BUSY; return false; }
    // ① 器件安全与单轴范围（顺序即优先级：先"能不能动"，再"目标合不合法"）。
    if (!device_check_lower(pose->lower_mm, e)) return false;
    if (!device_check_retract(pose->retract_mm, e)) return false;
    if (!device_check_rotate(pose->rotate_cmd_deg, e)) return false;

    // ②/③ 属"软件限位"（时序护栏 + 几何地图），台架实测可整段旁路。
    if (!s_limit_bypass) {
        arm_state_t st = {};
        device_get_state(&st);
        // ② 组合时序：转臂没到安全角之前不能深下降（"目标合法"不代表"路径安全"）。
        //    转臂仍在走、命令角无效、或当前命令角未越过护栏角，都算"未就位"。
        if (pose->lower_mm > ARM_LIFT_PSI_GUARD_COUNTS / ARM_LIFT_COUNTS_PER_MM &&
            (pose->rotate_cmd_deg < ARM_LIFT_PSI_GUARD_DEG || st.rotate_busy ||
             !st.rotate_command_valid ||
             st.commanded_pose.rotate_cmd_deg < ARM_LIFT_PSI_GUARD_DEG)) {
            if (e) *e = ARM_SAFE_MECHANICAL_GUARD;
            return false;
        }
        // ③ 几何安全地图（safe，纯几何）：实测包络表 + 深度分档（72 / 170）。
        arm_geo_result_t why = ARM_GEO_OK;
        if (!safe_geometry_check_pose(pose->lower_mm, pose->retract_mm,
                                      pose->rotate_cmd_deg, &why)) {
            if (e) *e = (why == ARM_GEO_SWEEP_ENVELOPE) ? ARM_SAFE_SWEEP_ENVELOPE
                                                        : ARM_SAFE_DEPTH_LIMIT;
            return false;
        }
    }
    return true;
}

// arm 域的舵机选择子必须与驱动枚举一一对应（0x21 协议 id 也按同一套编号）。
static_assert((int)ARM_SERVO_ROTATE  == (int)SERVO_ARM_ROTATE,  "servo id 0 mismatch");
static_assert((int)ARM_SERVO_MAST    == (int)SERVO_MAST,        "servo id 1 mismatch");
static_assert((int)ARM_SERVO_TRAY    == (int)SERVO_TRAY,        "servo id 2 mismatch");
static_assert((int)ARM_SERVO_GRIPPER == (int)SERVO_GRIPPER,     "servo id 3 mismatch");
static_assert((int)ARM_SERVO_COUNT   == (int)SERVO_COUNT,       "servo count mismatch");

arm_axis_state_t s_ax[ARM_AXIS_COUNT] = {
    { ARM_ZDT_ADDR_LIFT,   "LIFT", ARM_LIFT_MIN_PULSES,   ARM_LIFT_MAX_PULSES,
      0, 0, false, false, true, 0, 0, 0, 0, false, 0 },
    { ARM_ZDT_ADDR_EXTEND, "EXT",  ARM_EXTEND_MIN_PULSES, ARM_EXTEND_MAX_PULSES,
      0, 0, false, false, true, 0, 0, 0, 0, false, 0 },
};

bool s_calibrated = false;
bool s_released = false;
volatile bool s_soft_home_abort = false;

// 物料盘槽位角表：槽号是业务语义，角度是本层实现细节。
static const float s_tray_deg[ARM_TRAY_SLOT_COUNT] = {
    TRAY_SLOT1_DEG, TRAY_SLOT2_DEG, TRAY_SLOT3_DEG,
};

static const char *axis_name(arm_axis_t axis) {
    if (axis < 0 || axis >= ARM_AXIS_COUNT) return "?";
    return s_ax[axis].name;
}

arm_axis_state_t *device_axis_of(zdt_addr_t addr) {
    for (int i = 0; i < ARM_AXIS_COUNT; i++) {
        if (s_ax[i].addr == addr) return &s_ax[i];
    }
    return NULL;
}

// ── 单位换算（mm ↔ 编码器计数）────────────────────────────────────
// 对外是 mm，对内是编码器计数（65536/圈，= 0x36 回读单位）。
// 不引入"命令脉冲"（3200/圈）：那是 0xFD 位置命令的单位，两者差 20.48 倍。
static inline int32_t lower_counts(float mm) {
    return (int32_t)lroundf(mm * ARM_LIFT_COUNTS_PER_MM);
}
static inline int32_t retract_counts(float mm) {
    return (int32_t)lroundf(mm * ARM_EXTEND_COUNTS_PER_MM);
}

bool device_init(void) {
    bool ok = true;
    // L1 心跳保护写入（存储，掉电保持）：臂用 ARM_HEARTBEAT_MS（位置模式到位后
    // 长时间无命令，轮式 500ms 心跳会误急停）。写完回读核对（[Z] HEARTBEAT 打印）。
    for (int i = 0; i < ARM_AXIS_COUNT; i++) {
        if (!zdt_set_heartbeat_timeout(s_ax[i].addr, ARM_HEARTBEAT_MS, true)) {
            LOG.printf("[A] %s A%u 心跳保护写入失败\n",
                          s_ax[i].name, (unsigned)s_ax[i].addr);
            ok = false;
        }
    }
    delay(50);
    for (int i = 0; i < ARM_AXIS_COUNT; i++) {
        zdt_read_position(s_ax[i].addr);
        zdt_read_motor_status(s_ax[i].addr);
        zdt_read_heartbeat_timeout(s_ax[i].addr);
    }
    delay(50);
    return ok;
}

// 位置/状态周期回读：喂心跳（读命令也算喂狗）+ 位置跟踪 + 离线判定。
// 到位判定不在这里：速度闭环自己按死区收敛（见 device_axis.cpp）。
void device_tick(void) {
    static uint32_t last_poll_ms = 0;
    static uint32_t last_hb_ms = 0;
    const uint32_t now = millis();
    if (now - last_poll_ms < ARM_POLL_MS) return;
    last_poll_ms = now;

    for (int i = 0; i < ARM_AXIS_COUNT; i++) {
        arm_axis_state_t *st = &s_ax[i];
        // 停止未 ACK 期间**仍要读位置**：位置回读是"停止是否已生效"的独立证据
        // （见 device_axis.cpp service_pending_stops 的判据②）。读命令很轻，
        // 20ms 一拍的停止补发不会被它挤掉。
        zdt_read_position(st->addr);
        zdt_read_motor_status(st->addr);

        // 离线判定（响应级）：>ARM_OFFLINE_MS 无任何应答即判离线。
        // 不能用 TX 成败——总线在、电机不在时 TX 照样成功。
        if (st->present && now - st->last_resp_ms > ARM_OFFLINE_MS) {
            st->present = false;
            LOG.printf("[A!] %s A%u 离线（>%ums 无应答）\n",
                          st->name, (unsigned)st->addr, (unsigned)ARM_OFFLINE_MS);
        }
    }

    // 心跳保护时间周期回读：确认 L1 兜底一直在位。
    if (now - last_hb_ms >= ARM_HB_READBACK_MS) {
        last_hb_ms = now;
        for (int i = 0; i < ARM_AXIS_COUNT; i++) {
            zdt_read_heartbeat_timeout(s_ax[i].addr);
        }
    }
}

void device_handle_zdt_event(const zdt_event_t *event) {
    if (event == NULL) return;
    arm_axis_state_t *st = device_axis_of(event->addr);
    if (st == NULL) return;   // 非臂地址（轮 1-4 等）：忽略

    st->last_resp_ms = millis();
    st->present = true;

    const int index = (int)(st - s_ax);
    if (event->type == ZDT_EVENT_ACK && event->function == 0xFE) {
        s_stop_ack[index].fetch_add(1);
        return;
    }
    switch (event->type) {
    case ZDT_EVENT_SYSTEM_STATE: {
        // 0x3A 系统状态：一次带回"实时转速 + 相电流"，正是软接触回零的判据量。
        const zdt_emm_system_state_t *s = &event->value.system_state;
        st->telem_ma  = s->phase_ma;
        st->telem_rpm = (uint16_t)(s->actual_rpm < 0 ? -s->actual_rpm : s->actual_rpm);
        st->telem_ms  = millis();
        st->telem_valid = true;
        break;
    }
    case ZDT_EVENT_SIGNED_U16:
        if (event->function == 0x35) {          // 实时转速（备用来源）
            const int16_t v = event->value.i16;
            st->telem_rpm = (uint16_t)(v < 0 ? -v : v);
            st->telem_ms = millis();
            st->telem_valid = true;
        }
        break;
    case ZDT_EVENT_U16:
        if (event->function == 0x33 || event->function == 0x34) {   // 相电流（备用来源）
            st->telem_ma = event->value.u16;
            st->telem_ms = millis();
            st->telem_valid = true;
        }
        break;
    case ZDT_EVENT_SIGNED_U32:
        if (event->function == 0x36) {          // 位置回读：更新位置跟踪
            const zdt_signed_u32_t v = event->value.signed_u32;
            st->pos = v.negative ? -(int32_t)v.magnitude : (int32_t)v.magnitude;
            device_servo_note_pos(st);          // 速度闭环的新鲜度基准
        }
        break;
    case ZDT_EVENT_REACHED:
        // 位置模式遗留：本工程从不配置周期上报，该事件不会来。
        // 速度模式下到位由闭环自己判（进死区），这里不改 moving。
        break;
    case ZDT_EVENT_MOTOR_STATUS: {
        const uint8_t f = event->value.flags;
        if (st->moving && (f & 0x08 || f & 0x80)) {  // 堵转保护 / 过流过温
            s_motor_fault[index].store(true);        // 主循环停轴；事件在 loop 派发，LOG 入队不阻塞
        }
        break;
    }

    default:
        break;
    }
}

// ── 绝对目标（mm）────────────────────────────────────────────────
// 语义档位 → 零速保持拍数：**唯一换算点**（档位口径在 manip/arm/arm_settle.h）。
// 未知档位一律按满拍：宁可贵 240ms，也不能把"要不要停稳证据"判轻。
static uint8_t device_hold_ticks_for(arm_settle_t settle) {
    return (settle == ARM_SETTLE_TRANSIT) ? ARM_SERVO_HOLD_TICKS_TRANSIT
                                         : ARM_SERVO_HOLD_TICKS;
}
bool device_lower_to_mm(float mm, arm_settle_t settle) {
    return device_servo_begin(ARM_AXIS_LIFT, lower_counts(mm), ARM_MOVE_RPM,
                              device_hold_ticks_for(settle));
}
bool device_retract_to_mm(float mm, arm_settle_t settle) {
    return device_servo_begin(ARM_AXIS_EXTEND, retract_counts(mm), ARM_MOVE_RPM,
                              device_hold_ticks_for(settle));
}

// 位置模式入口（阶段 0 A/B 测量）。坐标系与上面两个函数完全一致：
// 同样经 lower_counts / retract_counts（mm → 编码器计数），再在 device_axis
// 内部折算成 0xFD 命令脉冲。公共层与对外接口始终只见 mm。
bool device_lower_to_mm_pos(float mm, uint16_t rpm, arm_settle_t settle) {
    return device_servo_begin_pos(ARM_AXIS_LIFT, lower_counts(mm), rpm,
                                  device_hold_ticks_for(settle));
}
bool device_retract_to_mm_pos(float mm, uint16_t rpm, arm_settle_t settle) {
    return device_servo_begin_pos(ARM_AXIS_EXTEND, retract_counts(mm), rpm,
                                  device_hold_ticks_for(settle));
}

// 转臂舵机唯一入口：维护态与未校准一律拒绝（上电后该路舵机的第一个信号
// 只能是完整校准的回 0 信号）。软件上限在 config/manip.h ARM_ROT_SOFT_MAX_DEG。
bool device_rotate_to_deg(float deg) {
    if (s_released) {
        LOG.println("[A!] 转臂命令被拒：维护态失能中（先恢复 + 校准）");
        return false;
    }
    if (!s_calibrated) {
        LOG.println("[A!] 臂端舵机拒绝信号：未校准；第一个信号必须是校准的回 0");
        return false;
    }
    // 写成 !(deg <= cap) 而非 deg > cap：顺带把 NaN 一起挡掉（NaN 比较全为假，
    // 会一路穿过 servo_set_deg 的 min/max 检查后被 lroundf 送给 LEDC）。
    // 拒绝而非钳位：钳位会让视觉状态机把 want 记成命令角，与实际位姿分叉。
    if (!(deg <= ARM_ROT_SOFT_MAX_DEG)) {
        LOG.printf("[A!] 转臂命令 %.2f° 超软件上限 %.1f°，拒绝"
                      "（上限在 config/manip.h ARM_ROT_SOFT_MAX_DEG）\n",
                      (double)deg, (double)ARM_ROT_SOFT_MAX_DEG);
        return false;
    }
    return servo_set_deg(SERVO_ARM_ROTATE, deg);
}

bool device_rotate_busy(void) { return servo_busy(SERVO_ARM_ROTATE); }
float device_rotate_command_deg(void) { return servo_get_deg(SERVO_ARM_ROTATE); }
float device_rotate_quantized_deg(float deg) { return servo_quantized_deg(SERVO_ARM_ROTATE, deg); }

// ── 末端与物料盘 ────────────────────────────────────────────────
// 夹爪角度语义以宏为准：SERVO_GRIPPER_OPEN_DEG=90°（张开安全位）、
// SERVO_GRIPPER_CLOSE_DEG=10°（闭合夹取）；上电必须去张开侧，去闭合会持续堵转。
bool device_gripper_set_deg(float deg) { return servo_set_deg(SERVO_GRIPPER, deg); }
bool device_gripper_open(void)  { return device_gripper_set_deg(SERVO_GRIPPER_OPEN_DEG); }
bool device_gripper_close(void) { return device_gripper_set_deg(SERVO_GRIPPER_CLOSE_DEG); }

float device_tray_slot_deg(uint8_t slot) {
    if (slot < 1 || slot > ARM_TRAY_SLOT_COUNT) return -1.0f;
    return s_tray_deg[slot - 1];
}

bool device_tray_select(uint8_t slot) {
    const float deg = device_tray_slot_deg(slot);
    return deg >= 0.0f && servo_set_deg(SERVO_TRAY, deg);
}

// 舵机直控：只认本 arm 域的三路（转臂/物料盘/夹爪）；雷达收放归 mast 子系统。
// 转臂必须走 device_rotate_to_deg（校准闸门 + 软件上限），不得绕过。
bool device_servo_set_deg(uint8_t servo_id, float deg) {
    switch (servo_id) {
    case ARM_SERVO_ROTATE:  return device_rotate_to_deg(deg);
    case ARM_SERVO_GRIPPER: return device_gripper_set_deg(deg);
    case ARM_SERVO_TRAY:    return device_tray_set_deg(deg);
    default:                return false;
    }
}

bool device_servo_busy(uint8_t servo_id) {
    return servo_id < ARM_SERVO_COUNT && servo_busy((servo_id_t)servo_id);
}

// 直接给命令角：与 device_tray_select 的区别只是"不经槽号表"。
// 序列模板里的槽位角本来就是这批已标定的角度，走这条避免再建一份槽号映射。
bool device_tray_set_deg(float deg) { return servo_set_deg(SERVO_TRAY, deg); }

// ── 维护态失能/恢复（人工摆位）──────────────────────────────────
// 失能用 CAN 广播（地址 0 = 所有节点）发 0xF3 0xAB 0x00：本车 5/6 两轴与四轮一起松轴。
// 为什么必须真失能：ZDT 使能状态下即使停转也锁轴，人工扳不动；且固件 500ms 心跳
// 会持续喂狗。失能期间任何运动/舵机命令一律拒绝。
bool device_is_released(void) { return s_released; }

bool device_set_released(bool released) {
    if (released) {
        s_calibrated = false;  // 人工搬动后原点不再可信，恢复后必须重新完整校准
        device_stop_all();
        const uint8_t off[] = { 0xAB, 0x00, 0x00 };
        const bool can_ok = zdt_send_command(0, 0xF3, off, sizeof(off));
        const bool sv_ok = servo_release(true);
        s_released = can_ok && sv_ok;
        LOG.printf("[A] 维护态失能：ZDT 广播松轴=%s，舵机松轴=%s（人工可自由摆位）\n",
                      can_ok ? "ok" : "FAIL", sv_ok ? "ok" : "FAIL");
        return s_released;
    }
    s_released = false;
    StepMotor_Enable(true);                 // 广播失能连带关了四轮，这里补回
    const bool wheels = StepMotor_IsEnabled();
    servo_release(false);
    LOG.printf("[A] 维护态恢复：四轮使能=%s；臂两轴仍需完整校准才可信\n",
                  wheels ? "ok" : "FAIL");
    return wheels;
}

// ── 只读状态 ────────────────────────────────────────────────────
bool device_axis_present(uint8_t axis) {
    return axis < ARM_AXIS_COUNT && s_ax[axis].present;
}
bool device_axis_busy(uint8_t axis) {
    return axis < ARM_AXIS_COUNT && (s_srv[axis].active || s_stop[axis].pending);
}
bool device_axis_failed(uint8_t axis) {
    return axis < ARM_AXIS_COUNT && s_ax[axis].fail;
}
int32_t device_axis_counts(uint8_t axis) {
    return axis < ARM_AXIS_COUNT ? s_ax[axis].pos : 0;
}
int32_t device_axis_target(uint8_t axis) {
    return axis < ARM_AXIS_COUNT ? s_ax[axis].target : 0;
}
float device_axis_mm(uint8_t axis) {
    if (axis >= ARM_AXIS_COUNT) return 0.0f;
    const float per_mm = (axis == ARM_AXIS_LIFT) ? ARM_LIFT_COUNTS_PER_MM
                                                 : ARM_EXTEND_COUNTS_PER_MM;
    return (float)s_ax[axis].pos / per_mm;
}

bool device_is_calibrated(void) { return s_calibrated; }

bool device_is_present(void) {
    for (int i = 0; i < ARM_AXIS_COUNT; i++) {
        if (!s_ax[i].present) return false;
    }
    return true;
}

bool device_is_busy(void) {
    for (int i = 0; i < ARM_AXIS_COUNT; i++) {
        if (s_srv[i].active || s_stop[i].pending) return true;
    }
    return device_rotate_busy();
}

// 状态快照：commanded 取"最近目标"，measured 取"最近回读"；
// 转臂两处都只能是命令角（该路无位置反馈）。
bool device_get_state(arm_state_t *out) {
    arm_state_t st = {};
    st.commanded_pose.lower_mm        = (float)s_ax[ARM_AXIS_LIFT].target / ARM_LIFT_COUNTS_PER_MM;
    st.commanded_pose.retract_mm      = (float)s_ax[ARM_AXIS_EXTEND].target / ARM_EXTEND_COUNTS_PER_MM;
    st.commanded_pose.rotate_cmd_deg  = device_rotate_command_deg();

    st.measured_pose.lower_mm         = device_axis_mm(ARM_AXIS_LIFT);
    st.measured_pose.retract_mm       = device_axis_mm(ARM_AXIS_EXTEND);
    st.measured_pose.rotate_cmd_deg   = device_rotate_command_deg();

    st.lower_feedback_valid   = s_ax[ARM_AXIS_LIFT].present;
    st.retract_feedback_valid = s_ax[ARM_AXIS_EXTEND].present;
    // 舵机从未出过命令时命令角为 -1（未知）⇒ 视为无有效命令角。
    st.rotate_command_valid   = st.commanded_pose.rotate_cmd_deg >= 0.0f;
    st.rotate_busy            = device_rotate_busy();
    st.lower_busy             = device_axis_busy(ARM_AXIS_LIFT);
    st.retract_busy           = device_axis_busy(ARM_AXIS_EXTEND);
    st.lower_present          = s_ax[ARM_AXIS_LIFT].present;
    st.retract_present        = s_ax[ARM_AXIS_EXTEND].present;
    st.lower_fault            = s_ax[ARM_AXIS_LIFT].fail;
    st.retract_fault          = s_ax[ARM_AXIS_EXTEND].fail;
    st.calibrated             = s_calibrated;
    st.released               = s_released;
    for (int i = 0; i < ARM_AXIS_COUNT; i++) {
        if (s_stop[i].pending) st.stop_pending = true;
    }
    if (out) *out = st;
    return true;
}

const char *device_axis_name(uint8_t axis) {
    return axis_name((arm_axis_t)axis);
}