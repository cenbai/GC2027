// ── 臂机构实现：ZDT #5 抬臂 + #6 伸缩，位置模式 ──────────────────
// 设计全文见 docs/操纵子系统设计.md §五。
//
// 事件流：CAN RX → zdt_handle_can_rx → app_zdt_event（main 注册）
//         → arm_handle_zdt_event（本模块，按地址 5/6 过滤）。
//
// 到位由速度闭环目标残差判定；累计耗时不判失败。
// 故障依据：反馈失联、非零驱动无编码器进展、软限位、
// 电机故障、离线或发送失败。故障锁存到fail，
// 下一次 arm_move 自动清除重试。

#include "arm_internal.h"   // 轴状态/共享标志（本模块内部共享面）

#include <Arduino.h>
#include <stdlib.h>
#include <atomic>
#include "arm_feedback.h"

#include "chassis_config.h"   // config/manip.h 经统一入口引入
#include "devices/servo/servo.h"  // 完整校准第 ② 步：转臂舵机回 ARM_CAL_ROT_DEG
#include "mecanum.h"               // 维护态恢复：重新使能四轮（广播失能会一起关掉）
#include "manip/arm_scan.h"        // 连续扫描状态机：arm_tick 里推进（发现器，不碰对中）
#include "manip/arm_scan.h"        // 连续扫描状态机：arm_tick 里推进（发现器，不碰对中）


bool s_calibrated = false;   // arm_calibrate() 成功后置位（本次上电可信）
// 维护态失能标志（0x37）：置位期间拒绝一切运动/校准命令，人工可自由搬动机构。
// 定义在文件前部：arm_calibrate 与 arm_rot_set_deg/arm_move_mm 三处都要读它。
bool s_released = false;

// 校准完成回调（0x30 上报）：0x25 手动校准与上电自动校准**都要**上报，
// 否则上位机看不到臂的校准状态（桥 arm_calib 恒 None）。声明放文件头是因为
// arm_tick() 里的自动校准路径要用它，而 arm_calibrate() 定义在其后。
static arm_calib_cb_t s_calib_cb = NULL;
void arm_set_calib_cb(arm_calib_cb_t cb) { s_calib_cb = cb; }

// arm_axis_state_t 定义已上提到 arm_internal.h（arm_home.cpp 也要用同一份）。

// 软接触回零的"外部中止请求"标志：由 arm_calib_abort() 置位、校准循环消费。
// volatile：校准是同步阻塞循环，标志可能在中断/其它上下文被置位。
volatile bool s_soft_home_abort = false;

arm_axis_state_t s_ax[ARM_AXIS_COUNT] = {
    { ARM_ZDT_ADDR_LIFT,   "LIFT", ARM_LIFT_MIN_PULSES,   ARM_LIFT_MAX_PULSES,
      0, 0, false, false, true, 0, 0, 0, 0, false, 0 },
    { ARM_ZDT_ADDR_EXTEND, "EXT",  ARM_EXTEND_MIN_PULSES, ARM_EXTEND_MAX_PULSES,
      0, 0, false, false, true, 0, 0, 0, 0, false, 0 },
};

const char *arm_axis_name(arm_axis_t axis) {
    if (axis < 0 || axis >= ARM_AXIS_COUNT) return "?";
    return s_ax[axis].name;
}

arm_axis_state_t *axis_of(zdt_addr_t addr) {
    for (int i = 0; i < ARM_AXIS_COUNT; i++) {
        if (s_ax[i].addr == addr) return &s_ax[i];
    }
    return NULL;
}

bool arm_init(void) {
    bool ok = true;
    // L1 心跳保护写入（存储，掉电保持）——位置模式到位后长时间无命令，
    // 轮式 500ms 心跳会误急停，故臂用 ARM_HEARTBEAT_MS(2000)（设计 §五）。
    // 写完后回读核对（结果经 [Z] HEARTBEAT 打印）。
    for (int i = 0; i < ARM_AXIS_COUNT; i++) {
        if (!zdt_set_heartbeat_timeout(s_ax[i].addr, ARM_HEARTBEAT_MS, true)) {
            Serial.printf("[A] %s A%u 心跳保护写入失败\n",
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
    return ok;
}

// ── 单位换算（2026-10-08 事故修复）─────────────────────────────
// 本模块对外一律用【编码器计数】（ZDT_EMM_COUNTS_PER_REV=65536/圈，即 0x36 读数单位），
// 与 config/manip.h 行程宏注释（"65536/转"）一致；下发 0xFD 位置命令时折算成
// 【命令脉冲】（ZDT_CMD_PULSE_PER_REV=3200/圈，手册 5.3.12）。两套单位差 20.48 倍：
// 曾导致 (a) 限位预判量纲错、(b) 行程宏被当命令脉冲直发（LIFT_PICK=-140000 本意
// −2.14 圈，直发会变成 −43.75 圈）。实测佐证见 docs/机械臂模块设计.md §9.5。
bool arm_move(arm_axis_t axis, int32_t target_counts, uint16_t rpm) {
    return servo_begin(axis, target_counts, rpm);
}

// 相对点动：目标 = 回读位置 + delta_counts，交给速度闭环走。
// 参数 delta_counts 单位 = 【编码器计数】（65536/圈），与 st->pos、行程宏一致。
// 软限位/离线/在动一律由 servo_begin 判（越限拒绝，不钳位）。
static bool arm_jog(arm_axis_t axis, int32_t delta_counts, uint16_t rpm) {
    if (axis < 0 || axis >= ARM_AXIS_COUNT) return false;
    if (delta_counts == 0) return true;
    arm_axis_state_t *st = &s_ax[axis];
    const int32_t predicted = st->pos + delta_counts;
    if (predicted < st->min_pulses || predicted > st->max_pulses) {
        Serial.printf("[A!] %s 点动越限：pos=%ld delta=%ld -> %ld 不在[%ld,%ld]，拒绝\n",
                      st->name, (long)st->pos, (long)delta_counts, (long)predicted,
                      (long)st->min_pulses, (long)st->max_pulses);
        return false;
    }
    return servo_begin(axis, predicted, rpm);
}

bool arm_axis_present(arm_axis_t axis) {
    if (axis < 0 || axis >= ARM_AXIS_COUNT) return false;
    return s_ax[axis].present;
}

int32_t arm_get_target(arm_axis_t axis) {
    if (axis < 0 || axis >= ARM_AXIS_COUNT) return 0;
    return s_ax[axis].target;
}

// 置零：0x0A 0x6D = "把当前位置角度清零"，**不产生任何运动**（手册 5.2.3）。
// ⛔ 曾经误用 0x06 0x45（编码器线性化校准：电机会正转一圈再反转一圈）——
//    那是"会动的校准"，既会撞机械端点，又把"置零"这件本该干净的事污染成动作。
bool arm_home(arm_axis_t axis) {
    if (axis < 0 || axis >= ARM_AXIS_COUNT || s_stop[axis].pending) return false;
    arm_axis_state_t *st = &s_ax[axis];
    if (!zdt_zero_current_position(st->addr)) {
        Serial.printf("[A!] %s 置零命令 TX FAIL\n", st->name);
        return false;
    }
    st->pos = 0;
    st->target = 0;
    st->moving = false;
    st->fail = false;
    s_srv[axis].active = false;
    s_srv[axis].cmd_rpm = 0;
    Serial.printf("[A] %s 置零：当前位置 = 0（无运动）\n", st->name);
    return true;
}

bool arm_stop_axis(arm_axis_t axis) {
    if (axis < 0 || axis >= ARM_AXIS_COUNT) return false;
    arm_axis_state_t *st = &s_ax[axis];
    // 摘掉运动闭环，FE停止持续补发至ACK；未确认仍对外busy。
    s_srv[axis].active = false;
    s_srv[axis].cmd_rpm = 0;
    st->moving = false;
    s_srv[axis].vel_mode=false;
    s_srv[axis].cmd_mm_s=0;
    return request_stop((int)axis);
}

void arm_stop_all(void) {
    for (int i = 0; i < ARM_AXIS_COUNT; i++) arm_stop_axis((arm_axis_t)i);
}

bool arm_axis_busy(arm_axis_t axis) {
    if (axis < 0 || axis >= ARM_AXIS_COUNT) return false;
    return s_srv[axis].active || s_stop[axis].pending;
}

bool arm_axis_failed(arm_axis_t axis) {
    if (axis < 0 || axis >= ARM_AXIS_COUNT) return false;
    return s_ax[axis].fail;
}

bool arm_is_busy(void) {
    for (int i = 0; i < ARM_AXIS_COUNT; i++) {
        if (s_srv[i].active || s_stop[i].pending) return true;
    }
    return false;
}

bool arm_is_present(void) {
    for (int i = 0; i < ARM_AXIS_COUNT; i++) {
        if (!s_ax[i].present) return false;
    }
    return true;
}

int32_t arm_get_pos(arm_axis_t axis) {
    if (axis < 0 || axis >= ARM_AXIS_COUNT) return 0;
    return s_ax[axis].pos;
}

// （外部"校准中止"入口 0x2D 已随标定通道一并剔除：完整校准是单一动作，
//   运行中的兜底是行程硬上限 + 超时；s_soft_home_abort 保留给将来的非阻塞实现。）

void arm_handle_zdt_event(const zdt_event_t *event) {
    if (event == NULL) return;
    arm_axis_state_t *st = axis_of(event->addr);
    if (st == NULL) return;   // 非臂地址（轮 1-4 等）：忽略

    st->last_resp_ms = millis();
    st->present = true;

    const int index=(int)(st-s_ax);
    if(event->type==ZDT_EVENT_ACK && event->function==0xFE) {
        s_stop_ack[index].fetch_add(1);return;
    }
    switch (event->type) {
    case ZDT_EVENT_SYSTEM_STATE: {
        // 0x3A 系统状态：一次带回"实时转速 + 相电流"，正是软接触回零的判据量。
        // 放这里缓存而不是软接触时逐次同步读：事件驱动已是异步，同步等应答需要
        // 在 arm_soft_home 的循环里收事件，缓存让读侧零等待、也无额外总线负载。
        const zdt_emm_system_state_t *s = &event->value.system_state;
        st->telem_ma  = s->phase_ma;
        st->telem_rpm = (uint16_t)(s->actual_rpm < 0 ? -s->actual_rpm : s->actual_rpm);
        st->telem_ms  = millis();
        st->telem_valid = true;
        break;
    }
    case ZDT_EVENT_SIGNED_U16:
        // 0x35 实时转速（备用来源，绝对值）
        if (event->function == 0x35) {
            const int16_t v = event->value.i16;
            st->telem_rpm = (uint16_t)(v < 0 ? -v : v);
            st->telem_ms = millis();
            st->telem_valid = true;
        }
        break;
    case ZDT_EVENT_U16:
        // 0x33/0x34 相电流（备用来源）
        if (event->function == 0x33 || event->function == 0x34) {
            st->telem_ma = event->value.u16;
            st->telem_ms = millis();
            st->telem_valid = true;
        }
        break;
    case ZDT_EVENT_SIGNED_U32:
        // 位置回读（0x36）：更新位置跟踪
        if (event->function == 0x36) {
            const zdt_signed_u32_t v = event->value.signed_u32;
            st->pos = v.negative ? -(int32_t)v.magnitude : (int32_t)v.magnitude;
            servo_note_pos(st);          // 速度闭环的新鲜度基准
        }
        break;
    case ZDT_EVENT_REACHED:
        // 位置模式遗留：本工程从不配置周期上报，该事件不会来（见 arm_tick 旧注）。
        // 速度模式下到位由闭环自己判（进死区），这里不再改 moving，免得打架。
        break;
    case ZDT_EVENT_MOTOR_STATUS: {
        const uint8_t f = event->value.flags;
        if (st->moving && (f & 0x08 || f & 0x80)) {  // 堵转保护 / 过流过温
            s_motor_fault[index].store(true); // 主循环停轴，RX回调不阻塞发送/打印
        }
        break;
    }
    default:
        break;
    }
}

void arm_tick(void) {
    arm_vis_tick();    // 视觉伺服对中状态机（内部自带 50Hz 节流，非运行态立即返回）
    arm_scan_tick();   // 连续扫描状态机（发现器；内部同样自带节流，非运行态立即返回）
    arm_servo_tick();  // 臂两轴速度闭环（20ms；只在有轴运动时干活）
    static uint32_t last_poll_ms = 0;
    static uint32_t last_hb_ms = 0;
    const uint32_t now = millis();
    if (now - last_poll_ms < ARM_POLL_MS) return;
    last_poll_ms = now;

    for (int i = 0; i < ARM_AXIS_COUNT; i++) {
        arm_axis_state_t *st = &s_ax[i];

        // 停止未ACK前不发普通查询，避免挤占停止帧和喂心跳。
        if(s_stop[i].pending)continue;
        // 位置/状态回读：喂心跳（读命令也算喂狗，见 chassis_config.h L1 注）
        // + 位置跟踪 + 运动期故障标志监视。
        zdt_read_position(st->addr);
        zdt_read_motor_status(st->addr);

        // 离线判定（响应级）：>ARM_OFFLINE_MS 无任何应答即判离线。
        // 不能用 TX 成败——总线在、电机不在时 TX 照样成功。
        if (st->present && now - st->last_resp_ms > ARM_OFFLINE_MS) {
            st->present = false;
            Serial.printf("[A!] %s A%u 离线（>%ums 无应答）\n",
                          st->name, (unsigned)st->addr, (unsigned)ARM_OFFLINE_MS);
        }

        // 到位判定已整体下沉到 arm_servo_tick()（速度闭环自己判死区）。
        // 位置模式时代的两条判据（REACHED 事件 / 位置进窗口）都已作废：
        // 前者本工程从不配置周期上报、永远不来；后者要求"命令后等到位"，
        // 正是把闭环锁死在秒级的原因。
    }

    // 心跳保护时间周期回读：确认 L1 兜底一直在位（与轮 1-4 巡检互补，
    // 覆盖 §五"心跳写入与回读同步补齐"的红线）。
    if (now - last_hb_ms >= ARM_HB_READBACK_MS) {
        last_hb_ms = now;
        for (int i = 0; i < ARM_AXIS_COUNT; i++) {
            if(!s_stop[i].pending)zdt_read_heartbeat_timeout(s_ax[i].addr);
        }
    }

#if ARM_CAL_AUTO_EN
    // ── 上电自动完整校准（只尝试一次）──────────────────────────────
    // 零点只在 arm_calibrate() 里建立；X42S 无掉电记录 ⇒ 每次上电必须重标，
    // 否则 st->pos 是编码器原始读数，软限位（相对零点定义）判据失效。
    // 放在 arm 模块内是本分：机械臂器件的唯一对外入口就是这里（模块设计 §三）。
    // 只试一次：离线/忙时跳过，不反复重试（避免总线恢复后突然顶臂）。
    static bool s_auto_cal_tried = false;
    if (!s_auto_cal_tried && millis() >= ARM_CAL_AUTO_DELAY_MS) {
        s_auto_cal_tried = true;
        if (!s_calibrated) {
            if (!arm_is_present()) {
                Serial.println("[A!] 上电自动校准跳过：有轴离线（可用 0x25 手动重试）");
            } else if (arm_is_busy()) {
                Serial.println("[A!] 上电自动校准跳过：有轴在运动（可用 0x25 手动重试）");
            } else {
                Serial.println("[A] 上电自动完整校准开始（同步阻塞，最长 ~90s）");
                arm_calib_result_t ar = {};
                const bool executed = arm_calibrate(&ar);
                Serial.printf("[A] 上电自动完整校准结束：zeroed=0x%02X elapsed=%lums\n",
                              (unsigned)ar.zeroed, (unsigned long)ar.elapsed_ms);
                // 上报 0x30：自动校准同样要让上位机看到状态（否则桥 arm_calib 恒 None）
                if (s_calib_cb) s_calib_cb(executed, &ar);
            }
        }
    }
#endif
}

// 臂端转臂舵机唯一入口：未校准一律拒绝（见 arm.h）。校准本身走 arm_calibrate()
// 内部的 servo_set_deg 直通——那是"第一个信号=校准回0"的落点。
bool arm_rot_busy(void) { return servo_busy(SERVO_ARM_ROTATE); }
float arm_rot_command_deg(void) { return servo_get_deg(SERVO_ARM_ROTATE); }
float arm_rot_quantized_deg(float deg) { return servo_quantized_deg(SERVO_ARM_ROTATE,deg); }

// ── 维护态失能/恢复（人工摆位；2026-10-13 用户要求）──────────────────
// 失能用 CAN 广播（地址 0 = 所有节点）发 0xF3 0xAB 0x00：本车 5/6 两轴与四轮一起松轴。
// 为什么必须真失能：ZDT 使能状态下即使停转也锁轴，人工扳不动；且固件 500ms 心跳
// 会持续喂狗。失能期间任何 arm_move/舵机命令一律拒绝（否则给出"命令被接受但机构
// 被人手按住"的假象）。恢复时把四轮重新使能；臂两轴是否使能取决于用户是否接着
// 走 arm_calibrate()（校准自身会发现场并重建零点），故这里不擅自使能两轴。
bool arm_is_released(void) { return s_released; }

bool arm_release(bool released) {
    if (released) {
        arm_stop_all();
        const uint8_t off[] = { 0xAB, 0x00, 0x00 };   // CAN ID 0 = 广播
        const bool can_ok = zdt_send_command(0, 0xF3, off, sizeof(off));
        const bool sv_ok = servo_release(true);
        s_released = can_ok && sv_ok;
        Serial.printf("[A] 维护态失能：ZDT 广播松轴=%s，舵机松轴=%s（人工可自由摆位）\n",
                      can_ok ? "ok" : "FAIL", sv_ok ? "ok" : "FAIL");
        return s_released;
    }
    s_released = false;
    const bool wheels = mecanum_enable();              // 广播失能连带关了四轮，这里补回
    servo_release(false);
    Serial.printf("[A] 维护态恢复：四轮使能=%s；臂两轴仍需 arm_calibrate() 才可信\n",
                  wheels ? "ok" : "FAIL");
    return wheels;
}

bool arm_rot_set_deg(float deg) {
    if (s_released) {
        Serial.println("[A!] 转臂命令被拒：维护态失能中（先 arm_release(false) + arm_calibrate）");
        return false;
    }
    if (!s_calibrated) {
        Serial.println("[A!] 臂端舵机拒绝信号：未校准；第一个信号必须是 0x25 校准的回0");
        return false;
    }
    // 软件上限（config/manip.h ARM_ROT_SOFT_MAX_DEG，2026-10-14 定案 230°）。
    // 写成 !(deg <= cap) 而非 deg > cap：顺带把 NaN 一起挡掉（NaN 的比较全为假，
    // 会一路穿过 servo_set_deg 的 min/max 检查后被 lroundf 送给 LEDC）。
    // 拒绝而非钳位：钳位会让 arm_vis/arm_scan 把 want 记成命令角，与实际位姿分叉。
    if (!(deg <= ARM_ROT_SOFT_MAX_DEG)) {
        Serial.printf("[A!] 转臂命令 %.2f° 超软件上限 %.1f°，拒绝"
                      "（上限在 config/manip.h ARM_ROT_SOFT_MAX_DEG）\n",
                      (double)deg, (double)ARM_ROT_SOFT_MAX_DEG);
        return false;
    }
    return servo_set_deg(SERVO_ARM_ROTATE, deg);
}

// ② 唯一运动入口：四个语义动作（单位 mm），底层换算 + 软限位 + 限速。
const char *arm_move_dir_name(arm_move_dir_t dir) {
    switch (dir) {
        case ARM_MOVE_UP:   return "上升";
        case ARM_MOVE_DOWN: return "降低";
        case ARM_MOVE_OUT:  return "伸长";
        case ARM_MOVE_IN:   return "收回";
        default:            return "?";
    }
}

bool arm_move_mm(arm_move_dir_t dir, uint16_t mm) {
    if (s_released) {
        Serial.println("[A!] 臂运动被拒：维护态失能中（先 arm_release(false) + arm_calibrate）");
        return false;
    }
    if (dir > ARM_MOVE_IN) return false;
    if (mm == 0) return true;                      // 空动作：不报错
    const arm_axis_t axis = (dir <= ARM_MOVE_DOWN) ? ARM_AXIS_LIFT : ARM_AXIS_EXTEND;
    const bool toward_zero = (dir == ARM_MOVE_UP || dir == ARM_MOVE_OUT);
    const float per_mm = (axis == ARM_AXIS_LIFT) ? ARM_LIFT_COUNTS_PER_MM
                                                 : ARM_EXTEND_COUNTS_PER_MM;
    const int32_t counts = (int32_t)((float)mm * per_mm + 0.5f);
    const int32_t delta = toward_zero ? -counts : counts;   // 计数增大＝离开零点
    Serial.printf("[A] %s %s %umm（%ld counts）\n", arm_axis_name(axis),
                  arm_move_dir_name(dir), (unsigned)mm, (long)counts);
    return arm_jog(axis, delta, ARM_MOVE_RPM);     // 内部做软限位预判（越限拒绝）
}

// ③ 只读
bool arm_is_calibrated(void) { return s_calibrated; }

float arm_get_pos_mm(arm_axis_t axis) {
    if (axis < 0 || axis >= ARM_AXIS_COUNT) return 0.0f;
    const float per_mm = (axis == ARM_AXIS_LIFT) ? ARM_LIFT_COUNTS_PER_MM
                                                 : ARM_EXTEND_COUNTS_PER_MM;
    return (float)arm_get_pos(axis) / per_mm;
}
