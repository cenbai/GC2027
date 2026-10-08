// ── 臂机构实现：ZDT #5 抬臂 + #6 伸缩，位置模式 ──────────────────
// 设计全文见 docs/操纵子系统设计.md §五。
//
// 事件流：CAN RX → zdt_handle_can_rx → app_zdt_event（main 注册）
//         → arm_handle_zdt_event（本模块，按地址 5/6 过滤）。
//
// 到位判据：REACHED 事件（地址匹配）置 moving=false；
// 失败判据：单轴命令超 ARM_AXIS_TIMEOUT_MS 无 REACHED、运动中出现
// 堵转保护/过流过温标志、离线后仍被命令。失败锁存到 fail，
// 下一次 arm_move 自动清除重试。

#include "arm.h"

#include <Arduino.h>
#include <stdlib.h>

#include "chassis_config.h"   // config/manip.h 经统一入口引入

typedef struct {
    zdt_addr_t  addr;
    const char *name;
    int32_t  min_pulses, max_pulses;
    int32_t  pos;          // 最近回读位置（脉冲；未知时按 0 计）
    int32_t  target;       // 最近一次命令目标
    bool     moving;
    bool     fail;         // 故障锁存
    bool     present;      // 在线（>ARM_OFFLINE_MS 无应答置 false，任何应答恢复）
    uint32_t last_resp_ms; // 最近一次该地址应答时刻（离线判据）
    uint32_t cmd_ms;       // 命令下发时刻（超时判据）
} arm_axis_state_t;

static arm_axis_state_t s_ax[ARM_AXIS_COUNT] = {
    { ARM_ZDT_ADDR_LIFT,   "LIFT", ARM_LIFT_MIN_PULSES,   ARM_LIFT_MAX_PULSES,
      0, 0, false, false, true, 0, 0 },
    { ARM_ZDT_ADDR_EXTEND, "EXT",  ARM_EXTEND_MIN_PULSES, ARM_EXTEND_MAX_PULSES,
      0, 0, false, false, true, 0, 0 },
};

const char *arm_axis_name(arm_axis_t axis) {
    if (axis < 0 || axis >= ARM_AXIS_COUNT) return "?";
    return s_ax[axis].name;
}

static arm_axis_state_t *axis_of(zdt_addr_t addr) {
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
// −2.14 圈，直发会变成 −43.75 圈）。实测佐证见 docs/机械臂标定清单.md。
static int32_t counts_to_cmd_pulses(int32_t counts) {
    return (int32_t)lroundf((float)counts / ZDT_COUNTS_PER_CMD_PULSE);
}

bool arm_move(arm_axis_t axis, int32_t target_counts, uint16_t rpm) {
    if (axis < 0 || axis >= ARM_AXIS_COUNT) return false;
    arm_axis_state_t *st = &s_ax[axis];

    if (!st->present) {
        Serial.printf("[A!] %s 离线，运动命令拒绝\n", st->name);
        return false;
    }
    // ⚠ 现在用【拒绝】而非钳位：钳位会让轴真的走到边界（历史隐患，见标定清单 §8.4 第 5 条）
    if (target_counts < st->min_pulses || target_counts > st->max_pulses) {
        Serial.printf("[A!] %s 目标 %ld counts 越软限位[%ld,%ld]，拒绝\n",
                      st->name, (long)target_counts,
                      (long)st->min_pulses, (long)st->max_pulses);
        return false;
    }
    if (st->pos == target_counts && !st->moving) {
        return true;   // 已在目标：无需命令
    }

    st->fail = false;  // 新命令清除故障锁存（允许重试）
    // 编码器计数 → 命令脉冲（绝对模式：目标相对电机内部坐标零点）
    const int32_t cmd = counts_to_cmd_pulses(target_counts);
    const zdt_position_t p = {
        .direction = (cmd >= 0) ? ZDT_CW : ZDT_CCW,
        .pulses = (uint32_t)labs(cmd),
    };
    if (!zdt_emm_move(st->addr, p, rpm, ARM_MOVE_ACCEL,
                      ZDT_POSITION_ABSOLUTE_ZERO, false)) {
        Serial.printf("[A!] %s A%u 位置命令 TX FAIL\n", st->name, (unsigned)st->addr);
        return false;
    }
    st->target = target_counts;
    st->moving = true;
    st->cmd_ms = millis();
    Serial.printf("[A] %s -> %ld counts (=%ld cmd pulses, %u rpm)\n",
                  st->name, (long)target_counts, (long)cmd, (unsigned)rpm);
    return true;
}

// 相对点动：走"相对当前位置"模式（ZDT_POSITION_RELATIVE_CURRENT），
// 不依赖软件侧绝对坐标。软限位按"回读位置 + delta_counts"预判，越限拒绝（不钳位）。
// 参数 delta_counts 单位 = 【编码器计数】（65536/圈），与 st->pos、行程宏一致；
// 下发时折算成命令脉冲（3200/圈）——两套单位差 20.48 倍，混淆会走错 20 倍行程。
bool arm_jog(arm_axis_t axis, int32_t delta_counts, uint16_t rpm) {
    if (axis < 0 || axis >= ARM_AXIS_COUNT) return false;
    arm_axis_state_t *st = &s_ax[axis];

    if (!st->present) {
        Serial.printf("[A!] %s 离线，点动拒绝\n", st->name);
        return false;
    }
    if (st->moving) {
        Serial.printf("[A!] %s 正在运动，点动拒绝\n", st->name);
        return false;
    }
    if (delta_counts == 0) return true;

    // 软限位预判：目标 = 回读位置（编码器计数）+ delta_counts；越限直接拒绝（不钳位）
    const int32_t predicted = st->pos + delta_counts;
    if (predicted < st->min_pulses || predicted > st->max_pulses) {
        Serial.printf("[A!] %s 点动越限：pos=%ld delta=%ld -> %ld 不在[%ld,%ld]，拒绝\n",
                      st->name, (long)st->pos, (long)delta_counts, (long)predicted,
                      (long)st->min_pulses, (long)st->max_pulses);
        return false;
    }

    // 编码器计数 → 命令脉冲（相对模式：相对当前实时位置）
    const int32_t cmd = counts_to_cmd_pulses(delta_counts);
    if (cmd == 0) {
        Serial.printf("[A!] %s 点动 %ld counts 折算后为 0 命令脉冲（<1 圈/20.48），拒绝\n",
                      st->name, (long)delta_counts);
        return false;
    }
    st->fail = false;
    const zdt_position_t p = {
        .direction = (cmd >= 0) ? ZDT_CW : ZDT_CCW,
        .pulses = (uint32_t)labs(cmd),
    };
    if (!zdt_emm_move(st->addr, p, rpm, ARM_MOVE_ACCEL,
                      ZDT_POSITION_RELATIVE_CURRENT, false)) {
        Serial.printf("[A!] %s A%u 点动 TX FAIL\n", st->name, (unsigned)st->addr);
        return false;
    }
    st->target = predicted;
    st->moving = true;
    st->cmd_ms = millis();
    Serial.printf("[A] %s JOG %+ld counts (=%+ld cmd pulses, pos=%ld -> %ld, %u rpm)\n",
                  st->name, (long)delta_counts, (long)cmd,
                  (long)st->pos, (long)predicted, (unsigned)rpm);
    return true;
}

bool arm_axis_present(arm_axis_t axis) {
    if (axis < 0 || axis >= ARM_AXIS_COUNT) return false;
    return s_ax[axis].present;
}

int32_t arm_get_target(arm_axis_t axis) {
    if (axis < 0 || axis >= ARM_AXIS_COUNT) return 0;
    return s_ax[axis].target;
}

bool arm_home(arm_axis_t axis) {
    if (axis < 0 || axis >= ARM_AXIS_COUNT) return false;
    arm_axis_state_t *st = &s_ax[axis];
    // 零点语义：以当前位置重定编码器零点（操作员预摆收拢位）。
    // 待机械限位方案定案后可升级为堵转回零（ZDT_HOME_STALL）。
    if (!zdt_calibrate_encoder(st->addr)) {
        Serial.printf("[A!] %s 编码器校准 TX FAIL\n", st->name);
        return false;
    }
    st->pos = 0;
    st->target = 0;
    st->moving = false;
    st->fail = false;
    Serial.printf("[A] %s 零点重定（当前位置 = 0）\n", st->name);
    return true;
}

bool arm_stop_axis(arm_axis_t axis) {
    if (axis < 0 || axis >= ARM_AXIS_COUNT) return false;
    arm_axis_state_t *st = &s_ax[axis];
    st->moving = false;
    return zdt_stop(st->addr, false);
}

void arm_stop_all(void) {
    for (int i = 0; i < ARM_AXIS_COUNT; i++) arm_stop_axis((arm_axis_t)i);
}

bool arm_axis_busy(arm_axis_t axis) {
    if (axis < 0 || axis >= ARM_AXIS_COUNT) return false;
    return s_ax[axis].moving;
}

bool arm_axis_failed(arm_axis_t axis) {
    if (axis < 0 || axis >= ARM_AXIS_COUNT) return false;
    return s_ax[axis].fail;
}

bool arm_is_busy(void) {
    for (int i = 0; i < ARM_AXIS_COUNT; i++) {
        if (s_ax[i].moving) return true;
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

void arm_handle_zdt_event(const zdt_event_t *event) {
    if (event == NULL) return;
    arm_axis_state_t *st = axis_of(event->addr);
    if (st == NULL) return;   // 非臂地址（轮 1-4 等）：忽略

    st->last_resp_ms = millis();
    st->present = true;

    switch (event->type) {
    case ZDT_EVENT_SIGNED_U32:
        // 位置回读（0x36）：更新位置跟踪
        if (event->function == 0x36) {
            const zdt_signed_u32_t v = event->value.signed_u32;
            st->pos = v.negative ? -(int32_t)v.magnitude : (int32_t)v.magnitude;
        }
        break;
    case ZDT_EVENT_REACHED:
        if (st->moving) {
            st->moving = false;
            Serial.printf("[A] %s 到位 %ld\n", st->name, (long)st->pos);
        }
        break;
    case ZDT_EVENT_MOTOR_STATUS: {
        const uint8_t f = event->value.flags;
        if (st->moving && (f & 0x08 || f & 0x80)) {  // 堵转保护 / 过流过温
            st->moving = false;
            st->fail = true;
            Serial.printf("[A!] %s 故障：STATUS=0x%02X（堵转保护=%d 过流过温=%d）\n",
                          st->name, f, (f & 0x08) ? 1 : 0, (f & 0x80) ? 1 : 0);
        }
        break;
    }
    default:
        break;
    }
}

void arm_tick(void) {
    static uint32_t last_poll_ms = 0;
    static uint32_t last_hb_ms = 0;
    const uint32_t now = millis();
    if (now - last_poll_ms < ARM_POLL_MS) return;
    last_poll_ms = now;

    for (int i = 0; i < ARM_AXIS_COUNT; i++) {
        arm_axis_state_t *st = &s_ax[i];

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

        // 单轴命令超时：无 REACHED 判失败（防序列原地傻等）
        if (st->moving && now - st->cmd_ms > ARM_AXIS_TIMEOUT_MS) {
            st->moving = false;
            st->fail = true;
            Serial.printf("[A!] %s 到位超时（>%ums 无 REACHED）\n",
                          st->name, (unsigned)ARM_AXIS_TIMEOUT_MS);
        }
    }

    // 心跳保护时间周期回读：确认 L1 兜底一直在位（与轮 1-4 巡检互补，
    // 覆盖 §五"心跳写入与回读同步补齐"的红线）。
    if (now - last_hb_ms >= ARM_HB_READBACK_MS) {
        last_hb_ms = now;
        for (int i = 0; i < ARM_AXIS_COUNT; i++) {
            zdt_read_heartbeat_timeout(s_ax[i].addr);
        }
    }
}
