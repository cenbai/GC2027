// 主机回归（arm）2/6：单位换算（mm↔编码器计数、rpm↔counts/s、命令脉冲、角度量化）
// 全部经**协议入口或 ctrl 公共入口**驱动，只对假器件侧可观测的量做断言：
// 目标计数 / 0xFD 脉冲参数 / 0x36 回读 / 0x28 上报帧 / 舵机命令角。
#include "arm_test_host.h"
#include "chassis_config.h"

#include <cstdio>
#include <cmath>

static int g_fail = 0;

static bool issue_move_mm(uint8_t dir, uint16_t mm) {
    uint8_t args[3] = { dir, (uint8_t)(mm >> 8), (uint8_t)mm };
    uint8_t p[5];
    const uint8_t n = arm_host_pack(p, 0x26, args, 3);
    arm_host_tx_reset();
    const bool handled = arm_host_cmd(p, n);
    return handled && arm_host_last_ack() == 1;
}

static bool wait_axis_idle(uint8_t axis, uint32_t max_ms = 60000) {
    return arm_host_pump_until([axis] { return !ctrl_axis_busy(axis); }, max_ms);
}

int main(void) {
    TEST_CHECK(arm_host_boot());
    TEST_CHECK(arm_host_calibrate());
    TEST_CHECK(ctrl_is_calibrated());

    // ── 1) mm → 编码器计数（升降 1656.8 counts/mm）──
    TEST_CHECK(wait_axis_idle(0));
    const int32_t z0 = fake_axis_counts(FAKE_ZDT_ADDR_LIFT);
    TEST_CHECK(issue_move_mm(1, 10));                       // dir=1 降低 10mm
    TEST_CHECK(wait_axis_idle(0));
    // 速度闭环的物理落点 = 10mm × 1656.8 counts/mm（残差进死区）——
    // 速度模式没有"目标位置"字段，只能以实测落点断言换算正确。
    const int32_t z10 = fake_axis_counts(FAKE_ZDT_ADDR_LIFT);
    TEST_CHECK(fabs((double)(z10 - z0) - 16568) <= ARM_SERVO_DEAD_COUNTS);
    // 编码器计数 → mm：arm_axis_mm 口径 = counts / 1656.8。
    TEST_CHECK_NEAR((double)z10 / ARM_LIFT_COUNTS_PER_MM, arm_axis_mm(0), 1e-3);
    TEST_CHECK_NEAR(10.0, arm_axis_mm(0), ARM_SERVO_DEAD_COUNTS / ARM_LIFT_COUNTS_PER_MM + 1e-3);

    // ── 2) 伸缩轴：531.35 counts/mm（与升降差 3 倍，禁止共用比例）──
    TEST_CHECK(wait_axis_idle(1));
    const int32_t d0 = fake_axis_counts(FAKE_ZDT_ADDR_EXT);
    TEST_CHECK(issue_move_mm(3, 20));                       // dir=3 收回 20mm
    TEST_CHECK(wait_axis_idle(1));
    TEST_CHECK(fabs((double)(fake_axis_counts(FAKE_ZDT_ADDR_EXT) - d0) - 10627.0) <=
               ARM_SERVO_DEAD_COUNTS);
    TEST_CHECK_NEAR((double)fake_axis_counts(FAKE_ZDT_ADDR_EXT) / ARM_EXTEND_COUNTS_PER_MM,
                    arm_axis_mm(1), 1e-3);

    // ── 3) 0x28 上报帧：mm×100 与 counts 两个字段必须同源（0x27 请求 → 0x28 应答）──
    {
        const uint8_t q[] = { 0xFE, 0x27, 0 };
        arm_host_tx_reset();
        TEST_CHECK(arm_host_cmd(q, sizeof(q)));
        uint8_t f[HOST_REPORT_BYTES];
        TEST_CHECK(arm_host_find_frame(0x28, f));
        TEST_CHECK(f[4] == 0);                              // axis
        const int32_t mm100 = arm_host_i32(&f[6]);
        const int32_t pos = arm_host_i32(&f[10]);
        TEST_CHECK(pos == fake_axis_counts(FAKE_ZDT_ADDR_LIFT));
        TEST_CHECK_NEAR((double)mm100 / 100.0, (double)pos / ARM_LIFT_COUNTS_PER_MM, 0.02);
        TEST_CHECK(f[5] & 0x01);                            // present
        TEST_CHECK(f[5] & 0x08);                            // calibrated
        TEST_CHECK(!(f[5] & 0x02));                         // 不在动
    }

    // ── 4) 命令脉冲换算：0x3C（位置模式到绝对 mm）→ 0xFD 脉冲 = Δcounts / 20.48 ──
    // 两者差 ZDT_EMM_COUNTS_PER_REV/ZDT_CMD_PULSE_PER_REV = 65536/3200 = 20.48 倍。
    {
        TEST_CHECK(wait_axis_idle(0));
        const int32_t pos_before = fake_axis_counts(FAKE_ZDT_ADDR_LIFT);
        const uint32_t frames_before = fake_axis_pos_cmd_frames(FAKE_ZDT_ADDR_LIFT);
        const int32_t want_counts = (int32_t)lroundf(5.0f * ARM_LIFT_COUNTS_PER_MM);   // 绝对 5.0mm
        const int32_t want_pulses =
            (int32_t)lroundf((float)(want_counts - pos_before) / ZDT_COUNTS_PER_CMD_PULSE);
        const uint8_t args[5] = { 0, 0, 50, 0, 100 };       // axis0, mm=5.0, rpm=100
        uint8_t p[7];
        const uint8_t n = arm_host_pack(p, 0x3C, args, 5);
        arm_host_tx_reset();
        TEST_CHECK(arm_host_cmd(p, n));
        TEST_CHECK(arm_host_last_ack() == 1);
        TEST_CHECK(fake_axis_pos_cmd_frames(FAKE_ZDT_ADDR_LIFT) == frames_before + 1);
        TEST_CHECK_NEAR((double)want_pulses, (double)fake_axis_last_pos_pulses(FAKE_ZDT_ADDR_LIFT), 1.0);
        TEST_CHECK(fake_axis_last_pos_rpm(FAKE_ZDT_ADDR_LIFT) == 100);   // < 安全上限 182
        TEST_CHECK(fake_axis_last_pos_mode(FAKE_ZDT_ADDR_LIFT) == ZDT_POSITION_RELATIVE_CURRENT);
        TEST_CHECK(wait_axis_idle(0));
        // 电机内部按脉冲走：落点与请求目标之差 ≤ 半个脉冲当量（20.48/2 counts）
        TEST_CHECK_NEAR((double)want_counts, (double)fake_axis_target_counts(FAKE_ZDT_ADDR_LIFT), 12.0);
        TEST_CHECK(fabs((double)fake_axis_counts(FAKE_ZDT_ADDR_LIFT) - (double)want_counts) <=
                   ARM_SERVO_DEAD_COUNTS);
    }

    // ── 5) mm/s → rpm：counts/s = mm/s × counts/mm；rpm = counts/s / 1092（整数截断）──
    // 注意这里验证的是 device_axis 的换算方向（速度指令），不涉及电机实际响应。
    {
        TEST_CHECK(wait_axis_idle(0));
        TEST_CHECK(ctrl_lower_velocity(30.0f));             // 30mm/s × 1656.8 = 49704 c/s
        arm_host_pump_ms(25);   // 速度帧由控制拍按 20ms 节拍下发（不是入口直接发）

        TEST_CHECK(fake_axis_cmd_dir(FAKE_ZDT_ADDR_LIFT) == 1);
        TEST_CHECK(fake_axis_cmd_rpm(FAKE_ZDT_ADDR_LIFT) == 45);   // 49704/1092 = 45.5 → 45
        ctrl_release_lower_velocity();
        TEST_CHECK(ctrl_lower_velocity(-60.0f));            // -99408 c/s ⇒ 91rpm，方向 CCW
        arm_host_pump_ms(25);
        TEST_CHECK(fake_axis_cmd_dir(FAKE_ZDT_ADDR_LIFT) == -1);
        TEST_CHECK(fake_axis_cmd_rpm(FAKE_ZDT_ADDR_LIFT) == 91);
        ctrl_release_lower_velocity();
        // 伸缩轴比例不同：30mm/s × 531.35 = 15940 c/s ⇒ 14rpm
        TEST_CHECK(ctrl_retract_velocity(30.0f));
        arm_host_pump_ms(25);
        TEST_CHECK(fake_axis_cmd_rpm(FAKE_ZDT_ADDR_EXT) == 14);
        TEST_CHECK(fake_axis_cmd_dir(FAKE_ZDT_ADDR_EXT) == 1);
        ctrl_release_retract_velocity();
    }
    // 速度上限按轴分开：请求 300mm/s 被钳到各轴自己的上限（升降 180 / 伸缩 140）。
    {
        TEST_CHECK(ctrl_lower_velocity(300.0f));
        arm_host_pump_ms(25);
        TEST_CHECK(fake_axis_cmd_rpm(FAKE_ZDT_ADDR_LIFT) ==
                   (uint16_t)((int32_t)(ARM_LIFT_VMAX_MM_S * ARM_LIFT_COUNTS_PER_MM) / 1092));
        ctrl_release_lower_velocity();
        TEST_CHECK(ctrl_retract_velocity(300.0f));
        arm_host_pump_ms(25);
        TEST_CHECK(fake_axis_cmd_rpm(FAKE_ZDT_ADDR_EXT) ==
                   (uint16_t)((int32_t)(ARM_EXTEND_VMAX_MM_S * ARM_EXTEND_COUNTS_PER_MM) / 1092));
        ctrl_release_retract_velocity();
    }

    // ── 6) 角度量化：命令角 → 脉宽 → 14 位占空比 → 角（0.1648°/步 @270°）──
    {
        const float q = ctrl_rotate_quantized_deg(90.0f);
        // 1 个 LEDC 步 = 20000us/16383 ≈ 1.2208us；转臂 2000us ↔ 270° ⇒ 0.1648°/步。
        const float step = (ARM_ROT_MAX_DEG - ARM_ROT_MIN_DEG) /
                           (float)(ARM_ROT_MAX_US - ARM_ROT_MIN_US) * 20000.0f / 16383.0f;
        TEST_CHECK(step > 0.15f && step < 0.18f);
        TEST_CHECK(fabsf(q - 90.0f) <= step * 0.5f + 1e-3f);
        TEST_CHECK(fabsf(ctrl_rotate_quantized_deg(q) - q) <= step * 0.5f + 1e-3f);   // 幂等（一拍内）
        TEST_CHECK(fabsf(ctrl_rotate_quantized_deg(0.0f) - 0.0f) <= step * 0.5f + 1e-3f);
        // 单调且相邻命令角的量化结果不越级
        float prev = -1.0f;
        for (float d = 0.0f; d <= 230.0f; d += 0.5f) {
            const float qq = ctrl_rotate_quantized_deg(d);
            TEST_CHECK(qq >= prev - 1e-3f);
            TEST_CHECK(fabsf(qq - d) <= step * 0.5f + 1e-2f);
            prev = qq;
        }
        // 0x21 下发 90.0°：命令角进舵机；231° 超软件上限（230°）被拒。
        const uint8_t a1[3] = { 0, 0x03, 0x84 };            // 900 ddeg = 90.0°
        uint8_t p[5];
        arm_host_tx_reset();
        TEST_CHECK(arm_host_cmd(p, arm_host_pack(p, 0x21, a1, 3)));
        TEST_CHECK(arm_host_last_ack() == 1);
        TEST_CHECK_NEAR(90.0f, fake_servo_cmd_deg(0), 1e-3);
        const uint8_t a2[3] = { 0, 0x09, 0x06 };            // 2310 ddeg = 231.0° > 软上限 230°
        arm_host_tx_reset();
        TEST_CHECK(arm_host_cmd(p, arm_host_pack(p, 0x21, a2, 3)));
        TEST_CHECK(arm_host_last_ack() == 0);
        TEST_CHECK_NEAR(90.0f, fake_servo_cmd_deg(0), 1e-3);   // 未被改动
    }

    return arm_host_finish("test_arm_units", g_fail);
}