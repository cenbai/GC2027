// 主机回归（arm）3/6：轴速度闭环 / 位置模式 / 准入拒绝（真实 device_axis + device）
// 驱动：0x26 ARM_MOVE_MM（速度闭环）、0x3C ARM_MOVE_MM_POS（位置模式）、0x21 舵机。
// 含"闭环入口新鲜度契约"：空闲 ≥300ms 后从 begin / begin_pos / velocity 三个入口进入闭环，
// 首拍不得以"位置回读失联"异常收尾（实机回归：链式第 2 环对中随机失败）。
// 断言物理语义：落点残差进死区、零速保持拍数、软限位/ψ-guard/未校准拒绝且机构不动。
#include "arm_test_host.h"
#include "chassis_config.h"

#include <cstdio>
#include <cmath>

static int g_fail = 0;

// 速度模式的设计到位界（device_axis 的 v==0 分支）：
// 规划段在 aerr ≤ DEAD_COUNTS + STOP_MARGIN_C2 时给零速（提前量＝减速滑行余量），
// 零速保持只判"位置不再变化"，不再要求残差回到 DEAD_COUNTS 以内。
// ⇒ 允许残差 = (DEAD_COUNTS + STOP_MARGIN_C2) / counts_per_mm（LIFT 0.64mm / EXT 2.0mm）。
static double speed_residual_bound_mm(double counts_per_mm) {
    return (double)(ARM_SERVO_DEAD_COUNTS + ARM_SERVO_STOP_MARGIN_C2) / counts_per_mm;
}

static bool issue_move_mm(uint8_t dir, uint16_t mm) {
    uint8_t args[3] = { dir, (uint8_t)(mm >> 8), (uint8_t)mm };
    uint8_t p[5];
    const uint8_t n = arm_host_pack(p, 0x26, args, 3);
    arm_host_tx_reset();
    return arm_host_cmd(p, n) && arm_host_last_ack() == 1;
}

static bool issue_move_mm_pos(uint8_t axis, uint16_t mm_x10, uint16_t rpm) {
    uint8_t args[5] = { axis, (uint8_t)(mm_x10 >> 8), (uint8_t)mm_x10,
                        (uint8_t)(rpm >> 8), (uint8_t)rpm };
    uint8_t p[7];
    const uint8_t n = arm_host_pack(p, 0x3C, args, 5);
    arm_host_tx_reset();
    return arm_host_cmd(p, n) && arm_host_last_ack() == 1;
}

static bool issue_servo(uint8_t id, int16_t ddeg) {
    uint8_t args[3] = { id, (uint8_t)((uint16_t)ddeg >> 8), (uint8_t)ddeg };
    uint8_t p[5];
    const uint8_t n = arm_host_pack(p, 0x21, args, 3);
    arm_host_tx_reset();
    return arm_host_cmd(p, n) && arm_host_last_ack() == 1;
}

static bool wait_axis_idle(uint8_t axis, uint32_t max_ms = 60000) {
    return arm_host_pump_until([axis] { return !ctrl_axis_busy(axis); }, max_ms);
}

static bool wait_all_idle(uint32_t max_ms = 60000) {
    return arm_host_pump_until([] { return !ctrl_is_busy(); }, max_ms);
}

// 把时序摆到"从空闲进入闭环"的真实边界：轴空闲 ≥300ms（空闲期位置回读只有
// ARM_POLL_MS=200ms 一次），并让距上一次巡检回读的间隔接近一个巡检周期。
// 位置回读应答是异步到达的（假层按命令后 1ms 派发），所以闭环首拍看到的是旧反馈时刻。
// 注：ARM_SERVO_FB_TIMEOUT_MS 现在大于巡检周期（见 config/manip.h 阈值依据），
// 空闲期天然不可能把反馈龄做到超阈值；这里保留发射"足够旧"的边界条件即可。
static void idle_to_stale_feedback(void) {
    const uint32_t t0 = (uint32_t)(host_us / 1000u);
    arm_host_pump_until([t0] { return (uint32_t)(host_us / 1000u) >= t0 + 320u; }, 5000);
    const uint32_t c0 = fake_axis_read_frames(FAKE_ZDT_ADDR_LIFT);
    arm_host_pump_until([c0] { return fake_axis_read_frames(FAKE_ZDT_ADDR_LIFT) > c0; }, 5000);
    const uint32_t poll_ms = fake_axis_last_read_ms(FAKE_ZDT_ADDR_LIFT);
    // 把回读"做旧"到超过失联阈值：阈值本身是参数，测试跟着宏走，不写死 150ms。
    arm_host_pump_until([poll_ms] {
        return (uint32_t)(host_us / 1000u) >= poll_ms + (uint32_t)ARM_POLL_MS * 3u / 4u;
    }, 5000);
    TEST_CHECK((uint32_t)(host_us / 1000u) - fake_axis_last_read_ms(FAKE_ZDT_ADDR_LIFT) >
               (uint32_t)ARM_POLL_MS / 2u);
}

int main(void) {
    TEST_CHECK(arm_host_boot());

    // ── 1) 未校准拒绝：任何运动/转臂命令都不得下发（零点不可信 ⇒ 限位判据失效）──
    {
        TEST_CHECK(!ctrl_is_calibrated());
        const int32_t z_before = fake_axis_counts(FAKE_ZDT_ADDR_LIFT);
        const uint32_t pos_frames = fake_axis_pos_cmd_frames(FAKE_ZDT_ADDR_LIFT);
        TEST_CHECK(!issue_move_mm(1, 10));
        TEST_CHECK(!issue_servo(0, 900));                   // 转臂第一个信号必须是校准回 0
        TEST_CHECK(fake_axis_counts(FAKE_ZDT_ADDR_LIFT) == z_before);
        TEST_CHECK(fake_axis_pos_cmd_frames(FAKE_ZDT_ADDR_LIFT) == pos_frames);
        TEST_CHECK(!ctrl_is_calibrated());
    }

    // ── 2) 校准：0x25 同步阻塞；结果 0x30 双轴归零、转臂回 0；电流判据由假器件顶住给出 ──
    {
        arm_host_tx_reset();
        // 校准前先记录位置：成功校准后两轴零点即当前位置（假器件从 0 起步，顶住即置 0）。
        TEST_CHECK(arm_host_calibrate());
        uint8_t f[HOST_REPORT_BYTES];
        TEST_CHECK(arm_host_find_frame(0x30, f));
        TEST_CHECK((f[4] & 0x01) != 0);                     // bit0 已执行
        TEST_CHECK((f[4] & 0x02) != 0);                     // bit1 升降命中
        TEST_CHECK((f[4] & 0x08) != 0);                     // bit3 伸缩命中
        TEST_CHECK((f[4] & 0x10) != 0);                     // bit4 双轴已归零
        TEST_CHECK(ctrl_is_calibrated());
        TEST_CHECK(fake_axis_counts(FAKE_ZDT_ADDR_LIFT) == 0);
        TEST_CHECK(fake_axis_counts(FAKE_ZDT_ADDR_EXT) == 0);
        TEST_CHECK_NEAR(0.0f, ctrl_rotate_command_deg(), 1e-3);
    }

    // ── 3) 速度闭环到到位：残差进死区、零速保持拍数、到位后不再漂 ──
    // 0x26 是**阻塞**命令（启动→ACK→等待闭环收尾），所以返回时轴已停稳；
    // 到位判据只能看物理量：落点残差、位置静止时刻到命令返回之间的拍数。
    {
        TEST_CHECK(wait_axis_idle(0));
        const int32_t z0 = fake_axis_counts(FAKE_ZDT_ADDR_LIFT);
        const uint32_t zero_before = fake_axis_zero_speed_frames(FAKE_ZDT_ADDR_LIFT);
        TEST_CHECK(issue_move_mm(1, 20));                   // 降低 20mm（阻塞到收尾）
        const uint32_t t_return = (uint32_t)(host_us / 1000u);
        const int32_t z1 = fake_axis_counts(FAKE_ZDT_ADDR_LIFT);
        TEST_CHECK_NEAR(20.0, (double)(z1 - z0) / ARM_LIFT_COUNTS_PER_MM,
                        speed_residual_bound_mm(ARM_LIFT_COUNTS_PER_MM));
        TEST_CHECK(!ctrl_axis_failed(0));                   // 正常到位不是异常收尾
        TEST_CHECK(!ctrl_axis_busy(0));                     // 闭环已落回 false
        // 闭环收尾必须下发过零速帧（不是"没发停就报到位"）
        TEST_CHECK(fake_axis_zero_speed_frames(FAKE_ZDT_ADDR_LIFT) >= zero_before + 1);
        // 零速保持拍数：位置最后一次变化 → 命令返回，应等于 ARM_SERVO_HOLD_TICKS 拍。
        const uint32_t t_move = fake_axis_last_move_ms(FAKE_ZDT_ADDR_LIFT);
        const uint32_t hold_ms = (uint32_t)ARM_SERVO_HOLD_TICKS * (uint32_t)ARM_SERVO_TICK_MS;
        TEST_CHECK(t_return >= t_move);
        TEST_CHECK_NEAR((double)hold_ms, (double)(t_return - t_move),
                        (double)ARM_SERVO_TICK_MS + 3.0);
        // 到位后位置稳定（再推 100 拍不漂）
        const int32_t z_stable = fake_axis_counts(FAKE_ZDT_ADDR_LIFT);
        arm_host_pump_ms(100);
        TEST_CHECK(fake_axis_counts(FAKE_ZDT_ADDR_LIFT) == z_stable);
    }

    // ── 4) 软限位拒绝：越行程目标一律拒绝且不下发（不钳位）──
    {
        TEST_CHECK(wait_axis_idle(0));
        const int32_t z_before = fake_axis_counts(FAKE_ZDT_ADDR_LIFT);
        const uint32_t pos_frames = fake_axis_pos_cmd_frames(FAKE_ZDT_ADDR_LIFT);
        TEST_CHECK(!issue_move_mm(1, 300));                 // 300mm > 全行程 163mm
        TEST_CHECK(fake_axis_counts(FAKE_ZDT_ADDR_LIFT) == z_before);
        TEST_CHECK(fake_axis_pos_cmd_frames(FAKE_ZDT_ADDR_LIFT) == pos_frames);
        TEST_CHECK(!issue_move_mm(3, 200));                 // 伸缩 200mm > 144mm
        // 0x26 失败必须回 ACK=0（不是静默忽略）
        uint8_t args[3] = { 1, 1, 44 };                     // dir=1 降低 300mm 的高字节写法
        uint8_t p[5];
        arm_host_tx_reset();
        TEST_CHECK(arm_host_cmd(p, arm_host_pack(p, 0x26, args, 3)));
        TEST_CHECK(arm_host_last_ack() == 0);
    }

    // ── 5) ψ-guard 拒绝：转臂 <100° 时不得深降（>105mm），且不下发 ──
    {
        TEST_CHECK(wait_axis_idle(0));
        TEST_CHECK(issue_servo(0, 500));                    // 转臂 50°
        TEST_CHECK_NEAR(50.0f, ctrl_rotate_command_deg(), 1e-3);
        const int32_t z_before = fake_axis_counts(FAKE_ZDT_ADDR_LIFT);
        const uint32_t pos_frames = fake_axis_pos_cmd_frames(FAKE_ZDT_ADDR_LIFT);
        TEST_CHECK(!issue_move_mm(1, 150));                 // 150mm > ψ-guard 105mm
        TEST_CHECK(fake_axis_counts(FAKE_ZDT_ADDR_LIFT) == z_before);
        TEST_CHECK(fake_axis_pos_cmd_frames(FAKE_ZDT_ADDR_LIFT) == pos_frames);
        // 转臂过 100° 后同一目标放行（guard 只在角不足时生效）
        TEST_CHECK(issue_servo(0, 1350));                   // 135°
        TEST_CHECK(issue_move_mm(1, 110));                  // 相对：20mm → 130mm（> ψ-guard 105mm）
        TEST_CHECK_NEAR(130.0, arm_axis_mm(0), speed_residual_bound_mm(ARM_LIFT_COUNTS_PER_MM));
        TEST_CHECK(!ctrl_axis_failed(0));
        // 回到浅位，避免后续用例从深位起步
        TEST_CHECK(issue_move_mm(0, 100));
        TEST_CHECK(wait_axis_idle(0));
    }

    // ── 6) 位置模式（0xFD）到位：目标交给电机内部规划，本层等停 + 零速保持后报到位 ──
    {
        TEST_CHECK(wait_axis_idle(0));
        const uint32_t pos_frames = fake_axis_pos_cmd_frames(FAKE_ZDT_ADDR_LIFT);
        // 0x3C 是**绝对**位置（不是相对量）：目标 = 12.0mm 处的编码器计数。
        const int32_t target_counts = (int32_t)lroundf(12.0f * ARM_LIFT_COUNTS_PER_MM);
        TEST_CHECK(issue_move_mm_pos(0, 120, 150));          // axis0，12.0mm，150rpm
        TEST_CHECK(fake_axis_pos_cmd_frames(FAKE_ZDT_ADDR_LIFT) == pos_frames + 1);
        TEST_CHECK(fake_axis_last_pos_mode(FAKE_ZDT_ADDR_LIFT) == ZDT_POSITION_RELATIVE_CURRENT);
        TEST_CHECK(wait_axis_idle(0));
        TEST_CHECK_NEAR((double)target_counts, (double)fake_axis_target_counts(FAKE_ZDT_ADDR_LIFT),
                        20.48 / 2.0 + 1.0);
        TEST_CHECK_NEAR((double)target_counts, (double)fake_axis_counts(FAKE_ZDT_ADDR_LIFT),
                        ARM_SERVO_DEAD_COUNTS);
        // 位置模式同样要过停止 ACK：busy 落下后无 pending（可以接着下发）
        TEST_CHECK(issue_move_mm(0, 5));
        TEST_CHECK(wait_axis_idle(0));
    }

    // ── 7) 闭环入口新鲜度契约：从空闲进入闭环不得在首拍假报"位置回读失联" ──
    // 空闲期位置回读只有 ARM_POLL_MS=200ms 一次，而失联判据 = ARM_SERVO_FB_TIMEOUT_MS；
    // 速度模式 begin（0x26）/ 位置模式 begin_pos（0x3C）/ 连续速度 velocity 三个入口
    // 在启动时都必须重置反馈新鲜度基准，否则第一拍就以"位置回读失联"异常收尾
    // （实机表现：链式第 2 环对中随机失败，闭环 11ms 结束）。
    for (int entry = 0; entry < 3; ++entry) {
        TEST_CHECK(wait_all_idle());
        if (entry == 0) {
            // 速度模式：0x26 相对 mm，闭环从空闲启动
            idle_to_stale_feedback();
            const int32_t z0 = fake_axis_counts(FAKE_ZDT_ADDR_LIFT);
            TEST_CHECK(issue_move_mm(1, 20));
            TEST_CHECK(!ctrl_axis_failed(0));          // 不得异常收尾
            TEST_CHECK_NEAR(20.0, (double)(fake_axis_counts(FAKE_ZDT_ADDR_LIFT) - z0) /
                            ARM_LIFT_COUNTS_PER_MM, speed_residual_bound_mm(ARM_LIFT_COUNTS_PER_MM));
        } else if (entry == 1) {
            // 位置模式：0x3C 绝对 mm，闭环从空闲启动
            idle_to_stale_feedback();
            const float cur = arm_axis_mm(0);
            const float target_mm = (cur < 60.0f) ? cur + 5.0f : cur - 5.0f;
            const uint16_t mm_x10 = (uint16_t)lroundf(target_mm * 10.0f);
            TEST_CHECK(issue_move_mm_pos(0, mm_x10, 150));
            TEST_CHECK(!ctrl_axis_failed(0));
            TEST_CHECK_NEAR(target_mm, arm_axis_mm(0), speed_residual_bound_mm(ARM_LIFT_COUNTS_PER_MM));
        } else {
            // 连续速度（视觉闭环入口）：从空闲启动后必须保持，不得首拍失联收尾。
            idle_to_stale_feedback();
            const int32_t z0 = fake_axis_counts(FAKE_ZDT_ADDR_LIFT);
            TEST_CHECK(ctrl_lower_velocity(20.0f));
            arm_host_pump_ms(ARM_SERVO_TICK_MS + 2);   // 至少过一个闭环节拍
            TEST_CHECK(!ctrl_axis_failed(0));
            TEST_CHECK(ctrl_velocity_active(0));
            arm_host_pump_ms(2u * (uint32_t)ARM_SERVO_TICK_MS);
            TEST_CHECK((int32_t)(fake_axis_counts(FAKE_ZDT_ADDR_LIFT) - z0) > 1000);   // 真的动了
            // TTL 已删除：不再更新速度命令也保持（退出连续速度只能由调用方显式 release）。
            arm_host_pump_ms(3u * (uint32_t)ARM_SERVO_TICK_MS);
            TEST_CHECK(ctrl_velocity_active(0));
            TEST_CHECK(!ctrl_axis_failed(0));
            ctrl_release_lower_velocity();
            TEST_CHECK(wait_axis_idle(0));
            const int32_t z1 = fake_axis_counts(FAKE_ZDT_ADDR_LIFT);
            arm_host_pump_ms(100);
            TEST_CHECK(fake_axis_counts(FAKE_ZDT_ADDR_LIFT) == z1);   // release 后零速停住
        }
    }

    if (g_fail) {
        // 失败时把固件日志尾部打到 stderr：断言只说"哪条语义不成立"，定位还需要事件流。
        std::fprintf(stderr, "DBG queued=%u delivered=%u pending=%u reads=%u\n",
                     (unsigned)fake_events_queued(), (unsigned)fake_events_delivered(),
                     (unsigned)fake_events_pending(),
                     (unsigned)fake_axis_read_frames(FAKE_ZDT_ADDR_LIFT));
        const std::string &lg = Serial.log;
        const size_t n = lg.size() > 4000 ? 4000 : lg.size();
        std::fprintf(stderr, "--- Serial.log tail ---\n%s\n", lg.substr(lg.size() - n).c_str());
    }
    return arm_host_finish("test_arm_servo", g_fail);
}