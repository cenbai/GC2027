// 主机回归（arm）4/6：链式取放（0x20 action=7）
//   ① 步表结构（白盒 #include task/chain.cpp）：13 步的步序/依赖掩码/落稳档位/参数来源；
//   ② 环→槽映射（协议 0x3A）合法性；
//   ③ 端到端：假电机 + 假相机（由真实位姿反算像素）跑完 3 环，断言 0x29 action=7 result=0
//      与最终位姿；命令流水按"5 次位置模式 LIFT ×3 环 / 3 次物料盘 / 9 次夹爪"核对。
// 白盒只为读 build_ring_steps（static）；端点用例全部走 arm_cmd_handle 协议入口。
#include "arm_test_host.h"

#include <cstdio>
#include <cmath>
#include <algorithm>

#include "chassis_config.h"
#include "manip/arm/arm_settle.h"
#include "manip/arm/task/task.h"
#include "manip/arm/getring/getring.h"

// 白盒：同 TU 编入 chain.cpp（run.py 的源列表已剔除 task/chain.cpp，避免重复符号）。
#include "../../src/manip/arm/task/chain.cpp"

static int g_fail = 0;

// ── ① 步表结构 ────────────────────────────────────────────────────────
static void check_step_table(void) {
    arm_ring_pose_result_t ring = {};
    ring.pose.lower_mm = 144.81f;
    ring.pose.retract_mm = 44.09f;
    ring.pose.rotate_cmd_deg = 131.0f;
    ring.pose_valid = true;
    ring.verified = true;

    chain_step_t st[CHAIN_MAX_STEPS] = {};
    const uint8_t n = build_ring_steps(3, &ring, 0, false, st);
    TEST_CHECK(n == 13);

    float pick_psi = 0.0f, pick_d = 0.0f;
    TEST_CHECK(task_pick_slot_params(3, &pick_psi, &pick_d));
    float tray_deg = 0.0f;
    TEST_CHECK(task_pick_slot_tray_deg(3, &tray_deg));

    // 步序：0 物料盘角 → 1 安全深度 → 2 取料角 → 3 取料读数 → 4 夹爪 50°
    //        → 5 抓取深 → 6 闭爪 → 7 收拢 2mm → 8 环读数 → 9 环角 → 10 环深
    //        → 11 张爪 → 12 抬离。
    const struct { uint8_t type; uint8_t servo; float angle; float mm; uint8_t deps; uint16_t settle_ms; uint8_t settle; } want[13] = {
        { CHAIN_STEP_SERVO,  ARM_SERVO_TRAY,    tray_deg,                    0.0f,
          0, 0, ARM_SETTLE_CONTACT },
        { CHAIN_STEP_LIFT,   0,                 0.0f,                        (float)ARM_LIFT_TURNTABLE_SAFE_PULSES / ARM_LIFT_COUNTS_PER_MM,
          CHAIN_DEV_ROT, 0, ARM_SETTLE_TRANSIT },
        { CHAIN_STEP_ROTATE, 0,                 pick_psi,                    0.0f,
          CHAIN_DEV_LIFT, 0, ARM_SETTLE_CONTACT },
        { CHAIN_STEP_EXTEND, 0,                 0.0f,                        pick_d,
          CHAIN_DEV_ROT | CHAIN_DEV_TRAY, 0, ARM_SETTLE_CONTACT },
        { CHAIN_STEP_SERVO,  ARM_SERVO_GRIPPER, ARM_CHAIN_GRIPPER_APPROACH_DEG, 0.0f,
          CHAIN_DEV_EXT, 0, ARM_SETTLE_CONTACT },
        { CHAIN_STEP_LIFT,   0,                 0.0f,                        (float)ARM_LIFT_PICK_PULSES / ARM_LIFT_COUNTS_PER_MM,
          CHAIN_DEV_EXT | CHAIN_DEV_GRIP, 0, ARM_SETTLE_CONTACT },
        { CHAIN_STEP_SERVO,  ARM_SERVO_GRIPPER, SERVO_GRIPPER_CLOSE_DEG,     0.0f,
          CHAIN_DEV_LIFT, 0, ARM_SETTLE_CONTACT },
        { CHAIN_STEP_LIFT,   0,                 0.0f,                        (float)ARM_LIFT_CARRY_PULSES / ARM_LIFT_COUNTS_PER_MM,
          CHAIN_DEV_GRIP, ARM_CHAIN_GRIP_SETTLE_MS, ARM_SETTLE_TRANSIT },
        { CHAIN_STEP_EXTEND, 0,                 0.0f,                        ring.pose.retract_mm,
          CHAIN_DEV_LIFT, 0, ARM_SETTLE_CONTACT },
        { CHAIN_STEP_ROTATE, 0,                 ring.pose.rotate_cmd_deg,    0.0f,
          CHAIN_DEV_LIFT | CHAIN_DEV_EXT, 0, ARM_SETTLE_CONTACT },
        { CHAIN_STEP_LIFT,   0,                 0.0f,                        ring.pose.lower_mm + ARM_CHAIN_PLACE_EXTRA_MM,
          CHAIN_DEV_EXT | CHAIN_DEV_ROT, 0, ARM_SETTLE_CONTACT },
        { CHAIN_STEP_SERVO,  ARM_SERVO_GRIPPER, SERVO_GRIPPER_OPEN_DEG,      0.0f,
          CHAIN_DEV_LIFT, 0, ARM_SETTLE_CONTACT },
        { CHAIN_STEP_LIFT,   0,                 0.0f,                        ring.pose.lower_mm - ARM_CHAIN_LIFT_AFTER_PLACE_MM,
          CHAIN_DEV_GRIP | CHAIN_DEV_ROT, ARM_CHAIN_GRIP_SETTLE_MS, ARM_SETTLE_TRANSIT },
    };
    for (uint8_t i = 0; i < 13; ++i) {
        TEST_CHECK(st[i].type == want[i].type);
        TEST_CHECK(st[i].servo == want[i].servo);
        TEST_CHECK_NEAR(want[i].angle, st[i].angle_deg, 1e-4);
        TEST_CHECK_NEAR(want[i].mm, st[i].pos_mm, 1e-3);
        TEST_CHECK(st[i].extra_deps == want[i].deps);
        TEST_CHECK(st[i].settle_ms == want[i].settle_ms);
        TEST_CHECK(st[i].settle == want[i].settle);
    }
    // 参数来源单一：三槽只差"取料角/取料读数"，其余步一致；槽号越界返回 0。
    for (uint8_t slot = 1; slot <= 3; ++slot) {
        chain_step_t ss[CHAIN_MAX_STEPS] = {};
        TEST_CHECK(build_ring_steps(slot, &ring, 0, false, ss) == 13);
        float r = 0.0f, d = 0.0f;
        TEST_CHECK(task_pick_slot_params(slot, &r, &d));
        TEST_CHECK_NEAR(r, ss[2].angle_deg, 1e-4);
        TEST_CHECK_NEAR(d, ss[3].pos_mm, 1e-3);
    }
    chain_step_t bad[CHAIN_MAX_STEPS] = {};
    TEST_CHECK(build_ring_steps(0, &ring, 0, false, bad) == 0);
    TEST_CHECK(build_ring_steps(4, &ring, 0, false, bad) == 0);

    // 第二层：释放点按命题物料标称总高 76mm 上移（lower_mm 减小）。
    chain_step_t stack[CHAIN_MAX_STEPS] = {};
    TEST_CHECK(build_ring_steps(3, &ring, 1, false, stack) == 13);
    const float stack_lower = ring.pose.lower_mm + ARM_CHAIN_PLACE_EXTRA_MM -
                              ARM_MATERIAL_HEIGHT_MM;
    TEST_CHECK_NEAR(stack_lower, stack[10].pos_mm, 1e-3);
    TEST_CHECK_NEAR(stack_lower - ARM_CHAIN_LIFT_AFTER_PLACE_MM, stack[12].pos_mm, 1e-3);

    // 环→槽回取链：安全抬升→环位夹取→安全抬升→槽位放回。
    chain_step_t back[CHAIN_MAX_STEPS] = {};
    TEST_CHECK(build_pickback_steps(3, &ring, false, back) == 13);
    TEST_CHECK(back[0].type == CHAIN_STEP_LIFT);
    TEST_CHECK(back[4].type == CHAIN_STEP_LIFT);
    TEST_CHECK_NEAR(ring.pose.lower_mm, back[4].pos_mm, 1e-3);
    TEST_CHECK(back[12].type == CHAIN_STEP_LIFT);
    TEST_CHECK_NEAR((float)ARM_LIFT_CARRY_PULSES / ARM_LIFT_COUNTS_PER_MM,
                    back[12].pos_mm, 1e-3);
    // 批次最后一件：13步后追加收臂尾步（伸回/转回/升顶）。
    chain_step_t final_steps[CHAIN_MAX_STEPS] = {};
    TEST_CHECK(build_ring_steps(3, &ring, 0, true, final_steps) == 17);
    TEST_CHECK(final_steps[13].type == CHAIN_STEP_LIFT);
    TEST_CHECK(final_steps[14].type == CHAIN_STEP_EXTEND);
    TEST_CHECK(final_steps[15].type == CHAIN_STEP_ROTATE);
    TEST_CHECK(final_steps[16].type == CHAIN_STEP_LIFT);
    TEST_CHECK_NEAR((float)ARM_LIFT_STOW_PULSES / ARM_LIFT_COUNTS_PER_MM,
                    final_steps[16].pos_mm, 1e-3);
}

// ── ② 环→槽映射（0x3A）──────────────────────────────────────────────
static void check_chain_map(void) {
    uint8_t args[3] = { 2, 1, 3 };
    uint8_t p[5];
    arm_host_tx_reset();
    TEST_CHECK(arm_host_cmd(p, arm_host_pack(p, 0x3A, args, 3)));
    TEST_CHECK(arm_host_last_ack() == 1);
    uint8_t map[3] = {};
    TEST_CHECK(chain_get_map(map));
    TEST_CHECK(map[0] == 2 && map[1] == 1 && map[2] == 3);
    // 非法映射（重复）拒绝且不改变现有值
    const uint8_t dup[3] = { 1, 1, 2 };
    arm_host_tx_reset();
    TEST_CHECK(arm_host_cmd(p, arm_host_pack(p, 0x3A, dup, 3)));
    TEST_CHECK(arm_host_last_ack() == 0);
    TEST_CHECK(chain_get_map(map) && map[0] == 2 && map[1] == 1 && map[2] == 3);
    // 恢复默认排列 1/2/3
    const uint8_t def[3] = { 1, 2, 3 };
    arm_host_tx_reset();
    arm_host_cmd(p, arm_host_pack(p, 0x3A, def, 3));
    TEST_CHECK(chain_get_map(map) && map[0] == 1 && map[1] == 2 && map[2] == 3);
    // 6B：映射+任务环序原子下发；非排列环序必须拒绝且不改映射。
    const uint8_t plan6[6] = { 2, 1, 3, 3, 2, 1 };
    uint8_t p8[8];
    arm_host_tx_reset();
    TEST_CHECK(arm_host_cmd(p8, arm_host_pack(p8, 0x3A, plan6, 6)));
    TEST_CHECK(arm_host_last_ack() == 1);
    TEST_CHECK(chain_get_map(map) && map[0] == 2 && map[1] == 1 && map[2] == 3);
    const uint8_t bad6[6] = { 2, 1, 3, 3, 3, 1 };
    arm_host_tx_reset();
    arm_host_cmd(p8, arm_host_pack(p8, 0x3A, bad6, 6));
    TEST_CHECK(arm_host_last_ack() == 0);
    TEST_CHECK(chain_get_map(map) && map[0] == 2 && map[1] == 1 && map[2] == 3);
    const uint8_t def6[6] = { 1, 2, 3, 3, 2, 1 };
    arm_host_tx_reset();
    arm_host_cmd(p8, arm_host_pack(p8, 0x3A, def6, 6));
    TEST_CHECK(arm_host_last_ack() == 1);
    // 0x3F 原料 palette：正常三色接受，重复/越界拒绝。
    const uint8_t pal[3] = { 1, 5, 6 };
    uint8_t p5[5];
    arm_host_tx_reset();
    arm_host_cmd(p5, arm_host_pack(p5, 0x3F, pal, 3));
    TEST_CHECK(arm_host_last_ack() == 1);
    const uint8_t badpal[3] = { 1, 1, 6 };
    arm_host_tx_reset();
    arm_host_cmd(p5, arm_host_pack(p5, 0x3F, badpal, 3));
    TEST_CHECK(arm_host_last_ack() == 0);
}

// ── ③ 端到端：3 环链式取放 ────────────────────────────────────────────
// 环列：三环共线等距 150mm，环3=R237.4/ψ131°；环2 由"距环3 150mm、R=186.2"定方位；
// 环1 = 2·P2 − P3（与 getring 的几何递推同一口径）。
static void place_ring_chain(void) {
    const float R3 = 237.4f, B3 = 131.0f;
    const float R2 = 186.2f;
    const float G = ARM_RING_PITCH_MM;
    const float cos_db = (R3 * R3 + R2 * R2 - G * G) / (2.0f * R3 * R2);
    const float db = acosf(std::max(-1.0f, std::min(1.0f, cos_db)));
    const float B2 = B3 + db * 180.0f / (float)M_PI;
    const float rad = (float)M_PI / 180.0f;
    const float p3x = R3 * cosf(B3 * rad), p3y = R3 * sinf(B3 * rad);
    const float p2x = R2 * cosf(B2 * rad), p2y = R2 * sinf(B2 * rad);
    const float p1x = 2.0f * p2x - p3x, p1y = 2.0f * p2y - p3y;
    const float R1 = sqrtf(p1x * p1x + p1y * p1y);
    // 方位角必须归一化到 [0,360)：转臂命令角/环方位角同口径（getring 的 norm_psi_deg 同理），
    // 否则 atan2 的负角会让"环"落到视野外（k·360px）。
    float B1 = atan2f(p1y, p1x) / rad;
    while (B1 < 0.0f) B1 += 360.0f;
    while (B1 >= 360.0f) B1 -= 360.0f;
    fake_cam_clear();
    fake_cam_add_ring(R3, B3, 3);
    fake_cam_add_ring(R2, B2, 2);
    fake_cam_add_ring(R1, B1, 1);
}

// 测试侧上界（规范禁止固件超时兜底，回归必须自己设预算）：
// host_on_tick 每拍查虚拟时钟，超预算就 arm_request_stop()，让阻塞动作以冻结收尾；
// host_vtask_limit 只作最后兜底，防止"STOP 也没被响应"时把回归挂死。
static uint64_t g_budget_us = 0;
static bool g_budget_hit = false;

static void host_tick_with_budget(void) {
    arm_host_control_step();
    if (g_budget_us != 0 && host_us > g_budget_us) {
        g_budget_hit = true;
        arm_request_stop();
    }
}

static int run_chain_e2e(void) {
    place_ring_chain();
    fake_cam_set_trace(true);
    fake_cmd_log_reset();
    arm_host_tx_reset();
    // 预算 120s 虚拟时间：真实链式约 45s；超出说明闭环没收敛，按失败处理而不是挂死。
    g_budget_us = host_us + 120000000ULL;
    g_budget_hit = false;
    host_on_tick = host_tick_with_budget;
    host_vtask_limit = 300000;   // 兜底：预算内 STOP 未被响应时也不挂死
    // 到站事务：0x16 之后臂已在观测位姿；这里先摆到该位姿，再建立本站三环位姿
    // （环2 精定位 → 环3 精定位 → 环1 递推）。链式动作只消费环表，不再自己定位。
    TEST_CHECK(arm_move_mm_pos(0, (float)ALIGN_OBS_LOWER_MM, 0));
    TEST_CHECK(arm_move_mm_pos(1, (float)ALIGN_OBS_RETRACT_MM, 0));
    TEST_CHECK(arm_servo_set_deg(0, (float)ALIGN_OBS_PSI_DEG));
    arm_wait_axes_idle();
    TEST_CHECK(arm_station_rings_establish((float)STATION_HEADING_REF_PSI_DEG));
    TEST_CHECK(getring_ring_count() == 3);
    fake_cmd_log_reset();       // 只统计链式动作自身的命令
    bool caught = false;
    const uint8_t cmd[4] = { 0xFE, 0x20, 7, 0 };
    try {
        TEST_CHECK(arm_host_cmd(cmd, sizeof(cmd)));
    } catch (HostStopTask &) {
        caught = true;
    }
    host_vtask_limit = -1;
    host_on_tick = arm_host_control_step;
    fake_cam_set_trace(false);
    if (g_budget_hit) {
        std::fprintf(stderr, "FAIL 链式取放在 120s 虚拟预算内未完成（已置 STOP 冻结）\n");
        ++g_fail;
        return 1;
    }
    if (caught) {
        std::fprintf(stderr, "FAIL 链式取放超过 180s 虚拟时间（未收敛）\n");
        // 打印固件日志尾部（LOG=Serial），用于定位卡在哪一步。
        const std::string &lg = Serial.log;
        const size_t n = lg.size() > 6000 ? 6000 : lg.size();
        std::fprintf(stderr, "--- Serial.log tail ---\n%s\n", lg.substr(lg.size() - n).c_str());
        ++g_fail;
        return 1;
    }
    TEST_CHECK(arm_host_last_ack() == 1);
    uint8_t f[HOST_REPORT_BYTES];
    TEST_CHECK(arm_host_find_frame(0x29, f));
    TEST_CHECK(f[4] == 7);          // action = CHAIN_PICK
    TEST_CHECK(f[5] == 0);          // result = OK
    TEST_CHECK(!arm_is_busy());

    // 命令流水结构：每环 13 步 ⇒ 15 次位置模式 LIFT、3 次物料盘角、9 次夹爪角。
    int n_pos = 0, n_tray = 0, n_grip = 0, n_rot = 0;
    const int ln = fake_cmd_log_count();
    const fake_cmd_record_t *log = fake_cmd_log();
    float grip_seq[9] = {0};
    int gi = 0;
    for (int i = 0; i < ln; ++i) {
        if (log[i].kind == 1) ++n_pos;
        if (log[i].kind == 2) {
            if (log[i].id == (uint8_t)ARM_SERVO_TRAY) ++n_tray;
            if (log[i].id == (uint8_t)ARM_SERVO_GRIPPER) {
                if (gi < 9) grip_seq[gi] = log[i].value;
                ++gi; ++n_grip;
            }
            if (log[i].id == (uint8_t)ARM_SERVO_ROTATE) ++n_rot;
        }
    }
    TEST_CHECK(n_pos == 17);  // 3×13步 + 最后一件动作内先抬安全高再收臂
    TEST_CHECK(n_tray == 3);
    TEST_CHECK(n_grip == 9);
    // 任务环序/映射确实决定取料槽顺序：order 3,2,1 + map{2,1,3} ⇒ 槽3,1,2。
    float tray_seq[3] = {0};
    int ti = 0;
    for (int i = 0; i < ln; ++i) {
        if (log[i].kind == 2 && log[i].id == (uint8_t)ARM_SERVO_TRAY && ti < 3)
            tray_seq[ti++] = log[i].value;
    }
    const uint8_t want_slots[3] = { 3, 1, 2 };
    for (int i = 0; i < 3; ++i) {
        float want_tray = 0.0f;
        TEST_CHECK(task_pick_slot_tray_deg(want_slots[i], &want_tray));
        TEST_CHECK_NEAR(want_tray, tray_seq[i], 1e-4);
    }
    // 每环夹爪时序：50°（伸入前收窄）→ 10°（闭爪）→ 90°（张开放料）
    for (int ring = 0; ring < 3; ++ring) {
        const int b = ring * 3;
        if (b + 2 < gi) {
            TEST_CHECK_NEAR(ARM_CHAIN_GRIPPER_APPROACH_DEG, grip_seq[b], 1e-4);
            TEST_CHECK_NEAR(SERVO_GRIPPER_CLOSE_DEG, grip_seq[b + 1], 1e-4);
            TEST_CHECK_NEAR(SERVO_GRIPPER_OPEN_DEG, grip_seq[b + 2], 1e-4);
        }
    }
    TEST_CHECK(n_rot >= 6);                       // 每环两次转臂（取料角 + 环角），另有对中命令
    // 最终位姿：批次最后一件动作内收臂到升降收拢位。
    const int32_t stow_counts = ARM_LIFT_STOW_PULSES;
    TEST_CHECK_NEAR((double)stow_counts, (double)fake_axis_target_counts(FAKE_ZDT_ADDR_LIFT),
                    (double)ARM_SERVO_DEAD_COUNTS + 200.0);
    TEST_CHECK_NEAR((double)stow_counts, (double)fake_axis_counts(FAKE_ZDT_ADDR_LIFT),
                    (double)ARM_SERVO_DEAD_COUNTS + 200.0);
    return 0;
}

static void run_pickback_e2e(void) {
    fake_cam_set_trace(true);
    fake_cmd_log_reset();
    arm_host_tx_reset();
    g_budget_us = host_us + 120000000ULL;
    g_budget_hit = false;
    host_on_tick = host_tick_with_budget;
    host_vtask_limit = 300000;
    bool caught = false;
    const uint8_t cmd[4] = { 0xFE, 0x20, 11, 0 };
    try { TEST_CHECK(arm_host_cmd(cmd, sizeof(cmd))); }
    catch (HostStopTask &) { caught = true; }
    host_vtask_limit = -1;
    host_on_tick = arm_host_control_step;
    fake_cam_set_trace(false);
    TEST_CHECK(!caught);
    TEST_CHECK(!g_budget_hit);
    TEST_CHECK(arm_host_last_ack() == 1);
    uint8_t f[HOST_REPORT_BYTES];
    TEST_CHECK(arm_host_find_frame(0x29, f));
    TEST_CHECK(f[4] == 11);         // action = CHAIN_PICKBACK
    TEST_CHECK(f[5] == 0);
    TEST_CHECK(!arm_is_busy());
}

int main(void) {
    TEST_CHECK(arm_host_boot());
    check_step_table();
    check_chain_map();
    // 全流程任务环序：map{2,1,3} order{3,2,1}（端到端验证顺序真的进入步表）。
    {
        const uint8_t plan6[6] = { 2, 1, 3, 3, 2, 1 };
        uint8_t p8[8];
        arm_host_tx_reset();
        TEST_CHECK(arm_host_cmd(p8, arm_host_pack(p8, 0x3A, plan6, 6)));
        TEST_CHECK(arm_host_last_ack() == 1);
    }
    TEST_CHECK(arm_host_calibrate());
    TEST_CHECK(ctrl_is_calibrated());
    run_chain_e2e();
    run_pickback_e2e();
    return arm_host_finish("test_arm_chain", g_fail);
}