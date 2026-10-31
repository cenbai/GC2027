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
        // 转臂与伸缩并行（都在 2.00mm 安全带上）：只等升降收拢，不再等伸缩
        { CHAIN_STEP_ROTATE, 0,                 ring.pose.rotate_cmd_deg,    0.0f,
          CHAIN_DEV_LIFT, 0, ARM_SETTLE_CONTACT },
        { CHAIN_STEP_LIFT,   0,                 0.0f,                        ring.pose.lower_mm + ARM_CHAIN_PLACE_EXTRA_MM,
          CHAIN_DEV_EXT | CHAIN_DEV_ROT, 0, ARM_SETTLE_CONTACT },
        { CHAIN_STEP_SERVO,  ARM_SERVO_GRIPPER, SERVO_GRIPPER_OPEN_DEG,      0.0f,
          CHAIN_DEV_LIFT, 0, ARM_SETTLE_CONTACT },
        // 抬离高度 = min(放料深−50mm, 转臂安全高度 45.00mm)：level=0 取 45.00（下一件第一步
        // 本来就是 45.00，不再停在 94.7 多耗一次停启）。
        { CHAIN_STEP_LIFT,   0,                 0.0f,                        (float)ARM_LIFT_TURNTABLE_SAFE_PULSES / ARM_LIFT_COUNTS_PER_MM,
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
    // 末步停在转臂安全高度 45.00（放回后爪里没料，不再回顶端 2.00 兜避让）。
    TEST_CHECK_NEAR((float)ARM_LIFT_TURNTABLE_SAFE_PULSES / ARM_LIFT_COUNTS_PER_MM,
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
// 环线参考角（环3→环1 的臂系方位，与环2−环3 同向）：由本测试的环几何算出并交给
// getring 当"环3 入口种子"的方向——真实系统给的是站点标定常量。
static float g_chain_line_ref_deg = -91.325f;

// bearing_offset_deg：整列环绕原点转一个角，用来把"环2 在观测构型下的偏心"摆进
// 特定像素窗口（残余窗口回归用）。
static void place_ring_chain(float bearing_offset_deg) {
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
    const float off = bearing_offset_deg;
    g_chain_line_ref_deg = atan2f(p1y - p3y, p1x - p3x) / rad + off;
    fake_cam_clear();
    fake_cam_add_ring(R3, B3 + off, 3);
    fake_cam_add_ring(R2, B2 + off, 2);
    fake_cam_add_ring(R1, B1 + off, 1);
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
    place_ring_chain(0.0f);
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
    TEST_CHECK(arm_station_rings_establish(g_chain_line_ref_deg));
    TEST_CHECK(getring_ring_count() == 3);
    fake_cmd_log_reset();       // 只统计链式动作自身的命令
    bool caught = false;
    // param 0x80 = 末件动作内收臂（本批之后要离开本站）；低 2 位码垛层 = 0。
    const uint8_t cmd[4] = { 0xFE, 0x20, 7, 0x80 };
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
    // 位置模式命令数：升降名义 17 + 伸缩 7 = 24，但"抬离已到 45.00"让件2/件3 的第一步与
    // 收臂尾步的第一条（都是 45.00）落进死区，各少一条 ⇒ 21。
    TEST_CHECK(n_pos == 21);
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

// 回取链末步的抬离高度：全部槽都停在转臂安全高度 45.00mm（放回后爪里没料、也没有横向
// 横移，不需要再回顶端兜避让；下一件第一步本来就是 45.00）。
static void check_pickback_end_height(void) {
    arm_ring_pose_result_t ring = {};
    ring.pose.lower_mm = 144.81f;
    ring.pose.retract_mm = 44.09f;
    ring.pose.rotate_cmd_deg = 131.0f;
    ring.pose_valid = true;
    ring.verified = true;
    const float safe_mm = (float)ARM_LIFT_TURNTABLE_SAFE_PULSES / ARM_LIFT_COUNTS_PER_MM;
    for (uint8_t slot = 1; slot <= ARM_TRAY_SLOT_COUNT; ++slot) {
        chain_step_t st[CHAIN_MAX_STEPS] = {};
        const uint8_t n = build_pickback_steps(slot, &ring, false, st);
        TEST_CHECK(n == 13);
        TEST_CHECK_NEAR((double)safe_mm, (double)st[n - 1].pos_mm, 1e-3);
    }
}

// 同一个环表、同一序列，但 param bit7=0：本批之后紧跟同站回取 ⇒ 不收臂。
// 断言末件不再走收臂尾步（升降命令 15 条），并停在放料后的抬离高度而非收拢位。
static void run_chain_no_stow(void) {
    fake_cmd_log_reset();
    arm_host_tx_reset();
    g_budget_us = host_us + 120000000ULL;
    g_budget_hit = false;
    host_on_tick = host_tick_with_budget;
    host_vtask_limit = 300000;
    bool caught = false;
    const uint8_t cmd[4] = { 0xFE, 0x20, 7, 0 };
    try { TEST_CHECK(arm_host_cmd(cmd, sizeof(cmd))); }
    catch (HostStopTask &) { caught = true; }
    host_vtask_limit = -1;
    host_on_tick = arm_host_control_step;
    TEST_CHECK(!caught);
    TEST_CHECK(!g_budget_hit);
    TEST_CHECK(arm_host_last_ack() == 1);
    uint8_t f[HOST_REPORT_BYTES];
    TEST_CHECK(arm_host_find_frame(0x29, f));
    TEST_CHECK(f[4] == 7);
    TEST_CHECK(f[5] == 0);
    int n_pos = 0;
    const int ln = fake_cmd_log_count();
    const fake_cmd_record_t *log = fake_cmd_log();
    for (int i = 0; i < ln; ++i) {
        if (log[i].kind == 1) ++n_pos;
    }
    // 升降 15 步 + 伸缩 6 步 = 21 条位置命令，但"抬离已到 45.00"后下一件第一步的 45.00
    // 落在死区、不再下发，所以少 2 条（件2/件3 各一条）。
    TEST_CHECK(n_pos == 19);
    // 收尾停在转臂安全高度 45.00（不是收拢位 9.05，也不是放料后的 94.7 中间停点）。
    TEST_CHECK_NEAR((double)ARM_LIFT_TURNTABLE_SAFE_PULSES,
                    (double)fake_axis_target_counts(FAKE_ZDT_ADDR_LIFT),
                    (double)ARM_SERVO_DEAD_COUNTS + 400.0);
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

// ── ④ 残余窗口回归：RANGE 不得与粗修互相推诿 ───────────────────────────
// 环2 在 0x16 观测构型下的偏心 u = kψ·(180° − B2)（kψ≈6.04px/°@w=192）。整列环多转
// 4.0°~5.6° ⇒ u≈35/30/25px，正好落在旧"下降折回门 22px"与"粗修退出带≈37.6px"之间：
// 旧逻辑在这里 RANGE 说"偏太多回粗修"、粗修说"已在带内"，两边都不发命令（主机曾 2944
// 次交替、117s 不收敛）。现在折回判据与粗修退出带是同一个几何函数（画内余量），
// 折回必然让粗修判"需要动"，必须能在预算内走完。
static int run_station_offset_regression(void) {
    const float offs[3] = { 4.0f, 4.8f, 5.6f };
    int fails = 0;
    for (unsigned i = 0; i < 3; ++i) {
        place_ring_chain(offs[i]);
        // 到站事务在 0x16 之后调用：先摆到观测位姿（与真实到站流程同序）。
        TEST_CHECK(arm_move_mm_pos(0, (float)ALIGN_OBS_LOWER_MM, 0));
        TEST_CHECK(arm_move_mm_pos(1, (float)ALIGN_OBS_RETRACT_MM, 0));
        TEST_CHECK(arm_servo_set_deg(0, (float)ALIGN_OBS_PSI_DEG));
        arm_wait_axes_idle();
        g_budget_us = host_us + 120000000ULL;
        g_budget_hit = false;
        host_on_tick = host_tick_with_budget;
        host_vtask_limit = 300000;
        const bool ok = arm_station_rings_establish(g_chain_line_ref_deg);
        host_vtask_limit = -1;
        host_on_tick = arm_host_control_step;
        const uint8_t n = getring_ring_count();
        if (!ok || g_budget_hit || n != 3) {
            std::fprintf(stderr,
                         "FAIL 残余窗口回归 off=%.1f°：establish=%d 环表=%u/3 budget_hit=%d\n",
                         (double)offs[i], (int)ok, (unsigned)n, (int)g_budget_hit);
            ++fails;
        }
    }
    return fails;
}

int main(void) {
    TEST_CHECK(arm_host_boot());
    check_step_table();
    check_pickback_end_height();
    check_chain_map();
    // 全流程任务环序：map{2,1,3} order{3,2,1}（端到端验证顺序真的进入步表）。
    {
        const uint8_t plan6[6] = { 2, 1, 3, 3, 2, 1 };
        uint8_t p8[8];
        arm_host_tx_reset();
        TEST_CHECK(arm_host_cmd(p8, arm_host_pack(p8, 0x3A, plan6, 6)));
        TEST_CHECK(arm_host_last_ack() == 1);
    }
    // 0x20 action=7 参数位：低 2 位=码垛层、bit7=收臂；其余位非法必须拒绝（ACK=0）。
    {
        const uint8_t bad[4] = { 0xFE, 0x20, 7, 0x04 };
        arm_host_tx_reset();
        arm_host_cmd(bad, sizeof(bad));
        TEST_CHECK(arm_host_last_ack() == 0);
    }
    TEST_CHECK(arm_host_calibrate());
    TEST_CHECK(ctrl_is_calibrated());
    run_chain_e2e();
    run_chain_no_stow();
    run_pickback_e2e();
    g_fail += run_station_offset_regression();
    return arm_host_finish("test_arm_chain", g_fail);
}