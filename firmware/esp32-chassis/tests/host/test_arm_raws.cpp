#include "manip/arm/getRaws/getRaws.h"
#include <cmath>
#include <cstdio>
#include "arm_test_host.h"
#include "config/manip.h"
#include "manip/arm/task/task.h"

static int g_fail = 0;
#define CHECK(cond) do { if (!(cond)) { \
    std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); ++g_fail; \
} } while (0)

static void test_track_continuity(void) {
    arm_raw_track_t track;
    arm_raws_track_reset(&track);
    CHECK(!track.active);
    // 放行 = "窗口时间够" **且** "窗口内有足够独立样本"（防丢帧把转动的料误判成静止）
    CHECK(!arm_raws_track_update(&track, 100.0f, 100.0f, 0u));          // 锚点
    CHECK(!arm_raws_track_update(&track, 101.0f, 100.0f, 40u));
    CHECK(!arm_raws_track_update(&track, 101.0f, 100.0f, 80u));
    CHECK(!arm_raws_track_update(&track, 102.0f, 100.0f, 120u));
    CHECK(arm_raws_track_update(&track, 102.0f, 100.0f, ARM_RAW_STABLE_MS));  // 时间够 + 样本够
    // 只有时间够、中间没样本（模拟丢帧）⇒ 不放行
    arm_raws_track_reset(&track);
    CHECK(!arm_raws_track_update(&track, 200.0f, 100.0f, 1000u));
    CHECK(!arm_raws_track_update(&track, 200.0f, 100.0f, 1000u + ARM_RAW_STABLE_MS));
    // 单帧超带即判"仍在动"并重锚（刻意保留：它同时挡住"臂运动中的帧"进测量窗）
    CHECK(!arm_raws_track_update(&track, 216.0f, 100.0f, 1400u));
    CHECK(track.stable_since_ms == 1400u);
    CHECK(!arm_raws_track_update(&track, 216.0f, 100.0f, 1440u));
    CHECK(!arm_raws_track_update(&track, 216.0f, 100.0f, 1480u));
    CHECK(arm_raws_track_update(&track, 216.0f, 100.0f, 1400u + ARM_RAW_STABLE_MS));
    arm_raws_track_miss(&track);
    CHECK(!track.active);

    // 转盘匀速转动（每帧 5px @30fps ≈ 150px/s，10 秒/圈量级）不得判停稳：
    // 停稳判据是"窗口锚点起 ARM_RAW_STABLE_MS 内累计位移 ≤ 6px"，单帧位移只有 5px，
    // 按帧间位移判的旧实现会误判静止。6px/150ms = 40px/s 仍远低于转动的 130~260px/s。
    arm_raws_track_reset(&track);
    uint32_t t = 2000u;
    for (int i = 0; i < 20; ++i, t += 33u) {
        CHECK(!arm_raws_track_update(&track, 100.0f + 5.0f * (float)i, 100.0f, t));
    }
    // 停住后：最多再等一个窗口才放行（窗口锚点最后一次重算在停住前 ~66ms 内）
    const float stop_u = 100.0f + 5.0f * 19.0f;
    // 停住后：故意再跳 10px 把窗口锚点钉在 t，再连给样本，验"一个窗口 + 足够样本"才放行。
    CHECK(!arm_raws_track_update(&track, stop_u + 10.0f, 100.0f, t));
    CHECK(!arm_raws_track_update(&track, stop_u + 10.0f, 100.0f, t + 40u));
    CHECK(!arm_raws_track_update(&track, stop_u + 10.0f, 100.0f, t + 80u));
    CHECK(!arm_raws_track_update(&track, stop_u + 10.0f, 100.0f, t + 120u));
    CHECK(arm_raws_track_update(&track, stop_u + 10.0f, 100.0f, t + ARM_RAW_STABLE_MS));
}

static bool observe_pose(void) {
    if (!ctrl_rotate_to_deg(ARM_RAW_OBSERVE_PSI_DEG) ||
        !ctrl_retract_to_mm(ARM_RAW_OBSERVE_RETRACT_MM) ||
        !ctrl_lower_to_mm(ARM_RAW_OBSERVE_LOWER_MM)) return false;
    return arm_host_pump_until([] { return !ctrl_is_busy(); }, 15000);
}

// 指定物理命令是否与第 i 条在同一控制拍内下发（= 三轴协同步真并行，不是串行）。
// 窗口取 3 个控制拍（60ms）：三条命令在同一个 task_tick 里下发，但速度环的物理帧
// 由下一拍控制任务发出，日志落点最多差 1~2 拍；串行执行时相邻两轴的间隔是几百毫秒。
// 轴可能是速度命令（kind=0）也可能是位置模式（kind=1，0xFD）：断言只关心"这个轴会不会在
// 同一控制拍里被下发"，两种物理帧都算数（2026-11-01 起 task 步表改走位置模式）。
static bool same_tick_has(const fake_cmd_record_t *log, int n, int i, uint8_t kind, uint8_t id) {
    for (int j = i; j >= 0 && log[j].ms + 60u >= log[i].ms; --j)
        if ((log[j].kind == kind || (kind == 0 && log[j].kind == 1)) && log[j].id == id) return true;
    for (int j = i + 1; j < n && log[j].ms <= log[i].ms + 60u; ++j)
        if ((log[j].kind == kind || (kind == 0 && log[j].kind == 1)) && log[j].id == id) return true;
    return false;
}

static void test_action9_three_arbitrary_stops(void) {
    CHECK(arm_host_boot());
    CHECK(arm_host_calibrate());
    const struct { float u, v; uint8_t slot; } cases[3] = {
        { 210.0f,  95.0f, 1 }, { 75.0f, 210.0f, 2 }, { 265.0f, 110.0f, 3 }
    };
    for (const auto &tc : cases) {
        arm_host_tx_reset(); fake_cmd_log_reset();
        const size_t log_start = Serial.log.size();
        const uint32_t grip_before = fake_servo_cmd_count(ARM_SERVO_GRIPPER);
        fake_cam_material_dynamic_set(tc.u, tc.v, 40, 40, 90);
        const uint8_t cmd[4] = { 0xFE, 0x20, 9, (uint8_t)((1 << 4) | tc.slot) };
        host_vtask_limit = 90000;
        try { CHECK(arm_host_cmd(cmd, sizeof(cmd))); }
        catch (HostStopTask &) { CHECK(false); std::printf("%s\n", Serial.log.c_str()); }
        host_vtask_limit = -1;
        CHECK(arm_host_last_ack() == 1);
        uint8_t result[HOST_REPORT_BYTES];
        CHECK(arm_host_find_frame(0x29, result));
        CHECK(result[4] == 9 && result[5] == 0 && result[6] == 0);
        // 抓取深度由 ARM_RAW_GRAB_LOWER_MM 决定（2026-11-01 用户口径 60.00mm），
        // 断言用宏拼串，避免常量和测试各写一份。
        char grab_mm[32];
        std::snprintf(grab_mm, sizeof(grab_mm), "pos=%.2fmm", (double)ARM_RAW_GRAB_LOWER_MM);
        CHECK(Serial.log.find(grab_mm, log_start) != std::string::npos);
        // 步表结构（2026-11-01 二次合并，原 22 步 → 18 步 → 16 步）：16 步；前缀不再单列
        // "抬到 2.00mm 持料高度"；抓取接近由"转臂 → 伸缩 → 下降"三条串行并成一条三轴协同步
        // （type=6，位姿运行时写入，升降目标 = 抓取深度）；车载槽放料与回观测构型
        // 各一条三轴协同步 ⇒ 全程 3 条 POSE。
        CHECK(Serial.log.find("启动，16 步", log_start) != std::string::npos);
        CHECK(Serial.log.find("步7/16 type=6", log_start) != std::string::npos);
        CHECK(Serial.log.find("步7/16 type=6", log_start) != std::string::npos &&
              Serial.log.find(grab_mm, log_start) != std::string::npos);
        CHECK(Serial.log.find("步16/16 type=6", log_start) != std::string::npos);
        bool saw_arbitrary_pose = false;
        const fake_cmd_record_t *log = fake_cmd_log();
        for (int i = 0; i < fake_cmd_log_count(); ++i) {
            if (log[i].kind == 2 && log[i].id == ARM_SERVO_ROTATE &&
                std::fabs(log[i].value - ARM_RAW_OBSERVE_PSI_DEG) > 0.5f)
                saw_arbitrary_pose = true;
        }
        CHECK(saw_arbitrary_pose);
        float tray_deg = 0.0f;
        CHECK(task_pick_slot_tray_deg(tc.slot, &tray_deg));
        CHECK(std::fabs(fake_servo_target_deg(ARM_SERVO_TRAY) - tray_deg) < 0.01f);
        CHECK(std::fabs(fake_servo_target_deg(ARM_SERVO_GRIPPER) - SERVO_GRIPPER_OPEN_DEG) < 0.01f);
        CHECK(fake_servo_cmd_count(ARM_SERVO_GRIPPER) >= grip_before + 2);
        CHECK(std::fabs(fake_servo_target_deg(ARM_SERVO_ROTATE) - ARM_RAW_OBSERVE_PSI_DEG) < 0.01f);
        // 两条三轴协同步必须"同拍"下发：放料（转臂到槽取放角 ‖ 伸缩到槽半径）与
        // 回观测构型（升降→0.81 ‖ 伸缩→65.50 ‖ 转臂→180）各一次。
        float slot_psi = 0.0f, slot_retract = 0.0f;
        CHECK(task_pick_slot_params(tc.slot, &slot_psi, &slot_retract));
        bool pose_place_same_tick = false;
        bool pose_home_same_tick = false;
        const int cmd_n = fake_cmd_log_count();
        for (int i = 0; i < cmd_n; ++i) {
            if (log[i].kind != 2 || log[i].id != ARM_SERVO_ROTATE) continue;
            if (std::fabs(log[i].value - slot_psi) < 0.01f &&
                same_tick_has(log, cmd_n, i, 0, ARM_ZDT_ADDR_EXTEND))
                pose_place_same_tick = true;
            if (std::fabs(log[i].value - ARM_RAW_OBSERVE_PSI_DEG) < 0.01f &&
                same_tick_has(log, cmd_n, i, 0, ARM_ZDT_ADDR_LIFT) &&
                same_tick_has(log, cmd_n, i, 0, ARM_ZDT_ADDR_EXTEND))
                pose_home_same_tick = true;
        }
        CHECK(pose_place_same_tick);
        CHECK(pose_home_same_tick);
        CHECK(fake_cam_capture_mode() == 0);
        const float depth_tol_mm = (ARM_SERVO_DEAD_COUNTS + 1.0f) / ARM_LIFT_COUNTS_PER_MM;
        const float actual_depth = fake_axis_counts(ARM_ZDT_ADDR_LIFT) / ARM_LIFT_COUNTS_PER_MM;
        CHECK(std::fabs(actual_depth - ARM_RAW_OBSERVE_LOWER_MM) <= depth_tol_mm);
    }
}

static void test_action10_locate_without_grasp(void) {
    CHECK(arm_host_boot());
    CHECK(arm_host_calibrate());
    arm_host_tx_reset(); fake_cmd_log_reset();
    const size_t log_start = Serial.log.size();
    const uint32_t grip_before = fake_servo_cmd_count(ARM_SERVO_GRIPPER);
    fake_cam_material_dynamic_set(210.0f, 95.0f, 40, 40, 90);
    const uint8_t cmd[4] = { 0xFE, 0x20, 10, 0 };
    host_vtask_limit = 90000;
    try { CHECK(arm_host_cmd(cmd, sizeof(cmd))); }
    catch (HostStopTask &) { CHECK(false); std::printf("%s\n", Serial.log.c_str()); }
    host_vtask_limit = -1;
    CHECK(arm_host_last_ack() == 1);
    uint8_t result[HOST_REPORT_BYTES];
    CHECK(arm_host_find_frame(0x29, result));
    if (!(result[4] == 10 && result[5] == 0 && result[6] == 0)) {
        std::printf("[diag] action10 result=%u/%u/%u\n%s\n", result[4], result[5], result[6],
                    Serial.log.c_str());
    }
    CHECK(result[4] == 10 && result[5] == 0 && result[6] == 0);
    CHECK(Serial.log.find("pos=48.50mm", log_start) == std::string::npos);
    CHECK(fake_servo_cmd_count(ARM_SERVO_GRIPPER) == grip_before + 1); // 只开爪，无闭爪
    CHECK(std::fabs(fake_servo_target_deg(ARM_SERVO_GRIPPER) - SERVO_GRIPPER_OPEN_DEG) < 0.01f);
    // 期望位姿用**模型常量**换算（不是字面量）：模型值改口径时这里自动跟随。
    const float expect_psi = ARM_RAW_OBSERVE_PSI_DEG -
        (210.0f - ARM_VIS_CX_PX) / ARM_RAW_K_PSI;
    const float expect_d = ARM_RAW_OBSERVE_RETRACT_MM +
        (95.0f - ARM_VIS_CY_PX) / ARM_RAW_K_D_PX_PER_MM;
    CHECK(std::fabs(fake_servo_target_deg(ARM_SERVO_ROTATE) - expect_psi) < 0.20f);
    const float actual_d = fake_axis_counts(ARM_ZDT_ADDR_EXTEND) / ARM_EXTEND_COUNTS_PER_MM;
    const float d_tol_mm = (ARM_SERVO_DEAD_COUNTS + ARM_SERVO_STOP_MARGIN_C2 + 1.0f) /
                           ARM_EXTEND_COUNTS_PER_MM;
    CHECK(std::fabs(actual_d - expect_d) <= d_tol_mm);
    const float depth_tol_mm = (ARM_SERVO_DEAD_COUNTS + 1.0f) / ARM_LIFT_COUNTS_PER_MM;
    const float actual_depth = fake_axis_counts(ARM_ZDT_ADDR_LIFT) / ARM_LIFT_COUNTS_PER_MM;
    CHECK(std::fabs(actual_depth - ARM_RAW_OBSERVE_LOWER_MM) <= depth_tol_mm);
}

static void test_gain_mismatch_estimates_pose(void) {
    // plant 增益取**原料区实测范围**（kψ 6.5~12.3 px/°、kd 1.76~4.49 px/mm，
    // 见 temp/analysis3/calib.md）：独立 plant 与控制模型（7.0 / 2.4）必须有失配，
    // 但失配程度要落在物理可能范围内——把 plant 摆到 2.15 那种量级，转臂会先撞
    // ARM_ROT_SOFT_MAX_DEG（230°）而不是收敛，测的就不是控制律了。
    const struct { float u, v, kpsi, kd; } cases[] = {
        { 220.0f, 105.0f, 8.20f, 3.40f },   // 两个 plant 增益都高于控制初值
        {  92.0f, 175.0f, 4.40f, 1.80f },   // 两个 plant 增益都低于控制初值
        { 215.0f, 180.0f, 7.30f, 4.20f },   // 交叉失配，防止靠同向巧合收敛
        { 100.0f, 100.0f, 11.00f, 2.10f }
    };
    for (const auto &tc : cases) {
        CHECK(arm_host_boot()); CHECK(arm_host_calibrate()); CHECK(observe_pose());
        fake_cam_material_dynamic_set(tc.u, tc.v, 40, 40, 90);
        fake_cam_material_dynamic_gains_set(tc.kpsi, tc.kd);
        arm_pose_t pose = {};
        vision_servo_result_t result = VISION_SERVO_RUNNING;
        host_vtask_limit = 90000;       // 仅测试防挂死预算，不进入固件
        try { result = arm_raws_locate_target(&pose, 1); }
        catch (HostStopTask &) { CHECK(false); std::printf("%s\n", Serial.log.c_str()); }
        host_vtask_limit = -1;
        const float expect_psi = ARM_RAW_OBSERVE_PSI_DEG -
            (tc.u - ARM_VIS_CX_PX) / tc.kpsi;
        const float expect_d = ARM_RAW_OBSERVE_RETRACT_MM +
            (tc.v - ARM_VIS_CY_PX) / tc.kd;
        std::printf("raw mismatch kpsi=%.2f kd=%.2f result=%u psi=%.3f/%.3f d=%.3f/%.3f\n",
                    (double)tc.kpsi, (double)tc.kd, (unsigned)result,
                    (double)pose.rotate_cmd_deg, (double)expect_psi,
                    (double)pose.retract_mm, (double)expect_d);
        const size_t estimate_log = Serial.log.rfind("[RAW] 目标位姿估计");
        if (estimate_log != std::string::npos) {
            const size_t end = Serial.log.find('\n', estimate_log);
            std::printf("%.*s\n", (int)(end - estimate_log), Serial.log.c_str() + estimate_log);
        }
        CHECK(result == VISION_SERVO_POSE_READY);
        if (result != VISION_SERVO_POSE_READY) continue;
        const arm_raw_target_t measured = {
            tc.u + tc.kpsi * (pose.rotate_cmd_deg - ARM_RAW_OBSERVE_PSI_DEG),
            tc.v + tc.kd * (ARM_RAW_OBSERVE_RETRACT_MM - pose.retract_mm)
        };
        const float error = std::hypot(measured.u_px - ARM_VIS_CX_PX,
                                       measured.v_px - ARM_VIS_CY_PX);
        // 把估计位姿代回独立 plant：检验的是目标位姿精度，不是机械臂已实际对齐。
        CHECK(error <= 2.02f);
    }
}

int main(void) {
    test_track_continuity();
    test_gain_mismatch_estimates_pose();
    test_action10_locate_without_grasp();
    test_action9_three_arbitrary_stops();
    if (g_fail == 0) { std::printf("test_arm_raws: PASS\n"); return 0; }
    std::printf("test_arm_raws: %d failure(s)\n", g_fail);
    return 1;
}
