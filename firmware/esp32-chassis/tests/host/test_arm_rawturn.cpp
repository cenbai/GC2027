// 主机回归（arm）：原料区转盘停窗判定（纯逻辑，不碰器件/相机/时钟）。
// 真实源码：manip/arm/getring/raw_turn_wait.cpp。
// 断言的是**物理语义**而不是实现细节：
//   ① 匀速转动的盘永远判不出"停稳"（命题：转盘 6-10 秒/圈 ⇒ 转的时候一定能看出在动）；
//   ② 停住后连续 N 个静止样本才判停稳（单样本跳变不改判）；
//   ③ 跨 ±180° 走最短弧，不把正常转动当成剧烈跳变；
//   ④ 断帧不推翻已有判定、也不冒充停稳；
//   ⑤ 两条通道各用自己的物理量，通道切换时重建基准（不混单位）。
#include "arm_test_host.h"

#include <cstdio>
#include <cmath>

#include "manip/arm/getring/raw_turn_wait.h"

static int g_fail = 0;

// 把观测喂给判定器（取地址必须在左值上，故先落局部变量）。
static arm_raw_turn_state_t feed_angle(arm_raw_turn_wait_t *w, uint32_t t_ms, float deg) {
    arm_raw_turn_obs_t o{};
    o.now_ms    = t_ms;
    o.has_angle = true;
    o.angle_deg = deg;
    return arm_raw_turn_wait_feed(w, &o);
}

static arm_raw_turn_state_t feed_none(arm_raw_turn_wait_t *w, uint32_t t_ms) {
    arm_raw_turn_obs_t o{};
    o.now_ms = t_ms;
    return arm_raw_turn_wait_feed(w, &o);
}

static arm_raw_turn_obs_t obs_angle(uint32_t t_ms, float deg) {
    arm_raw_turn_obs_t o{};
    o.now_ms    = t_ms;
    o.has_angle = true;
    o.angle_deg = deg;
    return o;
}

static arm_raw_turn_obs_t obs_none(uint32_t t_ms) {
    arm_raw_turn_obs_t o{};
    o.now_ms = t_ms;
    return o;
}

int main(void) {
    arm_raw_turn_wait_t w;

    // ── 1) 匀速转动（命题 6 秒/圈 ⇒ 20°/s；采样 200ms ⇒ 每样本 4°）永远判不出停稳 ──
    // 判据是"看到它不动"，不是"等了足够久"：这一条直接对应命题"每转停留次数和时间以现场为准"。
    arm_raw_turn_wait_init(&w);
    {
        bool ever_still = false;
        float ang = 0.0f;
        for (int i = 0; i < 200; ++i) {              // 40s 连续转
            const arm_raw_turn_state_t st = feed_angle(&w, (uint32_t)(i * 200), ang);
            if (st == ARM_RAW_TURN_STILL) ever_still = true;
            ang = fmodf(ang + 4.0f, 360.0f);         // 20°/s × 0.2s
        }
        TEST_CHECK(!ever_still);
        TEST_CHECK(w.state == ARM_RAW_TURN_MOVING);
    }

    // ── 2) 停住后必须"连续 N 个静止样本"才判停稳（N=3，采样 200ms ⇒ ≥600ms）──
    arm_raw_turn_wait_init(&w);
    feed_angle(&w, 0,   10.0f);   // 建基准
    TEST_CHECK(w.state == ARM_RAW_TURN_UNKNOWN);
    feed_angle(&w, 200, 10.0f);   // 静止样本 1
    TEST_CHECK(w.state == ARM_RAW_TURN_UNKNOWN);          // 单样本不改判
    feed_angle(&w, 400, 10.05f);  // 静止样本 2
    TEST_CHECK(w.state == ARM_RAW_TURN_UNKNOWN);
    feed_angle(&w, 600, 10.1f);   // 静止样本 3 ⇒ 确认停稳
    TEST_CHECK(w.state == ARM_RAW_TURN_STILL);
    float angle_out = 0.0f;
    TEST_CHECK(arm_raw_turn_wait_angle(&w, &angle_out));
    TEST_CHECK_NEAR(10.1, angle_out, 1e-4);

    // ── 3) 跨 ±180° 走最短弧：179° → -179° 是 2°，不是 358° ──
    // 断言"不会被判成在转"而不是"会判停稳"：2° 恰落在中间带（>0.35 且 ≤2.0），
    // 中间带本就不该宣布停稳。这一条真正防的是把跨零的 2° 算成 358° 剧烈跳变。
    arm_raw_turn_wait_init(&w);
    feed_angle(&w, 0,   179.0f);
    feed_angle(&w, 200, -179.0f);   // 实际只转了 2°
    TEST_CHECK(w.state != ARM_RAW_TURN_MOVING);
    feed_angle(&w, 400, -179.05f);  // 真正停住（位移 0.05°）
    feed_angle(&w, 600, -179.10f);
    feed_angle(&w, 800, -179.15f);
    TEST_CHECK(w.state == ARM_RAW_TURN_STILL);

    // ── 4) 断帧：不推翻已有判定，也不冒充停稳 ──
    arm_raw_turn_wait_init(&w);
    feed_angle(&w, 0, 0.0f);
    feed_angle(&w, 200, 0.0f);
    feed_angle(&w, 400, 0.0f);
    feed_angle(&w, 600, 0.0f);
    TEST_CHECK(w.state == ARM_RAW_TURN_STILL);
    for (int i = 0; i < 3; ++i) {
        feed_none(&w, (uint32_t)(800 + i * 200));
    }
    TEST_CHECK(w.state == ARM_RAW_TURN_STILL);            // 断帧保持原判定

    // 但"从未有过有效样本"时，断帧不能凭空给出停稳
    arm_raw_turn_wait_init(&w);
    for (int i = 0; i < 10; ++i) {
        feed_none(&w, (uint32_t)(i * 200));
    }
    TEST_CHECK(w.state == ARM_RAW_TURN_UNKNOWN);

    // ── 5) 采样间隔不足的样本不参与判据（高频帧不该把真实位移稀释掉）──
    arm_raw_turn_wait_init(&w);
    feed_angle(&w, 0, 0.0f);
    // 转得很慢但连续：每 50ms 走 0.3°（=6°/s），间隔低于 120ms 门 ⇒ 不参与判据
    for (int i = 1; i <= 20; ++i) {
        feed_angle(&w, (uint32_t)(i * 50), 0.3f * (float)i);
    }
    TEST_CHECK(w.state == ARM_RAW_TURN_UNKNOWN);          // 一直没建立可比样本
    // 之后突然快速转动：每样本 5°（> moving_deg 2.0°）。
    // 需要连续 2 个这样的样本才确认"在转"（moving_samples=2），单样本不改判。
    // 注意起点要接着慢速段最后一个参与判据的样本（t=900, a=5.4）继续同向累加：
    // 若反向回到 5.0°，Δ 虽小却会清零 moving_run，测的就不是"确认在转"了。
    feed_angle(&w, 1100, 10.4f);    // Δ=5.0° ⇒ moving_run=1，仍未确认
    TEST_CHECK(w.state != ARM_RAW_TURN_MOVING);
    feed_angle(&w, 1400, 15.4f);    // Δ=5.0° ⇒ moving_run=2 ⇒ 确认在转
    TEST_CHECK(w.state == ARM_RAW_TURN_MOVING);

    // ── 6) 退化通道（只有像素）：用像素门判动/不动，且给不出极角 ──
    arm_raw_turn_wait_init(&w);
    {
        arm_raw_turn_obs_t o{};
        o.now_ms = 0;    o.has_px = true; o.cu_px = 100.0f; o.cv_px = 100.0f;
        arm_raw_turn_wait_feed(&w, &o);
        o.now_ms = 200;  o.cu_px = 100.2f; o.cv_px = 100.1f;
        arm_raw_turn_wait_feed(&w, &o);
        o.now_ms = 400;  o.cu_px = 100.3f; o.cv_px = 100.2f;
        arm_raw_turn_wait_feed(&w, &o);
        o.now_ms = 600;  o.cu_px = 100.3f; o.cv_px = 100.2f;
        arm_raw_turn_wait_feed(&w, &o);
        TEST_CHECK(w.state == ARM_RAW_TURN_STILL);
        // 像素通道给不出极角：调用方必须知道"停稳但不知道角度"，不能瞎抓
        float a = 0.0f;
        TEST_CHECK(!arm_raw_turn_wait_angle(&w, &a));
    }

    // ── 7) 中间带（既不算动也不算静）不宣布停稳 ──
    // 缓慢蠕动是最危险的情形：宁可继续等，也不能判停后下爪。
    arm_raw_turn_wait_init(&w);
    feed_angle(&w, 0, 0.0f);
    for (int i = 1; i <= 30; ++i) {
        feed_angle(&w, (uint32_t)(i * 200), 1.0f * (float)i); // 每样本 1°：介于 0.35 与 2.0 之间
    }
    TEST_CHECK(w.state != ARM_RAW_TURN_STILL);

    // ── 8) 抓取时机契约：判出停稳 ≠ 可以立刻下爪 ──
    // 命题：停窗时长以现场为准 ⇒ 必须"稳够久"才下爪，否则停窗边缘下爪会追着转盘跑。
    {
        arm_raw_turn_wait_init(&w);
        // 停住：t=0,200,400,600 四个静止样本 ⇒ t=600 判停稳
        feed_angle(&w, 0, 0.0f);
        feed_angle(&w, 200, 0.0f);
        feed_angle(&w, 400, 0.0f);
        feed_angle(&w, 600, 0.0f);
        TEST_CHECK(w.state == ARM_RAW_TURN_STILL);

        float ang = 0.0f;
        // 刚判停稳的当下：不满足"稳够久"（时长门 1500ms）
        TEST_CHECK(arm_raw_turn_wait_grab_ready(&w, 600, 1500, &ang) == ARM_RAW_GRAB_TOO_SHORT);
        // 稳了 900ms：还不够
        TEST_CHECK(arm_raw_turn_wait_grab_ready(&w, 1500, 1500, &ang) == ARM_RAW_GRAB_TOO_SHORT);
        // 稳了 ≥1500ms：可以下爪，且给出极角
        TEST_CHECK(arm_raw_turn_wait_grab_ready(&w, 2100, 1500, &ang) == ARM_RAW_GRAB_OK);
        TEST_CHECK_NEAR(0.0, ang, 1e-4);

        // 还在转的时候一律不给抓
        arm_raw_turn_wait_init(&w);
        feed_angle(&w, 0, 0.0f);
        feed_angle(&w, 200, 10.0f);
        feed_angle(&w, 400, 20.0f);
        TEST_CHECK(w.state == ARM_RAW_TURN_MOVING);
        TEST_CHECK(arm_raw_turn_wait_grab_ready(&w, 5000, 1500, &ang) == ARM_RAW_GRAB_NOT_STILL);

        // 转起来之后"停稳计时"必须归零：不能把两次停窗的时长累加
        arm_raw_turn_wait_init(&w);
        feed_angle(&w, 0, 0.0f);
        feed_angle(&w, 200, 0.0f);
        feed_angle(&w, 400, 0.0f);
        feed_angle(&w, 600, 0.0f);          // 第一次停稳
        feed_angle(&w, 800, 30.0f);         // 又转了
        feed_angle(&w, 1000, 60.0f);
        TEST_CHECK(w.state == ARM_RAW_TURN_MOVING);
        TEST_CHECK(arm_raw_turn_wait_still_ms(&w, 1000) == 0);
        // 再次停稳后重新计时：到 2000ms 只有 400ms，不该放行
        feed_angle(&w, 1400, 60.0f);
        feed_angle(&w, 1600, 60.0f);
        feed_angle(&w, 1800, 60.0f);
        feed_angle(&w, 2000, 60.0f);
        TEST_CHECK(w.state == ARM_RAW_TURN_STILL);
        TEST_CHECK(arm_raw_turn_wait_grab_ready(&w, 2000, 1500, &ang) == ARM_RAW_GRAB_TOO_SHORT);
    }

    // ── 9) 动作 9/10 在未标定状态下必须拒绝启动 ──
    // 这是"参数没实测就不许动"的强制点：判据参数是哨兵值，动作层必须拒绝建表。
    // 一旦有人把 ARM_RAW_PICK_ENABLE 置 1 却没填实测值，编译期断言会先报错（task.cpp）。
#if !ARM_RAW_PICK_ENABLE
    TEST_CHECK(arm_host_boot());
    {
        // 0x20 MANIP_ACTION(action, param)
        const uint8_t p9[] = { 0xFE, 0x20, 0x09, 0x01 };   // PICK_RAW_TURN 工位1
        arm_host_tx_reset();
        arm_host_cmd(p9, sizeof(p9));
        TEST_CHECK(arm_host_last_ack() == 0);              // ACK=0 = 被拒，不是执行失败
        const uint8_t p10[] = { 0xFE, 0x20, 0x0A, 0x01 };  // PLACE_ON_TRAY 槽位1
        arm_host_tx_reset();
        arm_host_cmd(p10, sizeof(p10));
        TEST_CHECK(arm_host_last_ack() == 0);
    }
#endif

    return arm_host_finish("test_arm_rawturn", g_fail);
}