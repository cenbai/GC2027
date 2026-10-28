// 主机回归（arm）6/6a：臂上报帧字节级导出（真实 arm_cmd.cpp + link.cpp）
// 真实代码组帧 → 桩串口捕获 → stdout 打十六进制 + 期望字段；
// Python 侧（test_arm_proto_cross.py）用真实桥 protocol.py 的 split_reports_ex/parse_report
// 回读，逐字段核对"固件发的就是桥解析的"。
// 同时把 arm 命令的字节布局（桥 pack_* vs 固件 arm_cmd_handle 的 len 口径）交叉核对：
// C++ 侧按协议手写字节并实际喂给 arm_cmd_handle（ACK=1 证明固件接受了该布局）。
#include "arm_test_host.h"

#include <cstdio>
#include <cstring>

#include "manip/arm/getring/scan/scan.h"   // scan_busy（调试 budget 失败用）

static int g_fail = 0;

// 阻塞动作预算（规范不给固件超时兜底，主机回归必须自己设上界）：
// 超预算就 arm_request_stop() 让阻塞动作以冻结收尾；host_vtask_limit 只作最后兜底。
static uint64_t g_budget_us = 0;
static bool g_budget_hit = false;

static void host_tick_with_budget(void) {
    ctrl_control_step();
    if (g_budget_us != 0 && host_us > g_budget_us) {
        g_budget_hit = true;
        arm_request_stop();
    }
}

static void budget_begin(uint32_t ms) {
    g_budget_us = host_us + (uint64_t)ms * 1000ULL;
    g_budget_hit = false;
    host_on_tick = host_tick_with_budget;
    host_vtask_limit = 400000;
}

static void budget_end(const char *what) {
    host_on_tick = arm_host_control_step;
    host_vtask_limit = -1;
    g_budget_us = 0;
    if (g_budget_hit) {
        std::fprintf(stderr, "FAIL %s 超过预算（已置 STOP 冻结）\n", what);
        std::fprintf(stderr, "DBG busy lift=%d ext=%d rot=%d scan=%d pos=%d/%d target=%d/%d host_vtask=%d\n",
                     (int)ctrl_axis_busy(0), (int)ctrl_axis_busy(1), (int)ctrl_rotate_busy(),
                     (int)scan_busy(), (int)fake_axis_counts(FAKE_ZDT_ADDR_LIFT),
                     (int)fake_axis_counts(FAKE_ZDT_ADDR_EXT),
                     (int)fake_axis_target_counts(FAKE_ZDT_ADDR_LIFT),
                     (int)fake_axis_target_counts(FAKE_ZDT_ADDR_EXT), host_vtask_calls);
        const std::string &lg = Serial.log;
        const size_t n = lg.size() > 3000 ? 3000 : lg.size();
        std::fprintf(stderr, "--- Serial.log tail ---\n%s\n", lg.substr(lg.size() - n).c_str());
        ++g_fail;
        arm_stop();
    }
}

// 从串口字节流里按"AA 0E FE"帧头找 16B 上报帧（流里还有 5B ACK，不能按帧长对齐硬切）。
// 只导出 CRC 通过的帧：错帧不算上报帧（这就是帧完整性检查在 arm 用例里的守门点）。
static void dump_frames(const char *tag) {
    uint8_t buf[64][HOST_REPORT_BYTES];
    int n = 0;
    const std::vector<uint8_t> &tx = Serial.tx;
    for (size_t off = 0; off + HOST_REPORT_BYTES <= tx.size() && n < 64; ++off) {
        if (tx[off] == 0xAA && tx[off + 1] == LINK_REPORT_LEN && tx[off + 2] == 0xFE &&
            tx[off + HOST_REPORT_BYTES - 1] ==
                link_frame_crc8((uint8_t)LINK_REPORT_LEN, &tx[off + 2], LINK_REPORT_PAYLOAD)) {
            for (int i = 0; i < HOST_REPORT_BYTES; ++i) buf[n][i] = tx[off + i];
            ++n;
            off += HOST_REPORT_BYTES - 1;
        }
    }
    std::printf("# FRAMES %s n=%d\n", tag, n);
    for (int j = 0; j < n; ++j) {
        std::printf("FRAME ");
        for (int i = 0; i < HOST_REPORT_BYTES; ++i) std::printf("%02x", buf[j][i]);
        std::printf("\n");
    }
}

static bool send(const uint8_t *p, uint8_t len) {
    arm_host_tx_reset();
    const bool handled = arm_host_cmd(p, len);
    return handled;
}

static void dump_cmd_layout(const char *name, const uint8_t *p, uint8_t len) {
    std::printf("# CMD %s ", name);
    for (uint8_t i = 0; i < len; ++i) std::printf("%02x", p[i]);
    std::printf(" ack=%d\n", arm_host_last_ack());
}

int main(void) {
    TEST_CHECK(arm_host_boot());

    // ── 0x25 校准 → 0x30 校准结果帧 ──
    arm_host_tx_reset();
    {
        const uint8_t p[] = { 0xFE, 0x25 };
        TEST_CHECK(send(p, sizeof(p)));
        TEST_CHECK(arm_host_last_ack() == 1);
        uint8_t f[HOST_REPORT_BYTES];
        TEST_CHECK(arm_host_find_frame(0x30, f));
        std::printf("# ACAL flags=%u lift_reason=%u ext_reason=%u lift_pos=%d ext_pos=%d\n",
                    (unsigned)f[4], (unsigned)f[5], (unsigned)f[6],
                    arm_host_i32(&f[7]), arm_host_i32(&f[11]));
    }

    // ── 0x26 降低 12mm → 0x27 轴0 → 0x28 ──
    {
        const uint8_t mv[] = { 0xFE, 0x26, 1, 0, 12 };
        TEST_CHECK(send(mv, sizeof(mv)));
        TEST_CHECK(arm_host_last_ack() == 1);
        const uint8_t q[] = { 0xFE, 0x27, 0 };
        arm_host_tx_reset();
        TEST_CHECK(send(q, sizeof(q)));
        uint8_t f[HOST_REPORT_BYTES];
        TEST_CHECK(arm_host_find_frame(0x28, f));
        // flags 语义：bit0 在线 / bit1 闭环中 / bit2 上一条动作异常收尾 / bit3 已校准。
        std::printf("# APOS0 axis=%u flags=%u mm100=%d counts=%d failed=%d\n",
                    (unsigned)f[4], (unsigned)f[5], arm_host_i32(&f[6]), arm_host_i32(&f[10]),
                    (int)ctrl_axis_failed(0));
        dump_frames("apos0");
    }
    // ── 0x21 转臂 90° → 0x27 轴2（命令角语义）──
    {
        const uint8_t sv[] = { 0xFE, 0x21, 0, 0x03, 0x84 };   // 900 ddeg = 90.0°
        TEST_CHECK(send(sv, sizeof(sv)));
        TEST_CHECK(arm_host_last_ack() == 1);
        const uint8_t q[] = { 0xFE, 0x27, 2 };
        arm_host_tx_reset();
        TEST_CHECK(send(q, sizeof(q)));
        uint8_t f[HOST_REPORT_BYTES];
        TEST_CHECK(arm_host_find_frame(0x28, f));
        std::printf("# APOS2 axis=%u flags=%u mm100=%d counts=%d\n",
                    (unsigned)f[4], (unsigned)f[5], arm_host_i32(&f[6]), arm_host_i32(&f[10]));
        dump_frames("apos2");
    }

    // ── 0x38 扫描（阻塞）→ 0x38 sub=2 → 0x39 ──
    {
        arm_host_pump_ms(500);            // 等 0x21 转臂斜坡走完（scan_start 要求舵机空闲）
        fake_cam_clear();
        fake_cam_add_ring(237.4f, 131.0f, 3);
        fake_cam_add_ring(237.4f, 172.2f, 2);
        // 扫描入口角取 lo=135°（实测入口姿态 ψ135°，环3 在视野内）；hi=230°、step=5°。
        const uint8_t sc[] = { 0xFE, 0x38, 0, 0x34, 0xBC, 0x59, 0xD8, 0x00, 0x32, 0x01, 0x00 };
        budget_begin(40000);
        TEST_CHECK(send(sc, sizeof(sc)));
        budget_end("0x38 scan");
        TEST_CHECK(arm_host_last_ack() == 1);
        const uint8_t q[] = { 0xFE, 0x38, 2 };
        arm_host_tx_reset();
        TEST_CHECK(send(q, sizeof(q)));
        uint8_t f[HOST_REPORT_BYTES];
        TEST_CHECK(arm_host_find_frame(0x39, f));
        std::printf("# ASCAN state=%u reason=%u psi_cmd=%u steps=%u rings_seen=%u "
                    "hints_pending=%u elapsed_s=%u\n",
                    (unsigned)f[4], (unsigned)f[5], (unsigned)f[6], (unsigned)f[7],
                    (unsigned)f[8], (unsigned)f[9], (unsigned)f[14]);
        dump_frames("ascan");
    }

    // ── 0x2E sub=3 对中（阻塞）→ 0x2E sub=2 → 0x31 ──
    {
        const uint8_t al[] = { 0xFE, 0x2E, 3, 0x43, 0x44 };   // 17220 cdeg = 172.20°
        budget_begin(60000);
        TEST_CHECK(send(al, sizeof(al)));
        budget_end("0x2E align");
        TEST_CHECK(arm_host_last_ack() == 1);
        const uint8_t q[] = { 0xFE, 0x2E, 2 };
        arm_host_tx_reset();
        TEST_CHECK(send(q, sizeof(q)));
        uint8_t f[HOST_REPORT_BYTES];
        TEST_CHECK(arm_host_find_frame(0x31, f));
        std::printf("# AVIS state=%u reason=%u n_rings=%u iters=%u u_err=%d v_err=%d "
                    "w_px=%u ring_no=%u\n",
                    (unsigned)f[4], (unsigned)f[5], (unsigned)f[6], (unsigned)f[7],
                    arm_host_i16(&f[8]), arm_host_i16(&f[10]), arm_host_u16(&f[12]),
                    (unsigned)f[14]);
        dump_frames("avis");
    }

    // ── 0x20 action=4 STOW（阻塞）→ 0x29 ──
    {
        const uint8_t ac[] = { 0xFE, 0x20, 4, 0 };
        arm_host_tx_reset();
        budget_begin(30000);
        TEST_CHECK(send(ac, sizeof(ac)));
        budget_end("0x20 stow");
        TEST_CHECK(arm_host_last_ack() == 1);
        uint8_t f[HOST_REPORT_BYTES];
        TEST_CHECK(arm_host_find_frame(0x29, f));
        std::printf("# ARES action=%u result=%u\n", (unsigned)f[4], (unsigned)f[5]);
        dump_frames("ares");
    }

    // ── 命令字节布局：固件 arm_cmd_handle 实际受理（ACK=1）+ 桥 pack_* 交叉 ──
    {
        const uint8_t c_servo[]   = { 0xFE, 0x21, 0, 0x03, 0x84 };
        const uint8_t c_tray[]    = { 0xFE, 0x23, 1 };
        const uint8_t c_mast[]    = { 0xFE, 0x24, 1 };
        const uint8_t c_move[]    = { 0xFE, 0x26, 3, 0x00, 0x00 };
        const uint8_t c_pos[]     = { 0xFE, 0x27, 0 };
        const uint8_t c_servo_us[]= { 0xFE, 0x2A, 0, 0x05, 0xDC };
        const uint8_t c_limits[]  = { 0xFE, 0x2B, 0 };
        const uint8_t c_vis_ab[]  = { 0xFE, 0x2E, 1 };
        const uint8_t c_vis_st[]  = { 0xFE, 0x2E, 2 };
        const uint8_t c_cam[]     = { 0xFE, 0x2F, 0, 0 };
        const uint8_t c_rel[]     = { 0xFE, 0x37, 0 };
        const uint8_t c_scan_ab[] = { 0xFE, 0x38, 1 };
        const uint8_t c_scan_st[] = { 0xFE, 0x38, 2 };
        const uint8_t c_map[]     = { 0xFE, 0x3A, 1, 2, 3 };
        const uint8_t c_posmode[] = { 0xFE, 0x3C, 0, 0x00, 0x5B, 0x00, 0x64 };
        dump_cmd_layout("servo_set", c_servo, sizeof(c_servo));
        dump_cmd_layout("tray_set", c_tray, sizeof(c_tray));
        dump_cmd_layout("mast_set", c_mast, sizeof(c_mast));
        dump_cmd_layout("move_mm", c_move, sizeof(c_move));
        dump_cmd_layout("arm_pos", c_pos, sizeof(c_pos));
        dump_cmd_layout("servo_us", c_servo_us, sizeof(c_servo_us));
        dump_cmd_layout("arm_limits", c_limits, sizeof(c_limits));
        dump_cmd_layout("vis_abort", c_vis_ab, sizeof(c_vis_ab));
        dump_cmd_layout("vis_status", c_vis_st, sizeof(c_vis_st));
        dump_cmd_layout("cam_ctl", c_cam, sizeof(c_cam));
        dump_cmd_layout("arm_release", c_rel, sizeof(c_rel));
        dump_cmd_layout("scan_abort", c_scan_ab, sizeof(c_scan_ab));
        dump_cmd_layout("scan_status", c_scan_st, sizeof(c_scan_st));
        dump_cmd_layout("chain_map", c_map, sizeof(c_map));
        dump_cmd_layout("move_mm_pos", c_posmode, sizeof(c_posmode));
    }

    return arm_host_finish("arm_frame_dump", g_fail);
}