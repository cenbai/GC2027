// 主机回归 4a/4：上报帧字节布局 + 帧完整性（真实 src/app/chassis_events.cpp + src/link/link.cpp）
// 真实代码组帧 → 桩串口捕获 → stdout 打十六进制；Python 侧（test_proto_cross.py）用
// 真实 firmware/maixcam-chassis/app/protocol.py 的 split_reports_ex/parse_report 回读，
// 逐字段核对"固件发的就是桥解析的"。两侧同时对着协议文档断言，避免"各自自洽"。
//
// 另外做固件侧解析器的**帧完整性自检**（同样用真实 link.cpp）：
//   成帧 → 喂回解析器 ⇒ 必须回调（干净帧往返一致）；
//   翻一个字节 / 删一个字节 / 改坏 len ⇒ 必须**不回调**且计数增加（错帧绝不当命令）；
//   错帧之后再喂干净帧 ⇒ 必须照常回调（0xAA + 时间超时负责重同步）。
#include <cstdio>
#include <cstring>
#include <cstdint>
#include <vector>

#include "harness.h"

#include "chassis/Chassis.h"   // Chassis_IsMoving
#include "chassis/Imu.h"       // Imu_GetScale / Imu_YawRad / Imu_RateDps
#include "chassis/Mecanum.h"   // Mecanum_EncYawRad（0x3D 第二条航向通道）
#include "chassis/Map.h"       // Map_Pose / Map_Calibrated
#include "manip/mast.h"        // mast_state_known / mast_is_settling
#include "esp_system.h"        // esp_reset_reason
#include "app/chassis_events.h"
#include "chassis/Chassis_Path.h"   // CHASSIS_PATH_MAX_WP（0x0C 单帧点数上限）
#include "link/link.h"              // LINK_MAX_PAYLOAD / LINK_REPORT_LEN / link_crc8_*
#include "chassis/Chassis_Config.h" // LINK_MAX_PAYLOAD/CHASSIS_PATH_MAX_WP 等常量导出

// ── 依赖替身 ────────────────────────────────────────────────────────────
static float g_x = 1234.0f, g_y = 567.0f, g_h = 180.25f;
static bool g_moving = false;
static bool g_calibrated = true;
static float g_scale = 0.9987f;

void Map_Pose(float *x_mm, float *y_mm, float *heading_deg) {
    if (x_mm) *x_mm = g_x;
    if (y_mm) *y_mm = g_y;
    if (heading_deg) *heading_deg = g_h;
}
bool Map_Calibrated(void) { return g_calibrated; }
bool Chassis_IsMoving(void) { return g_moving; }
float Imu_GetScale(void) { return g_scale; }
// 姿态通道（0x3D）：两条航向各自独立给值，交叉核对才看得出字段有没有串位。
static float g_yaw_imu = 1.2340f;     // rad
static float g_yaw_enc = 1.2000f;     // rad
static float g_rate    = -2.50f;      // dps
float Imu_YawRad(void) { return g_yaw_imu; }
float Imu_RateDps(void) { return g_rate; }
float Mecanum_EncYawRad(void) { return g_yaw_enc; }
bool mast_state_known(void) { return true; }
bool mast_is_settling(void) { return false; }
esp_reset_reason_t esp_reset_reason(void) { return ESP_RST_POWERON; }

// 按帧内 len 逐帧切（不再假设"上报帧 15B 硬切"）：线长 = len + 2，
// 这样本程序对帧格式变化（加 CRC）本身也是自检。
static void dump_frames(const char *tag) {
    const std::vector<uint8_t> &tx = Serial.tx;
    std::vector<std::vector<uint8_t>> frames;
    size_t off = 0;
    while (off + 2 <= tx.size()) {
        if (tx[off] != 0xAA) { ++off; continue; }
        const size_t total = 2 + (size_t)tx[off + 1];
        if (off + total > tx.size()) break;
        frames.emplace_back(tx.begin() + (long)off, tx.begin() + (long)(off + total));
        off += total;
    }
    std::printf("# %s frames=%zu bytes=%zu\n", tag, frames.size(), tx.size());
    for (const std::vector<uint8_t> &f : frames) {
        std::printf("FRAME ");
        for (uint8_t b : f) std::printf("%02x", (unsigned)b);
        std::printf("\n");
    }
}

// ── 固件解析器自检（真实 link_feed/link_frame_crc8）─────────────────────
static int g_cb_n = 0;
static uint8_t g_cb_len = 0;
static uint8_t g_cb_payload[LINK_MAX_PAYLOAD];
static link_parser_t g_parser = LINK_PARSER_INIT;

static void on_cmd(const uint8_t *payload, uint8_t len) {
    ++g_cb_n;
    g_cb_len = len;
    if (len <= sizeof g_cb_payload) memcpy(g_cb_payload, payload, len);
}

static void feed(const std::vector<uint8_t> &bytes) {
    for (uint8_t b : bytes) link_feed(&g_parser, b);
}

static void parser_selfcheck(void) {
    // 命令形态的 payload（0x13 SET_RADAR_DUTY）——本程序只验成帧/解帧，不跑命令分发。
    const uint8_t cmd[3] = {0xFE, 0x13, 50};
    Serial.tx.clear();
    link_tx_usb(cmd, sizeof cmd);
    const std::vector<uint8_t> clean(Serial.tx);
    const bool shape_ok = clean.size() == sizeof cmd + LINK_FRAME_OVERHEAD &&
                          clean[0] == 0xAA && clean[1] == sizeof cmd + 1 &&
                          clean[clean.size() - 1] ==
                              link_frame_crc8(clean[1], cmd, sizeof cmd);

    link_set_cmd_handler(on_cmd);
    link_reset_stats();
    g_cb_n = 0;

    // 1) 干净帧往返：CRC 通过 ⇒ 回调收到同样 payload
    feed(clean);
    const bool clean_ok = (g_cb_n == 1 && g_cb_len == sizeof cmd &&
                           memcmp(g_cb_payload, cmd, sizeof cmd) == 0);

    // 2) 翻一个字节：必须拒收（CRC 不过），错误计数 +1
    std::vector<uint8_t> flipped(clean);
    flipped[3] ^= 0x01;                     // 翻转 payload 第 1 字节（cmd 号）
    feed(flipped);
    const bool corrupt_rejected = (g_cb_n == 1 && link_stats()->crc_err == 1);

    // 3) 错帧之后紧跟干净帧：必须照常回调（0xAA 重入重新对齐）
    feed(clean);
    const bool resync_crc = (g_cb_n == 2);

    // 4) len 字段被改坏：不进 payload 阶段，计数 bad_len（不回调）
    std::vector<uint8_t> bad_len(clean);
    bad_len[1] = 0xFF;
    feed(bad_len);
    const bool len_rejected = (g_cb_n == 2 && link_stats()->bad_len >= 1);

    // 5) 丢一个字节（串口丢字节的真实形态）：半帧只能等超时复位，绝不回调
    feed(clean);
    const bool after_len_ok = (g_cb_n == 3);
    std::vector<uint8_t> shortened(clean);
    shortened.erase(shortened.begin() + 2);
    feed(shortened);
    delay(60);                              // 真机由 usb_rx_task 每 1ms 调 link_parser_timeout
    link_parser_timeout(&g_parser);
    const bool short_rejected = (g_cb_n == 3 && link_stats()->timeout_drop >= 1);

    // 6) 超时复位后同样能继续收干净帧
    feed(clean);
    const bool resync_timeout = (g_cb_n == 4);

    std::printf("# parser shape=%d clean=%d corrupt_rejected=%d resync_crc=%d "
                "len_rejected=%d after_len=%d short_rejected=%d resync_timeout=%d "
                "cb=%d crc_err=%lu bad_len=%lu timeout_drop=%lu\n",
                (int)shape_ok, (int)clean_ok, (int)corrupt_rejected, (int)resync_crc,
                (int)len_rejected, (int)after_len_ok, (int)short_rejected,
                (int)resync_timeout, g_cb_n,
                (unsigned long)link_stats()->crc_err,
                (unsigned long)link_stats()->bad_len,
                (unsigned long)link_stats()->timeout_drop);
}

int main(void) {
    // 固件侧协议常量导出：Python 侧（test_proto_cross.py）与 protocol.py 常量交叉核对，
    // 防止"固件改了 n 上限/载荷上限/帧长、桥没改"的静默不一致。
    std::printf("# link_max_payload %d\n", LINK_MAX_PAYLOAD);
    std::printf("# link_max_frame_len %d\n", LINK_MAX_FRAME_LEN);
    std::printf("# link_report_len %d\n", LINK_REPORT_LEN);            // len 字段值
    std::printf("# link_report_bytes %d\n", LINK_REPORT_LEN + 2);      // 线上字节数
    std::printf("# link_ack_len %d\n", LINK_ACK_LEN);                  // ACK len 字段值
    std::printf("# path_max_wp %d\n", CHASSIS_PATH_MAX_WP);

    // 顺序固定，Python 侧按序核对：BOOT 内部 = 0x0A + 0x0B
    Serial.tx.clear();
    app_send_boot_report();
    dump_frames("boot");

    Serial.tx.clear();
    app_send_status();
    dump_frames("status");

    Serial.tx.clear();
    app_on_arrived(1, 100, 200, -12345);
    dump_frames("arrived");

    Serial.tx.clear();
    app_send_gyro_scale_report();
    dump_frames("gyro");

    Serial.tx.clear();
    app_send_align_report(0, 2, -321, 456, -578, 789);
    dump_frames("align");

    Serial.tx.clear();
    app_send_attitude_report();
    dump_frames("attitude");

    Serial.tx.clear();
    app_send_turnmeas_report(-116, 2, 47, 16, 0x01);
    dump_frames("turnmeas");

    // 固件解析器帧完整性自检（放在最后：上面用 Serial.tx 抓帧，避免互相干扰）
    parser_selfcheck();

    return 0;
}
