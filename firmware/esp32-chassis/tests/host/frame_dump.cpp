// 主机回归 4a/4：上报帧字节布局（真实 src/app/chassis_events.cpp + src/link/link.cpp）
// 真实代码组帧 → 桩串口捕获 → stdout 打十六进制；Python 侧（test_proto_cross.py）用
// 真实 firmware/maixcam-chassis/app/protocol.py 的 split_reports_ex/parse_report 回读，
// 逐字段核对"固件发的就是桥解析的"。两侧同时对着协议文档断言，避免"各自自洽"。
#include <cstdio>
#include <cstring>
#include <cstdint>

#include "harness.h"

#include "chassis/Chassis.h"   // Chassis_IsMoving
#include "chassis/Imu.h"       // Imu_GetScale / Imu_YawRad / Imu_RateDps
#include "chassis/Mecanum.h"   // Mecanum_EncYawRad（0x3D 第二条航向通道）
#include "chassis/Map.h"       // Map_Pose / Map_Calibrated
#include "manip/mast.h"        // mast_state_known / mast_is_settling
#include "esp_system.h"        // esp_reset_reason
#include "app/chassis_events.h"
#include "chassis/Chassis_Path.h"   // CHASSIS_PATH_MAX_WP（0x0C 单帧点数上限）
#include "link/link.h"              // LINK_MAX_PAYLOAD（0x0C 帧长上限）
#include "chassis/Chassis_Config.h" // PATH_CORNER_R_MM（桥 planner 圆弧复核共用常量）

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

static void dump_frames(const char *tag) {
    std::printf("# %s frames=%zu bytes=%zu\n", tag,
                Serial.tx.size() / 15, Serial.tx.size());
    for (size_t off = 0; off + 15 <= Serial.tx.size(); off += 15) {
        std::printf("FRAME ");
        for (size_t i = 0; i < 15; ++i) std::printf("%02x", Serial.tx[off + i]);
        std::printf("\n");
    }
}

int main(void) {
    // 固件侧协议常量导出：Python 侧（test_proto_cross.py）与 protocol.py 常量交叉核对，
    // 防止"固件改了 n 上限/载荷上限、桥没改"的静默不一致。
    std::printf("# link_max_payload %d\n", LINK_MAX_PAYLOAD);
    std::printf("# path_max_wp %d\n", CHASSIS_PATH_MAX_WP);
    std::printf("# path_corner_r_mm %.3f\n", (double)PATH_CORNER_R_MM);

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

    return 0;
}
