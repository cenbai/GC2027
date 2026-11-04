#include "chassis_events.h"

#include <Arduino.h>
#include <math.h>
#include <string.h>

#include "esp_system.h"

#include "chassis/Chassis.h"   // Chassis_IsMoving
#include "chassis/Chassis_Shake.h" // Chassis_Shake_Get（0x44 晃动统计）
#include "chassis/Imu.h"       // Imu_GetScale / Imu_YawRad / Imu_RateDps
#include "chassis/Mecanum.h"   // Mecanum_EncYawRad（轮速航向通道）
#include "chassis/Map.h"       // Map_Pose / Map_Calibrated
#include "manip/mast.h"        // mast_state_known / mast_is_settling（0x05 flags bit2）
#include "../link/link.h"      // link_tx_usb

// ── 大端打包辅助：上报帧 payload（FE cmd + 11B）的数据段 ───────────────
static void put_i32(uint8_t *p, int32_t v) {
    p[0] = (uint8_t)(v >> 24); p[1] = (uint8_t)(v >> 16);
    p[2] = (uint8_t)(v >> 8);  p[3] = (uint8_t)v;
}
static void put_i16(uint8_t *p, int16_t v) {
    p[0] = (uint8_t)((uint16_t)v >> 8); p[1] = (uint8_t)v;
}

// 0x05 状态帧：位姿取 Map（场地系 mm / 0.01°），flags 见头文件。
void app_send_status(void) {
    float x_mm = 0.0f, y_mm = 0.0f, h_deg = 0.0f;
    Map_Pose(&x_mm, &y_mm, &h_deg);
    uint8_t f[13] = {0xFE, 0x05};
    put_i32(&f[2], (int32_t)lroundf(x_mm));
    put_i32(&f[6], (int32_t)lroundf(y_mm));
    put_i16(&f[10], (int16_t)lroundf(h_deg * 100.0f));
    const bool radar_pose_ok = mast_state_known() && !mast_is_settling();
    f[12] = (uint8_t)((Chassis_IsMoving() ? 0x01u : 0u) |
                      (Map_Calibrated() ? 0x02u : 0u) |
                      (radar_pose_ok ? 0x04u : 0u));
    link_tx_usb(f, sizeof f);
}

// 0x09 ARRIVED：动作正常完成时由命令任务调用（被 STOP 打断不调用）。
void app_on_arrived(uint8_t reason, int32_t x_mm, int32_t y_mm, int16_t heading_cdeg) {
    uint8_t f[13] = {0xFE, 0x09, reason};
    put_i32(&f[3], x_mm);
    put_i32(&f[7], y_mm);
    put_i16(&f[11], heading_cdeg);
    link_tx_usb(f, sizeof f);
}

// ── 0x0A BOOT：[reason][seq_i32] ────────────────────────────────────
// reason：0=正常上电 1=软件重启 2=看门狗 3=掉电复位 4=其他
void app_send_boot_report(void) {
    uint8_t reason = 4;
    const esp_reset_reason_t rr = esp_reset_reason();
    if (rr == ESP_RST_POWERON) reason = 0;
    else if (rr == ESP_RST_SW) reason = 1;
    else if (rr == ESP_RST_TASK_WDT || rr == ESP_RST_WDT) reason = 2;
    else if (rr == ESP_RST_BROWNOUT) reason = 3;

    static uint32_t boot_seq = 0;
    const uint32_t seq = ++boot_seq;
    uint8_t f[13] = {0xFE, 0x0A, reason};
    put_i32(&f[3], (int32_t)seq);
    link_tx_usb(f, sizeof f);
    // 原始复位原因（Bc_InitAtBoot 已在 setup 最前面打过一次；这里带 seq 再留一条进日志环）：
    //   0=UNKNOWN 1=POWERON 2=EXT 3=SW 4=PANIC 5=INT_WDT 6=TASK_WDT 7=WDT 9=BROWNOUT
    Serial.printf("[B] BOOT reason=%u raw=%d seq=%lu\n",
                  (unsigned)reason, (int)rr, (unsigned long)seq);
    app_send_gyro_scale_report();   // 复位后标度回宏值：立刻上报真值
}

// ── 0x0B 陀螺标度真值：单值新布局（旧 cw/ccw/coarse 三参数废弃）──────
void app_send_gyro_scale_report(void) {
    const int16_t scale_i = (int16_t)lroundf(Imu_GetScale() * 10000.0f);
    uint8_t f[13] = {0xFE, 0x0B};
    put_i16(&f[2], scale_i);
    // f[4..12] 保持 0：上报帧 payload 定长 13B（FE cmd + 11B），9 字节预留。
    link_tx_usb(f, sizeof f);
}

// ── 0x3B 站点精定位结果 ─────────────────────────────────────────────
void app_send_align_report(uint8_t code, uint8_t iters,
                                   int16_t du_c, int16_t dv_c,
                                   int16_t df0_dmm, int16_t dr0_dmm) {
    uint8_t f[13] = {0xFE, 0x3B, code, iters};
    put_i16(&f[4], du_c);
    put_i16(&f[6], dv_c);
    put_i16(&f[8], df0_dmm);
    put_i16(&f[10], dr0_dmm);
    f[12] = 0;
    link_tx_usb(f, sizeof f);
}

// ── 0x3D 姿态原始观测：IMU 与轮速两条航向通道 + 角速率 ──────────────
// 只报原始量：转角换算、标度、零偏都留给分析侧（固件不做标定判断）。
void app_send_attitude_report(void) {
    uint8_t f[13] = {0xFE, 0x3D};
    put_i32(&f[2], (int32_t)lroundf(Imu_YawRad() * 1000.0f));        // mrad（逆时针为正）
    put_i32(&f[6], (int32_t)lroundf(Mecanum_EncYawRad() * 1000.0f)); // mrad（同上，轮速口径）
    put_i16(&f[10], (int16_t)lroundf(Imu_RateDps() * 100.0f));       // 0.01 dps
    f[12] = Chassis_IsMoving() ? 0x01u : 0x00u;
    link_tx_usb(f, sizeof f);
}

// ── 0x44 晃动统计（IMU 加速度口径）──────────────────────────────────
// 只报统计量：ah_rms/ah_p2p/az_rms（mg）+ 样本数 + 均值（静态倾角证据）。
void app_send_shake_report(void) {
    const chassis_shake_t *sh = Chassis_Shake_Get();
    uint8_t f[13] = {0xFE, 0x44};
    const float k = 1000.0f;   // g → mg
    put_i16(&f[2], (int16_t)lroundf(sh->ah_rms_g * k));
    put_i16(&f[4], (int16_t)lroundf(sh->ah_p2p_g * k));
    put_i16(&f[6], (int16_t)lroundf(sh->az_rms_g * k));
    put_i16(&f[8], (int16_t)lroundf(sh->ah_mean_g * k));
    f[10] = sh->n;
    f[11] = sh->valid ? 0x01u : 0x00u;
    f[12] = 0;
    link_tx_usb(f, sizeof f);
}

// ── 0x45 四轮 ZDT 内部 PID（统一读取接口）────────────────────────────
// 一台电机三个 u32 装不进 13B 定长 payload ⇒ 拆两帧（sub 0: kp+ki，sub 1: kd）。
void app_send_motor_pid_report(uint8_t idx, uint32_t kp, uint32_t ki, uint32_t kd) {
    uint8_t f[13] = {0xFE, 0x45};
    f[2] = 0;                       // sub=0
    f[3] = idx;
    f[4] = (uint8_t)(kp >> 24); f[5] = (uint8_t)(kp >> 16); f[6] = (uint8_t)(kp >> 8); f[7] = (uint8_t)kp;
    f[8] = (uint8_t)(ki >> 24); f[9] = (uint8_t)(ki >> 16); f[10] = (uint8_t)(ki >> 8); f[11] = (uint8_t)ki;
    link_tx_usb(f, sizeof f);
    uint8_t g[13] = {0xFE, 0x45};
    g[2] = 1;                       // sub=1
    g[3] = idx;
    g[4] = (uint8_t)(kd >> 24); g[5] = (uint8_t)(kd >> 16); g[6] = (uint8_t)(kd >> 8); g[7] = (uint8_t)kd;
    link_tx_usb(g, sizeof g);
}

// ── 0x3E 三环点集误差（0x18 op=1）──────────────────────────────────
void app_send_turnmeas_report(int16_t dpsi_cdeg, int16_t dx_dmm, int16_t dy_dmm,
                                     int16_t rmse_dmm, uint8_t flags) {
    uint8_t f[13] = {0xFE, 0x3E};
    put_i16(&f[2], dpsi_cdeg);
    put_i16(&f[4], dx_dmm);
    put_i16(&f[6], dy_dmm);
    put_i16(&f[8], rmse_dmm);
    f[10] = flags & 0x01u;
    // f[11..12] 保持 0：上报帧 payload 定长 13B（FE cmd + 11B）。
    link_tx_usb(f, sizeof f);
}
