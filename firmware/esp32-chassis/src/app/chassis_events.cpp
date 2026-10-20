#include "chassis_events.h"

#include <Arduino.h>
#include "esp_system.h"

#include "imu.h"   // imu_get_gyro_scale
#include "../link/link.h"

// 陀螺标度回读帧：0xAA 0x0D 0xFE 0x0B [cw_i16][ccw_i16][coarse_i16]（各 ×10000）
// 为什么要有回读：web 改标度是写进 RAM 的，ESP32 一复位就回到编译期宏值。
// 只信"桥里缓存的值"会踩这个坑，所以固件每次改完 + 每次 BOOT 都主动上报真值。
void app_send_gyro_scale_report(void) {
    float cw = 0.0f, ccw = 0.0f, coarse = 0.0f;
    imu_get_gyro_scale(&cw, &ccw, &coarse);
    const int16_t cw_i     = (int16_t)(cw * 10000.0f + 0.5f);
    const int16_t ccw_i    = (int16_t)(ccw * 10000.0f + 0.5f);
    const int16_t coarse_i = (int16_t)(coarse * 10000.0f + 0.5f);
    uint8_t f[13] = {0xFE, 0x0B,
                     (uint8_t)(cw_i >> 8),     (uint8_t)cw_i,
                     (uint8_t)(ccw_i >> 8),    (uint8_t)ccw_i,
                     (uint8_t)(coarse_i >> 8), (uint8_t)coarse_i, 0, 0, 0, 0, 0};
    link_tx_usb(f, sizeof f);
}

// ARRIVED 事件帧：0xAA 0x0D 0xFE 0x09 [reason][x_i32][y_i32][yaw_i16 0.01°]
// 单通道 USB（MaixCAM 调试桥 = 决策核主链路；UART1 已让给 IMU，2026-09-30）。
void app_on_arrived(uint8_t reason, int32_t x, int32_t y, int16_t yaw_c) {
    uint8_t f[13] = {0xFE, 0x09, reason,
                     (uint8_t)(x >> 24), (uint8_t)(x >> 16),
                     (uint8_t)(x >> 8), (uint8_t)x,
                     (uint8_t)(y >> 24), (uint8_t)(y >> 16),
                     (uint8_t)(y >> 8), (uint8_t)y,
                     (uint8_t)(yaw_c >> 8), (uint8_t)yaw_c};
    link_tx_usb(f, sizeof f);
}

// ACTION_RESULT 事件帧：0xAA 0x0D 0xFE 0x29 [action][result][9×rsv]
// 操纵域动作完成/失败上报（0x20 MANIP_ACTION 的对应事件），单通道同 0x09。
// result 码定义见 arm/task/task.h（arm_task_result_t）。
// ⚠ payload 必须凑满 13 字节：桥侧 split_reports_ex() 按**硬编码 15 字节定长**
//   切帧（2 字节头 + 13 字节 payload，见 app/protocol.py 的 REPORT_LEN），不足
//   长度的帧匹配不上白名单、会被当文字日志丢进 junk（症状：固件日志里明明
//   "→ OK"，但 snapshot["action_result"] 永远是 None）。留白给后续扩展。
void app_send_action_result(uint8_t action, uint8_t result) {
    uint8_t f[13] = {0xFE, 0x29, action, result, 0, 0, 0, 0, 0, 0, 0, 0, 0};
    link_tx_usb(f, sizeof f);
}

// 站点精定位闭环结果帧：0xAA 0x0D 0xFE 0x3B [code][iters][du_c][dv_c][5×rsv]
// code 语义在 nav/station_align.h；du/dv 以 0.01px 定长上报（桥侧 /100 显示）。
// 13 字节 payload：与 0x05/0x09 同长，桥侧 split_reports_ex 的定长切帧不用改。
void app_send_station_align_report(uint8_t code, uint8_t iters,
                                   int16_t du_c, int16_t dv_c,
                                   int16_t df0_dmm, int16_t dr0_dmm) {
    uint8_t f[13] = {0xFE, 0x3B, code, iters,
                     (uint8_t)(du_c >> 8), (uint8_t)du_c,
                     (uint8_t)(dv_c >> 8), (uint8_t)dv_c,
                     (uint8_t)(df0_dmm >> 8), (uint8_t)df0_dmm,
                     (uint8_t)(dr0_dmm >> 8), (uint8_t)dr0_dmm,
                     0};
    link_tx_usb(f, sizeof f);
}

// 卡尔曼滤波器状态帧：0xAA 0x0D 0xFE 0x3C [fid][flags][upd_u16][x0][x1][P00][rsv]
// 1Hz，由 est/kf_registry 的 kf_tick 统一发（新增滤波器自动有帧，不用改这里）。
void app_send_kf_report(uint8_t filter_id, uint8_t flags, uint16_t updates,
                        int16_t x0_c, int16_t x1_c, uint16_t p00_c) {
    uint8_t f[13] = {0xFE, 0x3C, filter_id, flags,
                     (uint8_t)(updates >> 8), (uint8_t)updates,
                     (uint8_t)(x0_c >> 8), (uint8_t)x0_c,
                     (uint8_t)(x1_c >> 8), (uint8_t)x1_c,
                     (uint8_t)(p00_c >> 8), (uint8_t)p00_c,
                     0};
    link_tx_usb(f, sizeof f);
}

void app_send_batch_progress(uint8_t slot, uint8_t ring) {
    uint8_t f[13] = {0xFE, 0x32, slot, ring, 0, 0, 0, 0, 0, 0, 0, 0, 0};
    link_tx_usb(f, sizeof f);
}

// ── BOOT 事件上报（0xAA 0x0D 0xFE 0x0A [reason][seq_i32]）────────
// 主动通知上位机"ESP32 已启动/复位，坐标系与标定全部丢失"。此前复位
// 静默，上位机继续按旧坐标发命令导致跑飞撞墙（实测 2026-08-16：复位后
// calib=False 车反方向全速跑 1m+）。此后坐标系由启动默认标定重建
// （MAP_DEFAULT_CALIB_EN=1：上电 3s 后自动标定启停区1，见 map_tick），
// 自动标定前发来的命令仍会被"未标定拒绝"安全网挡下。
// reason: 0=正常上电 1=软件重启 2=看门狗 3=掉电复位 4=其他
// 帧结构与 0x05/0x09 一致（15 字节），server.py 解析后置 boot 标志。
void app_send_boot_report(void) {
    uint8_t boot_f[15] = {0xAA, 0x0D, 0xFE, 0x0A, 0x00};
    const esp_reset_reason_t rr = esp_reset_reason();
    uint8_t reason = 4;  // 其他
    if (rr == ESP_RST_POWERON) reason = 0;
    else if (rr == ESP_RST_SW) reason = 1;
    else if (rr == ESP_RST_TASK_WDT || rr == ESP_RST_WDT) reason = 2;
    else if (rr == ESP_RST_POWERON) reason = 3;
    boot_f[4] = reason;
    static uint32_t boot_seq = 0;
    const uint32_t seq = ++boot_seq;
    boot_f[5] = (uint8_t)(seq >> 24); boot_f[6] = (uint8_t)(seq >> 16);
    boot_f[7] = (uint8_t)(seq >> 8);  boot_f[8] = (uint8_t)seq;
    memset(&boot_f[9], 0, 6);
    Serial.write(boot_f, sizeof boot_f);
    Serial.printf("[B] BOOT reason=%u seq=%lu (坐标系丢失，3s 后自动标定默认发车点)\n",
                  (unsigned)reason, (unsigned long)seq);
    app_send_gyro_scale_report();   // 复位后标度回宏值：立刻上报真值，别让页面显示旧值
}
