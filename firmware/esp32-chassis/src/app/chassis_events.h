#ifndef CHASSIS_EVENTS_H
#define CHASSIS_EVENTS_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// ── 底盘 → 上位机事件帧（0xAA 0x0D 0xFE ...，单通道 USB CDC）────
// 帧打包集中在此，main 只调语义化入口。

// ARRIVED 事件帧 0x09 [reason][x_i32][y_i32][yaw_i16 0.01°]。
// reason：0=平移到位 1=转向到位 2=进展/边界/TX 安全故障（见 0x09 语义）。
// 注册给 map 层（map_set_arrived_cb）。
void app_on_arrived(uint8_t reason, int32_t x, int32_t y, int16_t yaw_c);

// ACTION_RESULT 事件帧 0x29 [action][result] —— 与 0x09 ARRIVED 平行。
// action/result 语义见 arm/task/task.h（arm_task_type_t / arm_task_result_t）。
// 由 main 注册为 manip 结果回调（manip_set_result_cb）。
void app_send_action_result(uint8_t action, uint8_t result);
// 0x32 三槽连续任务单件进度 [slot][ring]，仅代表放料步表走完。
void app_send_batch_progress(uint8_t slot, uint8_t ring);

// 站点精定位闭环结果帧 0x3B：
//   [code][iters][du_0p01px_i16][dv_0p01px_i16][df0_0p1mm_i16][dr0_0p1mm_i16]
// code 语义见 nav/station_align.h（SA_CODE_*）；iters = 已执行的修正移动次数；
// du/dv = 收尾时 KF 的残余像素误差；df0/dr0 = **首次修正量**（车体系 mm）——
// 它才是"这一程走偏了多少"的量测，跨轮次攒样本做误差辨识/收敛判据就看它。
// 事件非同步 ACK：0x16 op=0 的 ACK 只代表状态机起来了，结果看这一帧。
void app_send_station_align_report(uint8_t code, uint8_t iters,
                                   int16_t du_c, int16_t dv_c,
                                   int16_t df0_dmm, int16_t dr0_dmm);

// 卡尔曼滤波器状态帧 0x3C（1Hz，与 [KF] 日志同源）：
//   [filter_id][flags][updates_u16][x0_0p01][x1_0p01][P00_0p01][rsv]
// flags bit0=数值健康。为什么要有这一帧：KF 状态以前只能从 [KF] 文本日志里"看"，
// 桥侧没法机读——调参/收敛判据/跨轮次样本都得靠解析日志字符串，既脆又慢。
// 单位：x 与 P 都按 0.01 上报（x 是 px，P 是 px²）；P 上限 655.35，超了截断。
void app_send_kf_report(uint8_t filter_id, uint8_t flags, uint16_t updates,
                        int16_t x0_c, int16_t x1_c, uint16_t p00_c);

// 陀螺标度回读帧 0x0B [cw_i16][ccw_i16][coarse_i16]（各 ×10000）。
// 每次改完标度 / 每次 BOOT / 周期 5s 补发（开机帧常丢，见 main loop 注释）。
void app_send_gyro_scale_report(void);

// BOOT 事件帧 0x0A [reason][seq_i32]（15 字节，结构与 0x05/0x09 一致）。
// 主动通知上位机"ESP32 已启动/复位，坐标系与标定全部丢失"（reason 见 .cpp）。
// setup() 末尾调用一次，随后立即补发一帧陀螺标度真值。
void app_send_boot_report(void);

#ifdef __cplusplus
}
#endif

#endif // CHASSIS_EVENTS_H
