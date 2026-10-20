#ifndef CHASSIS_EVENTS_H
#define CHASSIS_EVENTS_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// ── 底盘 → 上位机上报帧（0xAA 0x0D 0xFE <cmd> + 11B 数据，15 字节定长）──
// 桥侧 protocol.py 的 split_reports_ex() 按硬编码帧头白名单 + REPORT_LEN=15
// 定长切帧：少一个字节就会被当文字日志丢进 junk。故本文件每帧 payload 恒 13B。
// 帧打包集中在此，main 只调语义化入口。

// 0x05 状态帧：[x_i32 mm][y_i32 mm][heading_i16 0.01°][flags]
// flags bit0=moving bit1=calibrated bit2=radar_pose_ok（舵机确定位，雷达外参成立）。
void app_send_status(void);

// 0x09 ARRIVED：[reason][x_i32][y_i32][heading_i16 0.01°]
// reason：0=平移动作正常完成 1=转向动作正常完成；被用户 STOP 打断的动作不发本帧。
void app_on_arrived(uint8_t reason, int32_t x_mm, int32_t y_mm, int16_t heading_cdeg);

// 0x0A BOOT：[reason][seq_i32]（11B 数据 = reason+seq+7×0）。
// setup() 末尾发一次：告诉上位机"已启动/复位，坐标系为默认播种值"。
void app_send_boot_report(void);

// 0x0B 陀螺标度真值：[scale_i16 ×10000][9×0]。
// 改完标度 / BOOT 时回读，之后状态帧任务每 5s 补发（开机帧常丢）。
void app_send_gyro_scale_report(void);

// 0x3B 站点精定位结果：[code][iters][du_i16 0.01px][dv_i16][df0_i16 0.1mm][dr0_i16]
// code/iters/du/dv/df0/dr0 语义见 chassis/Chassis.h 的 chassis_align_result_t。
void app_send_align_report(uint8_t code, uint8_t iters,
                                   int16_t du_c, int16_t dv_c,
                                   int16_t df0_dmm, int16_t dr0_dmm);


#ifdef __cplusplus
}
#endif

#endif // CHASSIS_EVENTS_H
