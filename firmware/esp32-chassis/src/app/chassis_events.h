#ifndef CHASSIS_EVENTS_H
#define CHASSIS_EVENTS_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// ── 底盘 → 上位机上报帧（线上 16B：AA 0E FE <cmd> + 11B 数据 + CRC8）──────
// 帧格式见 link/link.h：len 字段 = payload + 1（含 CRC），CRC 覆盖 len 字节 + payload。
// 桥侧 protocol.py 的 split_reports_ex() 按帧内 len + CRC 切帧并要求每帧 payload
// 定长 13B（REPORT_LEN=16）：CRC 不对的帧直接丢，长度的定长性仍由本文件保证。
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

// 0x3D 姿态原始观测（转向误差标定的观测通道）：
// [yaw_imu_mrad_i32][yaw_enc_mrad_i32][rate_cdps_i16][flags]（11B 用满）
// flags bit0 = Chassis_IsMoving。两条航向通道独立上报，不在固件里做任何换算。
void app_send_attitude_report(void);
// 0x44 SHAKE：IMU 加速度口径的晃动统计（窗口去直流 RMS / 峰峰值，单位 mg）。
void app_send_shake_report(void);
// 0x45 MOTOR_PID：四轮 ZDT 内部 PID（13B 定长约定装不下 3×u32 ⇒ 每台分两帧）：
//   sub=0: [idx][kp u32][ki u32]
//   sub=1: [idx][kd u32]
void app_send_motor_pid_report(uint8_t idx, uint32_t kp, uint32_t ki, uint32_t kd);

// 0x3E 三环点集误差（0x18 op=1 的结果）：
// [dpsi_cdeg_i16][dx_dmm_i16][dy_dmm_i16][rmse_dmm_i16][flags][2×0]
// dpsi 与 Imu_YawRad 同号（逆时针为正）；dx/dy 是**臂系**位移（臂轴↔车体轴旋转未标定，
// 只比模长/趋势）；flags bit0 = 拟合有效。
void app_send_turnmeas_report(int16_t dpsi_cdeg, int16_t dx_dmm, int16_t dy_dmm,
                                     int16_t rmse_dmm, uint8_t flags);

// 0x3B 站点精定位结果：[code][iters][du_i16 0.01px][dv_i16][df0_i16 0.1mm][dr0_i16]
// code/iters/du/dv/df0/dr0 语义见 chassis/Chassis.h 的 chassis_align_result_t。
void app_send_align_report(uint8_t code, uint8_t iters,
                                   int16_t du_c, int16_t dv_c,
                                   int16_t df0_dmm, int16_t dr0_dmm);


#ifdef __cplusplus
}
#endif

#endif // CHASSIS_EVENTS_H
