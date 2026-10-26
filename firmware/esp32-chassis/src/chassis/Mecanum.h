#ifndef CHASSIS_MECANUM_H
#define CHASSIS_MECANUM_H

#include <stdbool.h>
#include <stdint.h>

// ══ 麦轮：逆解 + 轮编码器里程计（对应参考队 CarBody/Mecanum.c）══
// 车体系：+X=车头前、+Y=车体左；ω_ccw 逆时针为正。
// 本模块只做运动学换算：速度命令 → 四轮目标；四轮增量 → 车体系位移。
// 场地系位姿积分与标定在 Map 模块（本模块不知道场地坐标）。

// 使能四轮 + 清里程计基准；启动 20ms 编码器轮询任务。
bool Mecanum_Init(void);

// 逆解并写四轮目标。零速 = 停车。超出轮速上限时等比限幅。
void Mecanum_Drive(float vx_f_mm_s, float vy_l_mm_s, float omega_ccw_dps);
void Mecanum_Stop(void);

// 取车体系位移增量（mm）：四轮新编码器读数齐后累加，取走即清零（单消费者口径）。
// 无新数据返回 false。多消费者请用下面的 seq/cursor 接口。
bool Mecanum_TakeDelta(float *dx_f_mm, float *dy_l_mm);

// 增量序列号：每产生一组新里程增量 +1。多消费者各持自己的 cursor，互不吞数据。
uint32_t Mecanum_DeltaSeq(void);
// 读取 cursor 之后的所有增量并聚合（mm，车体系 +X 前 / +Y 左），cursor 推进到当前 seq。
// 返回 true = 有新增量；cursor 落后超过环形缓冲容量（64 组）时只保留最新 64 组（如实丢最旧）。
bool Mecanum_ReadDelta(uint32_t *cursor, float *dx_f_mm, float *dy_l_mm);

// 清里程计（四轮位置基准重新锁存；位姿重锚时由 Map 调用）。轮速航向同时清零。
void Mecanum_ResetOdom(void);

// 轮速运动学航向（rad，逆时针为正，与 Imu_YawRad 同号）：旋转分量位移 / 等效转向半径累加。
// 与 IMU 是两条独立通道（0x3D 姿态观测同时上报），供转向误差/KF 标定对比——
// 它证不了陀螺标度，但能给出"轮子以为转了多少"的独立口径。
float Mecanum_EncYawRad(void);

#endif // CHASSIS_MECANUM_H
