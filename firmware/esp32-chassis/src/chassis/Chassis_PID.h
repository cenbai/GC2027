#ifndef CHASSIS_CHASSIS_PID_H
#define CHASSIS_CHASSIS_PID_H

// ══ 位置式 PID（参考队 Control/PID.c 的最小实现：误差死区 + 输出限幅 + 积分分离）══
// 只服务两个环：航向环（Chassis_SetSpeed 内每拍）、视觉伺服各轴（预留）。
// 用法：Init 一次；每个固定控制拍调一次 Update(error)；返回值即输出。
// 注意：本实现的 Kd 作用在误差上（参考队同款），调用方保证每拍周期固定。

typedef struct {
    float kp, ki, kd;
    float deadband;    // |error| <= deadband 视为已到，输出 0（参考 0.5°）
    float out_limit;   // 输出对称限幅（<=0 表示不限）
    float integ_limit; // 积分分离阈值：|error| > 该值不积分（<=0 表示始终积分）
    float ek_1;        // 上拍误差
    float ek_sum;      // 积分和
    float out;         // 最近输出
} chassis_pid_t;

void  Chassis_PID_Init(chassis_pid_t *p, float kp, float ki, float kd,
                       float deadband, float out_limit);
void  Chassis_PID_Reset(chassis_pid_t *p);
float Chassis_PID_Update(chassis_pid_t *p, float error);

#endif // CHASSIS_CHASSIS_PID_H
