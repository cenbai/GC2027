// ══ 位置式 PID（误差死区 + 输出限幅 + 积分分离）═══════════════════════════
// 职责：SISO 位置式 PID；只服务航向环（控制任务每 2ms 一拍）与视觉伺服轴（预留）。
// 契约：调用方保证固定周期调用 Update —— Kd 直接作用在"每拍误差差"上（参考队同款），
//       不吃 dt；deadband 内输出 0 并清微分历史；out_limit>0 时输出对称限幅。
// 禁止：不做抗饱和回算、不做滤波、不做状态/配额/结果码——这里只有公式。
#include "Chassis_PID.h"

#include <math.h>

void Chassis_PID_Init(chassis_pid_t *p, float kp, float ki, float kd,
                      float deadband, float out_limit) {
    if (p == NULL) return;
    p->kp = kp;
    p->ki = ki;
    p->kd = kd;
    p->deadband = (deadband < 0.0f) ? -deadband : deadband;
    p->out_limit = out_limit;
    p->integ_limit = 0.0f;   // 0 = 不分离；航向环 Ki=0，用不到积分分离
    p->ek_1 = 0.0f;
    p->ek_sum = 0.0f;
    p->out = 0.0f;
}

void Chassis_PID_Reset(chassis_pid_t *p) {
    if (p == NULL) return;
    p->ek_1 = 0.0f;
    p->ek_sum = 0.0f;
    p->out = 0.0f;
}

float Chassis_PID_Update(chassis_pid_t *p, float error) {
    if (p == NULL) return 0.0f;

    // 死区：|e| ≤ deadband 视为已到，输出 0（航向环的"到点"判据，参考 0.5°）。
    // 同时把上拍误差清 0：否则下一次出带时 Kd 项会拿死区前的旧误差算差分，
    // 在出带第一拍多踢一脚（参考队原公式正是这个行为，这里显式消掉）。
    if (fabsf(error) <= p->deadband) {
        p->ek_1 = 0.0f;
        p->out = 0.0f;
        return 0.0f;
    }

    // 积分分离：integ_limit>0 时只在 |e| ≤ 阈值内累加，防大误差下积分饱和。
    if (p->integ_limit <= 0.0f || fabsf(error) <= p->integ_limit) {
        p->ek_sum += error;
    }

    // 位置式：OUT = Kp·e + Ki·Σe + Kd·(e − e_prev)。
    p->out = p->kp * error + p->ki * p->ek_sum + p->kd * (error - p->ek_1);
    p->ek_1 = error;

    // 输出对称限幅：航向环的 ω 限幅（YAW_MAX_DPS=180°/s）走这里。
    if (p->out_limit > 0.0f) {
        if (p->out > p->out_limit) p->out = p->out_limit;
        else if (p->out < -p->out_limit) p->out = -p->out_limit;
    }
    return p->out;
}
