#include "Chassis_PID.h"

// TODO(motion-core): 本文件由运动核心实现替换（桩）。
void Chassis_PID_Init(chassis_pid_t *p, float, float, float, float, float) {
    if (p) { p->kp = p->ki = p->kd = 0.0f; p->deadband = 0.0f; p->out_limit = 0.0f;
             p->integ_limit = 0.0f; p->ek_1 = 0.0f; p->ek_sum = 0.0f; p->out = 0.0f; }
}
void Chassis_PID_Reset(chassis_pid_t *p) { if (p) { p->ek_1 = 0.0f; p->ek_sum = 0.0f; p->out = 0.0f; } }
float Chassis_PID_Update(chassis_pid_t *p, float error) { (void)p; (void)error; return 0.0f; }
