#ifndef CHASSIS_STEPMOTOR_H
#define CHASSIS_STEPMOTOR_H

#include <stdbool.h>
#include <stdint.h>

#include "zdt_motor.h"   // zdt_event_t（CAN 事件路由）

// ══ 四轮 ZDT 执行器（对应参考队 Hardware/StepMotor.c）══════════════
// 结构：上层只写"四轮目标 RPM"结构体；10ms 刷新任务把四轮帧带 Sync 位下发，
// 最后一条 0x00 0xFF 0x66 广播让四轮同时生效。目标未变也每拍刷新——丢一帧最多旧速 10ms。
// 轮序固定：0=左前 1=右前 2=左后 3=右后。rpm 正负号=ZDT 方向（CW/CCW），
// 具体哪一轮哪个符号由 Mecanum 逆解决定，本层不做运动学。
// 编码器：0x36 位置应答由 CAN 事件路由到 StepMotor_OnZdtEvent 写入绝对位置缓存。

void StepMotor_Init(void);     // CAN 需已由 main 初始化；使能四轮并启动 10ms 刷新任务
void StepMotor_Enable(bool on);
bool StepMotor_IsEnabled(void);

void StepMotor_SetTarget(uint8_t wheel, float rpm_signed);
void StepMotor_SetTargets(const float rpm_signed[4]);
// 四轮目标 0：刷新任务按速度 0 保持帧下发（速度模式闭环，轮子有保持力）。
void StepMotor_StopNow(void);
// 停止边界的一次性急刹（0xFE 0x98 + 广播）：0x02 STOP/动作中止用；之后仍由刷新任务保持 0 速。
void StepMotor_BrakeNow(void);

// 编码器位置：轮询 + 缓存。四轮都有新应答后 GetNewPositions 返回 true 并清标志。
void StepMotor_RequestPositions(void);
bool StepMotor_GetNewPositions(int32_t counts[4]);

// CAN 事件路由入口（0x36 位置应答 → 位置缓存；其他事件忽略）。
void StepMotor_OnZdtEvent(const zdt_event_t *ev);

#endif // CHASSIS_STEPMOTOR_H
