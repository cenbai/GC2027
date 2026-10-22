// ── 四轮 ZDT 执行器：目标结构 + 10ms 帧刷新任务 + 0x36 位置缓存 ────────────
// 职责：只做"四轮目标 RPM → ZDT 协议帧"的执行器层，以及"0x36 位置应答 → 绝对位置缓存"。
//       不做运动学（Mecanum）、不做控制算法（Chassis）、不做任何状态判定。
// 结构（对标参考队 StepMotor.c 的"控制与发送分离"）：上层只写目标结构体；10ms 刷新任务
//       把四轮速度帧带 Sync 位下发，四条全部入队后发 0x00 0xFF 0x66 广播让四轮同一拍生效。
//       目标未变也每拍刷新：丢一帧最多让该轮保持旧速 10ms。
// 轮序：0=左前 1=右前 2=左后 3=右后；CAN 地址 = {3,4,1,2}（整车接线定案，见 kWheelAddr）。
// rpm 符号：正=ZDT_CW、负=ZDT_CCW（旧实机映射；电机安装极性已由 Mecanum 并入 signed_rpm）。
// 依赖：can/zdt_motor（协议帧，CAN 须由 main 先初始化）、FreeRTOS。
// 禁止：心跳、停止重发机制、残留自愈、读数自检、统计上报——刷新任务的每拍下发就是唯一机制。

#include "StepMotor.h"

#include <Arduino.h>
#include <math.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "Chassis_Config.h"

// 轮下标 → ZDT CAN 地址（LF/RF/LR/RR）。属整车接线拓扑（实机 2026-08-20 定案），
// 不是可调参数；换电机/接线后必须逐轮点动重新核对。
static const uint8_t kWheelAddr[4] = {3, 4, 1, 2};

// 目标结构：控制任务（或阻塞动作）写、刷新任务读；一把临界区保护整个四元组，
// 保证刷新拍看到的是同一时刻的四轮目标（不会出现"新左轮 + 旧右轮"的撕裂组合）。
static portMUX_TYPE s_target_mux = portMUX_INITIALIZER_UNLOCKED;
static float s_target_rpm[4];

// 四轮绝对位置缓存：CAN 事件回调（CAN RX 任务）写、里程计任务读。
static portMUX_TYPE s_pos_mux = portMUX_INITIALIZER_UNLOCKED;
static int32_t s_pos_counts[4];
static bool s_pos_new[4];

static volatile bool s_enabled = false;
static bool s_task_started;   // 初始化幂等：重复 Init 不再建任务

// ── 刷新任务的一拍：四轮各一帧（带 Sync 位）→ 四条都入队才发广播同步 ──────
// 零目标也走速度帧（0xF6 rpm=0，Sync=1）：速度模式闭环把轮速钉在 0，静止时轮子
// 有保持力（可精确摆放/推动小车），且不产生任何自转。0xFE 0x98 是协议定义的
// "立即停止"（急刹），从巡航速按曲线减速要秒级，不能当零速保持用——只在动作/STOP
// 边界由 StepMotor_BrakeNow() 发一次。
// 刷新任务对目标（含零目标）一视同仁：每拍下发当前目标，丢一帧最多旧速 10ms。
static void stepmotor_refresh_once(void) {
    float rpm[4];
    portENTER_CRITICAL(&s_target_mux);
    memcpy(rpm, s_target_rpm, sizeof rpm);
    portEXIT_CRITICAL(&s_target_mux);

    bool all_sent = true;
    for (int i = 0; i < 4; i++) {
        const float r = rpm[i];   // 幅度上限由唯一调用方 Mecanum 等比限幅（WHEEL_MAX_RPM）
        const uint16_t mag = (uint16_t)lroundf(fabsf(r));
        // 零目标 = 速度 0 的保持帧（不是 0xFE 急停）：闭环把轮速钉在 0，
        // 静止时轮子不被轻易推动/滚动——精确摆放小车需要这个保持力。
        all_sent = zdt_set_speed(kWheelAddr[i], r > 0.0f ? ZDT_CW : ZDT_CCW,
                                 mag, MOTOR_ACCEL, true) && all_sent;
    }
    // 任一帧没入队就本拍不广播：四轮保持上一拍速度，下一拍重发全部目标（不清任何标志）。
    if (all_sent) zdt_sync_trigger();
}

static void stepmotor_refresh_task(void *arg) {
    (void)arg;
    TickType_t last_wake = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(MOTOR_REFRESH_MS));
        // 未使能时驱动器不执行速度帧，不发无效流量；使能后下一拍自动接上当前目标。
        if (!s_enabled) continue;
        stepmotor_refresh_once();
    }
}

void StepMotor_Init(void) {
    if (s_task_started) return;
    portENTER_CRITICAL(&s_target_mux);
    memset(s_target_rpm, 0, sizeof s_target_rpm);
    portEXIT_CRITICAL(&s_target_mux);
    portENTER_CRITICAL(&s_pos_mux);
    memset(s_pos_counts, 0, sizeof s_pos_counts);
    memset(s_pos_new, 0, sizeof s_pos_new);
    portEXIT_CRITICAL(&s_pos_mux);

    // 四轮使能：不做逐台 3A 自检/回读（状态判定不属于执行器结构）。
    for (int i = 0; i < 4; i++) zdt_set_enable(kWheelAddr[i], true, false);
    s_enabled = true;

    s_task_started = xTaskCreatePinnedToCore(stepmotor_refresh_task, "stepmotor", 4096,
                                             NULL, 5, NULL, 1) == pdPASS;
}

void StepMotor_Enable(bool on) {
    for (int i = 0; i < 4; i++) zdt_set_enable(kWheelAddr[i], on, false);
    s_enabled = on;
}

bool StepMotor_IsEnabled(void) { return s_enabled; }

void StepMotor_SetTarget(uint8_t wheel, float rpm_signed) {
    if (wheel > 3) return;
    portENTER_CRITICAL(&s_target_mux);
    s_target_rpm[wheel] = rpm_signed;
    portEXIT_CRITICAL(&s_target_mux);
}

void StepMotor_SetTargets(const float rpm_signed[4]) {
    if (rpm_signed == NULL) return;
    portENTER_CRITICAL(&s_target_mux);
    memcpy(s_target_rpm, rpm_signed, sizeof s_target_rpm);
    portEXIT_CRITICAL(&s_target_mux);
}

void StepMotor_StopNow(void) {
    static const float zero[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    StepMotor_SetTargets(zero);
}

// 停止边界的一次性急刹（0xFE 0x98，四轮 Sync + 广播）：只用于 0x02 STOP/动作中止，
// 让"软件说停"立刻停；之后的刷新拍继续发速度 0 保持帧。常态零速不走这里。
void StepMotor_BrakeNow(void) {
    for (int i = 0; i < 4; i++) zdt_stop(kWheelAddr[i], true);
    zdt_sync_trigger();
}

void StepMotor_RequestPositions(void) {
    for (int i = 0; i < 4; i++) zdt_read_position(kWheelAddr[i]);
}

bool StepMotor_GetNewPositions(int32_t counts[4]) {
    if (counts == NULL) return false;
    bool all_new = true;
    portENTER_CRITICAL(&s_pos_mux);
    for (int i = 0; i < 4; i++) {
        if (!s_pos_new[i]) {
            all_new = false;
            break;
        }
    }
    if (all_new) {
        for (int i = 0; i < 4; i++) {
            counts[i] = s_pos_counts[i];
            s_pos_new[i] = false;   // 取走即清；缺任一轮本拍不清，等下一条应答补齐
        }
    }
    portEXIT_CRITICAL(&s_pos_mux);
    return all_new;
}

void StepMotor_OnZdtEvent(const zdt_event_t *ev) {
    if (ev == NULL) return;
    if (ev->type != ZDT_EVENT_SIGNED_U32 || ev->function != 0x36) return;
    int wheel = -1;
    for (int i = 0; i < 4; i++) {
        if (kWheelAddr[i] == ev->addr) {
            wheel = i;
            break;
        }
    }
    if (wheel < 0) return;
    const int32_t counts = ev->value.signed_u32.negative
                               ? -(int32_t)ev->value.signed_u32.magnitude
                               : (int32_t)ev->value.signed_u32.magnitude;
    portENTER_CRITICAL(&s_pos_mux);
    s_pos_counts[wheel] = counts;
    s_pos_new[wheel] = true;
    portEXIT_CRITICAL(&s_pos_mux);
}