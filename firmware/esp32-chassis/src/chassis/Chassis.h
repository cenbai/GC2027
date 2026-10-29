#ifndef CHASSIS_CHASSIS_H
#define CHASSIS_CHASSIS_H

#include <stdbool.h>
#include <stdint.h>

#include "Chassis_Path.h"   // chassis_wp_t（连续路径执行）

// ══ 底盘运动原语 + 2ms 控制任务（对应参考队 zpclyn CarBody/Chassis.c）══
// 结构：世界系速度 →（实测航向旋到车体）→ 麦轮逆解；航向 PID 输出的 ω 叠加进四轮。
// 所有阻塞动作 = 一次调用、内部 2ms 一拍推进；期间控制任务照常运行。
// 坐标系与单位见 docs/底盘固件架构与编码规范.md §五：
//   场地系 x 右 y 下；航向 = 车头场地视觉角度（0=东 90=南 180=西 270=北）；
//   ω_ccw 逆时针为正（d(heading)/dt = -ω）。
// 依赖：Mecanum（逆解/里程计）、StepMotor（执行）、Imu（航向）、Map（位姿）、arm_cam（视觉）。
//
// ── 航向链路生命周期（全固件唯一规则；与 Imu.h / Map.h 同一条）──────────
// 1) IMU yaw 零位只在 Imu_Init（开机）建立；运行时不重置、不重采零位
//    （0x11/0x12 只改零偏/标度模型，不属于重锚）。
// 2) 场地航向基准（Map heading origin）只在三处写：Map_Init（开机播种）、
//    Map_CalibrateHeading（0x06 带航向 = 整机 odom 重置）、**站点事务**（到站后按三环量测
//    真值把基准纠回站点航向；用户 2026-10-29 裁决）。两参数 0x06 只锚位置。
// 3) 本文件的航向目标只在开机播种、动作命令（SetHeading/TurnTo/TurnBy/路径计划）
//    与 0x06 带航向（main 传命令值）写。**动作结束、停车、校准都不得用实测航向
//    重定义目标**——参考队 Chassis_AnglePID.Need_Value 只累加命令增量，从不取实测。
// 4) 航向环只在动作进行中存在：动作设置点置"动作驱动"、Chassis_Stop 清除；空闲四轮
//    零速、不跑 PID（等价参考队把 PID 写在动作 while 内，动作结束即停表）。
//    不设时间窗/新鲜度/阈值门限。

// 站点精定位结果（0x3B 上报字段）。
typedef struct {
    uint8_t code;          // 0=进精度带 1=未完成（无视觉/超时/被 STOP；残余如实上报）
    uint8_t iters;         // 已执行的修正移动次数
    float   du_px, dv_px;  // 收尾残余像素误差
    float   df0_mm, dr0_mm;// 首次修正量（车体系：f 车头前 / r 车体右）
} chassis_align_result_t;

// 初始化并启动 2ms 控制任务。需在 StepMotor/Imu/Map 初始化之后调用。
bool Chassis_Init(void);

// ── 动作设置点（命令任务写、控制任务每拍读）──────────────────────
// 世界系速度（mm/s）。航向目标保持当前值：动作不重取实测、不覆写目标。
// 控制任务把速度按实测航向旋到车体，叠加航向 PID 的 ω 后交 Mecanum_Drive。
void  Chassis_SetSpeed(float vx_field_mm_s, float vy_field_mm_s);
// 路径执行专用设置点：多一个参考航向与航向速率前馈（deg/s）。
// 控制任务输出 ω_ccw = −(PID(航向误差) + 航向速率)：腿内转向段用前馈消掉跟踪滞后。
void  Chassis_SetPathSetpoint(float vx_field_mm_s, float vy_field_mm_s,
                              float heading_deg, float heading_rate_dps);
// 只保航向（速度 0）：写绝对航向目标（命令值，不取实测）。
void  Chassis_SetHeading(float heading_hold_deg);
// 动作结束边界：速度目标清零、停航向环（下一刷新拍四轮收 0 RPM）。
// **不覆写航向目标**：停止不是重锚事件。
void  Chassis_Stop(void);
bool  Chassis_IsMoving(void);

// 角度归一到 (-180, 180]。
static inline float Chassis_Wrap180(float d) {
    while (d > 180.0f)  d -= 360.0f;
    while (d <= -180.0f) d += 360.0f;
    return d;
}

// ── 阻塞动作返回值：true=正常完成；false=被用户 STOP / 硬件无数据中止（电机已停）──
// 按世界系速度 (vx, vy) 平移 dist_mm；期间保持当前航向目标（不重取实测）。dist<=0 直接返回 true。
// 速度律 = min(正弦起步前馈, √(2·MOVE_BRAKE_MARGIN·MOTOR_ACC_MM_S2·剩余距离))（距离域刹车包线）；
// **完成判据 = 轮里程位置到目标**（|剩余距离| ≤ MOVE_END_TOL_MM），不是墙钟到点。
bool Chassis_MoveOnce(float vx_field_mm_s, float vy_field_mm_s, float dist_mm);
// 地图系点到点移动（保持当前航向目标）。方向/距离由 Map 当前位姿算得（位姿只作规划输入）。
bool Chassis_MoveTo(int32_t x_mm, int32_t y_mm, uint16_t speed_mm_s);
// 车体系相对平移（0x01 MOVE）：dx=车头前、dy=车体左；保持当前航向目标。
bool Chassis_MoveBody(int32_t dx_mm, int32_t dy_mm, uint16_t speed_mm_s);
// 转到场地系绝对航向（deg）。目标只写一次；到位判据：误差连续 YAW_SETTLE_TICKS 拍进死区；
// 唯一中止 = IMU 样本停更 > IMU_STALE_ABORT_MS（传感器故障）。
bool Chassis_TurnTo(float heading_deg);
// 相对转 delta_deg（正=航向角增大，即物理顺时针/右转）：在"当前航向目标"上累加，
// 不从实测航向重算（参考队 Need_Value += Delta_Angle）。
bool Chassis_TurnBy(float delta_deg);
// 连续路径执行（0x0C PATH_LEG）：一条腿的点位序列（场地系），内部用 Chassis_Path
// 编译成时间参数化计划并逐拍执行；腿内不停车。位置 = C2 连续曲线（折线 + 内点 κ 连续
// 圆角，无曲率阶跃）；航向与平移切线**解耦**（mecanum 边走边转，梯形 ω，∫ωdt=Δψ）。
// 起始位姿取 Map_Pose 当前值（位姿只作规划输入）。
// 0x0C 帧不带到站航向/窗口 ⇒ 本入口用默认口径：到站航向=末段方向，旋转窗口占整腿弧长，
// 腿末留 PATH_RUN_TAIL_FRAC(5%) 弧长恒航向（w0=0, w1=0.95）以保证腿末航向已收敛。
// 电机已停后返回：
//   0 = 正常走完（main 回 ARRIVED(0)）；
//   1 = 被用户 0x02 STOP 中止（main 不回 ARRIVED，桥按 STOP epoch 收尾）；
//   2 = 无法执行：几何退化/无法成弧，或 IMU 样本停更 > IMU_STALE_ABORT_MS
//       （main 回 ARRIVED(2)，桥按"本腿失败"如实中止序列——这是错误上报，不是安全门）。
int Chassis_RunPath(const chassis_wp_t *wps, uint8_t n, uint16_t speed_mm_s);

// 连续路径 + 指定到站航向与转向窗口（w0/w1 为占该腿**弧长**比例，[0,1]；被 tail_mm 截断）。
// 与 Chassis_RunPath 的唯一区别：航向剖面按 h_start→end_h 在窗口内连续转完，
// 到站航向与"在宽区转"的窗口都由规划器决定，不再固定成"末段方向"。
// 按弧长而不是时间：宽区/窄区是几何量，路线层在 S 空间直接算出可用弧长区间。
int Chassis_RunPathTo(const chassis_wp_t *wps, uint8_t n, uint16_t speed_mm_s,
                      float end_h_deg, float tail_mm, float w0, float w1);

// 站点视觉精定位（0x16）：测环心像素 → J 反解车体系位移 → 走一步 → 再测，
// 进 ALIGN_TOL_MM 收手；唯一中止 = 视觉无新测量（ALIGN_FRAME_TIMEOUT_MS）或被 0x02 STOP
//（不设整段累计时长门/迭代上限：不收敛不是固件放弃的理由）。
// 结果写 out（可为 NULL）。返回 true=code 0（进带）；false=code 1（未完成，残余如实写在 out）。
bool Chassis_AlignRing(chassis_align_result_t *out);

// ── STOP 请求（USB RX 任务调用；阻塞动作每拍检查）──────────────
void Chassis_RequestStop(void);
void Chassis_ClearStopRequest(void);

// ── 0x16 精定位参数运行时修改（RAM；复位回默认）────────────────
// id：0..3=J 四元，4=tol(mm)，5=speed(mm/s)。
bool Chassis_AlignSetParam(uint8_t id, float value);

#endif // CHASSIS_CHASSIS_H
