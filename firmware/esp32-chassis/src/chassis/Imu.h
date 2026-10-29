#ifndef CHASSIS_IMU_H
#define CHASSIS_IMU_H

#include <stdbool.h>
#include <stdint.h>

// ══ 航向：IWT603 纯陀螺 Z 轴积分（参考 zpclyn HWT101 方案）══════════
// 规则：开机静止采零偏（IMU_BIAS_MS 窗口均值，无静止判据/无重试循环）→ 陀螺角速度
// 投影到重力垂直轴 → 扣零偏后积分成航向（rad）。上电时车必须静止是使用规范。
// 物理逆时针为正（右手 +Z）；与场地视觉航向的关系：heading = 航向基准 - 本角度（Map 负责换算）。
// 禁用磁力计融合（车体固有磁场不可用）。航向开机起连续累积、永不重置；
// 绝对航向目标由 Chassis_TurnTo 闭环吸收残差，不靠重锚。
//
// 航向链路生命周期（全固件唯一规则；与 Chassis.h / Map.h 同一条）：
//   · yaw 零位只在 Imu_Init（开机）建立；运行时不重置、不重采零位；
//     0x11/0x12 只改零偏/标度模型，不属于重锚；
//   · "场地朝向↔yaw"的映射只在开机、0x06 带航向（整机 odom 重置）、站点事务（按三环
//     量测真值纠回站点航向）三处覆写；
//   · 控制目标与航向环归 Chassis：目标只由命令/开机/odom 重置写，航向环只在动作
//     期间出力（空闲不跑 PID）——用结构（动作边界）保证，不用时间窗/门限。
// 运行时标度 0x12 只存 RAM；0x0B 回读真值。

bool  Imu_Init(void);        // 初始化设备并启动采样/积分任务（含开机零偏窗口）
float Imu_YawRad(void);      // 纯陀螺积分（rad，逆时针为正，连续无回绕）
float Imu_RateDps(void);     // 垂直轴角速度（deg/s，零偏已扣；航向环 D 项用）
bool  Imu_Ok(void);          // 已收到过有效样本
uint32_t Imu_LastSampleMs(void); // 最近一次有效陀螺样本的 millis（航向环的传感器故障判据）
// 0x11：IMU 官方零偏校准（车必须完全静止）——读回模块 GZOFFSET → 增量写 → 回读校验 → 重采软件零偏。
// 只有本命令动模块寄存器；零偏窗未结算（无可用残差）时拒绝写入，绝不把 0 写进模块。
bool  Imu_CalibrateGyro(void);
// 重采软件零偏窗（IMU_BIAS_RECAL_MS；0x03/0x06 这类"操作者声明静止"的手势）：只重采软件零偏，
// 不写模块寄存器。重采期间用旧零偏**继续积分**，窗满原子切换（旧写法窗内不积分 ⇒ 0x06 后
// 首个动作前 ~1.1s 转角丢失，而桥只等 0.4s）。唯一零偏权威 = 本软件零偏。
// 零偏不是常量：所有零偏窗都必须通过"有效窗"判据（样本数 + 窗内极差）才结算，否则作废重开；
// 结算后在**线微调**（IMU_BIAS_TRACK_MS×K）持续把零偏推向传感器真实零点，使它脱离模块
// 1 LSB=0.061dps=3.66°/min 的量化栅格并跟随慢漂。冻结常量 ⇒ 静止 yaw 恒速膨胀。
bool  Imu_BiasRestart(void);
// 零偏窗结算计数：每次窗满 +1。KF 侧据此把"零偏残差"状态归零（同一物理量只允许一个权威）。
uint32_t Imu_BiasGeneration(void);
// 当前生效的软件零偏（deg/s，诊断/日志用）。
float Imu_BiasDps(void);
void  Imu_SetScale(float scale); // 0x12：陀螺标度（单一全局量）
float Imu_GetScale(void);

#endif // CHASSIS_IMU_H
