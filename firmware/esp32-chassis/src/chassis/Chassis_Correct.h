#ifndef CHASSIS_CHASSIS_CORRECT_H
#define CHASSIS_CHASSIS_CORRECT_H

#include <stdbool.h>
#include <stdint.h>

#include "chassis/Chassis.h"       // chassis_align_result_t

// ══ 到站纠偏（锚定）：把移动中攒下的位置偏移与航向偏移都纠回正确值 ══
// 职责：给 0x1A / 0x1B **共用的一次调用**——到站后按站点表判定"这站有没有真值"：
//   · 没有真值（has_ring=0）⇒ 什么都不做（没有真值就没有可纠的东西，只管走）；
//   · 有真值 ⇒ 把位置与航向两笔偏移都纠回正确值，并让基准记住纠正结果。
//   为什么与执行链路无关：两条链路都会攒误差，到有真值的站点一律清零；不清零，下一段就从
//   错位姿出发（用户 2026-10-29 裁决：锚定属于"到站"语义，与走哪条路无关）。
// 顺序 = 桥侧验证过的 _anchor_station（**不得改序**）：
//   ① 摆 0x16 标定观测位姿（J/参考像素只在该位姿成立）
//   ② 0x16 像素伺服：位置纠偏 + 成功后按站点标称重播种位置/odom
//   ③ 0x20 三环批量定位（航向真值来源）
//   ④ 0x17 量测 → 0x06 声明航向基准 → 0x08 转到站点航向
//   ⑤ 收尾：按站点标称落基准（位置+航向一起，等价原 0x06 三参数那一步）
// 实现只做**顺序编排与落基准**：几何/控制/真值换算全部复用既有已验证链路
//   （Chassis_AlignRing / est/Station_Heading / Mecanum / Map / arm 公开门面），不复制公式。
// 依赖：Chassis（转向、像素伺服）、Map（重锚、航向基准）、Chassis_Route（站点表 + has_ring）、
//       est/Station_Heading（三环线角）、manip/arm 的公开门面（观测位姿、三环定位、环位姿）。
// 禁止：选路/路径/速度决策；协议帧收发（上报由调用方做）；重试/配额/稳定窗/失败分级。
// 返回：true = 已纠回正确位姿（或该站无真值，无需纠）；false = 真实失败（调用方如实上报）。

// 模块初始化（开机一次）：装入三环航向参考线角常量。
void Chassis_Correct_Init(void);

// 到站统一入口（0x1A / 0x1B 共用）：调用一次即完成锚定行为。
bool Chassis_Correct_StationArrive(uint8_t station_id);

// 0x16 op0 的核：像素伺服 + 成功后按站点标称重播种位置/odom（命令路径与到站事务共用一份）。
bool Chassis_Correct_AlignStation(chassis_align_result_t *res);

// 0x17 的量测核：读三环 → 线角/质量校验 → 绝对航向误差 e 与真值 h_true（附诊断量）。
// 纯量测：不写基准、不动车、不喂 KF（喂 KF 由命令路径自己做）。
// 返回 false = 三环不足 / 线退化 / 量测不合格（此时不写任何出参）。
bool Chassis_Correct_MeasureHeading(float target_deg, float *e_deg, float *h_true_deg,
                                    float *psi_deg, float *p32_mm, float *p21_mm,
                                    float *coll_mm);

// 0x17 的参考线角标定（RAM）：车按站点摆正时测一次后写入。
void Chassis_Correct_SetHeadingRef(float ref_psi_deg);

// 读 arm action=8 交付的三条已验证环位姿（臂系平面坐标 mm），返回条数 0..3。
// 0x17 / 0x18 / 到站事务共用（几何换算只在 arm 门面内，本模块不复制半径公式）。
uint8_t Chassis_Correct_RingPoints(float *px, float *py);

#endif // CHASSIS_CHASSIS_CORRECT_H
