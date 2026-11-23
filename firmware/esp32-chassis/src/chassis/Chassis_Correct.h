#ifndef CHASSIS_CHASSIS_CORRECT_H
#define CHASSIS_CHASSIS_CORRECT_H

#include <stdbool.h>
#include <stdint.h>

#include "chassis/Chassis.h"       // chassis_align_result_t

// ══ 站点事务：到站量测（位置 + 本站三环位姿）与离站纠正（航向）════════════
// 为什么分两段（用户 2026-10-31 裁决"先位置、再航向"）：
//   环位姿在**同一车体姿态**下测、也在**同一车体姿态**下用（本站放料 / 回取都在转向之前），
//   航向纠正的物理转身排在那些动作之后。转向会改变臂系里环的方位（实测：车转 +11.78° 时
//   三环线角同向 +11.05°），转向前的环位姿在转向后不再成立 —— 环位姿的有效期就是"本次
//   停靠、车身未动"。因此不做任何跨转向的坐标换算，也不引入任何转向几何常量。
// 顺序（**不得改序**）：
//   到站  ① 摆 0x16 标定观测位姿（J/参考像素只在该位姿成立）
//         ② 0x16 像素伺服：位置纠偏 + 成功后按站点标称重播种位置/odom
//         ③ 本站三环位姿一次建立（arm 门面）：环2 精定位（入口=0x16 观测构型，就地）
//            → 环3 精定位（入口=环2 实测 + 环心距 + 环线参考角）→ 环1 实测（入口=P2+150·û 递推种子）→ 三环共线等距自检/约束纠偏
//         **①②③ 是三环位姿的唯一入口**（同一个函数：Chassis_Correct_RingsEntry）；
//         三环没有"示教位姿入口"，也不能跳过 0x16 单独定位（环位姿在臂系，必须带车体位姿）。
//   动作  桥发 0x20 action=7/11：全程消费同一套环位姿（车身不动，无需复测）
//   离站  ④ 环2/环3 两点定线 → 航向真值 → Map 落航向基准 → TurnTo 站点航向
//         ⑤ 收尾：按站点标称落基准（位置+航向一起，等价原 0x06 三参数那一步）
// 实现只做**顺序编排与落基准**：几何/控制/真值换算全部复用既有已验证链路
//   （Chassis_AlignRing / est/Station_Heading / Mecanum / Map / arm 公开门面），不复制公式。
// 依赖：Chassis（转向、像素伺服）、Map（重锚、航向基准）、Chassis_Stations（站点表 + has_ring）、
//       est/Station_Heading（环线两点定线）、manip/arm 的公开门面（观测位姿、三环位姿、环坐标）。
// 禁止：选路/路径/速度决策；协议帧收发（上报由调用方做）；重试/配额/稳定窗/失败分级。
// 返回：true = 已完成（或该站无真值，无需做）；false = 真实失败（调用方如实上报）。

// 模块初始化（开机一次）：装入环线参考方向常量、清离站待办。
void Chassis_Correct_Init(void);

// 到站入口（0x1B 调用）：位置重锚 + 本站三环位姿，并记下"待离站纠正"。
// align_out：到站段内部那次 0x16 的结果（0x3B 的字段来源），由调用方上报 ——
// 与 0x16 命令路径同样"桥侧可见"。该站没有真值（has_ring=0）时不跑 0x16，
// 出参 code 置 0xFF 表示"本次没有精定位结果"，调用方不要发 0x3B。
// flags：0x1B 的到站标志（bit0 = 本站环位姿**只认物料框**：暂存区码垛批次，环已被上一批
// 物料压住；其余位保留）。
bool Chassis_Correct_StationArrive(uint8_t station_id, uint8_t flags, chassis_align_result_t *align_out);

// **三环位姿的唯一入口**（0x20 action=8 调用；到站段 ①②③ 与之共用同一份实现）：
// 摆 0x16 观测构型 → 0x16 像素伺服（有站点 latch 就重锚位置）→ 本站三环位姿。
// 车会被 0x16 推动 ⇒ 本次停靠的"待离站纠正"作废（与 0x16 op0 同语义）。
// true = 环表 3/3 就绪；false = 真实失败（未校准/摆位被拒/未进带/环2 或环3 实测失败）。
// align_out = 0x16 那一步的结果（0x3B 的字段来源）；调用方负责上报，
// 这样"位置纠正"在桥侧始终可见（原先只有 0x16 命令路径上报，入口内部调用不可见）。
bool Chassis_Correct_RingsEntry(chassis_align_result_t *align_out);

// 离站纠正（0x1B 入口调用）：两点定线纠航向 + 转身 + 落站点标称。
// 没有待纠正的站点时直接返回 true。只纠一次，失败如实返回 false。
bool Chassis_Correct_StationDepart(void);

// 运动命令（0x01/0x04/0x07/0x08/0x0C）使"本次停靠"作废 ⇒ 清掉待离站纠正。
// 为什么必须清：环表只属于那次停靠的车体位姿，车动过再用它量航向就是把错位姿当量测。
void Chassis_Correct_CancelDepart(void);

// 0x16 op0 的核：像素伺服 + 成功后按站点标称重播种位置/odom（命令路径与到站事务共用一份）。
bool Chassis_Correct_AlignStation(chassis_align_result_t *res);

// 航向量测核（0x17 命令与离站纠正共用）：读本站环表的环2/环3 → 两点定线 → 环心距校验
// → 绝对航向误差 e 与真值 h_true（附 psi/pitch 诊断量）。
// 纯量测：不写基准、不动车、不喂 KF（喂 KF 由命令路径自己做）。
// 返回 false = 环表缺环2/环3 / 线退化 / 环心距不合格（此时不写任何出参）。
bool Chassis_Correct_MeasureHeading(float target_deg, float *e_deg, float *h_true_deg,
                                    float *psi_deg, float *pitch_mm);

// 0x17 的参考线角标定（RAM）：车按站点摆正时测一次后写入。
void Chassis_Correct_SetHeadingRef(float ref_psi_deg);

// 读本站环表的三条环位姿（臂系平面坐标 mm；idx 0..2 = 环3/环2/环1，环1 是递推点），
// 返回条数 0..3。0x17/0x18 标定链路用（几何换算只在 arm 门面内，本模块不复制半径公式）。
uint8_t Chassis_Correct_RingPoints(float *px, float *py);

#endif // CHASSIS_CHASSIS_CORRECT_H
