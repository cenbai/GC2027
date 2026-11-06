#ifndef CHASSIS_CHASSIS_STATIONS_H
#define CHASSIS_CHASSIS_STATIONS_H

#include <stdbool.h>
#include <stdint.h>

// ══ 站点表：站号 → 标称站位姿 + 环真值标志（唯一来源）══════════════════════
// 消费方（全部只读）：
//   · 0x1B FALLBACK_GOTO_STATION：到站位置与到站航向（轴对齐 MOVE_TO + TURN_TO）；
//   · 站点事务（Chassis_Correct）：has_ring=1 的站才做"位置重锚 + 三环真值 + 离站纠航向"；
//   · 0x16 STATION_ALIGN：成功后按本站标称位姿重播种位置/odom。
// 口径：坐标 = **车心到站位姿**（不是环心）——0x16 对准完成后车心落在该点。
// 编号（ROUTE_ST_*）必须与桥 app/params.py 的 STATION_POS_MM /
// STATION_ARRIVAL_HEADING_DEG 逐项同值同序，**不得改号**（桥只发站号，不发坐标）。
// 到站航向（用户事实）：启停区1/2 朝西 180；二维码朝南 90；原料区朝西 180；
//   粗加工朝东 0；暂存区朝南 90。
// has_ring：粗加工(4)/暂存(5) 有三环真值 ⇒ 到站锚定/离站纠航向；其余站无可纠的真值，只走不纠。
// no_spin：原料(3)/暂存(5) 站上**不得原地旋转**（会踢到物料/原料环）⇒ 到站航向在最后一个节点
//   上提前转（那里有足够旋转域），到站零转身；与"全量直行"无关，只约束到站这一次转向。
typedef enum {
    ROUTE_ST_DOCK1 = 0,   // 启停区1 (2250,150)   航向 180
    ROUTE_ST_DOCK2 = 1,   // 启停区2 (2250,2250)  航向 180
    ROUTE_ST_QR    = 2,   // 二维码  (2050,1200)  航向 90（朝南）
    ROUTE_ST_RAW   = 3,   // 原料区  (1200,350)   航向 180
    ROUTE_ST_ROUGH = 4,   // 粗加工  (1200,2050)  航向 0
    ROUTE_ST_TEMP  = 5,   // 暂存区  (350,1200)   航向 90
    ROUTE_ST_COUNT
} route_station_id_t;

// 站内工作位（可选）：到站位姿不变，0x1B 到站（含事务）完成后若 has_work=1，
// 再在当前航向下走一段**站内到位位移**到工作位（与"启停区出入"同属站内事务）：
// 离站时不需要额外动作，Fallback 的"起点吸附支路"会从工作位自动走回首节点（= 站点）。
// 用途：原料区转盘在站内侧，车心要到 (1200,300) 才够得着，但站点标称仍保持 (1200,350)。
typedef struct {
    float   x_mm, y_mm, heading_deg;   // 到站位姿（车心）
    uint8_t has_ring;                  // 本站有三环真值（到站锚定/离站纠航向）
    uint8_t has_work;                  // 有站内工作位
    uint8_t no_spin;                   // 站上禁止原地转（到站转向提前到最后一个节点）
    float   work_x_mm, work_y_mm;      // 站内工作位（车心；只允许与站点同一 x 或同一 y）
} route_station_t;

// 站点表查询：越界（>= ROUTE_ST_COUNT）或 out 为空返回 false，此时不写出参。
bool Chassis_Station_Get(uint8_t station_id, route_station_t *out);

#endif // CHASSIS_CHASSIS_STATIONS_H