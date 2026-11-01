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
typedef enum {
    ROUTE_ST_DOCK1 = 0,   // 启停区1 (2250,150)   航向 180
    ROUTE_ST_DOCK2 = 1,   // 启停区2 (2250,2250)  航向 180
    ROUTE_ST_QR    = 2,   // 二维码  (2050,1200)  航向 90（朝南）
    ROUTE_ST_RAW   = 3,   // 原料区  (1200,350)   航向 180
    ROUTE_ST_ROUGH = 4,   // 粗加工  (1200,2050)  航向 0
    ROUTE_ST_TEMP  = 5,   // 暂存区  (350,1200)   航向 90
    ROUTE_ST_COUNT
} route_station_id_t;

typedef struct {
    float   x_mm, y_mm, heading_deg;
    uint8_t has_ring;
} route_station_t;

// 站点表查询：越界（>= ROUTE_ST_COUNT）或 out 为空返回 false，此时不写出参。
bool Chassis_Station_Get(uint8_t station_id, route_station_t *out);

#endif // CHASSIS_CHASSIS_STATIONS_H
