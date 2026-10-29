#ifndef CHASSIS_CHASSIS_AVOID_H
#define CHASSIS_CHASSIS_AVOID_H

#include <stdbool.h>
#include <stdint.h>

// ══ 可通行区域/通道（固定静态块 + 雷达点 → 可通行区几何 + 半宽；纯逻辑，可主机测试）══
// 职责：只回答"哪些空间可通行"，输出**可通行通道骨架折线 + 每点半宽**（不含转向判断、不含选路、
//   不含节点图）。具体走哪条具体路径、在哪转向由 Route 用 Path 既有几何判据决定。
// 坐标系/单位：场地系 x 右（正东）、y 下（正南），原点左上，场地 2400×2400mm；长度 mm。
// 依赖：无（只 stdint/stdbool；无堆/无 STL/无动态内存/无 FreeRTOS/无 Arduino）。
// 禁止：输出 rot_ok/转向可行性、生成候选路线、节点图假设、运行时安全网/重试/超时。
// 口径：静态障碍 = 四个 450×450 四角块；雷达点 = 车心禁止区方形 CSO（半宽 150+75=225mm，
//   与 Path 的雷达 75mm 余量同源）；通道内点按 150mm 车方形判通行。
// 纯逻辑：无堆、无 STL、无状态机；不可行如实返回 false（out->reason）。

#define AVOID_FIELD_MM       2400.0f   // 场地边长（mm）
#define AVOID_HALF_MM        150.0f    // 车体方形半宽（mm）
#define AVOID_R_OBST_MM      75.0f     // 雷达点余量（mm；CSO 半宽 = AVOID_HALF_MM + 本值）
#define AVOID_CH_MAX_PT      24        // 通道骨架点上限（含首末点）

typedef struct {
    float x_mm;   // 场地系 x（mm）
    float y_mm;   // 场地系 y（mm）
} avoid_obst_t;

// 可通行通道：骨架折线 + 每点可通行半宽（到最近障碍的车心余量，mm，>=0）。
// pt[0] = 起点（当前位姿），pt[n-1] = 目标站点；中间点 = 可通行区骨架采样点。
typedef struct {
    uint8_t  n;                              // 2..AVOID_CH_MAX_PT
    struct {
        float x_mm;
        float y_mm;
        float half_w_mm;                     // 该点可通行半宽（mm，>=0；0 = 贴边）
    } pt[AVOID_CH_MAX_PT];
    uint8_t  reason;                         // AVOID_OK / AVOID_ERR_*
} avoid_channel_t;

#define AVOID_OK                0
#define AVOID_ERR_BAD_INPUT     1   // 入参非法（NaN / 障碍数超限 / out=NULL）
#define AVOID_ERR_START_BLOCKED 2   // 起点附近无可通行格点
#define AVOID_ERR_GOAL_BLOCKED  3   // 目标站点不可通行（被封死）
#define AVOID_ERR_NO_PATH       4   // 无连通可通行路径

// 车心 (x_mm,y_mm) 处 300x300 车方形是否在可通行区域内（静态 4 块 + 雷达点 CSO）。
// 纯几何判据；不做任何状态/历史；任何 (x,y) 都可调用。
bool Chassis_Avoid_PointPassable(float x_mm, float y_mm,
                                 const avoid_obst_t *obs, uint8_t n_obs);

// ── 3×3 节点图与站点行驶序列（选路唯一决策点）────────────────────────────
// 场地可通行空间能摆出的最密规整网格就是 3×3：每轴三条走廊中线 {350,1200,2050}，
// 9 个节点全部落在走廊中线（离四角块/墙 >=150mm），12 条相邻边都是 850mm 走廊段。
// 两个节点之间常有多条可行序列（对角最多 6 条），**选哪条由本模块决定**（避障的唯一落点）；
// 下游（Route / 保底执行器）只消费节点序列，不再做任何选路。
#define AVOID_GRID_N           3                                        // 每轴走廊线条数
#define AVOID_GRID_NODE_N      (AVOID_GRID_N * AVOID_GRID_N)            // 9 个节点
#define AVOID_ROUTE_MAX_NODE   8                                        // 序列上限（含首末；3×3 最长 5）
#define AVOID_ROUTE_SAMPLE_MM  50.0f                                    // 边可用性采样步距

// 节点索引 = row * AVOID_GRID_N + col（row -> y，col -> x，升序）。
bool Chassis_Avoid_NodeXY(uint8_t idx, float *x_mm, float *y_mm);
// 就近节点：x/y 各自吸附到最近的走廊线（纯几何；不做可行性判断）。
bool Chassis_Avoid_NearestNode(float x_mm, float y_mm, uint8_t *idx);

// 站点行驶序列：起点节点 -> 目标节点的**最短可通行节点序列**。
// 边可用性 = 沿恒定走廊段每 AVOID_ROUTE_SAMPLE_MM 采样 Chassis_Avoid_PointPassable
// （几何判据仍只有这一处）。不可行如实返回 false（out->reason）。
typedef struct {
    uint8_t n;                                  // 1..AVOID_ROUTE_MAX_NODE
    uint8_t node[AVOID_ROUTE_MAX_NODE];          // 节点索引序列（含首末节点）
    uint8_t reason;                              // AVOID_OK / AVOID_ERR_*
} avoid_route_t;

bool Chassis_Avoid_PlanRoute(uint8_t start_node, uint8_t goal_node,
                             const avoid_obst_t *obs, uint8_t n_obs,
                             avoid_route_t *out);

// 规划一条"可通行通道"：起点位姿 -> 目标站点坐标。
//   obs：雷达点障碍（可为 NULL/0）；越界/NaN 输入返回 false（out->reason）。
//   out：通道骨架 + 每点半宽；false = 不可行（out->reason 给原因）。
// 不阻塞、无堆、确定性：同一输入逐位一致。
bool Chassis_Avoid_BuildChannel(float sx_mm, float sy_mm, float gx_mm, float gy_mm,
                                const avoid_obst_t *obs, uint8_t n_obs,
                                avoid_channel_t *out);

#endif // CHASSIS_CHASSIS_AVOID_H
