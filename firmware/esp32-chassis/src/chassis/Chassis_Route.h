#ifndef CHASSIS_CHASSIS_ROUTE_H
#define CHASSIS_CHASSIS_ROUTE_H

#include <stdbool.h>
#include <stdint.h>

#include "Chassis_Path.h"

// ══ 场地级路径生成：站点 ID + 当前位姿 + 障碍 → 腿序列（纯逻辑，可主机测试）══
// 用户定案（2026-10-24）：**轨迹生成在 ESP32 内部（core0 规划任务）**，不交给 MaixCAM。
// 桥只下发"去哪个站"（0x1A GOTO_STATION 的 station_id），本模块负责：
//   站点表 → T/S 双空间连续规划 → 单腿优先（每腿 ≤ CHASSIS_PATH_MAX_WP 点）
//   → 交给 Chassis_Path 编译成 C2 连续路径（折线 + 内点 κ 连续圆角）+ 解耦梯形航向
//     的时间参数化计划。
// 纯逻辑：只读入参（位姿/障碍由调用方给），不发命令、不读反馈、无状态机、无判据。
//
// 腿结构（2026-10-25 单腿化）：
//   · **每个站间移动优先编译成 1 条腿**（一条连续路径，腿内不停车）：点位 = 起点 → 走廊转折
//     → 进近直线 → 站点；转向窗口 w0/w1（**占该腿弧长的比例**）取 S 空间内时长装得下 Δψ 的
//     最长连续区间，由 Chassis_Path_BuildToW 编译 + 真实 At() 逐拍扫掠复核后采用。
//   · 1 条腿做不到（窗口不够/扫掠越界/点位 >14）才拆多腿，腿数即停走次数，如实反映在 n_leg。
//   · **不产出 n_wp==1 的腿**：main.cpp 把 1 点腿当 MoveTo 执行，会丢掉到站航向。
//   · 到站航向精确 = 站点表 heading；末段为进近直线（窗口在到站前收尾，扫掠复核保证摆正）。
//
// 口径（唯一来源；改一处必须同批改 docs/底盘固件架构与编码规范.md §十二）：
//   · 静态硬障碍 = 4 个四角块 450×450（用户裁决：暂存/粗加工地面标线不是实体障碍，
//     原料转盘与二维码板不在场内）；雷达点障碍按"点 + ROUTE_OBST_R_MM"叠加。
//   · 车心禁止区 CSO = 障碍外扩 ROUTE_CAR_HALF_MM + ROUTE_OBST_R_MM（尖角/Chebyshev 口径）。
//   · **T 空间** = 平移可行集（车体 150 包络）：cardinal 姿态下 300×300 正方形旋转 90° 与自身
//     重合 ⇒ 平移可行性与航向无关，可只用位置表示。
//   · **S 空间** = 转向可行集（45° 包络 212.132）：比 T 窄；p∈S ⇒ 任意航向余量 ≥0，
//     所以转向段整体限制在 S 内即安全（这是"转向安排到宽区"的几何依据）。
//   · 自由集边界只可能落在障碍投影的**临界线**上 ⇒ 临界线围成的矩形 cell 图保持连通性，
//     用它做最短路是完备的（不是采样近似）。
//   · **到站航向由规划器给定**：旋转腿在 S 内的宽区完成（边走边转，无原地转），
//     腿末航向 = 到站航向；站点落在雷达软余量（ROUTE_ST_SOFT_MM）内时，末点退到最近 T 内点，
//     由 main.cpp 既有"TurnTo + MoveTo"尾巴收尾。
// 禁止：运行时安全网、重试、超时判据、按位姿复核到位；规划失败如实返回 false。

// ── 站点 ID（唯一来源；桥 app/params.py 的 STATIONS 表必须同值）──
typedef enum {
    ROUTE_ST_DOCK1 = 0,   // 启停区1 (2250,150)  航向 180
    ROUTE_ST_DOCK2 = 1,   // 启停区2 (2250,2250) 航向 180
    ROUTE_ST_QR    = 2,   // 二维码  (2200,1200) 航向 0
    ROUTE_ST_RAW   = 3,   // 原料区  (1200,180)  航向 180
    ROUTE_ST_ROUGH = 4,   // 粗加工  (1200,2100) 航向 0
    ROUTE_ST_TEMP  = 5,   // 暂存区  (260,1200)  航向 90
    ROUTE_ST_COUNT
} route_station_id_t;

#define ROUTE_MAX_LEG 8              // 一次 GOTO_STATION 的最大腿数

// ── 场地/车体口径（与桥 planner.py 同值）──
#define ROUTE_FIELD_MM      2400.0f
#define ROUTE_CAR_HALF_MM   150.0f   // 车体半宽（外接正方形口径，与桥 HX/HY 同）
#define ROUTE_OBST_R_MM     75.0f    // 点障碍膨胀余量（R_OBJ 25 + R_SIGMA 25 + R_SAFE 25）
#define ROUTE_STATION_OK_MM 40.0f    // 起点距站点的"已在站内"判据（只用于省掉空腿）
#define ROUTE_ST_SOFT_MM    20.0f    // 站点落在雷达软余量内的容差：超出即判不可达（与独立真值 20mm 栅格同量级）

typedef struct { float x_mm, y_mm, heading_deg; } route_station_t;
typedef struct { float x_mm, y_mm; } route_obst_t;   // 场地系点障碍（雷达）

typedef struct {
    uint8_t      n_wp;                            // 2..CHASSIS_PATH_MAX_WP（不产出 1 点腿）
    chassis_wp_t wp[CHASSIS_PATH_MAX_WP];         // 场地系点位（不含起点）
    uint16_t     speed_mm_s;                      // 该腿速度上限（0 = 默认）
    // 到站航向与转向窗口必须随腿一起下发：执行端 Chassis_RunPath 会**重新编译**计划，
    // 若不把这些量带过去，规划时的到站航向与"在宽区转"的窗口都会丢（实测到站航向差 90°）。
    // end_h_deg = NAN 表示"不指定，腿末航向 = 末段方向"。
    float        end_h_deg;
    float        w0;                              // 转向窗口起点（占该腿**弧长**比例，合同 §3.1）
    float        w1;                              // 转向窗口终点（占该腿**弧长**比例）
    float        tail_mm;                         // 末段直线入位长度（该段内航向恒定）
} route_leg_t;

typedef struct {
    bool        feasible;
    uint8_t     reason;      // 0=OK 1=NO_ROUTE 2=BAD_START 3=BAD_STATION 4=GEOMETRY
                             // 5=DOCK_BLOCKED（保留未用）6=NO_ROT_SPACE（T 连通但连通域内无 S 点）
    uint8_t     n_leg;
    route_leg_t leg[ROUTE_MAX_LEG];
    float       est_s;       // 逐腿 Chassis_Path_Build 求和的时间估计（mm/s 口径下）
    float       est_len_mm;  // 折线总长
    float       min_margin_mm;  // 折线（含圆弧采样）对静态/雷达障碍的最小扫掠余量，负 = 侵入
} route_plan_t;

// 站点表查询（越界返回 false）。
bool    Chassis_Route_Station(uint8_t station_id, route_station_t *out);
// 生成"当前位姿 → 目标站点"的腿序列。speed_mm_s=0 用 PATH_SPEED_DEFAULT_MM_S。
// 返回 false = 不可行（out->reason 给原因）；不许兜底重试。
bool Chassis_Route_Plan(uint8_t station_id, float sx_mm, float sy_mm, float sh_deg,
                        const route_obst_t *obs, uint8_t n_obs,
                        uint16_t speed_mm_s, route_plan_t *out);

// ══ 规划任务（core0）══
// 命令任务（core1）投递请求 → 本任务在后台核生成腿序列 → 命令任务取结果。
// 只做投递/取结果，不做运动、不碰串口；等待方忙询 + vTaskDelay(1)，**无超时判据**
// （规划是有限次 BFS，必然返回；失败由 Chassis_Route_Plan 的布尔结果如实上报）。
// 单生产者/单消费者握手：req_seq 递增 → 任务处理 → done_seq 追上。
bool Chassis_RouteTask_Start(void);
bool Chassis_RouteTask_Plan(uint8_t station_id, float sx_mm, float sy_mm, float sh_deg,
                            const route_obst_t *obs, uint8_t n_obs,
                            uint16_t speed_mm_s, route_plan_t *out);

#endif // CHASSIS_CHASSIS_ROUTE_H
