#ifndef CHASSIS_CHASSIS_PATH_H
#define CHASSIS_CHASSIS_PATH_H

#include <stdbool.h>
#include <stdint.h>

// ══ 连续路径：点位序列 → 时间参数化执行序列（一条腿）══════════════════════
// 对应参考队 zpclyn CarBody/Chassis_Path.c 的"参数化指令 + 时间推进"结构，
// 但点位来自运行时规划器（场地系折线），所以本模块负责编译：
//   折线 → 直线段 + 拐角相切圆弧（半径 PATH_CORNER_R_MM）+ 起步原地转向（可选）；
//   速度剖面按拐角限速做前向/后向约束，段间不停车（与 MoveOnce 同款平滑剖面）。
// 用户定案的运动形态：腿内航向 = 路径切线（车头朝行进方向），拐角沿圆弧平顺转；
//   纯前馈（不加位置闭环），精度由站点 0x16 精定位 + 0x06 重播种承担。
// 纯逻辑模块：不依赖 Arduino/FreeRTOS/Map，可在主机编译测试（tests/host）。
// 禁止：状态机、按位姿判定到位、运行时安全门；本模块只生成计划、不读任何反馈。

#define CHASSIS_PATH_MAX_WP 14                              // 单帧协议点位数上限（LINK_MAX_PAYLOAD=64）
#define CHASSIS_PATH_MAX_PH (CHASSIS_PATH_MAX_WP * 2 + 2)   // LINE/ARC 各最多 n 个 + 起步 TURN

typedef struct { float x_mm, y_mm; } chassis_wp_t;   // 场地系点位（不含起点）

typedef enum {
    CHASSIS_PH_TURN = 0,   // 原地转向（v=0；名义转向段 + settle 保持段）
    CHASSIS_PH_LINE = 1,   // 直线（恒向，速度剖面在相内分段）
    CHASSIS_PH_ARC  = 2,   // 拐角圆弧（恒速，航向线性过渡）
} chassis_ph_kind_t;

typedef struct {
    uint8_t kind;             // chassis_ph_kind_t
    float t0_s, t1_s;         // 相位绝对时间窗 [t0, t1)
    float h0_deg, h1_deg;     // 参考航向（场地视觉角，未 wrap；TURN/ARC 线性插值，LINE 恒定）
    float heading_rate_dps;   // 参考航向变化率（TURN 转向段/ARC 非零；LINE=0）
    float v_peak;             // 该相位峰值速度 mm/s（LINE 剖面；ARC 恒速；TURN=0）
    float t_ramp_s;           // TURN：名义转向时长（其后为原地 settle 保持，rate=0）
    float t_acc_s, t_cruise_s, t_dec_s;  // LINE：相位内部分段时长（相对 t0；ARC/TURN 不用）
    float v0, v1;             // LINE 起/终速度 mm/s（ARC 用 v0；TURN=0）
} chassis_path_phase_t;

typedef struct {
    uint8_t n_wp;                 // 输入点位数
    uint8_t n_ph;                 // 编译出的相位数
    chassis_path_phase_t ph[CHASSIS_PATH_MAX_PH];
    float total_s;                // 整条腿时长
    bool built;
} chassis_path_t;

// 编译一条腿：wps 为场地系点位（不含起点），起点 = (sx_mm, sy_mm, sh_deg)。
// speed_cap_mm_s <= 0 时用 PATH_SPEED_DEFAULT_MM_S；返回 false = 参数退化/几何失败。
bool Chassis_Path_Build(chassis_path_t *plan, const chassis_wp_t *wps, uint8_t n,
                        float speed_cap_mm_s, float sx_mm, float sy_mm, float sh_deg);

// 查 t 时刻的执行量（世界系速度 + 参考航向 + 参考航向速率）。
// t<0 按 0 处理；t>=total_s 输出全零（v=0，航向停在末相位终点）。
typedef struct {
    float vx_field_mm_s, vy_field_mm_s;
    float heading_deg;
    float heading_rate_dps;
} chassis_path_out_t;
void  Chassis_Path_At(const chassis_path_t *plan, float t_s, chassis_path_out_t *out);
float Chassis_Path_Duration(const chassis_path_t *plan);

// 角度归一到 (-180, 180]（本模块与 Chassis 共用同一约定）。
static inline float Chassis_Path_Wrap180(float d) {
    while (d > 180.0f) d -= 360.0f;
    while (d <= -180.0f) d += 360.0f;
    return d;
}

#endif // CHASSIS_CHASSIS_PATH_H
