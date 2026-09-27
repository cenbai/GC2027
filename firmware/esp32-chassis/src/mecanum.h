#ifndef MECANUM_H
#define MECANUM_H

#include <stdbool.h>
#include <stdint.h>

#include "zdt_motor.h"  // 事件回调接口用 zdt_event_t

#ifdef __cplusplus
extern "C" {
#endif

// ── 麦轮底盘运动 ────────────────────────────────────────────
// 坐标系固定在底盘自身：+X 为车头前方，+Y 为车体左侧。

// 初始化：使能全部四轮电机（锁轴），并逐台读 3A 状态标志自检。
// 自检结果经 zdt 事件回调打印（使能=0 或堵转保护=1 即故障轮）。
bool mecanum_init(void);

// 主循环周期入口：轮询 IMU 并维护航向保持状态（IMU 为 mecanum 私有依赖，
// 外部一律通过本函数获取 IMU 数据流，不得直接 include imu.h）。
bool mecanum_tick(void);

// ZDT 事件转发入口：main 的事件回调把电机事件转给本函数，
// 里程计用 0x36 位置应答积分四轮位移。
void mecanum_handle_zdt_event(const zdt_event_t *event);

// ── 里程计数据（供 map 定位层换算使用）──────────────────────
// x/y：世界系（启动朝向系）累积 mm（启动位置为原点；+X=启动车头方向，
//      +Y=启动车体左侧；odom_integrate 用绝对陀螺仪角把车体系增量旋转
//      到世界系，TURN_TO 转向后语义仍然正确）
// yaw_rel_rad：相对航向基准（弧度；基准由 reset_yaw_reference 重置，
//      仅用于显示角，不影响世界系坐标）
typedef struct {
    int32_t x, y;
    float yaw_rel_rad;
    bool moving;
} mecanum_odom_t;
void mecanum_get_odom(mecanum_odom_t *out);

// 重置航向基准：以当前 IMU yaw 为 0 基准（map 标定位置时调用）。
// 只影响 yaw_rel 显示基准，不改变 odom 世界系坐标。
void mecanum_reset_yaw_reference(void);

// 重置世界系旋转基准：以当前 IMU yaw 为世界系 +X 基准。
// 搬运/旋转过车后调用（带航向标定），清除 yaw_abs 的历史污染。
// 之后 odom 世界系 = 标定时刻朝向系；map 层用 world_heading_deg 转场地系。
void mecanum_reset_world_yaw_reference(void);

// 使能全部四轮电机（锁轴）。停用用 mecanum_stop()。
bool mecanum_enable(void);

// 立即停止全部四轮电机。急停和正常停机均使用此接口。
bool mecanum_stop(void);

// 编码器反推的旋转弧长（mm，累计、带符号）：把四轮增量的"旋转分量"
// (−w0+w1−w2+w3)/4 累加。与陀螺积分角对照，可反解真实旋转半径
// R_true = |弧长| / |转角(rad)|（用于分辨"陀螺少算"还是"半径/轮子几何不对"）。
float mecanum_enc_rot_arc_mm(void);

// 打印残留速度防护统计（停止帧失败次数 / 空闲补停次数）。
// 由 main 的健康巡检周期调用；只在有异常时才有输出。
void mecanum_log_safety_stats(void);

// 沿底盘坐标系中的 (x_mm, y_mm) 完成相对平移。
// speed_mm_s 为平移速度上限，单位 mm/s。
bool mecanum_move(int32_t x_mm, int32_t y_mm, uint16_t speed_mm_s);

// 原地完成相对转角。正值逆时针，负值顺时针，单位为度。
bool mecanum_turn(int32_t omega_deg);

// ── 导航速度闭环（map 层控制器的执行器）──────────────────
// map 层每控制周期计算车体系速度 (vx, vy) mm/s 与修正角速度 omega_deg_s，
// 本函数纯合成下发（无航向保持——保持逻辑在 map 层 yaw 环）。
// 全零 = 停车。速度模式下四轮持续旋转，适合 20Hz 周期连续修正。
bool mecanum_nav_speed(int32_t vx_mm_s, int32_t vy_mm_s, float omega_deg_s);

// 到位上报由 map 层 NAV 状态机驱动（误差死区 + NAV_ARRIVE_SETTLE_MS 静止确认），
// 不再依赖电机 REACHED/3A 到位标志（旧位置模式执行链已废弃，2026-08-16 阶段2）。

#ifdef __cplusplus
}
#endif

#endif // MECANUM_H
