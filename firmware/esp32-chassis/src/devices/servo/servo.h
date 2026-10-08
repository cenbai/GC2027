#ifndef DEVICES_SERVO_SERVO_H
#define DEVICES_SERVO_SERVO_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// ── LEDC 舵机驱动（4 路，50Hz）：脉宽区间可标定 + 斜坡限速 ──────────
// 设计全文见 docs/操纵子系统设计.md §六。
// 参数（引脚/脉宽/角度区间/斜率）全在 config/manip.h，可 -D 覆盖。
//
// 上电不输出脉冲（舵机松轴）；首条命令直接写目标脉宽——舵机无位置反馈，
// 跳变不可避免，调试时首条命令先给中间位（SERVO_HOME_DEG）。
// 之后所有命令走斜坡限速（SERVO_SLEW_DPS），servo_tick() 20ms 推进。

typedef enum {
    SERVO_ARM_ROTATE = 0,  // 转臂舵机（GPIO11，机械臂 SIG）
    SERVO_MAST       = 1,  // 雷达收放舵机（GPIO12，雷达 SIG）
    SERVO_TRAY       = 2,  // 物料盘舵机（GPIO13，物料 SIG）
    SERVO_GRIPPER    = 3,  // 夹爪舵机（GPIO14，夹爪 SIG）
    SERVO_COUNT      = 4
} servo_id_t;

// 初始化 LEDC 通道（不输出脉冲）。返回 false = LEDC 资源分配失败。
bool servo_init(void);

// 设目标角（度）：限幅到 [SERVO_MIN_DEG, SERVO_MAX_DEG] 后执行。
// 首条命令立即到位（跳变），之后按斜坡限速逼近。id 越界返回 false。
bool servo_set_deg(servo_id_t id, float deg);

// ── 脉宽直控（量程标定专用，2026-10-08 新增）─────────────────────────
// 为什么需要：全部角度控制都建立在"脉宽↔角度"映射上，而这套映射对本车四路舵机
// **尚未验证**（型号 YANTRS B0850-MGX-E 铭牌标 180/270/360/Many laps 多量程）。
// 标定必须先能**绕过映射直接给脉宽**，观察舵机实际行为，才能反推真实端点/量程。
// 注意：本接口不做该路角度限幅（脉宽限幅在 500-2500us），用于探边界——
// 调用方必须确保机械安全（见 docs/机械臂标定清单.md 舵机章节）。
bool servo_set_us(servo_id_t id, uint16_t us);

// 当前输出脉宽（us）；未激活返回 0。
uint16_t servo_get_us(servo_id_t id);

// 当前输出角（斜坡中的实时值）；未激活（从未命令过）返回 -1。
float servo_get_deg(servo_id_t id);

// 斜坡进行中（输出角尚未到目标角）。
bool servo_busy(servo_id_t id);

// 主循环周期入口：内部按 SERVO_TICK_MS(20ms) 节流，推进所有路的斜坡。
void servo_tick(void);

// ── 上电确定态查询（2026-10-06 用户定案：舵机不允许悬空）──────────────
// 四路都必须在"已知默认位"上，否则依赖它们位姿的功能（尤其雷达外参）不可信。
// 返回 true = 全部四路都已激活到确定位且不在斜坡中。
bool servo_state_known(void);
// 指定路是否已确定（激活且不忙）。id 越界返回 false。
bool servo_known(servo_id_t id);

#ifdef __cplusplus
}
#endif

#endif // DEVICES_SERVO_SERVO_H
