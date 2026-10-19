#ifndef DEVICES_SERVO_SERVO_H
#define DEVICES_SERVO_SERVO_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// ── LEDC 舵机驱动（4 路，50Hz）：按路脉宽区间可标定 ──────────
// 设计全文见 docs/机械臂模块设计.md §5.8/§7。
// 参数（引脚/脉宽/角度区间）全在 config/manip.h，可 -D 覆盖。
//
// 所有角度命令一律【一次直写完整目标】（无软件斜坡），包括大动作和对中小修正。
// 不按当前角度或角度差切换限速，不拆分同一运动；servo_busy() 仅按
// SERVO_SPEED_DPS 估算到位等待，不负责推进角度，也不代表位置反馈。

typedef enum {
    SERVO_ARM_ROTATE = 0,  // 转臂舵机（GPIO14，原理图网络名"夹爪 SIG"）；**归属臂模块**：上电不驱动，
                           // 唯一入口经 ctrl_rotate_to_deg()（未校准时拒绝该路任何角度信号）
    SERVO_MAST       = 1,  // 雷达收放舵机（GPIO12，雷达 SIG）
    SERVO_TRAY       = 2,  // 物料盘舵机（GPIO13，物料 SIG）
    SERVO_GRIPPER    = 3,  // 夹爪舵机（GPIO11，原理图网络名"机械臂 SIG"）
    SERVO_COUNT      = 4
} servo_id_t;

// 初始化 LEDC 通道；随后按 config/manip.h 的**按路开关**把允许的路驱动到上电默认位
// （转臂那路 SERVO_BOOT_EN_ARM_ROT=0 ⇒ 上电不驱动＝松轴）。返回 false = LEDC 资源分配失败。
bool servo_init(void);

// 设目标角（度）：越该路 [min_deg, max_deg] 或 id 越界返回 false；合法目标一次直写脉宽。
bool servo_set_deg(servo_id_t id, float deg);

// ── 脉宽直控（量程标定专用，2026-10-08 新增）─────────────────────────
// 为什么需要：全部角度控制都建立在"脉宽↔角度"映射上，而这套映射对本车四路舵机
// **尚未验证**（型号 YANTRS B0850-MGX-E 铭牌标 180/270/360/Many laps 多量程）。
// 标定必须先能**绕过映射直接给脉宽**，观察舵机实际行为，才能反推真实端点/量程。
// 注意：本接口不做该路角度限幅（脉宽限幅在 500-2500us），用于探边界——
// 调用方必须确保机械安全（见 docs/机械臂模块设计.md §9.3 D 组）。
bool servo_set_us(servo_id_t id, uint16_t us);

// 当前输出脉宽（us）；未激活返回 0。
uint16_t servo_get_us(servo_id_t id);

// 当前【命令】角；未激活（从未命令过）返回 -1。
float servo_get_deg(servo_id_t id);
// 只读输出量化映射，不把不同小数角当成不同PWM。
float servo_quantized_deg(servo_id_t id, float deg);

// 是否仍在运动：舵机无位置反馈，按 角度差/SERVO_SPEED_DPS 推算的到位时刻判定。
bool servo_busy(servo_id_t id);

// ── 上电确定态查询（2026-10-06 用户定案：舵机不允许悬空）──────────────
// 依赖位姿的功能（尤其雷达外参）要求对应那路在"已知默认位"上。
// ⚠ 转臂那路是例外：上电【不驱动】（避免直写 0° 撞机），臂模块完整校准前位姿未知
//   ⇒ 校准前本函数必然返回 false，属预期（雷达外参判据实际用 mast_state_known()）。
// 返回 true = 四路都已激活且到位估算等待结束（无实测位置反馈）。
bool servo_state_known(void);
// 指定路是否已确定（激活且不忙）。id 越界返回 false。
bool servo_known(servo_id_t id);

// ── 维护态：整组舵机失能/恢复（2026-10-13 新增）──────────────────────
// servo_release(true)：四路脉宽全写 0（松轴），并锁住后续任何命令——人工可自由扳动
//   机构；servo_set_deg / servo_set_us 与臂模块转臂入口一律被拒。
// servo_release(false)：解锁，并把"曾出过命令"的路恢复到失能前的最后目标角。
//   ⚠ 从未出过命令的路保持松轴（不含转臂）；动机构前必须先 arm_calibrate()。
// 用途：台架手动摆位，省去逐轴发运动命令的时间。松轴期间位置不可信。
bool servo_release(bool released);
bool servo_is_released(void);

#ifdef __cplusplus
}
#endif

#endif // DEVICES_SERVO_SERVO_H
