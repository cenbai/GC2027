#ifndef MANIP_MANIP_H
#define MANIP_MANIP_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// ── 取放序列状态机：五种原子动作（非阻塞 tick，与 nav 同构）────────
// 设计全文见 docs/操纵子系统设计.md §二/§四。
//
// PICK_TURNTABLE / PLACE_RING / STACK / STOW / HOME 五种原子动作，
// 决策核（底盘 MaixCAM #1）只发 0x20 MANIP_ACTION，只收 0x29
// ACTION_RESULT 完成/失败事件。取放时序、互锁、安全网在本模块
// 本地闭环，失败 → 中止 + 回安全态 + 如实上报，禁止原地死循环。
//
// stowed（收拢态）语义：臂几何处于运输安全姿态（与是否持料无关，
// 持料状态 pits[] 由决策核管理）。上电未知 → 按未收拢处理（安全侧），
// 任一动作成功完成后置 true；0x22 直控/0x21 转臂直控后失效。

typedef enum {
    MANIP_ACT_PICK_TURNTABLE = 1,  // param = 转盘槽位 1..3
    MANIP_ACT_PLACE_RING     = 2,  // param 忽略
    MANIP_ACT_STACK          = 3,  // param = 码垛层 1..3
    MANIP_ACT_STOW           = 4,  // param 忽略（收拢，互锁放行条件）
    MANIP_ACT_HOME           = 5,  // param 忽略（回零 + 收拢）
    MANIP_ACT_COUNT          = 5
} manip_action_t;

// 0x29 ACTION_RESULT 的 result 码（如实上报，上位机按码处置）
typedef enum {
    MANIP_RES_OK        = 0,  // 动作完成
    MANIP_RES_TIMEOUT   = 1,  // 某步超时（舵机斜坡 / 臂 REACHED 未按时期到）
    MANIP_RES_ARM_ERR   = 2,  // 臂故障（超时/堵转保护/过流过温/离线）
    MANIP_RES_BAD_PARAM = 3,  // 参数非法（动作/槽位/层号）
    MANIP_RES_INTERNAL  = 4,  // 内部错误（步表溢出等）
} manip_result_t;

// 结果上报回调（main 注册 app 层 0x29 打包发送）。与 0x09 ARRIVED 平行。
typedef void (*manip_result_cb_t)(uint8_t action, uint8_t result);
void manip_set_result_cb(manip_result_cb_t cb);

// 启动原子动作。返回 false = 动作非法/参数非法/正忙（正忙由 exec 互锁
// 先行拦截，这里是双保险）。动作完成后经回调上报 0x29。
bool manip_start(uint8_t action, uint8_t param);

// 主循环周期入口：驱动序列状态机（步推进 / 到位与超时判定 / 失败回安全态）。
void manip_tick(void);

// 0x02 STOP 全机急停：冻结序列，**不**发 0x29（设计 §三）。
void manip_abort_freeze(void);

bool manip_is_busy(void);    // 序列进行中
bool manip_is_stowed(void);  // 臂几何收拢（运动互锁判据）

// 0x22 ARM_MOVE / 0x21 转臂直控后调用：直控使收拢态未知 → 置未收拢。
void manip_notify_direct_move(void);

const char *manip_action_name(uint8_t action);
const char *manip_result_name(uint8_t result);

#ifdef __cplusplus
}
#endif

#endif // MANIP_MANIP_H
