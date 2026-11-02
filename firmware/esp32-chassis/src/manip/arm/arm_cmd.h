#ifndef MANIP_ARM_ARM_CMD_H
#define MANIP_ARM_ARM_CMD_H

// ── 机械臂/舵机命令处理（组合根的臂侧子树）───────────────────────────
// 职责：臂域协议命令的分发与相应上报；把命令映射成 arm.h 的阻塞动作。
// 依赖：arm.h（唯一门面）、link（帧收发）、servo/mast（设备直控通道）。
// 禁止：在本层写控制律或安全判据；不得直接触碰 ctrl/getring/task 内部头。

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// arm_cmd_init()：arm_init() + 注册 0x29 动作结果 / 0x30 校准结果回调。
bool arm_cmd_init(void);

// arm_cmd_handle()：由 main 的命令分发在 default 分支调用；
//   true  = 本帧是臂命令（已处理并回 ACK，main 不再回）；
//   false = 非臂命令（main 回 ACK=0）。
// 动作命令在本函数内阻塞到收尾（先 ACK 后阻塞）。
bool arm_cmd_handle(const uint8_t *payload, uint8_t len);

// 0x29 ACTION_RESULT 上报（臂域唯一出口）。正常路径由 task 收尾回调触发；main 的三环
// 位姿建立入口（0x20 action=8，不经 task）也走这一个出口，不另立上报格式。
// result 取值见 task.h 的 TASK_RES_*。STOP 冻结不应调用（冻结不回报）。
void arm_cmd_send_action_result(uint8_t action, uint8_t result);

#ifdef __cplusplus
}
#endif

#endif // MANIP_ARM_ARM_CMD_H
