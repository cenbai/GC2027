#ifndef MANIP_ARM_ARM_CMD_H
#define MANIP_ARM_ARM_CMD_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// ── 机械臂/舵机命令处理（组合根的臂侧子树）───────────────────────────
// 负责 0x20/0x21/0x23/0x24/0x25/0x26/0x27/0x2A/0x2B/0x2E/0x2F/0x37/0x38/0x3A
// 的分发，以及对应的 0x28/0x29/0x30/0x31/0x39 上报与 arm 回调注册。
// 语义全部沿用 arm 模块既有实现（只搬移命令外壳，不改臂内部逻辑）；
// 命令任务串行执行，因此这里是唯一会同时触碰 arm 门面的地方。
//
// arm_cmd_init()：arm_init() + 注册 0x29 动作结果 / 0x30 校准结果回调。
// arm_cmd_handle()：由 main 的命令分发在 default 分支调用；
//   true  = 本帧是臂命令（已处理并回 ACK，main 不再回）；
//   false = 非臂命令（main 回 ACK=0）。
bool arm_cmd_init(void);
bool arm_cmd_handle(const uint8_t *payload, uint8_t len);

#ifdef __cplusplus
}
#endif

#endif // MANIP_ARM_ARM_CMD_H
