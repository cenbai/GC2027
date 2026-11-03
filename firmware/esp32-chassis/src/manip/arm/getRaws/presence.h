#ifndef MANIP_ARM_GETRAWS_PRESENCE_H
#define MANIP_ARM_GETRAWS_PRESENCE_H

// 抓取/放置**正确性**判定（命题：显示装置要显示"抓取正确次数/放置正确次数"）
//
// 物理事实（用户给定）：抓取成功后物料会稳定检出；抓空时视野里没有稳定物料。
// 判据只用这条事实，不新增传感器、不新增独立行程：
//   抓取后 → 转去物料盘 的既有行程里连续采帧，看有没有"稳定检出"的物料框，
//   稳定检出且颜色 = 本次目标色 ⇒ 抓取正确；颜色不符 ⇒ 不计正确；无稳定检出 ⇒ 抓空
//   （抓空只在原料域有意义：粗加工区按物理事实不会抓空）。
//   放置后 → 抬离的行程里若**不再**稳定检出该件 ⇒ 放置正确（件已脱离夹爪）。
//
// 稳定性口径与 getRaws 停稳判据同源：同色样本数、框中心离散度、框宽离散度。

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    ARM_PRESENCE_PENDING = 0,   // 窗口未结算
    ARM_PRESENCE_HOLDING,       // 稳定检出（窗口内已成立）
    ARM_PRESENCE_NONE,          // 窗口内无稳定物料 = 抓空 / 件已脱离
} arm_presence_t;

typedef enum {
    ARM_GRASP_RESULT_PENDING = 0,
    ARM_GRASP_RESULT_OK,        // 稳定检出且颜色与目标一致
    ARM_GRASP_RESULT_WRONG,     // 稳定检出但颜色不符
    ARM_GRASP_RESULT_EMPTY,     // 无稳定检出 = 抓空
} arm_grasp_result_t;

// 抓取窗口：expect_color = 任务码颜色 1..6；0 = 不校验颜色（只看有没有）。
void arm_presence_grasp_begin(uint8_t expect_color);
// 放置窗口：判"件是否已脱离夹爪"。
void arm_presence_place_begin(void);
// 每拍调用（只有新帧才计样本）；返回当前窗口状态。
arm_presence_t arm_presence_tick(void);
// 结算：更新计数并给出判据。color_out = 采信的颜色（0=未知）。
arm_grasp_result_t arm_presence_grasp_end(uint8_t *color_out);
// 放置结算：NONE（不再稳定检出）= 放置正确。
bool arm_presence_place_end(void);

// 计数（唯一来源；HMI 与桥都从这里取）。
uint16_t arm_presence_grasp_ok(void);
uint16_t arm_presence_grasp_all(void);
uint16_t arm_presence_place_ok(void);
uint16_t arm_presence_place_all(void);
bool arm_presence_counts_changed(uint16_t *gen);   // 计数变化通知（HMI 刷新用）

#ifdef __cplusplus
}
#endif

#endif
