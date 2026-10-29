#ifndef APP_BREADCRUMB_H
#define APP_BREADCRUMB_H

#include <stdint.h>

// ══ 复位面包屑（RTC 保留内存，复位不丢、只有断电才丢）════════════════════════════
// 要解决的问题（2026-10-29 实机）：ESP 偶发自发重启/僵死，panic 时的回溯走的是那条会
// 一起死掉的 USB CDC，现场什么都看不到；复位原因又被归成"4=其他"，分不清 PANIC/看门狗。
// 做法：在关键位置写一个 8 字节标签（4 字符 tag + 4 字节附加），RTC_NOINIT 保留；
// 下次启动**第一件事**把它打出来 ⇒ "复位前最后在做什么" 一目了然。
// 禁止：参与任何判据/控制；它只是取证。
#define BC_SLOTS 4

void Bc_InitAtBoot(void);          // setup() 最前面调用：校验魔数并把上次的内容打印出来
void Bc_Note(const char *tag4, uint32_t extra);   // 记录一条（tag 取前 4 字符）
void Bc_Dump(const char *why);     // 打印当前内容（诊断用）

#endif // APP_BREADCRUMB_H
