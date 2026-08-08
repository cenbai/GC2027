#pragma once

// 1.3" ST7789 240x240 TFT 显示模块（独立低优先级任务，调用侧不阻塞）
// 引脚在 platformio.ini build_flags 中配置：CS=41 DC=40 RES=39 SDA=38 SCL=37

void display_init(void);
void display_show_task_code(const char *code12);          // 任务码界面：2行×6位
void display_show_status(const char *s1, const char *s2); // 状态页：两行文本
