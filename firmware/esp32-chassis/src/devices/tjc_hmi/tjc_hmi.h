#ifndef TJC_HMI_H
#define TJC_HMI_H

// ═══════════════════════════════════════════════════════════════
// 淘晶驰 TJC8048X270_011N 串口屏（任务码显示装置）
//
// 职责：把「任务码 + 完成情况」显示到屏上 —— 自带 5x7 点阵字模，用 fill 逐块
//       放大绘制，不依赖屏内字库，因此不需要用 USART HMI 烧工程。
//       另提供 clear/fill/文本对齐/背光等基础图元。
// 不负责：串口成帧校验（本模块只发不收）、任务状态机、12mm 判定
//         （只按 TJC_HMI_DOT_PX 出像素，换算见下）。
//
// 传输：ESP32-S3 三个硬件 UART 已满（UART0=臂相机 / UART1=IMU / UART2=雷达），
//       屏是只写的（不需要回执），故用 **RMT 外设产生 UART 波形** 在 GPIO17 上
//       发 TX：硬件定时、不关中断、不占用 UART。GPIO18 预留（当前不用）。
//
// 尺寸换算（800x480，可视 154.08x85.92mm）：480px/85.92mm = 5.586 px/mm
//       ⇒ 12mm ≈ 67px；字高 = 7*TJC_HMI_DOT_PX ⇒ DOT=10 时 70px ≈ 12.5mm（达标）
//
// 迁移状态：模块已接入（tjc_hmi_init），显示内容由任务层按动作结果更新。
// ═══════════════════════════════════════════════════════════════

#include <stdbool.h>
#include <stdint.h>

// 区域显示用站点枚举：口径唯一来源 = chassis/Chassis_Stations.h（ROUTE_ST_*）。
// 本模块只负责把站号翻成屏上的短标签，不自己定义区域口径。
#include "chassis/Chassis_Stations.h"

// ── 配置（全部 #ifndef 保护，可用 -D 覆盖）────────────────────────
#ifndef TJC_HMI_TX_PIN
#define TJC_HMI_TX_PIN 43  // ESP TX → 屏 RX（2026-11-03 改线：17/18 让给臂端相机，屏 RX 挪到 43）
#endif
// 注：本模块只写不读，屏的 TX 目前不接；将来若要收回执，接到一个空闲脚即可。
#ifndef TJC_HMI_SCREEN_TX_PIN
#define TJC_HMI_SCREEN_TX_PIN (-1)   // -1 = 未接（只写不读）
#endif
// 1 = 上电先发 ref_stop 冻结屏自带工程的控件刷新（防止它覆盖我们画的内容）。
// fill 直接写帧缓冲，不受 ref_stop 影响；若某块屏上 ref_stop 连 fill 一起冻住，置 0。
#ifndef TJC_HMI_REF_STOP
#define TJC_HMI_REF_STOP 1
#endif
#ifndef TJC_HMI_BAUD
#define TJC_HMI_BAUD 9600  // 屏出厂默认；屏侧可用 bauds=6 永久改 115200
#endif
#ifndef TJC_HMI_RMT_CH
#define TJC_HMI_RMT_CH 0  // RMT 通道（固件其余部分未使用 RMT）
#endif
#ifndef TJC_HMI_WIDTH_PX
#define TJC_HMI_WIDTH_PX 800
#endif
#ifndef TJC_HMI_HEIGHT_PX
#define TJC_HMI_HEIGHT_PX 480
#endif
#ifndef TJC_HMI_VISIBLE_MM_Y
#define TJC_HMI_VISIBLE_MM_Y 85.92f
#endif
#ifndef TJC_HMI_DOT_PX
#define TJC_HMI_DOT_PX 10
#endif
// 本屏实测 R/B 通道相反（2026-11-03：送 RGB565=31(纯蓝) 屏显示红色）。
// 置 1 时发送前把 R/B 交换（等价 BGR565）。白/绿/灰在交换下不变，所以以前没暴露。
#ifndef TJC_HMI_RB_SWAP
#define TJC_HMI_RB_SWAP 1
#endif

// ── 版式（TASK / STATE 两列）──────────────────────────────────────
#ifndef TJC_HMI_X_LAB_PX
#define TJC_HMI_X_LAB_PX 8
#endif
#ifndef TJC_HMI_X_CODE_PX
#define TJC_HMI_X_CODE_PX 124
#endif
#ifndef TJC_HMI_X_CODE_RIGHT_PX
#define TJC_HMI_X_CODE_RIGHT_PX 534
#endif
#ifndef TJC_HMI_X_RIGHT_PX
#define TJC_HMI_X_RIGHT_PX 790
#endif
#ifndef TJC_HMI_Y_HEAD_PX
#define TJC_HMI_Y_HEAD_PX 40
#endif
#ifndef TJC_HMI_Y_ROW1_PX
#define TJC_HMI_Y_ROW1_PX 150
#endif
#ifndef TJC_HMI_Y_ROW2_PX
#define TJC_HMI_Y_ROW2_PX 260
#endif
// 第四行 DOING：当前位于 / 要前往的区域（HOME / QRCODE / RAWS / …）
#ifndef TJC_HMI_Y_ROW3_PX
#define TJC_HMI_Y_ROW3_PX 370
#endif
#ifndef TJC_HMI_X_AREA_PX
#define TJC_HMI_X_AREA_PX 370  // 区域值左边（"DOING:" 6 字从 x=8 起占 350px ⇒ 到 358）
#endif
#ifndef TJC_HMI_STATE_MAX_CHARS
#define TJC_HMI_STATE_MAX_CHARS 4  // 再长会顶到任务码列
#endif
// 白底黑字（命题「亮光显示」下白底最醒目）。要换配色改这三个宏即可。
#ifndef TJC_HMI_BG_COLOR
#define TJC_HMI_BG_COLOR 65535  // 白
#endif
#ifndef TJC_HMI_HEAD_COLOR
#define TJC_HMI_HEAD_COLOR 0  // 黑：表头与 P1/P2 标签
#endif
#ifndef TJC_HMI_CODE_COLOR
#define TJC_HMI_CODE_COLOR 0  // 黑：完成情况、区域值
#endif
#ifndef TJC_HMI_TASK_COLOR
#define TJC_HMI_TASK_COLOR 63488  // 红：任务码（命题要求醒目；白底上最扎眼）
#endif

// ── RGB565 颜色 ──────────────────────────────────────────────────
#define TJC_HMI_BLACK 0
#define TJC_HMI_WHITE 65535
#define TJC_HMI_RED 63488
#define TJC_HMI_GREEN 2016
#define TJC_HMI_BLUE 31
#define TJC_HMI_YELLOW 65504
#define TJC_HMI_GRAY 33840
#define TJC_HMI_MAGENTA 63519

typedef void (*tjc_hmi_sink_t)(const uint8_t *data, uint16_t len);

// 初始化屏幕 TX（RMT → GPIO17，9600 8N1）。false = RMT 配置失败（诊断用）。
bool tjc_hmi_init(void);
// 外部给出口（主机测试/其它传输用）。sink 必须自己追加 FF FF FF。
bool tjc_hmi_init_sink(tjc_hmi_sink_t sink);

// 发一条指令（本模块负责补 3 字节 FF FF FF）。**阻塞到发完**；不关中断、
// 不占 UART，期间 2ms 控制拍/10ms 四轮刷新照常运行（0x02 STOP 由控制拍处理）。
void tjc_hmi_send(const char *cmd);

// ── 基础图元 ────────────────────────────────────────────────────
void tjc_hmi_clear(uint16_t color);
void tjc_hmi_fill_rect(int x_px, int y_px, int w_px, int h_px, uint16_t color);
void tjc_hmi_backlight(int percent);  // dim 0~100；命题「亮光显示」用 100

// ── 自绘大字 ────────────────────────────────────────────────────
int tjc_hmi_text_width_px(const char *s);
void tjc_hmi_text_at(const char *s, int x_px, int y_px, uint16_t color);
void tjc_hmi_text_right(const char *s, int x_right_px, int y_px, uint16_t color);
void tjc_hmi_text_center(const char *s, int x_left_px, int x_right_px, int y_px,
                         uint16_t color);
int tjc_hmi_glyph_height_px(void);
float tjc_hmi_glyph_height_mm(void);

// ── 任务码版式（命题样例 156+123+516+231：前两组=P1，后两组=P2）──────
void tjc_hmi_show_task(const char *code);
void tjc_hmi_set_state(int batch, const char *state);  // 只重画那一行
// 一次性套用整屏状态（桥每步边界推一帧）：只重画变化的部分，内容没变就不发指令。
// state_a/state_b：0=WAIT 1=RUN 2=DONE；area：route_station_id_t，其它值表示不改。
void tjc_hmi_apply(const char *task_code, uint8_t state_a, uint8_t state_b, uint8_t area);

// 抓取/放置**正确性**计数（命题：显示装置上显示"抓取正确次数/放置正确次数"）。
// 替换原 DOING 行的内容：GR<ok>/<all> PL<ok>/<all>。计数没变不重画。
void tjc_hmi_set_counts(uint16_t grasp_ok, uint16_t grasp_all,
                        uint16_t place_ok, uint16_t place_all);
// 第四行：当前位于 / 要前往的区域，只重画这一行。
// 入参用站点枚举（ROUTE_ST_DOCK1/DOCK2/QR/RAW/ROUGH/TEMP），不传裸字符串。
void tjc_hmi_set_area(route_station_id_t station_id);
const char *tjc_hmi_task_code(int batch);

#endif  // TJC_HMI_H
