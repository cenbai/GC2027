// ═══════════════════════════════════════════════════════════════
// TJC 串口屏显示驱动实现（渲染 + 位操作软 UART TX）
//
// 传输为什么是位操作：ESP32-S3 三个硬件 UART 已被臂相机/IMU/雷达占满，屏只写不读，
// 只能在 GPIO18 上自己产生 UART 波形（GPIO17 是屏 TX，不接）。RMT 路线实测不可用（等待不生效，见下方注释），
// 位操作靠 CPU 忙等保证时序，确定可控。
// 阻塞语义：一条指令发完才返回（约 1.04ms/字节）；期间逐字节关中断 1.04ms，
// 2ms 控制拍与 10ms 四轮刷新在字节间隙运行，STOP 仍由控制拍处理。
//
// 无动态内存、无异常、无虚函数；缓冲全部静态。
// ═══════════════════════════════════════════════════════════════

#include "tjc_hmi.h"

#include <Arduino.h>
#include <stdio.h>
#include <string.h>

#include "esp_timer.h"          // esp_timer_get_time()：标定用硬件时基
#include "xtensa/core-macros.h"  // xthal_get_ccount()：周期计数器定时

#include "tjc_hmi_font.h"

namespace {

const int kDot = TJC_HMI_DOT_PX;
const int kRowH = 7 * TJC_HMI_DOT_PX;
const int kAdvance = 6 * TJC_HMI_DOT_PX;
const int kScreenW = TJC_HMI_WIDTH_PX;

bool g_ready = false;
tjc_hmi_sink_t g_sink = nullptr;

// 9600 8N1 ⇒ 每 bit 104us
const uint32_t kBitUs = 1000000UL / TJC_HMI_BAUD;

char g_code1[16] = "156+123";
char g_code2[16] = "516+231";
char g_state1[TJC_HMI_STATE_MAX_CHARS + 1] = "WAIT";
char g_state2[TJC_HMI_STATE_MAX_CHARS + 1] = "WAIT";
// 第四行区域：站号 → 短标签。站号口径来自 chassis/Chassis_Stations.h，
// 这里只做显示名映射（最长 7 字，与 x=370 起、右边界 790 的宽度账吻合）。
const char *const kAreaLabel[ROUTE_ST_COUNT] = {
    "HOME1",    // ROUTE_ST_DOCK1  启停区1
    "HOME2",    // ROUTE_ST_DOCK2  启停区2
    "QRCODE",   // ROUTE_ST_QR     二维码站
    "RAWS",     // ROUTE_ST_RAW    原料区
    "ROUGH",    // ROUTE_ST_ROUGH  粗加工区
    "STAGING",  // ROUTE_ST_TEMP   暂存区
};
uint8_t g_area_id = 0xFF;  // 0xFF = 尚未设置

// ── 非阻塞：命令侧写「目标状态」，显示任务写「已渲染状态」──────────────
// 绘制是 9600 下的位操作，整屏约 2s。放在命令任务里会卡住整条指令流水，
// 所以命令侧只更新目标状态并置脏位就返回，绘制交给 tjc_hmi_task（core0 后台域）。
enum { DIRTY_ALL = 0x1u };   // 只用"有事要处理"一个语义，具体重画什么由显示任务比较得出

portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
volatile uint32_t s_dirty = 0;
char s_want_code[20] = "";        // 目标任务码原文（空 = 不下发）
uint8_t s_want_st[2] = {0, 0};    // 目标完成情况 0=WAIT 1=RUN 2=DONE
uint16_t s_want_cnt[2] = {0, 0};  // 目标 GR/PL 正确次数

char s_show_code[20] = "";        // 已渲染的任务码原文
char s_show_st[2][TJC_HMI_STATE_MAX_CHARS + 1] = {"WAIT", "WAIT"};
uint16_t s_show_cnt[2] = {0, 0};
bool s_task_up = false;

// 位操作发 UART。GPIO 寄存器直写，避开 digitalWrite 的查表开销吃掉 bit 预算。
//
// ⚠ ESP32-S3 的 out_w1ts/out_w1tc 只覆盖 GPIO0~31；GPIO32 及以上在 out1_w1ts/out1_w1tc。
// 用错寄存器时 1u<<43 在 32 位上移位计数回绕成 43&31=11 ⇒ 电平写到 GPIO11（夹爪舵机脚）
// 上，GPIO43 一个电平都出不去，屏自然一直停在出厂 demo。
#if (TJC_HMI_TX_PIN) < 32
inline void tx_high() { GPIO.out_w1ts = (1u << (TJC_HMI_TX_PIN)); }
inline void tx_low() { GPIO.out_w1tc = (1u << (TJC_HMI_TX_PIN)); }
#else
inline void tx_high() { GPIO.out1_w1ts.val = (1u << ((TJC_HMI_TX_PIN) - 32)); }
inline void tx_low() { GPIO.out1_w1tc.val = (1u << ((TJC_HMI_TX_PIN) - 32)); }
#endif

// 为什么不用 RMT（2026-11-03 实测，S3 + Arduino core 2.0.17）：
//   实测 rmt_write_items(wait_tx_done=true) 与额外的 rmt_wait_tx_done() 都只等到
//   「约 1 个 item 发完」就返回（probe：40 item 148us / 10 item 157us / 1 item 121us，
//   标称应为 4160/1040/104us）。于是后一块立刻覆盖 RMT 内存 ⇒ 波形根本没按时钟发出去，
//   屏收不到（表现为屏一直停在出厂 demo）。位操作的时序由 CPU 忙等保证，确定可控。
//
// 用 CPU 周期计数器定时。为什么不用 micros()：实测 micros() 单次约 5us，
//   按「绝对时刻 + micros() 忙等」测出来 n=1 用 1091us（标称 1040），每位偏 +4.8%，
//   10 位累积漂移接近半个 bit ⇒ 屏端采样点错位，收不到正确字节。
//   240MHz ÷ 9600 = 25000 周期/位，是整数、零累积误差。
// 每字节 1.04ms 且期间关中断：104us 的 bit 被 tick ISR 拉长 ~20us 就会判错。
// 逐字节关/开中断，字节之间留出时间给 2ms 控制拍与 10ms 四轮刷新。
// 周期/位：运行期用硬件定时器标定（见 tjc_hmi_init）。
// 直接用 F_CPU/BAUD 实测偏 +4.7%（1089us vs 标称 1040us），说明 F_CPU 与实际时钟不符，
// 10 位累积漂移接近半个 bit，屏端采样点会错位。
uint32_t g_cycles_per_bit = 25000;
uint8_t g_tx_pin_state = 0;  // init 里在配成 OUTPUT 之前探一次，之后就不要再动这个脚
uint32_t g_cycles_per_us = 240;
uint32_t g_calib_us = 0;

const uint32_t kCyclesPerBit() { return g_cycles_per_bit; }

void bb_write_bytes(const uint8_t *data, uint16_t len) {
  const uint32_t cpb = kCyclesPerBit();
  for (uint16_t i = 0; i < len; i++) {
    const uint8_t b = data[i];
    portDISABLE_INTERRUPTS();
    const uint32_t c0 = xthal_get_ccount();
    tx_low();  // 起始位
    for (int k = 0; k < 8; k++) {  // 8 数据位，LSB 先
      const uint32_t target = c0 + static_cast<uint32_t>(k + 1) * cpb;
      while (static_cast<int32_t>(xthal_get_ccount() - target) < 0) {
      }
      if ((b >> k) & 1u) {
        tx_high();
      } else {
        tx_low();
      }
    }
    const uint32_t c_stop = c0 + 9 * cpb;
    while (static_cast<int32_t>(xthal_get_ccount() - c_stop) < 0) {
    }
    tx_high();  // 停止位
    const uint32_t c_end = c0 + 10 * cpb;
    while (static_cast<int32_t>(xthal_get_ccount() - c_end) < 0) {
    }
    portENABLE_INTERRUPTS();
  }
}

void bb_sink(const uint8_t *data, uint16_t len) { bb_write_bytes(data, len); }

// 完成情况配色。白底黑字下彩色（绿/黄）对比度差，统一用正文色；
// 若将来改回深底，把这里换回 GREEN/YELLOW/GRAY 即可。
uint16_t state_color(const char *s) {
  (void)s;
  return TJC_HMI_CODE_COLOR;
}

void hline(int y_px) {
  char cmd[48];
  snprintf(cmd, sizeof cmd, "fill 0,%d,%d,3,%d", y_px, kScreenW, TJC_HMI_HEAD_COLOR);
  tjc_hmi_send(cmd);
}

// 5x7 字模按 dot 放大：同行连续点合并、上下整段一致的纵向合并，减少指令数。
void glyph(char ch, int x_px, int y_px, uint16_t color) {
  const uint8_t *g = TJC_HMI_FONT5X7[tjc_hmi_font_index(ch)];
  uint8_t bits[TJC_HMI_FONT_ROWS][TJC_HMI_FONT_COLS];
  bool used[TJC_HMI_FONT_ROWS][TJC_HMI_FONT_COLS];
  for (int r = 0; r < TJC_HMI_FONT_ROWS; r++) {
    for (int c = 0; c < TJC_HMI_FONT_COLS; c++) {
      bits[r][c] = (g[r] >> (4 - c)) & 1;
      used[r][c] = false;
    }
  }

  char cmd[72];
  for (int r = 0; r < TJC_HMI_FONT_ROWS; r++) {
    for (int c = 0; c < TJC_HMI_FONT_COLS; c++) {
      if (!bits[r][c] || used[r][c]) continue;

      int c2 = c;
      while (c2 + 1 < TJC_HMI_FONT_COLS && bits[r][c2 + 1] && !used[r][c2 + 1]) c2++;

      int r2 = r;
      while (r2 + 1 < TJC_HMI_FONT_ROWS) {
        bool same = true;
        for (int cc = c; cc <= c2; cc++) {
          if (!bits[r2 + 1][cc] || used[r2 + 1][cc]) {
            same = false;
            break;
          }
        }
        if (!same) break;
        r2++;
      }
      for (int rr = r; rr <= r2; rr++) {
        for (int cc = c; cc <= c2; cc++) used[rr][cc] = true;
      }

      snprintf(cmd, sizeof cmd, "fill %d,%d,%d,%d,%u", x_px + c * kDot, y_px + r * kDot,
               (c2 - c + 1) * kDot, (r2 - r + 1) * kDot, static_cast<unsigned>(color));
      tjc_hmi_send(cmd);
    }
  }
}

void draw_text(const char *s, int x_px, int y_px, uint16_t color) {
  if (s == nullptr) return;
  for (int i = 0; s[i] != 0; i++) glyph(s[i], x_px + i * kAdvance, y_px, color);
}

void draw_header(void) {
  char cmd[48];
  snprintf(cmd, sizeof cmd, "fill 0,%d,%d,%d,%d", TJC_HMI_Y_HEAD_PX - 12, kScreenW, kRowH + 24,
           TJC_HMI_BG_COLOR);
  tjc_hmi_send(cmd);

  // TASK 左对齐到任务码列起点（= 分号右邻），与下面 A;/B; 的行首对齐；
  // 居中会让它比任务码整体右移约 90px，看起来是错位的。
  tjc_hmi_text_at("TASK", TJC_HMI_X_CODE_PX, TJC_HMI_Y_HEAD_PX, TJC_HMI_HEAD_COLOR);
  tjc_hmi_text_right("STATE", TJC_HMI_X_RIGHT_PX, TJC_HMI_Y_HEAD_PX, TJC_HMI_HEAD_COLOR);

  hline(TJC_HMI_Y_HEAD_PX + kRowH + 12);
}

void draw_row(int batch, const char *code, const char *state) {
  const int y_px = (batch == 1) ? TJC_HMI_Y_ROW1_PX : TJC_HMI_Y_ROW2_PX;

  char cmd[48];
  snprintf(cmd, sizeof cmd, "fill 0,%d,%d,%d,%d", y_px - 8, kScreenW, kRowH + 16,
           TJC_HMI_BG_COLOR);
  tjc_hmi_send(cmd);

  // 批次标签 A: / B:（冒号与任务码分隔）；两个字宽与原来的 P1/P2 相同，列位不用改
  char lab[4];
  snprintf(lab, sizeof lab, "%c:", (batch == 1) ? 'A' : 'B');
  tjc_hmi_text_at(lab, TJC_HMI_X_LAB_PX, y_px, TJC_HMI_HEAD_COLOR);
  tjc_hmi_text_at(code, TJC_HMI_X_CODE_PX, y_px, TJC_HMI_TASK_COLOR);

  char st[TJC_HMI_STATE_MAX_CHARS + 1];
  strncpy(st, state, TJC_HMI_STATE_MAX_CHARS);
  st[TJC_HMI_STATE_MAX_CHARS] = 0;
  tjc_hmi_text_right(st, TJC_HMI_X_RIGHT_PX, y_px, state_color(st));
}

const char *area_label(uint8_t id) {
  return (id < ROUTE_ST_COUNT) ? kAreaLabel[id] : "--";
}

// 第四行：抓取/放置**正确次数**（命题口径：只要求这两个数，不含尝试次数）。
void draw_counts_row_values(uint16_t gr_ok, uint16_t pl_ok) {
  const int y_px = TJC_HMI_Y_ROW3_PX;
  char cmd[48];
  snprintf(cmd, sizeof cmd, "fill 0,%d,%d,%d,%d", y_px - 8, kScreenW, kRowH + 16,
           TJC_HMI_BG_COLOR);
  tjc_hmi_send(cmd);

  char buf[24];
  snprintf(buf, sizeof buf, "GR:%u PL:%u", (unsigned)gr_ok, (unsigned)pl_ok);
  tjc_hmi_text_at(buf, TJC_HMI_X_LAB_PX, y_px, TJC_HMI_HEAD_COLOR);
}

// 在正中间那个 '+' 处拆两批：156+123+516+231 → 156+123 | 516+231
void split_task(const char *code, char *a, size_t acap, char *b, size_t bcap) {
  int plus_at[8];
  int n_plus = 0;
  for (int i = 0; code[i] != 0 && n_plus < 8; i++) {
    if (code[i] == '+') plus_at[n_plus++] = i;
  }
  if (n_plus >= 1) {
    const int split = plus_at[n_plus / 2];
    size_t n1 = static_cast<size_t>(split);
    if (n1 > acap - 1) n1 = acap - 1;
    memcpy(a, code, n1);
    a[n1] = 0;
    strncpy(b, code + split + 1, bcap - 1);
    b[bcap - 1] = 0;
  } else {
    strncpy(a, code, acap - 1);
    a[acap - 1] = 0;
    b[0] = 0;
  }
}

// 读引脚在内部下拉/上拉下的电平：返回 (pd<<1)|pu。
// ⚠ 只能在 pinMode(OUTPUT) 之前对 TX 脚用；对已配成输出的脚用会把驱动关掉。
uint8_t probe_pin_state(int pin) {
  pinMode(pin, INPUT_PULLDOWN);
  delay(5);
  const int pd = digitalRead(pin);
  pinMode(pin, INPUT_PULLUP);
  delay(5);
  const int pu = digitalRead(pin);
  pinMode(pin, INPUT);
  return static_cast<uint8_t>((pd << 1) | pu);
}

}  // namespace

// ── 基础图元（这些是"立即发"的同步接口，只给显示任务/调试用）─────────
// 面板 R/B 通道可能相反：只在"真正发给屏"的这一处做一次变换，上层一律用标准 RGB565。
uint16_t screen_color(uint16_t c) {
#if TJC_HMI_RB_SWAP
  return static_cast<uint16_t>(((c & 0xF800u) >> 11) | (c & 0x07E0u) | ((c & 0x001Fu) << 11));
#else
  return c;
#endif
}

void tjc_hmi_send(const char *cmd) {
  if (!g_ready || cmd == nullptr) return;
  static uint8_t buf[96];
  size_t n = strlen(cmd);
  if (n > sizeof buf - 3) n = sizeof buf - 3;
  memcpy(buf, cmd, n);
  buf[n] = 0xFF;
  buf[n + 1] = 0xFF;
  buf[n + 2] = 0xFF;
  g_sink(buf, static_cast<uint16_t>(n + 3));

  // 位操作是"关中断忙等"：一条指令 ~22ms 基本不放手。整屏上百条 ⇒ 连续几秒饿死
  // core0 的 IDLE0，task WDT（默认盯 IDLE0，超时 5s）会直接 abort。
  // 每 8 条让出 1 tick：字节间的空隙对 UART 完全无害，代价约 4%。
  static uint32_t s_send_cnt = 0;
  if ((++s_send_cnt & 0x07u) == 0u) vTaskDelay(1);
}

void tjc_hmi_fill_rect(int x_px, int y_px, int w_px, int h_px, uint16_t color) {
  char cmd[56];
  snprintf(cmd, sizeof cmd, "fill %d,%d,%d,%d,%u", x_px, y_px, w_px, h_px,
           static_cast<unsigned>(screen_color(color)));
  tjc_hmi_send(cmd);
}

// 整屏铺色用 fill 而不是 cls：实机 cls 在这块屏上不生效，fill 正常。
void tjc_hmi_clear(uint16_t color) {
  tjc_hmi_fill_rect(0, 0, kScreenW, TJC_HMI_HEIGHT_PX, color);
}

void tjc_hmi_backlight(int percent) {
  if (percent < 0) percent = 0;
  if (percent > 100) percent = 100;
  char cmd[24];
  snprintf(cmd, sizeof cmd, "dim=%d", percent);
  tjc_hmi_send(cmd);
}

int tjc_hmi_text_width_px(const char *s) {
  if (s == nullptr) return 0;
  const int n = static_cast<int>(strlen(s));
  return n ? (6 * n - 1) * kDot : 0;
}

void tjc_hmi_text_at(const char *s, int x_px, int y_px, uint16_t color) {
  draw_text(s, x_px, y_px, color);
}

void tjc_hmi_text_right(const char *s, int x_right_px, int y_px, uint16_t color) {
  draw_text(s, x_right_px - tjc_hmi_text_width_px(s), y_px, color);
}

void tjc_hmi_text_center(const char *s, int x_left_px, int x_right_px, int y_px,
                         uint16_t color) {
  draw_text(s, x_left_px + ((x_right_px - x_left_px) - tjc_hmi_text_width_px(s)) / 2, y_px,
            color);
}

int tjc_hmi_glyph_height_px(void) { return kRowH; }

float tjc_hmi_glyph_height_mm(void) {
  return static_cast<float>(kRowH) * TJC_HMI_VISIBLE_MM_Y / static_cast<float>(TJC_HMI_HEIGHT_PX);
}

// ══ 对外接口：全部非阻塞 ══════════════════════════════════════════════

static const char *const kStateName[3] = {"WAIT", "RUN", "DONE"};

static inline int state_id_of(const char *s) {
  if (s == nullptr) return 0;
  if (strcasecmp(s, "RUN") == 0 || strcasecmp(s, "RUNNING") == 0 ||
      strcasecmp(s, "DOING") == 0) {
    return 1;
  }
  if (strcasecmp(s, "DONE") == 0 || strcasecmp(s, "OK") == 0 ||
      strcasecmp(s, "PASS") == 0) {
    return 2;
  }
  return 0;
}

static void mark_dirty(void) {
  portENTER_CRITICAL(&s_mux);
  s_dirty |= DIRTY_ALL;
  portEXIT_CRITICAL(&s_mux);
}

void tjc_hmi_show_task(const char *code) {
  if (code == nullptr || *code == 0) return;
  portENTER_CRITICAL(&s_mux);
  strncpy(s_want_code, code, sizeof s_want_code - 1);
  s_want_code[sizeof s_want_code - 1] = 0;
  // 换任务码 = 整屏换内容：完成情况归零，避免把上一单的状态带到新单上
  s_want_st[0] = 0;
  s_want_st[1] = 0;
  s_dirty |= DIRTY_ALL;
  portEXIT_CRITICAL(&s_mux);
}

void tjc_hmi_set_state(int batch, const char *state) {
  if (state == nullptr || *state == 0) return;
  portENTER_CRITICAL(&s_mux);
  s_want_st[(batch == 1) ? 0 : 1] = static_cast<uint8_t>(state_id_of(state));
  s_dirty |= DIRTY_ALL;
  portEXIT_CRITICAL(&s_mux);
}

void tjc_hmi_set_counts(uint16_t grasp_ok, uint16_t grasp_all,
                        uint16_t place_ok, uint16_t place_all) {
  (void)grasp_all;
  (void)place_all;
  portENTER_CRITICAL(&s_mux);
  s_want_cnt[0] = grasp_ok;
  s_want_cnt[1] = place_ok;
  s_dirty |= DIRTY_ALL;
  portEXIT_CRITICAL(&s_mux);
}

void tjc_hmi_apply(const char *task_code, uint8_t state_a, uint8_t state_b, uint8_t area) {
  (void)area;  // 第四行已改为 GR/PL 正确次数，不再显示区域
  portENTER_CRITICAL(&s_mux);
  if (task_code != nullptr && *task_code != 0) {
    strncpy(s_want_code, task_code, sizeof s_want_code - 1);
    s_want_code[sizeof s_want_code - 1] = 0;
  }
  if (state_a < 3) s_want_st[0] = state_a;
  if (state_b < 3) s_want_st[1] = state_b;
  s_dirty |= DIRTY_ALL;
  portEXIT_CRITICAL(&s_mux);
}

const char *tjc_hmi_task_code(int batch) {
  return (batch == 1) ? g_code1 : g_code2;
}

// ── 显示任务侧：把目标状态与已渲染状态做差，只重画变化的那一块 ──────────
static const int kStateCellW = 6 * TJC_HMI_STATE_MAX_CHARS * kDot + 8;
static const int kStateCellX = TJC_HMI_X_RIGHT_PX - kStateCellW;

// 只刷完成情况那一格（约 1 条底色 + 十来个字形块），不碰任务码
static void draw_state_cell(int batch) {
  const int idx = (batch == 1) ? 0 : 1;
  const int y_px = (batch == 1) ? TJC_HMI_Y_ROW1_PX : TJC_HMI_Y_ROW2_PX;
  char cmd[64];
  snprintf(cmd, sizeof cmd, "fill %d,%d,%d,%d,%u", kStateCellX, y_px - 8, kStateCellW,
           kRowH + 16, static_cast<unsigned>(screen_color(TJC_HMI_BG_COLOR)));
  tjc_hmi_send(cmd);
  tjc_hmi_text_right(s_show_st[idx], TJC_HMI_X_RIGHT_PX, y_px, state_color(s_show_st[idx]));
}

static void render_full(void) {
  split_task(s_show_code[0] ? s_show_code : "--",
             g_code1, sizeof g_code1, g_code2, sizeof g_code2);
  tjc_hmi_clear(TJC_HMI_BG_COLOR);
  draw_header();
  draw_row(1, g_code1, s_show_st[0]);
  draw_row(2, g_code2, s_show_st[1]);
  draw_counts_row_values(s_show_cnt[0], s_show_cnt[1]);
}

// 显示任务主体：上电后先把屏自带工程压住，再画待机画面，之后按脏位增量绘制。
void tjc_hmi_task(void *arg) {
  (void)arg;
#if TJC_HMI_REF_STOP
  // 屏自带工程会在上电后铺一次自己的画面（它比 ESP 慢），用 ref_stop 冻结它的
  // 控件刷新；fill 直接写帧缓冲不受影响，于是它再也压不上来。
  tjc_hmi_send("ref_stop");
#endif
  vTaskDelay(pdMS_TO_TICKS(2500));   // 等屏自己的工程画完（不占用 setup 的时间）
  render_full();

  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(20));
    uint32_t d;
    char want_code[20];
    uint8_t want_st[2];
    uint16_t want_cnt[2];
    portENTER_CRITICAL(&s_mux);
    d = s_dirty;
    s_dirty = 0;
    memcpy(want_code, s_want_code, sizeof want_code);
    want_st[0] = s_want_st[0];
    want_st[1] = s_want_st[1];
    want_cnt[0] = s_want_cnt[0];
    want_cnt[1] = s_want_cnt[1];
    portEXIT_CRITICAL(&s_mux);
    if (!d) continue;

    // 1) 任务码变了 ⇒ 整屏重画（两行内容 + 表头），罕见
    bool code_changed = false;
    if (want_code[0] != 0 && strcmp(want_code, s_show_code) != 0) {
      strncpy(s_show_code, want_code, sizeof s_show_code - 1);
      s_show_code[sizeof s_show_code - 1] = 0;
      code_changed = true;
    }
    // 2) 完成情况变了 ⇒ 只刷那一格
    bool st_changed[2] = {false, false};
    for (int i = 0; i < 2; i++) {
      const char *want = kStateName[want_st[i] < 3 ? want_st[i] : 0];
      if (strcmp(s_show_st[i], want) != 0) {
        strncpy(s_show_st[i], want, TJC_HMI_STATE_MAX_CHARS);
        s_show_st[i][TJC_HMI_STATE_MAX_CHARS] = 0;
        st_changed[i] = true;
      }
    }
    // 3) GR/PL 变了 ⇒ 只刷第四行
    bool cnt_changed = (s_show_cnt[0] != want_cnt[0]) || (s_show_cnt[1] != want_cnt[1]);
    if (cnt_changed) {
      s_show_cnt[0] = want_cnt[0];
      s_show_cnt[1] = want_cnt[1];
    }

    if (code_changed) {
      render_full();
      // render_full 已用当前 s_show_st / s_show_cnt 重画，后面的格子增量就不用了
    } else {
      if (st_changed[0]) draw_state_cell(1);
      if (st_changed[1]) draw_state_cell(2);
      if (cnt_changed) draw_counts_row_values(s_show_cnt[0], s_show_cnt[1]);
    }
  }
}

bool tjc_hmi_init(void) {
  // 50ms 长窗标定 CPU 周期/微秒：窗口越长单次抖动影响越小。
  // 1e6/9600 = 1250/12 微秒/位 ⇒ 周期/位 = cycles_per_us * 1250 / 12。
  {
    const int64_t t0 = esp_timer_get_time();
    const uint32_t c0 = xthal_get_ccount();
    delay(50);
    const uint32_t c1 = xthal_get_ccount();
    const int64_t t1 = esp_timer_get_time();
    const int64_t us = t1 - t0;
    g_calib_us = static_cast<uint32_t>(us);
    if (us > 1000) {
      const uint32_t cpu = static_cast<uint32_t>((c1 - c0) / static_cast<uint32_t>(us));
      if (cpu >= 40 && cpu <= 1000) {
        g_cycles_per_us = cpu;
        g_cycles_per_bit = static_cast<uint32_t>(
            (static_cast<uint64_t>(cpu) * 1250ull + 6ull) / 12ull);
      }
    }
  }

  // 探针必须在 pinMode(OUTPUT) 之前做，且之后绝不能再把这个脚设成 INPUT，
  // 否则输出驱动被关掉、位操作写的电平根本到不了引脚。
  g_tx_pin_state = probe_pin_state(TJC_HMI_TX_PIN);

  pinMode(TJC_HMI_TX_PIN, OUTPUT);
  // UART 空闲电平是高。不顶高的话屏会把低电平当连续起始位、每 bit 吃一个 0x00。
  tx_high();
  g_sink = bb_sink;
  g_ready = true;

  Serial.printf("[HMI] TJC8048X270 TX=GPIO%d %ubps wired=%d cyc/bit=%lu glyph=%dpx(~%.1fmm)\n",
                TJC_HMI_TX_PIN, static_cast<unsigned>(TJC_HMI_BAUD),
                (g_tx_pin_state == 3) ? 1 : 0, static_cast<unsigned long>(g_cycles_per_bit),
                kRowH, tjc_hmi_glyph_height_mm());

  // 绘制全部交给后台任务（core0，与雷达解析同一个后台域）：setup 立即返回，
  // 命令任务此后也只在 setter 里置脏位，不会被 9600 的位操作卡住。
  s_task_up = (xTaskCreatePinnedToCore(tjc_hmi_task, "tjc_hmi", 4096, nullptr, 1, nullptr, 0) == pdPASS);
  if (!s_task_up) Serial.println("[HMI] !! display task create FAIL");
  return true;
}

bool tjc_hmi_init_sink(tjc_hmi_sink_t sink) {
  if (sink == nullptr) return false;
  g_sink = sink;
  g_ready = true;
  return true;
}
