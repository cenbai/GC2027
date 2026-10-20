// IWT603 WIT 私有协议层实现，接口见 imu_iwt603.h。
// 2026-09-30 bringup 实测定案（temp/iwt603_bringup，见 temp/wit_iwt603/PROTOCOL_NOTES.md
// 第六/七节）：默认波特率实为 115200；WZSTATIC=0/RRATE/RSW 写入生效；
// 命令帧间必须 ≥50ms 间隔（IWT_CMD_GAP_MS，勿回退）。

#include <Arduino.h>
#include "link/usb_tx.h"
#include "imu_iwt603.h"

#include "config/imu.h"   // IMU_PUMP_EN：core0 泵任务与读回等待可能并发调用本层

#if IMU_PUMP_EN
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#endif

#define IWT_FRAME_LEN 11  // 0x55 TYPE + 8 data + SUM

static iwt603_data_t d;
static HardwareSerial *iwt_uart = &Serial1;   // UART1（GPIO15=RX/16=TX），原 MaixCAM 备用链路已让出（2026-09-30 串口分配定案）

// ── 0x55 帧解析状态机 ─────────────────────────────────────────
static uint8_t  rx_buf[IWT_FRAME_LEN];
static uint8_t  rx_n = 0;

// ── 寄存器读回暂存（0x5F 帧与 iwt603_read_reg 之间交接）─────────
static uint16_t s_readback[4];
static volatile bool s_readback_ready = false;
static uint32_t s_gyro_frame_cnt = 0;   // 收到的 0x52 帧数（pump 增量检测用）

// UART 解析是单实例状态机：core0 泵任务、core1 的寄存器读回等待都会调 pump，
// 必须串行化（写入命令不碰解析状态，不需要加锁）。仅 IMU_PUMP_EN=1 时存在跨核并发。
#if IMU_PUMP_EN
static SemaphoreHandle_t s_pump_mux = NULL;
#endif

// 命令发送（定义在文件后部，begin 的波特率升级序列先用）
static void cmd_unlock(void);
static void cmd_write(uint8_t addr, uint16_t val);
static void cmd_save(void);

static void rx_reset(void) { rx_n = 0; }

// 处理一帧完整数据（rx_buf 已收满 11 字节）
static void rx_frame(void)
{
    const uint8_t type = rx_buf[1];
    uint8_t sum = 0;
    for (int i = 0; i < IWT_FRAME_LEN - 1; i++) sum += rx_buf[i];
    if (sum != rx_buf[IWT_FRAME_LEN - 1]) { d.rx_bad++; return; }

    auto i16le = [&](int off) -> int16_t {
        return (int16_t)((uint16_t)rx_buf[off] | ((uint16_t)rx_buf[off + 1] << 8));
    };

    switch (type) {
    case 0x51:  // 加速度 + 温度：raw/32768*16 g
        for (int i = 0; i < 3; i++)
            d.acc[i] = (float)i16le(2 + i * 2) / 32768.0f * 16.0f;
        d.acc_fresh = true;
        break;
    case 0x52:  // 角速度：raw/32768*2000 °/s（量程固定，见头文件）
        for (int i = 0; i < 3; i++)
            d.gyr[i] = (float)i16le(2 + i * 2) / 32768.0f * 2000.0f;
        d.gyro_fresh = true;
        s_gyro_frame_cnt++;
        break;
    case 0x53:  // 姿态角：raw/32768*180 °
        for (int i = 0; i < 3; i++)
            d.euler_deg[i] = (float)i16le(2 + i * 2) / 32768.0f * 180.0f;
        d.angle_fresh = true;
        break;
    case 0x5F:  // 寄存器读回：4 个寄存器，存到 pending 由 iwt603_read_reg 取走
        for (int i = 0; i < 4; i++)
            s_readback[i] = (uint16_t)rx_buf[2 + i * 2] | ((uint16_t)rx_buf[3 + i * 2] << 8);
        s_readback_ready = true;
        break;
    default:    // 其余类型（TIME/MAG/PORT/QUAT…）正常收到但忽略
        break;
    }
    d.rx_frames++;
}

static bool wait_first_frame(uint32_t timeout_ms)
{
    const uint32_t t0 = millis();
    while (millis() - t0 < timeout_ms) {
        iwt603_pump();
        if (d.rx_frames > 0) return true;
        delay(5);
    }
    return false;
}

bool iwt603_begin(void)
{
#if IMU_PUMP_EN
    // 先于任何 pump 调用创建（begin→wait_first_frame 就会 pump；泵任务在 init 之后才建）。
    if (s_pump_mux == NULL) s_pump_mux = xSemaphoreCreateMutex();
#endif
    memset(&d, 0, sizeof d);
    rx_reset();
    s_readback_ready = false;

    // 波特率自适应：规格书"模组参数"表默认档填 921600（旧系列惯例 9600），
    // 目标 115200 优先（可能已被上位机配过），逐档探测。
    static const uint32_t try_bauds[] = { IWT603_BAUD, 921600, 9600 };
    for (unsigned i = 0; i < sizeof try_bauds / sizeof try_bauds[0]; i++) {
        const uint32_t baud = try_bauds[i];
        iwt_uart->end();
        delay(50);
        iwt_uart->begin(baud, SERIAL_8N1, IWT603_RX_PIN, IWT603_TX_PIN);
        if (!wait_first_frame(IWT603_ONLINE_TIMEOUT_MS)) continue;

        if (baud == IWT603_BAUD) {
            LOG.printf("[I] IWT603 online @%d\n", (int)baud);
            return true;
        }
        // 非目标波特率：按官方流程升级——解锁 → 写 BAUD → 【切到目标波特率】
        // → 再解锁 → 保存。保存必须在新的波特率下发（旧波特率下保存不落盘）。
        LOG.printf("[I] IWT603 online @%d, upgrading to %d...\n", (int)baud, IWT603_BAUD);
        cmd_unlock(); delay(200);
        cmd_write(IWT_REG_BAUD, IWT_BAUD_VAL_115200);
        delay(200);
        iwt_uart->end();
        delay(50);
        iwt_uart->begin(IWT603_BAUD, SERIAL_8N1, IWT603_RX_PIN, IWT603_TX_PIN);
        cmd_unlock(); delay(200);
        cmd_save();
        if (wait_first_frame(IWT603_ONLINE_TIMEOUT_MS)) {
            LOG.printf("[I] IWT603 upgraded to %d\n", IWT603_BAUD);
            return true;
        }
        LOG.println("[I!] IWT603 no frame after baud switch -> check manual baud table");
        return false;
    }
    LOG.printf("[I!] IWT603 no response @115200/921600/9600 (RX=%d TX=%d) -> check wiring/power\n",
                  IWT603_RX_PIN, IWT603_TX_PIN);
    return false;
}

bool iwt603_pump(void)
{
#if IMU_PUMP_EN
    // 正常由 begin 创建；兜底路径（begin 之前的单线程调用）也不允许无锁并发。
    if (s_pump_mux == NULL) s_pump_mux = xSemaphoreCreateMutex();
    if (s_pump_mux != NULL && xSemaphoreTake(s_pump_mux, portMAX_DELAY) != pdTRUE) return false;
#endif
    const uint32_t gyro_before = s_gyro_frame_cnt;
    while (iwt_uart->available()) {
        const uint8_t b = (uint8_t)iwt_uart->read();
        if (rx_n == 0 && b != 0x55) continue;          // 帧间噪声字节跳过
        rx_buf[rx_n++] = b;
        if (rx_n >= IWT_FRAME_LEN) { rx_frame(); rx_reset(); }
    }
    const bool got_gyro = s_gyro_frame_cnt != gyro_before;   // 本次调用收到了新陀螺帧
#if IMU_PUMP_EN
    if (s_pump_mux != NULL) xSemaphoreGive(s_pump_mux);
#endif
    return got_gyro;
}

const iwt603_data_t *iwt603_get(void) { return &d; }

// ── 命令发送：内部 解锁 → 写 → 保存 ────────────────────────────
// 协议要求写操作 10s 内完成（超时自动锁），这里一次会话内发完。

static void cmd_unlock(void)
{
    static const uint8_t u[5] = {0xFF, 0xAA, 0x69, 0x88, 0xB5};
    iwt_uart->write(u, sizeof u);
    iwt_uart->flush();
}

static void cmd_save(void)
{
    static const uint8_t s[5] = {0xFF, 0xAA, 0x00, 0x00, 0x00};
    iwt_uart->write(s, sizeof s);
    iwt_uart->flush();
}

static void cmd_write(uint8_t addr, uint16_t val)
{
    const uint8_t w[5] = {0xFF, 0xAA, addr, (uint8_t)(val & 0xFF), (uint8_t)(val >> 8)};
    iwt_uart->write(w, sizeof w);
    iwt_uart->flush();
}

// 命令帧间最小间隔（ms）。2026-09-30 IWT603 实机 bringup 定案：模块命令解析器
// 要求帧间有间隔，反连发（unlock/write/save 背靠背 flush）会整体被吞——
// 表现为写寄存器"成功"但读写全部无效（RRATE 写 0.5Hz 帧率不变、读无 0x5F 应答）；
// 加 50~100ms 间隔后写立即生效、读正常应答。已固化为本层固定行为，勿回退。
#define IWT_CMD_GAP_MS 100

bool iwt603_write_reg(uint8_t addr, uint16_t val)
{
    if (!iwt_uart) return false;
    cmd_unlock();
    delay(IWT_CMD_GAP_MS);
    cmd_write(addr, val);
    delay(IWT_CMD_GAP_MS);
    cmd_save();
    return true;
}

bool iwt603_write_regs(const uint8_t *pairs, uint8_t pair_count)
{
    if (!iwt_uart || pair_count == 0) return false;
    cmd_unlock();
    delay(IWT_CMD_GAP_MS);
    for (uint8_t i = 0; i < pair_count; i++) {
        const uint8_t *p = pairs + i * 3;   // 每对 {addr, val_lo, val_hi}
        cmd_write(p[0], (uint16_t)p[1] | ((uint16_t)p[2] << 8));
        delay(IWT_CMD_GAP_MS / 2);
    }
    delay(IWT_CMD_GAP_MS);
    cmd_save();
    return true;
}

// 仅 init 期调用（此时泵任务尚未创建，单线程）；运行期不做寄存器读回。
// 若将来加运行期读回，s_readback_ready 的置位/清位握手也要纳入 s_pump_mux。
bool iwt603_read_reg(uint8_t addr, uint16_t *out4, uint32_t timeout_ms)
{
    if (!iwt_uart || !out4) return false;
    s_readback_ready = false;
    cmd_unlock();                       // 读也要先解锁（10s 窗口）
    delay(IWT_CMD_GAP_MS);
    const uint8_t r[5] = {0xFF, 0xAA, IWT_REG_READADDR, addr, 0x00};
    iwt_uart->write(r, sizeof r);
    iwt_uart->flush();
    const uint32_t t0 = millis();
    while (millis() - t0 < timeout_ms) {
        iwt603_pump();                  // 读回应答帧（0x5F）在数据流里
        if (s_readback_ready) {
            for (int i = 0; i < 4; i++) out4[i] = s_readback[i];
            return true;
        }
        delay(2);
    }
    for (int i = 0; i < 4; i++) out4[i] = 0;
    return false;
}
