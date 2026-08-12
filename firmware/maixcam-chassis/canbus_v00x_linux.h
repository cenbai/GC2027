#ifndef _CANBUS_V00X_LINUX_H
#define _CANBUS_V00X_LINUX_H

#include <stdbool.h>
#include <stdint.h>
#include <unistd.h>
#include <fcntl.h>
#include <time.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>

/*
 * ============================================================
 *  Hardware Abstraction — 调用方必须提供:
 * ============================================================
 *
 *  可调用:
 *     can_hal_rx()           → 返回 0(显性) 或 1(隐性)
 *     can_hal_tx(val)        → 驱动 TX: val=0(显性), val=1(隐性)
 *     can_hal_now_us()       → 返回当前微秒时间戳
 *
 *   初始化 (主循环启动前调用):
 *     can_hal_init(tx_gpio, rx_gpio)  → 0=成功
 *
 *   每个 bit 周期调用:
 *     can_hal_wait_us(us)    → 忙等指定微秒数
 *
 *   回调:
 *     canbus_rx_callback(fr) → 收到帧后触发 (如果 CAN_USE_RX_CALLBACK=1)
 *
 *  主循环需自行实现:
 *     - 轮询 RX 引脚检测下降沿 (SOF)
 *     - 以 bit 周期为间隔调用 canbus_timer_sample() 和 canbus_timer_boundary()
 * ============================================================
 */

/* 可省略的属性装饰器（ARM/RISC-V RAM函数用，Linux 不需要） */
#define RUN_FROM_RAM_DECORATOR

/* 以下由调用方 #define 后 include 本文件：
 *   CAN_KBPS         — 波特率 (kbps)
 *   CAN_TX_OPEN_DRAIN — 0=推挽, 1=开漏 (可选, 默认0)
 *   CAN_USE_RX_CALLBACK — 1=启用回调 (可选, 默认0)
 */
#ifndef CAN_KBPS
#error "必须 #define CAN_KBPS 再 include canbus_v00x_linux.h"
#endif

#define CAN_DOMINANT false
#define CAN_RECESIVE true

/* 时序 (微秒级) */
#define CAN_BIT_US          (1000 / CAN_KBPS)
#define CAN_SAMPLE_PCT      75
#define CAN_SAMPLE_US       (CAN_BIT_US * CAN_SAMPLE_PCT / 100)
#define CAN_RESYNC_EARLY_US (CAN_BIT_US / 5)
#define CAN_RESYNC_LATE_US  (CAN_BIT_US * 4 / 5)

typedef enum
{
    CAN_RX = 0,
    CAN_TX,
} Cb_action;

typedef enum
{
    CAN_IDLE = 0,
    CAN_SOF,
    CAN_ID,
    CAN_RTR,
    CAN_IDE,
    CAN_R0,
    CAN_DLC,
    CAN_DATA,
    CAN_CRC,
    CAN_CRC_DEL,
    CAN_ACK,
    CAN_ACK_DEL,
    CAN_EOF,
    CAN_ERR,
} Cb_state;

typedef struct
{
    uint16_t id;
    uint8_t dlc;
    bool rtr;
    uint8_t data[8];
    uint16_t crc;
} Cb_frame_t;

typedef struct
{
    Cb_state st;
    Cb_action act;

    uint8_t stuff_cnt, bit_cnt, byte_cnt;
    bool stuffing, prev_bit, current_bit;
    bool do_crc, send_ack;

    uint16_t rec_crc;

    Cb_frame_t *frame;

    bool tx_success;
    bool tx_busy;
} Canbus_t;

/* ======== 接收完成标志 (主循环轮询) ======== */
volatile Canbus_t my_bus;
volatile Cb_frame_t my_frame;
volatile Cb_frame_t can_rx_frame;
volatile uint8_t can_rx_ready = 0;

#if CAN_USE_RX_CALLBACK
static inline void canbus_rx_callback(volatile Cb_frame_t *fr) RUN_FROM_RAM_DECORATOR;
#endif

static inline void canbus_update_crc(Cb_frame_t *fr, bool bit) RUN_FROM_RAM_DECORATOR;
static inline void canbus_update_crc(Cb_frame_t *fr, bool bit)
{
    // bit enters as MSB
    bool crc_nxt = bit ^ ((fr->crc >> 14) & 1);
    fr->crc <<= 1;

    if (crc_nxt)
        fr->crc ^= 0x4599; // standard CAN CRC polynomial

    fr->crc &= 0x7FFF; // retain only 15 bits
}

static inline void canbus_rx_bit(Canbus_t *bus, bool bit) RUN_FROM_RAM_DECORATOR;
static inline void canbus_rx_bit(Canbus_t *bus, bool bit)
{
    // bit unstuffer
    if (bus->stuffing)
    {
        if (bus->stuff_cnt == 5)
        {
            if (bit == bus->prev_bit)
            {
                bus->st = CAN_ERR;
                bus->bit_cnt = 0;
                bus->stuffing = false;
                return;
            }
            bus->stuff_cnt = 1;
            bus->prev_bit = bit;

            if (bus->st == CAN_CRC_DEL) // turn off unstuffing after CRC delimiter
                bus->stuffing = false;

            return; // discard stuff bit
        }

        if (bit != bus->prev_bit)
        {
            bus->stuff_cnt = 1;
            bus->prev_bit = bit;
        }
        else
            bus->stuff_cnt++;
    }

    Cb_frame_t *frame = bus->frame;

    // update crc
    if (bus->do_crc)
        canbus_update_crc(frame, bit);

    // frame state machine
    Cb_state st = bus->st;

    switch (st)
    {
    case CAN_SOF:
        bus->stuffing = true;
        bus->stuff_cnt = 1;
        bus->prev_bit = bit;
        bus->do_crc = true;

        frame->id = 0;
        frame->dlc = 0;
        frame->crc = 0;

        for (uint8_t i = 0; i < 8; i++)
            frame->data[i] = 0;

        bus->st = CAN_ID;
        bus->bit_cnt = 0;
        bus->byte_cnt = 0;
        bus->rec_crc = 0;
        break;

    case CAN_ID:
        frame->id = (frame->id << 1) | bit;
        bus->bit_cnt++;

        if (bus->bit_cnt == 11)
        {
            bus->st = CAN_RTR;
            bus->bit_cnt = 0;
        }
        break;

    case CAN_RTR:
        frame->rtr = bit;
        bus->st = CAN_IDE;
        break;

    case CAN_IDE:
        if (bit)
        {
            bus->st = CAN_ERR;
            bus->stuffing = false;
        }
        else
            bus->st = CAN_R0;
        break;

    case CAN_R0:
        bus->st = CAN_DLC;
        break;

    case CAN_DLC:
        frame->dlc = (frame->dlc << 1) | bit;
        bus->bit_cnt++;

        if (bus->bit_cnt == 4)
        {
            if (frame->dlc > 8)
                frame->dlc = 8;
            bus->bit_cnt = 0;

            if (frame->dlc == 0 || frame->rtr)
            {
                bus->do_crc = false;
                bus->st = CAN_CRC;
            }
            else
                bus->st = CAN_DATA;
        }
        break;

    case CAN_DATA:
        frame->data[bus->byte_cnt] = (frame->data[bus->byte_cnt] << 1) | bit;
        bus->bit_cnt++;

        if (bus->bit_cnt == 8)
        {
            bus->bit_cnt = 0;
            bus->byte_cnt++;
            if (bus->byte_cnt == frame->dlc)
            {
                bus->do_crc = false;
                bus->st = CAN_CRC;
            }
        }
        break;

    case CAN_CRC:
        bus->rec_crc = (bus->rec_crc << 1) | bit;
        bus->bit_cnt++;

        if (bus->bit_cnt == 15)
        {
            bus->bit_cnt = 0;

            if (bus->rec_crc == frame->crc)
                bus->st = CAN_CRC_DEL;
            else
            {
                bus->st = CAN_ERR;
                bus->stuffing = false;
            }

            // edge case for crc bit15
            // disable unstuffer if 15th bit surely is NOT a stuff bit
            if (bus->stuff_cnt < 5)
                bus->stuffing = false;
        }
        break;

    case CAN_CRC_DEL:
        bus->send_ack = true;
        bus->st = CAN_ACK;
        break;

    case CAN_ACK:
        bus->send_ack = false;
        bus->st = CAN_ACK_DEL;
        break;

    case CAN_ACK_DEL:
        bus->st = CAN_EOF;
        break;

    case CAN_EOF:
        if (bit == CAN_DOMINANT)
        {
            bus->st = CAN_ERR;
            bus->bit_cnt = 0;
            bus->stuffing = false;
            return;
        }

        bus->bit_cnt++;

        if (bus->bit_cnt == 7)
        {
            // copy received frame to safe area and inform main loop
            can_rx_frame = *bus->frame;
            can_rx_ready = 1;

#if CAN_USE_RX_CALLBACK
            canbus_rx_callback(&can_rx_frame);
#endif

            bus->st = CAN_IDLE;
        }
        break;

    case CAN_ERR:
        if (bit == CAN_RECESIVE) // error recovery after 11 recessive bits
        {
            bus->bit_cnt++;
            if (bus->bit_cnt >= 11)
                bus->st = CAN_IDLE;
        }
        else
            bus->bit_cnt = 0;
        break;

    default:
        bus->st = CAN_IDLE;
        break;
    }
}

// initiate transmission
bool canbus_transmit_frame(volatile Cb_frame_t *tx_frame)
{
    // give up if busy
    if (my_bus.st != CAN_IDLE)
        return false;

    // copy frame to local buffer and clear the CRC scratchpad
    my_frame = *tx_frame;
    my_frame.crc = 0;

    // initialize state machine for Tx
    my_bus.act = CAN_TX;
    my_bus.st = CAN_SOF;
    my_bus.bit_cnt = 0;
    my_bus.byte_cnt = 0;
    my_bus.stuff_cnt = 1;
    my_bus.stuffing = true;
    my_bus.prev_bit = CAN_DOMINANT; // SOF is dominant
    my_bus.do_crc = true;

    my_bus.tx_busy = true;
    my_bus.tx_success = false;

    // assert SOF
    can_hal_tx(0); // dominant = pull LOW
    my_bus.current_bit = CAN_DOMINANT;

    // bit timing start reference set by main loop
    return true;
}

// listen-while-talking
static inline void canbus_tx_bit_sample(Canbus_t *bus, bool rx_bit) RUN_FROM_RAM_DECORATOR;
static inline void canbus_tx_bit_sample(Canbus_t *bus, bool rx_bit)
{
    bool expected_bit = bus->current_bit;

    // ack zone
    if (bus->st == CAN_ACK_DEL)
    {
        if (rx_bit == CAN_RECESIVE)
        {
            // nak error
            bus->act = CAN_RX;
            bus->st = CAN_ERR;
            bus->bit_cnt = 0;
            bus->stuffing = false;
            can_hal_tx(1); // recessive = HIGH
        }
        return;
    }

    if (expected_bit == CAN_RECESIVE && rx_bit == CAN_DOMINANT)
    {
        // lost arbitration; yield
        bus->act = CAN_RX;
        bus->st = CAN_ERR;
        bus->bit_cnt = 0;
        bus->stuffing = false;
        can_hal_tx(1); // recessive = HIGH
    }
    else if (expected_bit == CAN_DOMINANT && rx_bit == CAN_RECESIVE)
    {
        // bus error
        bus->act = CAN_RX;
        bus->st = CAN_ERR;
        bus->bit_cnt = 0;
        bus->stuffing = false;
        can_hal_tx(1); // recessive = HIGH
    }
}

// calculate and output bits
static inline void canbus_tx_bit_boundary(Canbus_t *bus) RUN_FROM_RAM_DECORATOR;
static inline void canbus_tx_bit_boundary(Canbus_t *bus)
{
    // bit stuffer
    if (bus->stuffing && bus->stuff_cnt == 5)
    {
        bool stuff_bit = !bus->prev_bit;
        can_hal_tx(stuff_bit == CAN_DOMINANT ? 0 : 1);

        bus->stuff_cnt = 1;
        bus->prev_bit = stuff_bit;

        if (bus->st == CAN_CRC_DEL)
            bus->stuffing = false;

        bus->current_bit = stuff_bit;
        return;
    }

    Cb_frame_t *frame = bus->frame;
    bool current_bit = CAN_RECESIVE;

    bool update_crc_now = bus->do_crc;

    switch (bus->st)
    {
    case CAN_SOF:
        bus->st = CAN_ID;
        bus->bit_cnt = 0;
        // Fallthrough

    case CAN_ID:
        current_bit = (frame->id >> (10 - bus->bit_cnt)) & 1;
        bus->bit_cnt++;
        if (bus->bit_cnt == 11)
        {
            bus->st = CAN_RTR;
            bus->bit_cnt = 0;
        }
        break;

    case CAN_RTR:
        current_bit = frame->rtr;
        bus->st = CAN_IDE;
        break;

    case CAN_IDE:
        current_bit = false;
        bus->st = CAN_R0;
        break;

    case CAN_R0:
        current_bit = false;
        bus->st = CAN_DLC;
        break;

    case CAN_DLC:
        current_bit = (frame->dlc >> (3 - bus->bit_cnt)) & 1;
        bus->bit_cnt++;
        if (bus->bit_cnt == 4)
        {
            bus->bit_cnt = 0;
            if (frame->dlc == 0 || frame->rtr)
            {
                bus->do_crc = false;
                bus->st = CAN_CRC;
            }
            else
                bus->st = CAN_DATA;
        }
        break;

    case CAN_DATA:
        current_bit = (frame->data[bus->byte_cnt] >> (7 - bus->bit_cnt)) & 1;
        bus->bit_cnt++;
        if (bus->bit_cnt == 8)
        {
            bus->bit_cnt = 0;
            bus->byte_cnt++;
            if (bus->byte_cnt == frame->dlc)
            {
                bus->do_crc = false;
                bus->st = CAN_CRC;
            }
        }
        break;

    case CAN_CRC:
        current_bit = (frame->crc >> (14 - bus->bit_cnt)) & 1;
        bus->bit_cnt++;
        if (bus->bit_cnt == 15)
        {
            bus->bit_cnt = 0;
            //  if (bus->stuff_cnt < 5)
            //     bus->stuffing = false;

            bus->st = CAN_CRC_DEL;
        }
        break;

    case CAN_CRC_DEL:
        bus->stuffing = false;
        current_bit = CAN_RECESIVE;
        bus->st = CAN_ACK;
        break;

    case CAN_ACK:
        current_bit = CAN_RECESIVE;
        bus->st = CAN_ACK_DEL;
        break;

    case CAN_ACK_DEL:
        current_bit = CAN_RECESIVE;
        bus->st = CAN_EOF;
        bus->bit_cnt = 0;
        break;

    case CAN_EOF:
        current_bit = CAN_RECESIVE;
        bus->bit_cnt++;
        if (bus->bit_cnt == 7)
        {
            bus->tx_success = true;
            bus->st = CAN_IDLE;
        }
        break;

    case CAN_ERR:
        current_bit = CAN_RECESIVE; // release the bus
        bus->bit_cnt++;
        if (bus->bit_cnt >= 11) // wait for 11 quiet bits
            bus->st = CAN_IDLE;
        break;

    default:
        current_bit = CAN_RECESIVE;
        bus->st = CAN_IDLE;
        break;
    }

    // bus driving:
    can_hal_tx(current_bit == CAN_DOMINANT ? 0 : 1);

    if (update_crc_now)
        canbus_update_crc(frame, current_bit);

    bus->current_bit = current_bit;

    // track stuffing
    if (bus->stuffing)
    {
        if (current_bit != bus->prev_bit)
        {
            bus->stuff_cnt = 1;
            bus->prev_bit = current_bit;
        }
        else
            bus->stuff_cnt++;
    }
}

/*
 * ============================================================
 *  Linux 入口 — 由主循环在正确时间调用
 * ============================================================
 */

/* 检测到下降沿 (SOF) 时由主循环调用 */
static inline void canbus_exti_handler(void)
{
    if (my_bus.act == CAN_RX)
    {
        // 在 ACK 附近禁止重同步
        if (my_bus.st == CAN_ACK || my_bus.st == CAN_CRC_DEL || my_bus.st == CAN_ACK_DEL)
            return;

        long now = can_hal_now_us();
        // 简化: 如果接近 bit 边界则重同步
        if (my_bus.st == CAN_IDLE)
        {
            my_bus.st = CAN_SOF;
        }
    }
}

/* 采样点 (CAN_SAMPLE_US 处) */
static inline void canbus_timer_sample(void)
{
    int rx_val = can_hal_rx();
    bool rx_bit = rx_val ? CAN_RECESIVE : CAN_DOMINANT;

    if (my_bus.act == CAN_RX)
        canbus_rx_bit((Canbus_t *)&my_bus, rx_bit);
    else if (my_bus.act == CAN_TX)
        canbus_tx_bit_sample((Canbus_t *)&my_bus, rx_bit);
}

/* bit 边界 */
static inline void canbus_timer_boundary(void)
{
    if (my_bus.act == CAN_RX)
    {
        // 发送 ACK
        if (my_bus.send_ack)
            can_hal_tx(0);
        else
            can_hal_tx(1);
    }
    else if (my_bus.act == CAN_TX)
        canbus_tx_bit_boundary((Canbus_t *)&my_bus);

    if (my_bus.st == CAN_IDLE)
    {
        my_bus.tx_busy = false;
        my_bus.act = CAN_RX;
    }
}

/* 初始化 (调用 can_hal_init 后调用此函数) */
static inline void canbus_init(void)
{
    can_hal_tx(1); // bus idle = recessive = HIGH

    my_bus.st = CAN_IDLE;
    my_bus.act = CAN_RX;
    my_bus.frame = (Cb_frame_t *)&my_frame;
}

static int canbus_send_with_retry(Cb_frame_t *f, unsigned int timeout_ms)
{
    unsigned int retry_cnt = 0;

    while (1)
    {
        while (my_bus.st != CAN_IDLE)
            ;
        canbus_transmit_frame(f);

        while (my_bus.tx_busy)
            ;

        if (my_bus.tx_success)
            return 0;

        else if (retry_cnt < 100)
        {
            usleep(1000); // 1ms
            if (timeout_ms)
                retry_cnt++;
        }
        else
            return -1;
    }
}

#endif
