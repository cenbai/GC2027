/**
 * can_main.c — SoftCAN for MaixCAM Pro (SG2002 / RISC-V)
 * =======================================================
 * 编译: zig cc -target riscv64-linux-musl -O2 -o can_main can_main.c
 *
 * stdin/stdout 协议:
 *   输入 "T <hex_id> <dlc> [data...]\n"  → 发送 CAN 帧
 *   输出 "R <hex_id> <dlc> [data...]\n"  ← 收到 CAN 帧
 *   输入 "Q\n"                            → 退出
 *
 * 用法: ./can_main <tx_gpio> <rx_gpio> <can_kbps>
 *   例: ./can_main 497 496 25
 *       (A17=497 TX → SN65HVD230 TXD, A16=496 RX → SN65HVD230 RXD)
 *
 * 日志 (stderr): 初始化信息和调试输出
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <unistd.h>
#include <fcntl.h>
#include <time.h>
#include <errno.h>
#include <sys/mman.h>

/* ---- HAL 前向声明 (canbus_v00x_linux.h 需要的) ---- */
int  can_hal_init(int tx_gpio, int rx_gpio);
void can_hal_tx(int val);
int  can_hal_rx(void);
long can_hal_now_us(void);

/* ---- SG2002 pinmux (via /dev/mem) ---- */
static void sg2002_pinmux_gpio(uint64_t addr, uint32_t val) {
    int fd = open("/dev/mem", O_RDWR | O_SYNC);
    if (fd < 0) return;
    size_t pg = 4096;
    void *map = mmap(0, pg, PROT_READ | PROT_WRITE, MAP_SHARED, fd, addr & ~(pg-1));
    if (map != MAP_FAILED) {
        *(volatile uint32_t *)((char *)map + (addr & (pg-1))) = val;
        munmap(map, pg);
    }
    close(fd);
}

static void set_pins_gpio(void) {
    /* A16 → GPIOA16: pinmux=3, oen=0x40 */
    sg2002_pinmux_gpio(0x03001040, 3);
    sg2002_pinmux_gpio(0x0300190c, 0x40);
    /* A17 → GPIOA17: pinmux=3, oen=0x40 */
    sg2002_pinmux_gpio(0x03001044, 3);
    sg2002_pinmux_gpio(0x03001910, 0x40);
    usleep(10000);
}

#define CAN_KBPS 25
#include "canbus_v00x_linux.h"

/* ============================================================
 *  GPIO & 定时器 HAL (via /dev/mem direct register access)
 * ============================================================
 * GPIO data register: 0x03020000
 *   bit 17 = GPIO 497 = A17 = TXD
 *   bit 16 = GPIO 496 = A16 = RXD
 */

#define GPIO_REG_BASE    0x03020000
#define GPIO_TX_BIT      (1 << 17)  /* 0x20000 */
#define GPIO_RX_BIT      (1 << 16)  /* 0x10000 */

static volatile uint32_t *_gpio_reg = NULL;  /* persistent mmap */

/* Helper: mmap a physical address region (1 page) */
static volatile uint32_t *mmap_reg(uint64_t phys_addr) {
    int fd = open("/dev/mem", O_RDWR | O_SYNC);
    if (fd < 0) return NULL;
    size_t pg = 4096;
    void *map = mmap(0, pg, PROT_READ | PROT_WRITE, MAP_SHARED, fd,
                     phys_addr & ~(pg - 1));
    close(fd);
    if (map == MAP_FAILED) return NULL;
    return (volatile uint32_t *)((char *)map + (phys_addr & (pg - 1)));
}

int can_hal_init(int tx_gpio, int rx_gpio) {
    (void)tx_gpio; (void)rx_gpio;

    /* Step 1: set SG2002 pinmux to GPIO mode (A16/A17) */
    set_pins_gpio();

    /* Step 2: unexport from sysfs if previously exported (avoids kernel conflict) */
    int ef = open("/sys/class/gpio/unexport", O_WRONLY);
    if (ef >= 0) {
        write(ef, "497", 3); write(ef, "496", 3); close(ef);
    }
    usleep(50000);

    /* Step 3: mmap GPIO data register & direction register */
    _gpio_reg = mmap_reg(GPIO_REG_BASE);
    if (!_gpio_reg) {
        fprintf(stderr, "[FATAL] mmap GPIO reg failed\n");
        return -1;
    }

    /* Step 4: configure direction via /dev/mem (bit 17=out, bit 16=in) */
    volatile uint32_t *dir_reg = mmap_reg(0x03020004);
    if (dir_reg) {
        *dir_reg |= GPIO_TX_BIT;   /* TX = output */
        *dir_reg &= ~GPIO_RX_BIT;  /* RX = input */
    }

    /* Step 5: idle = recessive = HIGH */
    *_gpio_reg |= GPIO_TX_BIT;
    return 0;
}

void can_hal_tx(int val) {
    if (val)
        *_gpio_reg |= GPIO_TX_BIT;      /* set bit → recessive (HIGH) */
    else
        *_gpio_reg &= ~GPIO_TX_BIT;     /* clear bit → dominant (LOW) */
}

int can_hal_rx(void) {
    return (*_gpio_reg & GPIO_RX_BIT) ? 1 : 0;
}

long can_hal_now_us(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec * 1000000L + ts.tv_nsec / 1000;
}

/* ============================================================
 *  CAN 帧解析/打印
 * ============================================================ */

static int parse_tx(const char *line, Cb_frame_t *fr) {
    const char *p = line;
    if (*p == 'T' || *p == 't') p++;
    while (*p == ' ') p++;

    unsigned int id; int dlc;
    if (sscanf(p, "%x %d", &id, &dlc) < 2) return -1;
    if (dlc < 0 || dlc > 8) return -1;

    fr->id = (uint16_t)id;
    fr->dlc = (uint8_t)dlc;
    fr->rtr = false;
    fr->crc = 0;

    /* skip to data bytes */
    p = strchr(p, ' '); if (!p) return -1; p++;
    p = strchr(p, ' '); if (!p && dlc > 0) return -1; if (p) p++;

    for (int i = 0; i < dlc; i++) {
        unsigned int byte;
        if (sscanf(p, "%x", &byte) != 1) return -1;
        fr->data[i] = (uint8_t)byte;
        p = strchr(p, ' ');
        if (!p && i < dlc - 1) return -1;
        if (p) p++;
    }
    return 0;
}

static void print_frame(const char *tag, const Cb_frame_t *fr) {
    printf("%s %X %d", tag, fr->id, fr->dlc);
    for (int i = 0; i < fr->dlc; i++)
        printf(" %02X", fr->data[i]);
    printf("\n");
    fflush(stdout);
}

/* ============================================================
 *  main — CAN 主循环
 * ============================================================ */

int main(int argc, char **argv) {
    if (argc != 4) {
        fprintf(stderr, "Usage: %s <tx_gpio> <rx_gpio> <kbps>\n", argv[0]);
        fprintf(stderr, "  e.g.: %s 497 496 25\n", argv[0]);
        return 1;
    }

    int tx_gpio = atoi(argv[1]);
    int rx_gpio = atoi(argv[2]);
    int kbps    = atoi(argv[3]);

    if (kbps < 5 || kbps > 500) {
        fprintf(stderr, "kbps out of range (5-500)\n");
        return 1;
    }

    long bit_us = 1000L / kbps;
    long sample_us = bit_us * CAN_SAMPLE_PCT / 100;

    fprintf(stderr, "[can_main] kbps=%d bit=%ldus sample=%ldus\n",
            kbps, bit_us, sample_us);
    fprintf(stderr, "[can_main] TX=gpio%d RX=gpio%d\n", tx_gpio, rx_gpio);

    if (can_hal_init(tx_gpio, rx_gpio) < 0)
        return 1;

    canbus_init();
    fprintf(stderr, "[can_main] CAN initialized, stdin/stdout mode\n");

    /* stdin non-blocking */
    int flags = fcntl(STDIN_FILENO, F_GETFL, 0);
    fcntl(STDIN_FILENO, F_SETFL, flags | O_NONBLOCK);

    int running = 1;
    char line[256]; int line_pos = 0;
    int prev_rx = 1; /* previous RX state for falling edge detection */
    int prev_tx_state = -1; /* last reported TX state */

    while (running) {
        long t0 = can_hal_now_us();
        int rx = can_hal_rx();

        /* ---- 下降沿检测 (SOF) ---- */
        if (rx == 0 && prev_rx == 1) {
            if (my_bus.st == CAN_IDLE && my_bus.act == CAN_RX) {
                my_bus.st = CAN_SOF;
            }
        }
        prev_rx = rx;

        /* ---- 忙等至采样点 ---- */
        while (can_hal_now_us() - t0 < sample_us) { /* spin */ }

        /* ---- 采样 ---- */
        canbus_timer_sample();

        /* ---- 忙等至 bit 边界 ---- */
        while (can_hal_now_us() - t0 < bit_us) { /* spin */ }

        /* ---- bit 边界 ---- */
        canbus_timer_boundary();

        /* ---- 接收完成通知 ---- */
        if (can_rx_ready) {
            can_rx_ready = 0;
    Cb_frame_t fr = *(volatile Cb_frame_t *)&can_rx_frame;
    print_frame("R", &fr);
        }

        /* ---- 发送完成通知 ---- */
        if (my_bus.tx_success && prev_tx_state != 1) {
            prev_tx_state = 1;
            fprintf(stderr, "[can_main] TX done\n");
        }
        if (!my_bus.tx_busy && prev_tx_state == 1) {
            prev_tx_state = -1;
        }

        /* ---- 处理 stdin ---- */
        char c;
        while (read(STDIN_FILENO, &c, 1) > 0) {
            if (c == '\n' || c == '\r') {
                if (line_pos > 0) {
                    line[line_pos] = '\0';
                    if (line[0] == 'T' || line[0] == 't') {
                        Cb_frame_t tx;
                        memset(&tx, 0, sizeof(tx));
                        if (parse_tx(line, &tx) == 0) {
                            /* wait for bus idle */
                            int wait = 0;
                            while (my_bus.st != CAN_IDLE && wait < 100000) {
                                canbus_timer_sample();
                                canbus_timer_boundary();
                                wait++;
                                /* still check rx while waiting */
                                if (can_rx_ready) {
                                    can_rx_ready = 0;
                            Cb_frame_t fr = *(volatile Cb_frame_t *)&can_rx_frame;
    print_frame("R", &fr);
                                }
                            }
                            if (canbus_transmit_frame(&tx)) {
                                fprintf(stderr, "[can_main] TX started ID=0x%X\n", tx.id);
                            } else {
                                fprintf(stderr, "[can_main] TX FAILED (busy)\n");
                            }
                        }
                    } else if (line[0] == 'Q' || line[0] == 'q') {
                        running = 0;
                    }
                    line_pos = 0;
                }
            } else if (line_pos < (int)sizeof(line) - 1) {
                line[line_pos++] = c;
            }
        }
    }

    can_hal_tx(1); /* idle */
    fprintf(stderr, "[can_main] done\n");
    return 0;
}
