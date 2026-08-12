/**
 * can_hal_linux.h — Linux sysfs GPIO 硬件抽象层
 * ============================================
 * 为 canbus_v00x 状态机提供 Linux 用户态 GPIO 操作。
 *
 * 引脚:
 *   CAN_TX_PIN = A17 = gpio497 → SN65HVD230 TXD
 *   CAN_RX_PIN = A16 = gpio496 → SN65HVD230 RXD
 */

#ifndef CAN_HAL_LINUX_H
#define CAN_HAL_LINUX_H

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <time.h>

/* ---- GPIO ---- */
static int _hal_tx_fd = -1;
static int _hal_rx_fd = -1;

static inline void _hal_gpio_write(int fd, int val) {
    char c = val ? '1' : '0';
    lseek(fd, 0, SEEK_SET);
    write(fd, &c, 1);
}

static inline int _hal_gpio_read(int fd) {
    char c;
    lseek(fd, 0, SEEK_SET);
    if (read(fd, &c, 1) < 0) return 1;
    return (c == '0') ? 0 : 1;
}

static int can_hal_init(int tx_num, int rx_num) {
    char buf[256];
    /* export */
    int fd = open("/sys/class/gpio/export", O_WRONLY);
    if (fd >= 0) {
        snprintf(buf, sizeof(buf), "%d", tx_num); write(fd, buf, strlen(buf));
        snprintf(buf, sizeof(buf), "%d", rx_num); write(fd, buf, strlen(buf));
        close(fd);
    }
    usleep(200000);

    /* direction */
    snprintf(buf, sizeof(buf), "/sys/class/gpio/gpio%d/direction", tx_num);
    fd = open(buf, O_WRONLY);
    if (fd >= 0) { write(fd, "out", 3); close(fd); }
    snprintf(buf, sizeof(buf), "/sys/class/gpio/gpio%d/direction", rx_num);
    fd = open(buf, O_WRONLY);
    if (fd >= 0) { write(fd, "in", 2); close(fd); }
    usleep(100000);

    /* open value fds */
    snprintf(buf, sizeof(buf), "/sys/class/gpio/gpio%d/value", tx_num);
    _hal_tx_fd = open(buf, O_RDWR);
    snprintf(buf, sizeof(buf), "/sys/class/gpio/gpio%d/value", rx_num);
    _hal_rx_fd = open(buf, O_RDWR);

    if (_hal_tx_fd < 0 || _hal_rx_fd < 0) {
        fprintf(stderr, "can_hal_init: failed to open GPIO value files\n");
        return -1;
    }
    /* bus idle = recessive = high */
    _hal_gpio_write(_hal_tx_fd, 1);
    return 0;
}

static inline void can_hal_tx(int val) {
    _hal_gpio_write(_hal_tx_fd, val);
}

static inline int can_hal_rx(void) {
    return _hal_gpio_read(_hal_rx_fd);
}

static inline long can_hal_now_us(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec * 1000000L + ts.tv_nsec / 1000;
}

#endif /* CAN_HAL_LINUX_H */
