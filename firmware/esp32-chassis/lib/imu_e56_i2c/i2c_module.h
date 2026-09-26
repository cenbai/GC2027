// I2C bus wrapper, ported from the vendor ESP-IDF IIC example (components/i2c_module).
// Two changes vs the vendor example, both verified on real hardware (2026-09-26):
//   1) pins per schematic GC2027PCB-v260921: SCL=GPIO5 (net SCL-IMU), SDA=GPIO4 (net SDA-IMU);
//      the vendor example used SCL=GPIO37 / SDA=GPIO38.
//   2) i2cRead/i2cWrite renamed to imu_i2c_read/imu_i2c_write: the Arduino core
//      (esp32-hal-i2c.h) already declares those names with a different signature.
// Device: E56 IMU, 7-bit address 0x23, 400kHz.
#ifndef __I2C_MODULE_H__
#define __I2C_MODULE_H__

#include "driver/i2c.h"
#include "esp_err.h"
#include <stdint.h>

// 定义I2C的SCL和SDA引脚 Define I2C SCL and SDA pins
#define I2C_MASTER_SCL_IO 5   // SCL -> GPIO5 (project wiring; example used 37)
#define I2C_MASTER_SDA_IO 4   // SDA -> GPIO4 (project wiring; example used 38)

// 使用I2C接口0 Use I2C port 0
#define I2C_MASTER_NUM I2C_NUM_0

// I2C通信时钟频率，400kHz  I2C clock frequency, 400kHz
#define I2C_MASTER_FREQ_HZ 400000

// I2C通信超时时间，单位：毫秒 I2C communication timeout, in milliseconds
#define I2C_MASTER_TIMEOUT_MS 1000

esp_err_t i2c_module_init(void);
esp_err_t imu_i2c_write(uint8_t addr, uint8_t reg, uint8_t len, uint8_t *data);
esp_err_t imu_i2c_read(uint8_t addr, uint8_t reg, uint8_t len, uint8_t *buf);

#endif
