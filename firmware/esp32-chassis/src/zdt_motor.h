#ifndef ZDT_MOTOR_H
#define ZDT_MOTOR_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// ZDT X42S Emm 固件自由协议（CAN）。不实现 X 固件专属运动与配置格式。
#define ZDT_MAX_MESSAGE_BYTES 128

// ⚠ 两套单位不同，混用会导致行程算错 20.48 倍（2026-10-08 实机事故，见 docs/机械臂模块设计.md §2）：
//   · 位置命令脉冲（0xFD 的脉冲数）：手册 5.3.12 —— 默认 1.8° 步进 + 细分 16
//     ⇒ 3200 脉冲 = 1 圈。
//   · 位置回读（0x36）：手册 5.8 —— 数值 0-65535 表示一圈 ⇒ 65536/圈（编码器计数）。
//   实测佐证：命令 +5000 脉冲后，0x36 读数变化 +102402，
//   比值 102402/5000 = 20.4804 = 65536/3200 ✓（手册两处定义一致，非误读）。
// 约定：**软件侧一律用编码器计数（ZDT_EMM_COUNTS_PER_REV）做位置跟踪与限位**，
//       下发位置命令时按 ZDT_CMD_PULSE_PER_REV 折算。
#define ZDT_EMM_COUNTS_PER_REV 65536UL   // 0x36 回读：计数/圈
#define ZDT_CMD_PULSE_PER_REV  3200UL    // 0xFD 命令：脉冲/圈（细分 16 × 200 步）
// 命令脉冲 ←→ 编码器计数 的换算比（编码器计数 = 命令脉冲 × 该系数）
#define ZDT_COUNTS_PER_CMD_PULSE ((float)ZDT_EMM_COUNTS_PER_REV / (float)ZDT_CMD_PULSE_PER_REV)

typedef uint8_t zdt_addr_t;

typedef enum {
    ZDT_CHECK_6B = 0,
    ZDT_CHECK_XOR = 1,
    ZDT_CHECK_CRC8 = 2,
} zdt_checksum_t;

typedef enum { ZDT_CW = 0, ZDT_CCW = 1 } zdt_direction_t;
typedef enum {
    ZDT_POSITION_RELATIVE_TARGET = 0,
    ZDT_POSITION_ABSOLUTE_ZERO = 1,
    ZDT_POSITION_RELATIVE_CURRENT = 2,
} zdt_position_mode_t;
typedef enum {
    ZDT_HOME_NEAREST = 0,
    ZDT_HOME_DIRECTION = 1,
    ZDT_HOME_STALL = 2,
    ZDT_HOME_LIMIT = 3,
    ZDT_HOME_COORDINATE_ZERO = 4,
    ZDT_HOME_RESTORE_POWER_LOSS = 5,
} zdt_home_mode_t;
typedef enum { ZDT_MOTOR_1P8_DEG = 0x19, ZDT_MOTOR_0P9_DEG = 0x32 } zdt_motor_type_t;
typedef enum { ZDT_OPEN_LOOP = 0, ZDT_CLOSED_LOOP = 1 } zdt_control_mode_t;
typedef enum { ZDT_FIRMWARE_X = 0, ZDT_FIRMWARE_EMM = 1,
               ZDT_FIRMWARE_EMM_TURBO = 2 } zdt_firmware_t;

typedef struct { zdt_direction_t direction; uint32_t pulses; } zdt_position_t;
typedef struct { bool negative; uint32_t magnitude; } zdt_signed_u32_t;
typedef struct {
    uint16_t rpm;
    uint8_t acceleration;
    zdt_position_mode_t mode;
    bool sync;
} zdt_fast_position_profile_t;
typedef struct {
    zdt_home_mode_t mode;
    zdt_direction_t direction;
    uint16_t rpm;
    uint32_t timeout_ms;
    uint16_t stall_rpm;
    uint16_t stall_current_ma;
    uint16_t stall_time_ms;
    bool power_on_home;
} zdt_home_config_t;
typedef struct { uint32_t kp; uint32_t ki; uint32_t kd; } zdt_emm_pid_t;
typedef struct {
    uint16_t total_channels;
    uint8_t channels_per_motor;
    uint8_t motion_mode;
    uint16_t single_speed_rpm;
    uint16_t acceleration;
    uint16_t dual_speed_step_rpm;
    uint32_t dual_position_step_raw;
} zdt_dmx_config_t;
typedef struct {
    uint16_t overtemperature_c;
    uint16_t overcurrent_ma;
    uint16_t detection_ms;
} zdt_protection_thresholds_t;
typedef struct {
    bool store;
    zdt_direction_t direction;
    uint16_t rpm;
    uint8_t acceleration;
    bool en_pin_start_stop;
} zdt_emm_autorun_t;
typedef struct {
    uint8_t motor_type_raw;
    uint8_t pulse_port_mode;
    uint8_t serial_port_mode;
    uint8_t en_active_level;
    uint8_t dir_active_level;
    uint8_t microsteps_raw;
    bool microstep_interpolation;
    uint16_t open_loop_current_ma;
    uint16_t closed_loop_stall_current_ma;
    uint16_t output_voltage_limit_raw;
    uint8_t uart_baud_index;
    uint8_t can_baud_index;
    zdt_addr_t address;
    uint8_t checksum_protocol;
    uint8_t response_mode;
    uint8_t stall_protection_mode;
    uint16_t stall_rpm;
    uint16_t stall_current_ma;
    uint16_t stall_time_ms;
    uint16_t reached_window_tenths_deg;
} zdt_emm_configuration_t;
typedef struct {
    uint16_t bus_mv;
    uint16_t phase_ma;
    uint16_t calibrated_encoder;
    zdt_signed_u32_t target_position_counts;
    int16_t actual_rpm;
    zdt_signed_u32_t actual_position_counts;
    zdt_signed_u32_t position_error_counts;
    uint8_t home_status;
    uint8_t motor_status;
} zdt_emm_system_state_t;

typedef enum {
    ZDT_EVENT_ACK,
    ZDT_EVENT_PARAMETER_ERROR,
    ZDT_EVENT_FORMAT_ERROR,
    ZDT_EVENT_HOME_ALREADY_REACHED,
    ZDT_EVENT_LIMIT_ACTIVE,
    ZDT_EVENT_REACHED,
    ZDT_EVENT_VERSION,
    ZDT_EVENT_PHASE_RL,
    ZDT_EVENT_U16,
    ZDT_EVENT_U32,
    ZDT_EVENT_SIGNED_U16,
    ZDT_EVENT_SIGNED_U32,
    ZDT_EVENT_HOME_STATUS,
    ZDT_EVENT_MOTOR_STATUS,
    ZDT_EVENT_COMBINED_STATUS,
    ZDT_EVENT_IO_STATUS,
    ZDT_EVENT_OPTIONS,
    ZDT_EVENT_HOME_CONFIG,
    ZDT_EVENT_PID,
    ZDT_EVENT_DMX_CONFIG,
    ZDT_EVENT_PROTECTION,
    ZDT_EVENT_SYSTEM_STATE,
    ZDT_EVENT_CONFIGURATION,
    ZDT_EVENT_RAW_MESSAGE,
    ZDT_EVENT_PROTOCOL_ERROR,
} zdt_event_type_t;
typedef enum {
    ZDT_PROTOCOL_BAD_FRAME,
    ZDT_PROTOCOL_PACKET_ORDER,
    ZDT_PROTOCOL_MESSAGE_TOO_LONG,
    ZDT_PROTOCOL_CHECKSUM,
    ZDT_PROTOCOL_UNSUPPORTED_RESPONSE,
} zdt_protocol_error_t;
typedef struct {
    zdt_event_type_t type;
    zdt_addr_t addr;
    uint8_t function;
    union {
        zdt_protocol_error_t protocol_error;
        struct { uint16_t firmware_version; uint8_t hardware_series_type;
                 uint8_t hardware_version; } version;
        struct { uint16_t resistance_mohm; uint16_t inductance_uh; } phase_rl;
        uint16_t u16;
        uint32_t u32;
        int16_t i16;
        int32_t i32;
        zdt_signed_u32_t signed_u32;
        uint8_t flags;
        struct { uint8_t home; uint8_t motor; } combined_status;
        zdt_home_config_t home_config;
        zdt_emm_pid_t pid;
        zdt_dmx_config_t dmx_config;
        zdt_protection_thresholds_t protection;
        zdt_emm_system_state_t system_state;
        zdt_emm_configuration_t configuration;
        // data 仅在事件回调执行期间有效，回调返回后不得继续持有。
        struct { const uint8_t *data; uint16_t len; } raw;
    } value;
} zdt_event_t;
typedef void (*zdt_event_cb_t)(const zdt_event_t *event);

void zdt_set_checksum(zdt_checksum_t checksum);
zdt_checksum_t zdt_get_checksum(void);
void zdt_set_event_callback(zdt_event_cb_t callback);

// 原始 ZDT 命令出口。body 不含功能码和校验码；返回 true 只代表 CAN 帧已入队。
bool zdt_send_command(zdt_addr_t addr, uint8_t function,
                      const uint8_t *body, uint16_t body_len);
bool zdt_send_multi(const uint8_t *embedded_commands, uint16_t len);
bool zdt_handle_can_rx(uint32_t can_id, const uint8_t *data,
                       uint8_t len, bool extended);

// 5.2 基础动作。
bool zdt_calibrate_encoder(zdt_addr_t addr);
bool zdt_restart(zdt_addr_t addr);
bool zdt_zero_current_position(zdt_addr_t addr);
bool zdt_clear_fault(zdt_addr_t addr);
bool zdt_factory_reset(zdt_addr_t addr);

// 5.3 Emm 运动控制。
bool zdt_set_enable(zdt_addr_t addr, bool enable, bool sync);
bool zdt_stop(zdt_addr_t addr, bool sync);
bool zdt_sync_trigger(void);
bool zdt_set_speed(zdt_addr_t addr, zdt_direction_t direction,
                   uint16_t rpm, uint8_t acceleration, bool sync);
bool zdt_emm_move(zdt_addr_t addr, zdt_position_t position,
                  uint16_t rpm, uint8_t acceleration,
                  zdt_position_mode_t mode, bool sync);
// 兼容旧调用方：脉冲范围受 int32_t 限制；新代码应使用 zdt_emm_move。
bool zdt_set_position(zdt_addr_t addr, int32_t pulses, uint16_t rpm,
                      uint8_t acceleration, zdt_position_mode_t mode, bool sync);
bool zdt_set_fast_position_profile(zdt_addr_t addr,
                                   const zdt_fast_position_profile_t *profile);
bool zdt_fast_position(zdt_addr_t addr, int32_t pulses);

// 5.4 回零。
bool zdt_set_home_zero(zdt_addr_t addr, bool save);
bool zdt_start_home(zdt_addr_t addr, zdt_home_mode_t mode, bool sync);
bool zdt_abort_home(zdt_addr_t addr);
bool zdt_write_home_config(zdt_addr_t addr, const zdt_home_config_t *config, bool save);

// 5.5、5.6、5.8 查询。
bool zdt_set_periodic_report(zdt_addr_t addr, uint8_t info_function, uint16_t period_ms);
bool zdt_read(zdt_addr_t addr, uint8_t function);
bool zdt_read_home_config(zdt_addr_t addr);
bool zdt_read_version(zdt_addr_t addr);
bool zdt_read_phase_rl(zdt_addr_t addr);
bool zdt_read_bus_voltage(zdt_addr_t addr);
bool zdt_read_bus_current(zdt_addr_t addr);
bool zdt_read_phase_current(zdt_addr_t addr);
bool zdt_read_encoder(zdt_addr_t addr);
bool zdt_read_input_pulses(zdt_addr_t addr);
bool zdt_read_target_position(zdt_addr_t addr);
bool zdt_read_setpoint_position(zdt_addr_t addr);
bool zdt_read_speed(zdt_addr_t addr);
bool zdt_read_position(zdt_addr_t addr);
bool zdt_read_position_error(zdt_addr_t addr);
bool zdt_read_temperature(zdt_addr_t addr);
bool zdt_read_home_status(zdt_addr_t addr);
bool zdt_read_motor_status(zdt_addr_t addr);
bool zdt_read_combined_status(zdt_addr_t addr);
bool zdt_read_io_state(zdt_addr_t addr);
bool zdt_read_options(zdt_addr_t addr);
bool zdt_read_pid(zdt_addr_t addr);
bool zdt_read_dmx_config(zdt_addr_t addr);
bool zdt_read_position_window(zdt_addr_t addr);
bool zdt_read_protection_thresholds(zdt_addr_t addr);
bool zdt_read_heartbeat_timeout(zdt_addr_t addr);
bool zdt_read_integral_limit(zdt_addr_t addr);
bool zdt_read_home_retreat(zdt_addr_t addr);
bool zdt_broadcast_read_id(void);
bool zdt_read_system_state(zdt_addr_t addr);
bool zdt_read_configuration(zdt_addr_t addr);

// 泵一次 CAN RX 事件环（can_rx_drain）：给"发请求后阻塞等应答"的代码用。
// 任何在自己的等待循环里 delay 等 ZDT 应答的地方都必须周期调用它，否则应答
// 只停在环里、永远等不到（见 can.h 的 drain 调用契约）。
void zdt_pump_rx(void);

// 5.6、5.7、5.8 类型化参数写入。
bool zdt_set_address(zdt_addr_t addr, zdt_addr_t new_addr, bool save);
bool zdt_set_microsteps(zdt_addr_t addr, uint16_t microsteps, bool save);
bool zdt_set_power_loss_flag(zdt_addr_t addr, bool set);
bool zdt_set_motor_type(zdt_addr_t addr, zdt_motor_type_t type, bool save);
bool zdt_set_firmware(zdt_addr_t addr, zdt_firmware_t firmware, bool save);
bool zdt_set_control_mode(zdt_addr_t addr, zdt_control_mode_t mode, bool save);
bool zdt_set_positive_direction(zdt_addr_t addr, zdt_direction_t direction, bool save);
bool zdt_set_key_lock(zdt_addr_t addr, bool locked, bool save);
bool zdt_set_speed_scale_tenth(zdt_addr_t addr, bool enabled, bool save);
bool zdt_set_open_loop_current(zdt_addr_t addr, uint16_t ma, bool save);
bool zdt_set_stall_current_limit(zdt_addr_t addr, uint16_t ma, bool save);
bool zdt_write_pid(zdt_addr_t addr, const zdt_emm_pid_t *pid, bool save);
bool zdt_write_dmx_config(zdt_addr_t addr, const zdt_dmx_config_t *config, bool save);
bool zdt_set_position_window(zdt_addr_t addr, uint16_t tenths_deg, bool save);
bool zdt_set_protection_thresholds(zdt_addr_t addr,
                                   const zdt_protection_thresholds_t *thresholds, bool save);
// 心跳保护时间（ms=0 关闭）；读取用 zdt_read_heartbeat_timeout()。
// 回读触发 ZDT_EVENT_U32 + function==0x16（见 main.cpp 的 [Z] HEARTBEAT 打印）。
bool zdt_set_heartbeat_timeout(zdt_addr_t addr, uint32_t timeout_ms, bool save);
bool zdt_set_integral_limit(zdt_addr_t addr, uint32_t limit, bool save);
bool zdt_set_home_retreat(zdt_addr_t addr, uint16_t tenths_deg, bool save);
bool zdt_set_parameter_lock(zdt_addr_t addr, uint8_t level, bool save);
bool zdt_set_autorun(zdt_addr_t addr, const zdt_emm_autorun_t *autorun);
bool zdt_write_configuration(zdt_addr_t addr,
                             const zdt_emm_configuration_t *config, bool save);

#ifdef __cplusplus
}
#endif

#endif // ZDT_MOTOR_H
