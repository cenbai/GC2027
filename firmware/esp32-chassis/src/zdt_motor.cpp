#include "zdt_motor.h"
#include "can.h"

#include <Arduino.h>
#include <string.h>

#define ZDT_RX_CONTEXTS 8
#define ZDT_RX_TIMEOUT_MS 100

typedef struct {
    bool active;
    zdt_addr_t addr;
    uint8_t function;
    uint8_t next_packet;
    uint16_t len;
    uint32_t received_ms;
    uint8_t data[ZDT_MAX_MESSAGE_BYTES];
} zdt_rx_context_t;

static zdt_checksum_t g_checksum = ZDT_CHECK_6B;
static zdt_event_cb_t g_event_callback = NULL;
static zdt_rx_context_t g_rx[ZDT_RX_CONTEXTS];

static uint16_t read_u16(const uint8_t *p) { return ((uint16_t)p[0] << 8) | p[1]; }
void zdt_pump_rx(void) { can_rx_drain(); }

static uint32_t read_u32(const uint8_t *p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8) | p[3];
}
static void write_u16(uint8_t *p, uint16_t value) { p[0] = value >> 8; p[1] = value; }
static void write_u32(uint8_t *p, uint32_t value) {
    p[0] = value >> 24; p[1] = value >> 16; p[2] = value >> 8; p[3] = value;
}
static zdt_signed_u32_t signed_u32(uint8_t sign, uint32_t value) {
    const zdt_signed_u32_t result = {
        .negative = sign != 0,
        .magnitude = value,
    };
    return result;
}

// 手册附录的 crc8Table 使用反射多项式 0x8C；初值为第一个待校验字节。
static uint8_t crc8(const uint8_t *data, uint16_t len) {
    if (len == 0) return 0;

    // 手册算法：crc8 初值为第一个字节，随后逐字节查表。
    uint8_t crc = *data++;
    while (--len) {
        crc ^= *data++;
        for (uint8_t bit = 0; bit < 8; bit++) {
            crc = (crc & 1) ? (uint8_t)((crc >> 1) ^ 0x8C) : (uint8_t)(crc >> 1);
        }
    }
    return crc;
}

static uint8_t checksum(zdt_addr_t addr, const uint8_t *data, uint16_t len) {
    if (g_checksum == ZDT_CHECK_6B) return 0x6B;
    uint8_t buffer[ZDT_MAX_MESSAGE_BYTES + 1];
    if (len > ZDT_MAX_MESSAGE_BYTES) return 0;
    buffer[0] = addr;
    memcpy(&buffer[1], data, len);
    if (g_checksum == ZDT_CHECK_XOR) {
        uint8_t value = 0;
        for (uint16_t i = 0; i <= len; i++) value ^= buffer[i];
        return value;
    }
    return crc8(buffer, len + 1);
}

static void emit(zdt_event_t *event) {
    if (g_event_callback != NULL) g_event_callback(event);
}
static void emit_simple(zdt_event_type_t type, zdt_addr_t addr, uint8_t function) {
    zdt_event_t event = {.type = type, .addr = addr, .function = function};
    emit(&event);
}
static void emit_protocol(zdt_addr_t addr, uint8_t function, zdt_protocol_error_t error) {
    zdt_event_t event = {.type = ZDT_EVENT_PROTOCOL_ERROR, .addr = addr, .function = function};
    event.value.protocol_error = error;
    emit(&event);
}

static bool send_packetized(zdt_addr_t addr, const uint8_t *message, uint16_t len) {
    uint16_t offset = 0;
    uint16_t packet = 0;
    while (offset < len) {
        uint8_t frame[8];
        uint8_t frame_len;
        if (packet == 0) {
            frame_len = (uint8_t)(len > 8 ? 8 : len);
            memcpy(frame, message, frame_len);
            offset += frame_len;
        } else {
            if (packet > UINT8_MAX) return false;
            frame[0] = message[0];
            frame_len = (uint8_t)(len - offset > 7 ? 8 : len - offset + 1);
            memcpy(&frame[1], &message[offset], frame_len - 1);
            offset += frame_len - 1;
        }
        if (!can_send(((uint32_t)addr << 8) | packet, frame, frame_len, true)) return false;
        packet++;
    }
    return true;
}

void zdt_set_checksum(zdt_checksum_t checksum_mode) {
    if (checksum_mode <= ZDT_CHECK_CRC8) g_checksum = checksum_mode;
}
zdt_checksum_t zdt_get_checksum(void) { return g_checksum; }
void zdt_set_event_callback(zdt_event_cb_t callback) { g_event_callback = callback; }

bool zdt_send_command(zdt_addr_t addr, uint8_t function,
                      const uint8_t *body, uint16_t body_len) {
    if ((body_len != 0 && body == NULL) || body_len > ZDT_MAX_MESSAGE_BYTES - 2) return false;
    uint8_t message[ZDT_MAX_MESSAGE_BYTES];
    message[0] = function;
    if (body_len) memcpy(&message[1], body, body_len);
    message[body_len + 1] = checksum(addr, message, body_len + 1);
    return send_packetized(addr, message, body_len + 2);
}

static bool command1(zdt_addr_t addr, uint8_t function, uint8_t byte) {
    return zdt_send_command(addr, function, &byte, 1);
}
static bool command2(zdt_addr_t addr, uint8_t function, uint8_t first, uint8_t second) {
    const uint8_t body[] = {first, second};
    return zdt_send_command(addr, function, body, sizeof(body));
}
static bool write_save_u8(zdt_addr_t addr, uint8_t function, uint8_t auxiliary,
                          bool save, uint8_t value) {
    const uint8_t body[] = {auxiliary, (uint8_t)(save ? 1 : 0), value};
    return zdt_send_command(addr, function, body, sizeof(body));
}
static bool write_save_u16(zdt_addr_t addr, uint8_t function, uint8_t auxiliary,
                           bool save, uint16_t value) {
    uint8_t body[4] = {auxiliary, (uint8_t)(save ? 1 : 0)};
    write_u16(&body[2], value);
    return zdt_send_command(addr, function, body, sizeof(body));
}
static bool write_save_u32(zdt_addr_t addr, uint8_t function, uint8_t auxiliary,
                           bool save, uint32_t value) {
    uint8_t body[6] = {auxiliary, (uint8_t)(save ? 1 : 0)};
    write_u32(&body[2], value);
    return zdt_send_command(addr, function, body, sizeof(body));
}

bool zdt_calibrate_encoder(zdt_addr_t addr) { return command1(addr, 0x06, 0x45); }
bool zdt_restart(zdt_addr_t addr) { return command1(addr, 0x08, 0x97); }
bool zdt_zero_current_position(zdt_addr_t addr) { return command1(addr, 0x0A, 0x6D); }
bool zdt_clear_fault(zdt_addr_t addr) { return command1(addr, 0x0E, 0x52); }
bool zdt_factory_reset(zdt_addr_t addr) { return command1(addr, 0x0F, 0x5F); }

bool zdt_send_multi(const uint8_t *embedded_commands, uint16_t len) {
    if (embedded_commands == NULL || len == 0 || len > UINT16_MAX - 5) return false;
    uint8_t body[ZDT_MAX_MESSAGE_BYTES - 2];
    if (len + 2 > sizeof(body)) return false;
    write_u16(body, len + 5);
    memcpy(&body[2], embedded_commands, len);
    return zdt_send_command(0, 0xAA, body, len + 2);
}

bool zdt_set_enable(zdt_addr_t addr, bool enable, bool sync) {
    const uint8_t body[] = {0xAB, (uint8_t)(enable ? 1 : 0), (uint8_t)(sync ? 1 : 0)};
    return zdt_send_command(addr, 0xF3, body, sizeof(body));
}
bool zdt_stop(zdt_addr_t addr, bool sync) { return command2(addr, 0xFE, 0x98, (uint8_t)(sync ? 1 : 0)); }
bool zdt_sync_trigger(void) { return command1(0, 0xFF, 0x66); }

bool zdt_set_speed(zdt_addr_t addr, zdt_direction_t direction,
                   uint16_t rpm, uint8_t acceleration, bool sync) {
    if (direction > ZDT_CCW || rpm > 3000) return false;
    uint8_t body[] = {direction, 0, 0, acceleration, (uint8_t)(sync ? 1 : 0)};
    write_u16(&body[1], rpm);
    return zdt_send_command(addr, 0xF6, body, sizeof(body));
}

bool zdt_emm_move(zdt_addr_t addr, zdt_position_t position, uint16_t rpm,
                  uint8_t acceleration, zdt_position_mode_t mode, bool sync) {
    if (position.direction > ZDT_CCW || rpm > 3000 || mode > ZDT_POSITION_RELATIVE_CURRENT) return false;
    uint8_t body[] = {position.direction, 0, 0, acceleration, 0, 0, 0, 0, mode, (uint8_t)(sync ? 1 : 0)};
    write_u16(&body[1], rpm);
    write_u32(&body[4], position.pulses);
    return zdt_send_command(addr, 0xFD, body, sizeof(body));
}
bool zdt_set_position(zdt_addr_t addr, int32_t pulses, uint16_t rpm,
                      uint8_t acceleration, zdt_position_mode_t mode, bool sync) {
    const zdt_position_t position = {
        .direction = pulses < 0 ? ZDT_CCW : ZDT_CW,
        .pulses = pulses < 0 ? (uint32_t)(-(int64_t)pulses) : (uint32_t)pulses,
    };
    return zdt_emm_move(addr, position, rpm, acceleration, mode, sync);
}
bool zdt_set_fast_position_profile(zdt_addr_t addr,
                                   const zdt_fast_position_profile_t *profile) {
    if (profile == NULL || profile->rpm > 3000 || profile->mode > ZDT_POSITION_RELATIVE_CURRENT) return false;
    uint8_t body[] = {0, 0, profile->acceleration, profile->mode, profile->sync ? (uint8_t)1 : (uint8_t)0};
    write_u16(body, profile->rpm);
    return zdt_send_command(addr, 0xF1, body, sizeof(body));
}
bool zdt_fast_position(zdt_addr_t addr, int32_t pulses) {
    uint8_t body[4]; write_u32(body, (uint32_t)pulses);
    return zdt_send_command(addr, 0xFC, body, sizeof(body));
}

bool zdt_set_home_zero(zdt_addr_t addr, bool save) { return command2(addr, 0x93, 0x88, (uint8_t)(save ? 1 : 0)); }
bool zdt_start_home(zdt_addr_t addr, zdt_home_mode_t mode, bool sync) {
    if (mode > ZDT_HOME_RESTORE_POWER_LOSS) return false;
    return command2(addr, 0x9A, mode, (uint8_t)(sync ? 1 : 0));
}
bool zdt_abort_home(zdt_addr_t addr) { return command1(addr, 0x9C, 0x48); }
bool zdt_write_home_config(zdt_addr_t addr, const zdt_home_config_t *config, bool save) {
    if (config == NULL || config->mode > ZDT_HOME_RESTORE_POWER_LOSS ||
        config->direction > ZDT_CCW || config->rpm > 3000 || config->stall_rpm > 3000 ||
        config->stall_current_ma > 5000) return false;
    uint8_t body[17] = {0xAE, (uint8_t)(save ? 1 : 0), config->mode, config->direction};
    write_u16(&body[4], config->rpm); write_u32(&body[6], config->timeout_ms);
    write_u16(&body[10], config->stall_rpm); write_u16(&body[12], config->stall_current_ma);
    write_u16(&body[14], config->stall_time_ms); body[16] = config->power_on_home ? (uint8_t)1 : (uint8_t)0;
    return zdt_send_command(addr, 0x4C, body, sizeof(body));
}

bool zdt_set_periodic_report(zdt_addr_t addr, uint8_t info_function, uint16_t period_ms) {
    const uint8_t body[] = {0x18, info_function, (uint8_t)(period_ms >> 8), (uint8_t)period_ms};
    return zdt_send_command(addr, 0x11, body, sizeof(body));
}
bool zdt_read(zdt_addr_t addr, uint8_t function) { return zdt_send_command(addr, function, NULL, 0); }
#define ZDT_READ_WRAPPER(name, function) bool name(zdt_addr_t addr) { return zdt_read(addr, function); }
ZDT_READ_WRAPPER(zdt_read_home_config, 0x22)
ZDT_READ_WRAPPER(zdt_read_version, 0x1F)
ZDT_READ_WRAPPER(zdt_read_phase_rl, 0x20)
ZDT_READ_WRAPPER(zdt_read_bus_voltage, 0x24)
ZDT_READ_WRAPPER(zdt_read_bus_current, 0x26)
ZDT_READ_WRAPPER(zdt_read_phase_current, 0x27)
ZDT_READ_WRAPPER(zdt_read_encoder, 0x31)
ZDT_READ_WRAPPER(zdt_read_input_pulses, 0x32)
ZDT_READ_WRAPPER(zdt_read_target_position, 0x33)
ZDT_READ_WRAPPER(zdt_read_setpoint_position, 0x34)
ZDT_READ_WRAPPER(zdt_read_speed, 0x35)
ZDT_READ_WRAPPER(zdt_read_position, 0x36)
ZDT_READ_WRAPPER(zdt_read_position_error, 0x37)
ZDT_READ_WRAPPER(zdt_read_temperature, 0x39)
ZDT_READ_WRAPPER(zdt_read_home_status, 0x3B)
ZDT_READ_WRAPPER(zdt_read_motor_status, 0x3A)
ZDT_READ_WRAPPER(zdt_read_combined_status, 0x3C)
ZDT_READ_WRAPPER(zdt_read_io_state, 0x3D)
ZDT_READ_WRAPPER(zdt_read_options, 0x1A)
ZDT_READ_WRAPPER(zdt_read_pid, 0x21)
bool zdt_read_dmx_config(zdt_addr_t addr) { return command1(addr, 0x49, 0x78); }
ZDT_READ_WRAPPER(zdt_read_position_window, 0x41)
ZDT_READ_WRAPPER(zdt_read_protection_thresholds, 0x13)
ZDT_READ_WRAPPER(zdt_read_heartbeat_timeout, 0x16)
ZDT_READ_WRAPPER(zdt_read_integral_limit, 0x23)
ZDT_READ_WRAPPER(zdt_read_home_retreat, 0x3F)
bool zdt_broadcast_read_id(void) { return zdt_read(0, 0x15); }
bool zdt_read_system_state(zdt_addr_t addr) { return command1(addr, 0x43, 0x7A); }
bool zdt_read_configuration(zdt_addr_t addr) { return command1(addr, 0x42, 0x6C); }

bool zdt_set_address(zdt_addr_t addr, zdt_addr_t new_addr, bool save) {
    return new_addr == 0 ? false : write_save_u8(addr, 0xAE, 0x4B, save, new_addr);
}
bool zdt_set_microsteps(zdt_addr_t addr, uint16_t microsteps, bool save) {
    if (microsteps == 0 || microsteps > 256) return false;
    return write_save_u8(addr, 0x84, 0x8A, save, microsteps == 256 ? 0 : (uint8_t)microsteps);
}
bool zdt_set_power_loss_flag(zdt_addr_t addr, bool set) { return command1(addr, 0x50, (uint8_t)(set ? 1 : 0)); }
bool zdt_set_motor_type(zdt_addr_t addr, zdt_motor_type_t type, bool save) {
    return (type != ZDT_MOTOR_1P8_DEG && type != ZDT_MOTOR_0P9_DEG) ? false : write_save_u8(addr, 0xD7, 0x35, save, type);
}
bool zdt_set_firmware(zdt_addr_t addr, zdt_firmware_t firmware, bool save) {
    return firmware > ZDT_FIRMWARE_EMM_TURBO ? false : write_save_u8(addr, 0xD5, 0x69, save, firmware);
}
bool zdt_set_control_mode(zdt_addr_t addr, zdt_control_mode_t mode, bool save) {
    return mode > ZDT_CLOSED_LOOP ? false : write_save_u8(addr, 0x46, 0x69, save, mode);
}
bool zdt_set_positive_direction(zdt_addr_t addr, zdt_direction_t direction, bool save) {
    return direction > ZDT_CCW ? false : write_save_u8(addr, 0xD4, 0x60, save, direction);
}
bool zdt_set_key_lock(zdt_addr_t addr, bool locked, bool save) { return write_save_u8(addr, 0xD0, 0xB3, save, (uint8_t)(locked ? 1 : 0)); }
bool zdt_set_speed_scale_tenth(zdt_addr_t addr, bool enabled, bool save) { return write_save_u8(addr, 0x4F, 0x71, save, (uint8_t)(enabled ? 1 : 0)); }
bool zdt_set_open_loop_current(zdt_addr_t addr, uint16_t ma, bool save) { return ma > 5000 ? false : write_save_u16(addr, 0x44, 0x33, save, ma); }
bool zdt_set_stall_current_limit(zdt_addr_t addr, uint16_t ma, bool save) { return ma > 5000 ? false : write_save_u16(addr, 0x45, 0x66, save, ma); }
bool zdt_write_pid(zdt_addr_t addr, const zdt_emm_pid_t *pid, bool save) {
    if (pid == NULL) return false;
    uint8_t body[14] = {0xC3, (uint8_t)(save ? 1 : 0)};
    write_u32(&body[2], pid->kp); write_u32(&body[6], pid->ki); write_u32(&body[10], pid->kd);
    return zdt_send_command(addr, 0x4A, body, sizeof(body));
}
bool zdt_write_dmx_config(zdt_addr_t addr, const zdt_dmx_config_t *config, bool save) {
    if (config == NULL || config->total_channels == 0 || config->total_channels > 64 ||
        config->channels_per_motor < 1 || config->channels_per_motor > 2 || config->motion_mode > 1 ||
        config->single_speed_rpm == 0 || config->single_speed_rpm > 3000) return false;
    uint8_t body[16] = {0x90, (uint8_t)(save ? 1 : 0)};
    write_u16(&body[2], config->total_channels); body[4] = config->channels_per_motor; body[5] = config->motion_mode;
    write_u16(&body[6], config->single_speed_rpm); write_u16(&body[8], config->acceleration);
    write_u16(&body[10], config->dual_speed_step_rpm); write_u32(&body[12], config->dual_position_step_raw);
    return zdt_send_command(addr, 0xD9, body, sizeof(body));
}
bool zdt_set_position_window(zdt_addr_t addr, uint16_t tenths_deg, bool save) { return write_save_u16(addr, 0xD1, 0x07, save, tenths_deg); }
bool zdt_set_protection_thresholds(zdt_addr_t addr, const zdt_protection_thresholds_t *thresholds, bool save) {
    if (thresholds == NULL) return false;
    uint8_t body[8] = {0x56, (uint8_t)(save ? 1 : 0)};
    write_u16(&body[2], thresholds->overtemperature_c); write_u16(&body[4], thresholds->overcurrent_ma); write_u16(&body[6], thresholds->detection_ms);
    return zdt_send_command(addr, 0xD3, body, sizeof(body));
}
// 心跳保护时间（手册 3.8 / 5.6.25：Addr 68 38 [存储] [时间u32] 6B）——ms=0 关闭。
// 电机级兜底：设定时间内没收到正确命令就急停，防"丢停止帧 → 永久巡航"。
bool zdt_set_heartbeat_timeout(zdt_addr_t addr, uint32_t timeout_ms, bool save) { return write_save_u32(addr, 0x68, 0x38, save, timeout_ms); }
bool zdt_set_integral_limit(zdt_addr_t addr, uint32_t limit, bool save) { return write_save_u32(addr, 0x4B, 0x57, save, limit); }
bool zdt_set_home_retreat(zdt_addr_t addr, uint16_t tenths_deg, bool save) { return write_save_u16(addr, 0x5C, 0xAC, save, tenths_deg); }
bool zdt_set_parameter_lock(zdt_addr_t addr, uint8_t level, bool save) { return level > 3 ? false : write_save_u8(addr, 0xD6, 0x4B, save, level); }
bool zdt_set_autorun(zdt_addr_t addr, const zdt_emm_autorun_t *autorun) {
    if (autorun == NULL || autorun->direction > ZDT_CCW || autorun->rpm > 3000) return false;
    uint8_t body[] = {0x1C, autorun->store ? (uint8_t)1 : (uint8_t)0, autorun->direction, 0, 0, autorun->acceleration, autorun->en_pin_start_stop ? (uint8_t)1 : (uint8_t)0};
    write_u16(&body[3], autorun->rpm);
    return zdt_send_command(addr, 0xF7, body, sizeof(body));
}
bool zdt_write_configuration(zdt_addr_t addr, const zdt_emm_configuration_t *config, bool save) {
    if (config == NULL || (config->motor_type_raw != ZDT_MOTOR_1P8_DEG && config->motor_type_raw != ZDT_MOTOR_0P9_DEG) ||
        config->pulse_port_mode > 4 || config->serial_port_mode > 4 || config->en_active_level > 2 ||
        config->dir_active_level > 1 || config->uart_baud_index > 8 || config->can_baud_index > 9 ||
        config->checksum_protocol > 4 || config->response_mode > 4 || config->stall_protection_mode > 2 ||
        config->open_loop_current_ma > 5000 || config->closed_loop_stall_current_ma > 5000 ||
        config->output_voltage_limit_raw > 5000 || config->stall_rpm > 3000 ||
        config->stall_current_ma > 5000 || config->address == 0) return false;
    uint8_t body[30] = {0xD1, (uint8_t)(save ? 1 : 0), config->motor_type_raw, config->pulse_port_mode,
                        config->serial_port_mode, config->en_active_level, config->dir_active_level,
                        config->microsteps_raw, config->microstep_interpolation ? (uint8_t)1 : (uint8_t)0, 0};
    write_u16(&body[10], config->open_loop_current_ma); write_u16(&body[12], config->closed_loop_stall_current_ma);
    write_u16(&body[14], config->output_voltage_limit_raw); body[16] = config->uart_baud_index;
    body[17] = config->can_baud_index; body[18] = config->address; body[19] = config->checksum_protocol;
    body[20] = config->response_mode; body[21] = config->stall_protection_mode;
    write_u16(&body[22], config->stall_rpm); write_u16(&body[24], config->stall_current_ma);
    write_u16(&body[26], config->stall_time_ms); write_u16(&body[28], config->reached_window_tenths_deg);
    return zdt_send_command(addr, 0x48, body, 30);
}

static uint16_t expected_length(uint8_t function) {
    switch (function) {
    case 0x22: return 17; case 0x21: return 14; case 0x49: return 16;
    // 手册的字节数包含电机地址；CAN 负载不含地址。
    case 0x43: return 30; case 0x42: return 32;
    case 0x1F: return 6; case 0x20: return 6; case 0x24: case 0x26: case 0x27:
    case 0x31: case 0x39: case 0x41: case 0x3C: case 0x16: case 0x3F: return 4;
    case 0x32: case 0x33: case 0x34: case 0x36: case 0x37: return 7;
    case 0x35: return 5; case 0x3B: case 0x3A: case 0x3D: case 0x1A: case 0x15: return 3;
    case 0x13: return 8; case 0x23: return 6;
    default: return 0;
    }
}

static zdt_rx_context_t *find_context(zdt_addr_t addr, uint8_t function, bool create) {
    zdt_rx_context_t *free_slot = NULL;
    const uint32_t now = millis();
    for (uint8_t i = 0; i < ZDT_RX_CONTEXTS; i++) {
        if (g_rx[i].active && now - g_rx[i].received_ms > ZDT_RX_TIMEOUT_MS) {
            g_rx[i].active = false;
        }
        if (g_rx[i].active && g_rx[i].addr == addr && g_rx[i].function == function) return &g_rx[i];
        if (!g_rx[i].active && free_slot == NULL) free_slot = &g_rx[i];
    }
    return create ? free_slot : NULL;
}

static void dispatch_message(zdt_addr_t addr, const uint8_t *message, uint16_t len) {
    if (len < 3) { emit_protocol(addr, 0, ZDT_PROTOCOL_BAD_FRAME); return; }
    const uint8_t function = message[0];
    if (message[len - 1] != checksum(addr, message, len - 1)) { emit_protocol(addr, function, ZDT_PROTOCOL_CHECKSUM); return; }
    const uint8_t *p = &message[1];
    const uint16_t body_len = len - 2;
    if (body_len == 1) {
        switch (p[0]) {
        case 0x02: emit_simple(ZDT_EVENT_ACK, addr, function); return;
        case 0x12: emit_simple(ZDT_EVENT_HOME_ALREADY_REACHED, addr, function); return;
        case 0x22: emit_simple(ZDT_EVENT_LIMIT_ACTIVE, addr, function); return;
        case 0xE2: emit_simple(ZDT_EVENT_PARAMETER_ERROR, addr, function); return;
        case 0xEE: emit_simple(ZDT_EVENT_FORMAT_ERROR, addr, function); return;
        case 0x9F: emit_simple(ZDT_EVENT_REACHED, addr, function); return;
        }
    }
    zdt_event_t event = {.addr = addr, .function = function};
    switch (function) {
    case 0x1F: if (body_len == 4) { event.type = ZDT_EVENT_VERSION; event.value.version.firmware_version = read_u16(p); event.value.version.hardware_series_type = p[2]; event.value.version.hardware_version = p[3]; emit(&event); return; } break;
    case 0x20: if (body_len == 4) { event.type = ZDT_EVENT_PHASE_RL; event.value.phase_rl.resistance_mohm = read_u16(p); event.value.phase_rl.inductance_uh = read_u16(&p[2]); emit(&event); return; } break;
    case 0x24: case 0x26: case 0x27: case 0x31: case 0x41: case 0x3F:
        if (body_len == 2) { event.type = ZDT_EVENT_U16; event.value.u16 = read_u16(p); emit(&event); return; } break;
    case 0x35: if (body_len == 3) { event.type = ZDT_EVENT_SIGNED_U16; event.value.i16 = p[0] ? -(int16_t)read_u16(&p[1]) : (int16_t)read_u16(&p[1]); emit(&event); return; } break;
    case 0x32: case 0x33: case 0x34: case 0x36: case 0x37:
        if (body_len == 5) { event.type = ZDT_EVENT_SIGNED_U32; event.value.signed_u32 = signed_u32(p[0], read_u32(&p[1])); emit(&event); return; } break;
    case 0x39: if (body_len == 2) { event.type = ZDT_EVENT_SIGNED_U16; event.value.i16 = p[0] ? (int16_t)p[1] : -(int16_t)p[1]; emit(&event); return; } break;
    case 0x3B: if (body_len == 1) { event.type = ZDT_EVENT_HOME_STATUS; event.value.flags = p[0]; emit(&event); return; } break;
    case 0x3A: if (body_len == 1) { event.type = ZDT_EVENT_MOTOR_STATUS; event.value.flags = p[0]; emit(&event); return; } break;
    case 0x3D: if (body_len == 1) { event.type = ZDT_EVENT_IO_STATUS; event.value.flags = p[0]; emit(&event); return; } break;
    case 0x1A: if (body_len == 1) { event.type = ZDT_EVENT_OPTIONS; event.value.flags = p[0]; emit(&event); return; } break;
    case 0x3C: if (body_len == 2) { event.type = ZDT_EVENT_COMBINED_STATUS; event.value.combined_status.home = p[0]; event.value.combined_status.motor = p[1]; emit(&event); return; } break;
    case 0x22: if (body_len == 15) { event.type = ZDT_EVENT_HOME_CONFIG; event.value.home_config.mode = (zdt_home_mode_t)p[0]; event.value.home_config.direction = (zdt_direction_t)p[1]; event.value.home_config.rpm = read_u16(&p[2]); event.value.home_config.timeout_ms = read_u32(&p[4]); event.value.home_config.stall_rpm = read_u16(&p[8]); event.value.home_config.stall_current_ma = read_u16(&p[10]); event.value.home_config.stall_time_ms = read_u16(&p[12]); event.value.home_config.power_on_home = p[14] != 0; emit(&event); return; } break;
    case 0x21: if (body_len == 12) { event.type = ZDT_EVENT_PID; event.value.pid.kp = read_u32(p); event.value.pid.ki = read_u32(&p[4]); event.value.pid.kd = read_u32(&p[8]); emit(&event); return; } break;
    case 0x13: if (body_len == 6) { event.type = ZDT_EVENT_PROTECTION; event.value.protection.overtemperature_c = read_u16(p); event.value.protection.overcurrent_ma = read_u16(&p[2]); event.value.protection.detection_ms = read_u16(&p[4]); emit(&event); return; } break;
    case 0x49:
        if (body_len == 14) {
            event.type = ZDT_EVENT_DMX_CONFIG;
            event.value.dmx_config.total_channels = read_u16(p);
            event.value.dmx_config.channels_per_motor = p[2];
            event.value.dmx_config.motion_mode = p[3];
            event.value.dmx_config.single_speed_rpm = read_u16(&p[4]);
            event.value.dmx_config.acceleration = read_u16(&p[6]);
            event.value.dmx_config.dual_speed_step_rpm = read_u16(&p[8]);
            event.value.dmx_config.dual_position_step_raw = read_u32(&p[10]);
            emit(&event); return;
        }
        break;
    case 0x16: case 0x23:
        if (body_len == 4) { event.type = ZDT_EVENT_U32; event.value.u32 = read_u32(p); emit(&event); return; } break;
    case 0x43:
        if (body_len == 28 && p[0] == 0x1F && p[1] == 0x09) {
            event.type = ZDT_EVENT_SYSTEM_STATE;
            event.value.system_state.bus_mv = read_u16(&p[2]);
            event.value.system_state.phase_ma = read_u16(&p[4]);
            event.value.system_state.calibrated_encoder = read_u16(&p[6]);
            event.value.system_state.target_position_counts = signed_u32(p[8], read_u32(&p[9]));
            event.value.system_state.actual_rpm = p[13] ? -(int16_t)read_u16(&p[14]) : (int16_t)read_u16(&p[14]);
            event.value.system_state.actual_position_counts = signed_u32(p[16], read_u32(&p[17]));
            event.value.system_state.position_error_counts = signed_u32(p[21], read_u32(&p[22]));
            event.value.system_state.home_status = p[26];
            event.value.system_state.motor_status = p[27];
            emit(&event); return;
        }
        break;
    case 0x42:
        if (body_len == 30 && p[0] == 0x21 && p[1] == 0x15) {
            event.type = ZDT_EVENT_CONFIGURATION;
            zdt_emm_configuration_t *c = &event.value.configuration;
            c->motor_type_raw = p[2]; c->pulse_port_mode = p[3]; c->serial_port_mode = p[4];
            c->en_active_level = p[5]; c->dir_active_level = p[6]; c->microsteps_raw = p[7];
            c->microstep_interpolation = p[8] != 0; c->open_loop_current_ma = read_u16(&p[10]);
            c->closed_loop_stall_current_ma = read_u16(&p[12]); c->output_voltage_limit_raw = read_u16(&p[14]);
            c->uart_baud_index = p[16]; c->can_baud_index = p[17]; c->address = p[18];
            c->checksum_protocol = p[19]; c->response_mode = p[20]; c->stall_protection_mode = p[21];
            c->stall_rpm = read_u16(&p[22]); c->stall_current_ma = read_u16(&p[24]);
            c->stall_time_ms = read_u16(&p[26]); c->reached_window_tenths_deg = read_u16(&p[28]);
            emit(&event); return;
        }
        break;
    }
    event.type = ZDT_EVENT_RAW_MESSAGE; event.value.raw.data = p; event.value.raw.len = body_len; emit(&event);
}

bool zdt_handle_can_rx(uint32_t can_id, const uint8_t *data, uint8_t len, bool extended) {
    if (!extended || data == NULL || len == 0 || len > 8) return false;
    const zdt_addr_t addr = (zdt_addr_t)(can_id >> 8);
    const uint8_t packet = (uint8_t)can_id;
    const uint8_t function = data[0];
    if (packet == 0) {
        const uint16_t expected = expected_length(function);
        if (len < 8 || expected == len) { dispatch_message(addr, data, len); return true; }
        zdt_rx_context_t *ctx = find_context(addr, function, true);
        if (ctx == NULL) { emit_protocol(addr, function, ZDT_PROTOCOL_MESSAGE_TOO_LONG); return false; }
        ctx->active = true; ctx->addr = addr; ctx->function = function; ctx->next_packet = 1;
        ctx->len = len; ctx->received_ms = millis(); memcpy(ctx->data, data, len);
        return true;
    }
    zdt_rx_context_t *ctx = find_context(addr, function, false);
    if (ctx == NULL || ctx->next_packet != packet || millis() - ctx->received_ms > ZDT_RX_TIMEOUT_MS || len < 2) {
        if (ctx != NULL) ctx->active = false;
        emit_protocol(addr, function, ZDT_PROTOCOL_PACKET_ORDER); return false;
    }
    if (ctx->len + len - 1 > ZDT_MAX_MESSAGE_BYTES) { ctx->active = false; emit_protocol(addr, function, ZDT_PROTOCOL_MESSAGE_TOO_LONG); return false; }
    memcpy(&ctx->data[ctx->len], &data[1], len - 1); ctx->len += len - 1; ctx->next_packet++; ctx->received_ms = millis();

    const uint16_t expected = expected_length(function);
    if (expected != 0 && ctx->len > expected) {
        ctx->active = false;
        emit_protocol(addr, function, ZDT_PROTOCOL_BAD_FRAME);
        return false;
    }
    if ((expected != 0 && ctx->len == expected) || (expected == 0 && len < 8)) {
        dispatch_message(addr, ctx->data, ctx->len);
        ctx->active = false;
    }
    return true;
}
