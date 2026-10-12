#pragma once
#include <stdint.h>
using esp_err_t=int;using gpio_num_t=int;
constexpr int ESP_OK=0;
constexpr int TWAI_MODE_NORMAL=0,TWAI_STATE_STOPPED=0,TWAI_STATE_RUNNING=1,TWAI_STATE_BUS_OFF=2,TWAI_STATE_RECOVERING=3;
constexpr uint32_t TWAI_ALERT_TX_FAILED=1,TWAI_ALERT_ERR_PASS=2,TWAI_ALERT_BUS_OFF=4;
struct twai_timing_config_t{int brp,tseg_1,tseg_2,sjw;bool triple_sampling;};
struct twai_general_config_t{int rx_queue_len,tx_queue_len;};
struct twai_filter_config_t{int dummy;};
struct twai_message_t{uint32_t identifier;uint8_t extd,data_length_code,data[8];};
struct twai_status_info_t{int state;unsigned tx_error_counter,rx_error_counter;};
#define TWAI_GENERAL_CONFIG_DEFAULT(a,b,c) twai_general_config_t{}
#define TWAI_FILTER_CONFIG_ACCEPT_ALL() twai_filter_config_t{}
int twai_read_alerts(uint32_t*,uint32_t);
int twai_get_status_info(twai_status_info_t*);
int twai_driver_install(const twai_general_config_t*,const twai_timing_config_t*,const twai_filter_config_t*);
int twai_driver_uninstall();int twai_start();int twai_reconfigure_alerts(uint32_t,void*);
int twai_transmit(const twai_message_t*,uint32_t);int twai_receive(twai_message_t*,uint32_t);
int twai_initiate_recovery();
