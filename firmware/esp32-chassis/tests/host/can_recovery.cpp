#include "Arduino.h"
#include <cassert>
#include <cstdio>
#include "../../src/can.cpp"
FakeSerial Serial;uint32_t clock_ms=5000;
int state=TWAI_STATE_RUNNING,tx_result=0,tx_count=0,recover_count=0,start_count=0,delay_count=0,start_result=0;
uint32_t millis(){return clock_ms;}
void delay(uint32_t x){clock_ms+=x;++delay_count;}
void vTaskDelay(uint32_t x){delay(x);}
int xTaskCreatePinnedToCore(void (*)(void*),const char*,uint32_t,void*,int,void*,int){return pdPASS;}
int twai_read_alerts(uint32_t*,uint32_t){return 1;}
int twai_get_status_info(twai_status_info_t* p){p->state=state;p->tx_error_counter=p->rx_error_counter=0;return 0;}
int twai_driver_install(const twai_general_config_t*,const twai_timing_config_t*,const twai_filter_config_t*){return 0;}
int twai_driver_uninstall(){return 0;}
int twai_start(){++start_count;if(start_result)return start_result;state=TWAI_STATE_RUNNING;return 0;}
int twai_reconfigure_alerts(uint32_t,void*){return 0;}
int twai_transmit(const twai_message_t*,uint32_t){++tx_count;return tx_result;}
int twai_receive(twai_message_t*,uint32_t){return 1;}
int twai_initiate_recovery(){++recover_count;state=TWAI_STATE_RECOVERING;return 0;}
int main(){
 assert(can_init(17,18,500));const uint8_t data[]={0xFE,0x98,0,0x6B};
 tx_result=1;for(int i=0;i<5;++i)assert(!can_send(0x500,data,4,true));int sent=tx_count;
 assert(!can_send(0x500,data,4,true) && tx_count==sent);
 state=TWAI_STATE_BUS_OFF;assert(!can_check_and_recover());assert(recover_count==1 && delay_count==0);
 for(int i=0;i<20;++i)assert(!can_check_and_recover());assert(recover_count==1 && delay_count==0);
 state=TWAI_STATE_STOPPED;start_result=1;assert(!can_check_and_recover());start_result=0;assert(can_check_and_recover());
 tx_result=0;assert(can_send(0x500,data,4,true) && tx_count==sent+1);
 assert(can_check_and_recover());assert(delay_count==0);
 puts("PASS: real CAN nonblocking BUS_OFF recovery/restart failure/immediate recovered stop/preserved down throttle");
}
