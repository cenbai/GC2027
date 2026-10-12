#pragma once
#include "FreeRTOS.h"
void vTaskDelay(uint32_t ms);
int xTaskCreatePinnedToCore(void (*)(void*),const char*,uint32_t,void*,int,void*,int);
