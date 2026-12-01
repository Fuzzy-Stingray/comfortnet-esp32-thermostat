#pragma once
#include "FreeRTOS.h"
BaseType_t xTaskCreatePinnedToCore(TaskFunction_t,const char*,const uint32_t,void*,UBaseType_t,TaskHandle_t*,const BaseType_t);
