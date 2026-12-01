#pragma once
#include <cstdint>
typedef uint32_t TickType_t; typedef int BaseType_t; typedef unsigned UBaseType_t;
typedef void* QueueHandle_t; typedef void* TaskHandle_t; typedef void (*TaskFunction_t)(void*);
#define pdTRUE 1
#define pdMS_TO_TICKS(x) ((TickType_t)(x))
#define portTICK_PERIOD_MS 1
