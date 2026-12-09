#pragma once
#include "freertos/FreeRTOS.h"
typedef void* SemaphoreHandle_t;
extern "C" int xSemaphoreTake(SemaphoreHandle_t, unsigned);
extern "C" int xSemaphoreGive(SemaphoreHandle_t);
