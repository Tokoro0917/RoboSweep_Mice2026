#pragma once
#include <stdint.h>
typedef struct { int unused; } ADC_HandleTypeDef;
extern ADC_HandleTypeDef hadc1;
int HAL_ADC_Start_DMA(ADC_HandleTypeDef *h, uint32_t *buf, uint32_t n);
int HAL_ADC_Stop_DMA(ADC_HandleTypeDef *h);
