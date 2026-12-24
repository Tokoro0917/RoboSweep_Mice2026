#pragma once
/* drv_ir.c のテスト用の、にせの HAL */
#include <stdint.h>
typedef struct { int unused; } GPIO_TypeDef;
typedef enum { GPIO_PIN_RESET = 0, GPIO_PIN_SET } GPIO_PinState;
#define SENSORLED_1_GPIO_Port ((GPIO_TypeDef *)0)
#define SENSORLED_1_Pin 1
#define SENSORLED_2_GPIO_Port ((GPIO_TypeDef *)0)
#define SENSORLED_2_Pin 2
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState s);
#define __disable_irq() ((void)0)
#define __enable_irq() ((void)0)
