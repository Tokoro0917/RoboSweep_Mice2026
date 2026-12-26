#include "drv_switch.h"

#include "main.h"

#define DEBOUNCE_MS 20

/* 基板にプルアップ抵抗がないので、マイコンの中のプルアップを使う（CubeMX の設定にはないピン） */
void switch_init(void) {
	GPIO_InitTypeDef g = { 0 };
	__HAL_RCC_GPIOA_CLK_ENABLE();
	__HAL_RCC_GPIOB_CLK_ENABLE();
	g.Pin = GPIO_PIN_12;
	g.Mode = GPIO_MODE_INPUT;
	g.Pull = GPIO_PULLUP;
	HAL_GPIO_Init(GPIOA, &g);
	HAL_GPIO_Init(GPIOB, &g);
}

int switch_pressed(uint32_t now) {
	static int stable, last;
	static uint32_t changed;
	int raw = (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_12) == GPIO_PIN_RESET ? SWITCH_S5 : 0)
			| (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_12) == GPIO_PIN_RESET ? SWITCH_S6 : 0);
	if (raw != last) {
		last = raw;
		changed = now;
	} else if (now - changed >= DEBOUNCE_MS) {
		stable = raw;
	}
	return stable;
}
