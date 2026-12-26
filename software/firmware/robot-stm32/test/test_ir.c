/*
 * drv_ir.c を PC 上で動かすテスト。
 * にせの ADC から値を入れ、「点灯時 - 消灯時」と、直近の値の中央値を確かめる。
 */
#include <stdio.h>
#include "main.h"
#include "adc.h"
#include "config.h"
#include "drv_ir.h"
#include "drv_time.h"

static int failures = 0;
#define CHECK(ok, ...) do { if (!(ok)) { printf("NG: " __VA_ARGS__); printf("\n"); failures++; } } while (0)

ADC_HandleTypeDef hadc1;
static uint16_t *dma;
static int led[3];
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState s) { (void)port; led[pin] = s; }
int HAL_ADC_Start_DMA(ADC_HandleTypeDef *h, uint32_t *buf, uint32_t n) { (void)h; (void)n; dma = (uint16_t *)buf; return 0; }
int HAL_ADC_Stop_DMA(ADC_HandleTypeDef *h) { (void)h; return 0; }
void time_delay_us(uint32_t us) { (void)us; }

/* 1 回分（2ms）測る。sig = 壁で返ってくる光、ambient = 外の光 */
static void measure(const int sig[IR_COUNT], int ambient) {
	for (int phase = 0; phase < 2; phase++) {
		ir_tick();
		dma[0] = 2000;
		for (int i = 0; i < IR_COUNT; i++) {
			dma[1 + i] = (uint16_t)(ambient + (led[i < 2 ? 1 : 2] ? sig[i] : 0));
		}
		ir_on_adc_complete();
	}
}

int main(void) {
	const int wall[IR_COUNT] = { 2000, 1800, 1700, 1600 };
	const int none[IR_COUNT] = { 0, 0, 0, 0 };
	const int spike[IR_COUNT] = { 3500, 3500, 3500, 3500 };
	ir_init();

	for (int n = 0; n < IR_MEDIAN_COUNT; n++) measure(wall, 300);
	for (int i = 0; i < IR_COUNT; i++) {
		CHECK(ir_get(i) == wall[i], "センサ %d: 値 %d", i, (int)ir_get(i));
		CHECK(ir_get_median(i) == wall[i], "センサ %d: 中央値 %d", i, (int)ir_get_median(i));
	}

	/* 半分より少ない回数だけ値が跳ねても、中央値は変わらない */
	for (int n = 0; n < IR_MEDIAN_COUNT / 2; n++) measure(n % 2 ? spike : none, 300);
	for (int i = 0; i < IR_COUNT; i++) {
		CHECK(ir_get(i) != wall[i], "センサ %d: 最新の値が変わっていない", i);
		CHECK(ir_get_median(i) == wall[i], "センサ %d: 跳ねた値に引きずられた（%d）", i, (int)ir_get_median(i));
	}

	/* 壁がなくなったら、IR_MEDIAN_COUNT 回で必ず入れ替わる */
	for (int n = 0; n < IR_MEDIAN_COUNT; n++) measure(none, 300);
	for (int i = 0; i < IR_COUNT; i++) CHECK(ir_get_median(i) == 0, "センサ %d: 古い値が残っている", i);

	/* しきい値の両側に揺れる値でも、中心が上なら「壁あり」 */
	for (int n = 0; n < IR_MEDIAN_COUNT; n++) {
		int noisy[IR_COUNT];
		for (int i = 0; i < IR_COUNT; i++) noisy[i] = 1600 + (n % 3 - 1) * 200;   /* 1400, 1600, 1800 */
		measure(noisy, 300);
	}
	for (int i = 0; i < IR_COUNT; i++) CHECK(ir_get_median(i) == 1600, "センサ %d: 揺れた値の中央値 %d", i, (int)ir_get_median(i));

	printf(failures ? "%d 件失敗\n" : "すべて OK\n", failures);
	return failures ? 1 : 0;
}
