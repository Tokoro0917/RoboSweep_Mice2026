/*
 * drv_console.c
 *
 * USART2 の受信（説明は drv_console.h）。
 *
 * MySWEEP1.ioc では USART2 の割り込みを使っていないので、ここで受信の割り込みだけを入れ、
 * 割り込みの関数（USART2_IRQHandler）もここに置く。
 * ※ CubeMX で USART2 の割り込みを有効にすると stm32f4xx_it.c にも同じ関数ができて、
 *   ビルドで重なる。そのときはこのファイルの USART2_IRQHandler を消し、
 *   stm32f4xx_it.c の USER CODE の中から drv_console_irq() を呼ぶ。
 * 送信（printf）は今まで通り HAL_UART_Transmit（割り込みなし）。
 */
#include "drv_console.h"

#include "usart.h"

#define BUF_SIZE 128   /* 2 のべき乗 */

static volatile uint8_t buf[BUF_SIZE];
static volatile uint16_t head = 0;   /* 割り込みが書く */
static volatile uint16_t tail = 0;   /* main ループが読む */

void drv_console_init(void) {
	head = tail = 0;
	__HAL_UART_ENABLE_IT(&huart2, UART_IT_RXNE);
	HAL_NVIC_SetPriority(USART2_IRQn, 2, 0);
	HAL_NVIC_EnableIRQ(USART2_IRQn);
}

int drv_console_getc(void) {
	if (tail == head) {
		return -1;
	}
	uint8_t c = buf[tail];
	tail = (uint16_t)((tail + 1) & (BUF_SIZE - 1));
	return c;
}

void drv_console_irq(void) {
	uint32_t sr = USART2->SR;
	if (sr & (USART_SR_RXNE | USART_SR_ORE)) {
		uint8_t c = (uint8_t)(USART2->DR & 0xFF);   /* SR → DR の順に読むと ORE も消える */
		uint16_t next = (uint16_t)((head + 1) & (BUF_SIZE - 1));
		if ((sr & USART_SR_RXNE) && next != tail) {
			buf[head] = c;
			head = next;
		}
	}
}

void USART2_IRQHandler(void) {
	drv_console_irq();
}
