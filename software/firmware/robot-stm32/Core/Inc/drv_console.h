/*
 * drv_console.h
 *
 * USB シリアル（USART2、ログと同じ線）から届く文字を受け取る。
 * 受信の割り込みを使い、届いた文字をためておく（ログを出している間に届いても落とさない）。
 */
#ifndef INC_DRV_CONSOLE_H_
#define INC_DRV_CONSOLE_H_

void drv_console_init(void);

/* ためた文字を 1 つ返す。なければ -1 */
int drv_console_getc(void);

/* USART2 の割り込みから呼ぶ */
void drv_console_irq(void);

#endif /* INC_DRV_CONSOLE_H_ */
