/* drv_switch.h  下基板の左後ろの角にあるスイッチ（S5 = PB12、S6 = PA12。押すと GND） */
#ifndef INC_DRV_SWITCH_H_
#define INC_DRV_SWITCH_H_

#include <stdint.h>

void switch_init(void);

#define SWITCH_S5 1
#define SWITCH_S6 2

/* 押しているスイッチ（SWITCH_S5 / SWITCH_S6 の足し算。20ms 続いた値だけを使う）。main ループから毎回呼ぶ */
int switch_pressed(uint32_t now);

#endif /* INC_DRV_SWITCH_H_ */
