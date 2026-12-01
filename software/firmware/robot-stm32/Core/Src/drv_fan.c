#include "drv_fan.h"

#include "tim.h"
#include "config.h"

#if FAN_POWER_PERCENT < 0 || FAN_POWER_PERCENT > 100
#error "FAN_POWER_PERCENT は 0〜100 にしてください"
#endif

static int on_state = 0;

void fan_init(void) {
	__HAL_TIM_SET_PRESCALER(&htim4, FAN_PWM_PRESCALER);
	__HAL_TIM_SET_AUTORELOAD(&htim4, FAN_PWM_PERIOD - 1);
	__HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_4, FAN_PWM_OFF);
	/* プリスケーラは次の更新から効くので、ここで更新して今すぐ効かせる */
	HAL_TIM_GenerateEvent(&htim4, TIM_EVENTSOURCE_UPDATE);
	HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_4);
	fan_set(0);
}

void fan_set(int on) {
	on_state = on ? 1 : 0;
	__HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_4, on_state ? FAN_PWM_ON : FAN_PWM_OFF);
}

int fan_is_on(void) {
	return on_state;
}
