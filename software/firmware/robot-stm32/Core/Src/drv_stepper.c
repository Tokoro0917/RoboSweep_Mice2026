#include "drv_stepper.h"

#include <math.h>
#include "main.h"
#include "tim.h"
#include "config.h"

typedef struct {
	TIM_HandleTypeDef *htim;
	uint32_t channel;
	GPIO_TypeDef *dir_port;
	uint16_t dir_pin;
	GPIO_PinState dir_forward;

	volatile int32_t steps;
	volatile int8_t running_dir;   /* 今の周期のパルスの向き（+1 / -1 / 0 = パルスなし） */
	volatile int8_t next_dir;      /* 次の周期に予約した向き */
	volatile int8_t pin_dir;       /* 方向ピンが今どちら向きか（+1 / -1） */
	volatile int8_t wanted_dir;    /* 切り替えたい向き */
} stepper_t;

/* パルスと向きのピンは、同じモータードライバにつながる 2 本を組にする（ピン名の L / R は実物と逆。config.h を参照） */
#define IC4_J2_WHEEL .htim = &htim3, .channel = TIM_CHANNEL_3, \
		.dir_port = MOTOR_CW_CCW_R_GPIO_Port, .dir_pin = MOTOR_CW_CCW_R_Pin   /* PC8 + PB14 */
#define IC3_J1_WHEEL .htim = &htim8, .channel = TIM_CHANNEL_4, \
		.dir_port = MOTOR_CW_CCW_L_GPIO_Port, .dir_pin = MOTOR_CW_CCW_L_Pin   /* PC9 + PB15 */

#if STEPPER_SWAP_WHEELS
#define LEFT_WHEEL  IC3_J1_WHEEL
#define RIGHT_WHEEL IC4_J2_WHEEL
#else
#define LEFT_WHEEL  IC4_J2_WHEEL
#define RIGHT_WHEEL IC3_J1_WHEEL
#endif

static stepper_t steppers[STEPPER_COUNT] = {
	[STEPPER_LEFT] = {
		LEFT_WHEEL,
		.dir_forward = STEPPER_LEFT_DIR_FORWARD_HIGH ? GPIO_PIN_SET : GPIO_PIN_RESET,
	},
	[STEPPER_RIGHT] = {
		RIGHT_WHEEL,
		.dir_forward = STEPPER_RIGHT_DIR_FORWARD_HIGH ? GPIO_PIN_SET : GPIO_PIN_RESET,
	},
};

static volatile int enabled = 0;
static float step_mm[STEPPER_COUNT];

static void write_dir_pin(stepper_t *s, int8_t dir) {
	GPIO_PinState back = (s->dir_forward == GPIO_PIN_SET) ? GPIO_PIN_RESET : GPIO_PIN_SET;
	HAL_GPIO_WritePin(s->dir_port, s->dir_pin, (dir > 0) ? s->dir_forward : back);
	s->pin_dir = dir;
}

static void stop_output(stepper_t *s) {
	__HAL_TIM_SET_COMPARE(s->htim, s->channel, 0);
	__HAL_TIM_SET_AUTORELOAD(s->htim, UINT16_MAX);
	s->next_dir = 0;
}

float stepper_step_mm(stepper_id_t id) {
	return step_mm[id];
}

void stepper_init(void) {
	float mm = (float)M_PI * TIRE_DIAMETER_MM * STEP_ANGLE_DEG / 360.0f;
	step_mm[STEPPER_LEFT] = mm * (1.0f + WHEEL_DIFF / 2.0f);
	step_mm[STEPPER_RIGHT] = mm * (1.0f - WHEEL_DIFF / 2.0f);

	for (int i = 0; i < STEPPER_COUNT; i++) {
		stepper_t *s = &steppers[i];
		s->htim->Instance->CR1 |= TIM_CR1_ARPE;   /* ARR を予約で書く */
		stop_output(s);
		write_dir_pin(s, +1);
		s->wanted_dir = +1;
		HAL_TIM_PWM_Start(s->htim, s->channel);   /* CCR は HAL の設定で予約になっている */
		HAL_TIM_Base_Start_IT(s->htim);
	}
	stepper_disable();
}

void stepper_enable(void) {
	if (enabled) {
		return;
	}
	HAL_GPIO_WritePin(MOTOR_ENABLE_GPIO_Port, MOTOR_ENABLE_Pin, GPIO_PIN_SET);
	/* リセットは最初の 1 回だけ。電流を切っている間（SLA7073 の Sleep1）も、ドライバは励磁の位置を覚えているので、
	 * リセットしなければ、入れ直したときに車輪が同じ位置へ戻る */
	static int was_reset = 0;
	if (!was_reset) {
		HAL_GPIO_WritePin(MD_RESET_GPIO_Port, MD_RESET_Pin, GPIO_PIN_SET);
	}
	HAL_Delay(3);   /* 電流の基準の電圧が落ち着くのを待つ */
	if (!was_reset) {
		HAL_GPIO_WritePin(MD_RESET_GPIO_Port, MD_RESET_Pin, GPIO_PIN_RESET);
		was_reset = 1;
	}
	enabled = 1;
}

void stepper_disable(void) {
	enabled = 0;
	for (int i = 0; i < STEPPER_COUNT; i++) {
		__disable_irq();
		stop_output(&steppers[i]);
		__enable_irq();
	}
	HAL_GPIO_WritePin(MOTOR_ENABLE_GPIO_Port, MOTOR_ENABLE_Pin, GPIO_PIN_RESET);
}

int stepper_is_enabled(void) {
	return enabled;
}

void stepper_set_speed(stepper_id_t id, float v) {
	stepper_t *s = &steppers[id];
	float speed = fabsf(v);
	int8_t dir = (v >= 0.0f) ? +1 : -1;

	__disable_irq();
	if (!enabled || speed < WHEEL_MIN_SPEED) {
		stop_output(s);
		__enable_irq();
		return;
	}

	float count = STEP_TIMER_HZ * step_mm[id] / speed;
	if (count > 65536.0f) {
		count = 65536.0f;
	}
	uint32_t arr = (uint32_t)(count + 0.5f) - 1U;

	__HAL_TIM_SET_AUTORELOAD(s->htim, arr);
	if (dir != s->pin_dir) {
		/* 向きを変える: 次の周期はパルスを出さず、その始まりで方向ピンを切り替える */
		s->wanted_dir = dir;
		__HAL_TIM_SET_COMPARE(s->htim, s->channel, 0);
		s->next_dir = 0;
	} else {
		__HAL_TIM_SET_COMPARE(s->htim, s->channel, arr / 2U);
		s->next_dir = dir;
	}

	/* 止まっていた（長い周期の途中）ときは、待たずにすぐ新しい周期を始める */
	if (s->running_dir == 0) {
		s->htim->Instance->EGR = TIM_EGR_UG;
	}
	__enable_irq();
}

int32_t stepper_get_steps(stepper_id_t id) {
	return steppers[id].steps;
}

void stepper_on_timer_update(const void *timer) {
	stepper_t *s = ((const void*)steppers[STEPPER_LEFT].htim->Instance == timer)
			? &steppers[STEPPER_LEFT] : &steppers[STEPPER_RIGHT];

	/* 終わった周期のパルスを数える */
	s->steps += s->running_dir;

	/* ここから始まる周期は、予約していた設定で動く */
	s->running_dir = s->next_dir;

	/* パルスを出さない周期の始まりなら、方向ピンを切り替えてよい */
	if (s->running_dir == 0 && s->wanted_dir != s->pin_dir) {
		write_dir_pin(s, s->wanted_dir);
	}
}
