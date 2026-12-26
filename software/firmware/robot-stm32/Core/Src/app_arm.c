#include "app_arm.h"

#include <stddef.h>
#include "config.h"
#include "drv_time.h"
#include "drv_servo.h"
#include "drv_fan.h"

typedef enum {
	ACT_TORQUE_ON,   /* 両方のサーボのトルクを ON */
	ACT_MOVE,        /* サーボを動かす */
	ACT_WAIT,        /* 待つ */
	ACT_FAN,         /* ファン ON / OFF */
	ACT_END,
} action_t;

typedef struct {
	action_t action;
	int a;   /* MOVE: サーボ ID / WAIT: ms / FAN: 0 or 1 */
	int b;   /* MOVE: 角度 x10 */
	int c;   /* MOVE: 時間 x10ms */
} step_t;

/* 姿勢の角度（CAD の角度、config.h）を、サーボに送る角度にする */
#define LOWER(phi)  ARM_LOWER(phi)
#define UPPER(psi)  ARM_UPPER(psi)

static const step_t SEQ_CATCH[] = {
	{ ACT_TORQUE_ON, 0, 0, 0 },
	/* ボールの上で構える */
	{ ACT_MOVE, SERVO_ID_UPPER, UPPER(ARM_CATCH_PSI), ARM_CATCH_PRE_TIME },
	{ ACT_MOVE, SERVO_ID_LOWER, LOWER(ARM_CATCH_PRE_PHI), ARM_CATCH_PRE_TIME },
	{ ACT_WAIT, ARM_CATCH_PRE_WAIT_MS, 0, 0 },
	/* 腕を下ろしてかぶせる */
	{ ACT_MOVE, SERVO_ID_LOWER, LOWER(ARM_CATCH_PHI), ARM_CATCH_TIME },
	{ ACT_WAIT, ARM_CATCH_WAIT_MS, 0, 0 },
	{ ACT_FAN, 1, 0, 0 },
	{ ACT_WAIT, ARM_CATCH_SUCK_MS, 0, 0 },   /* 吸い付くまで待つ */
	{ ACT_END, 0, 0, 0 },
};

/* つかむ姿勢のまま、腕を少し上げ下げしてボールを吸い付きやすくする（ファン ON）。
 * つかむ姿勢より下へは下げない（床・ボールに当たらない範囲は CAD で確かめた、つかむ姿勢まで） */
#define WIGGLE_UP    { ACT_MOVE, SERVO_ID_LOWER, LOWER(ARM_CATCH_PHI + ARM_WIGGLE_PHI), ARM_WIGGLE_TIME }, \
                     { ACT_WAIT, ARM_WIGGLE_WAIT_MS, 0, 0 }
#define WIGGLE_DOWN  { ACT_MOVE, SERVO_ID_LOWER, LOWER(ARM_CATCH_PHI), ARM_WIGGLE_TIME }, \
                     { ACT_WAIT, ARM_WIGGLE_WAIT_MS, 0, 0 }
static const step_t SEQ_WIGGLE[] = {
	{ ACT_TORQUE_ON, 0, 0, 0 },
	{ ACT_FAN, 1, 0, 0 },
	{ ACT_MOVE, SERVO_ID_UPPER, UPPER(ARM_CATCH_PSI), ARM_WIGGLE_TIME },
	WIGGLE_UP, WIGGLE_DOWN,
	WIGGLE_UP, WIGGLE_DOWN,
	WIGGLE_UP, WIGGLE_DOWN,
	/* 最後は少し持ち上げた状態で止める */
	{ ACT_MOVE, SERVO_ID_LOWER, LOWER(ARM_CATCH_PHI + ARM_WIGGLE_END_PHI), ARM_WIGGLE_TIME },
	{ ACT_WAIT, ARM_CATCH_SUCK_MS, 0, 0 },   /* 吸い付くまで待つ */
	{ ACT_END, 0, 0, 0 },
};

/* ホームへ戻る手順（SEQ_HOME と、投げてからホームへ戻る SEQ_THROW_HOME で使う） */
#define HOME_STEPS \
	{ ACT_TORQUE_ON, 0, 0, 0 }, \
	/* 先に腕だけを動かす（吸着ユニットを回すのは、腕が上がってから） */ \
	{ ACT_MOVE, SERVO_ID_LOWER, LOWER(ARM_HOME_PHI), ARM_HOME_TIME }, \
	{ ACT_WAIT, ARM_HOME_FIRST_WAIT_MS, 0, 0 }, \
	{ ACT_MOVE, SERVO_ID_UPPER, UPPER(ARM_HOME_PSI), ARM_HOME_TIME }, \
	{ ACT_FAN, 0, 0, 0 }, \
	{ ACT_WAIT, ARM_HOME_WAIT_MS, 0, 0 }

/* 投げる手順 */
#define THROW_STEPS \
	{ ACT_TORQUE_ON, 0, 0, 0 }, \
	{ ACT_MOVE, SERVO_ID_UPPER, UPPER(ARM_THROW_READY_PSI), ARM_THROW_READY_TIME }, \
	{ ACT_MOVE, SERVO_ID_LOWER, LOWER(ARM_THROW_READY_PHI), ARM_THROW_READY_TIME }, \
	{ ACT_WAIT, ARM_THROW_READY_WAIT_MS, 0, 0 }, \
	{ ACT_MOVE, SERVO_ID_UPPER, UPPER(ARM_THROW_PSI), ARM_THROW_TIME }, \
	{ ACT_WAIT, ARM_THROW_UPPER_WAIT_MS, 0, 0 }, \
	{ ACT_MOVE, SERVO_ID_LOWER, LOWER(ARM_THROW_PHI), ARM_THROW_TIME }, \
	/* 根元を振っている途中でファンを切って、ボールを離す */ \
	{ ACT_WAIT, ARM_THROW_FAN_OFF_MS, 0, 0 }, \
	{ ACT_FAN, 0, 0, 0 }, \
	{ ACT_WAIT, ARM_THROW_END_WAIT_MS - ARM_THROW_FAN_OFF_MS, 0, 0 }

static const step_t SEQ_HOME[] = {
	HOME_STEPS,
	{ ACT_END, 0, 0, 0 },
};

static const step_t SEQ_THROW[] = {
	THROW_STEPS,
	{ ACT_END, 0, 0, 0 },
};

/* 投げてからホームへ戻る（リモコンの L） */
static const step_t SEQ_THROW_HOME[] = {
	THROW_STEPS,
	HOME_STEPS,
	{ ACT_END, 0, 0, 0 },
};

#if ARM_THROW_FAN_OFF_MS < 0 || ARM_THROW_FAN_OFF_MS > ARM_THROW_END_WAIT_MS
#error "ARM_THROW_FAN_OFF_MS は 0〜ARM_THROW_END_WAIT_MS にしてください"
#endif

/* 持ち上げて運ぶ姿勢にする。ファンは ON のまま（自律走行用） */
static const step_t SEQ_CARRY[] = {
	{ ACT_TORQUE_ON, 0, 0, 0 },
	{ ACT_MOVE, SERVO_ID_UPPER, UPPER(ARM_CARRY_PSI), ARM_THROW_READY_TIME },
	{ ACT_MOVE, SERVO_ID_LOWER, LOWER(ARM_CARRY_PHI), ARM_THROW_READY_TIME },
	{ ACT_WAIT, ARM_THROW_READY_WAIT_MS, 0, 0 },
	{ ACT_END, 0, 0, 0 },
};

/* ボールを持ったまま見る: 見回す姿勢にする。ファンはそのまま（つかめたかをカメラで確かめる） */
static const step_t SEQ_LOOK[] = {
	{ ACT_TORQUE_ON, 0, 0, 0 },
	{ ACT_MOVE, SERVO_ID_LOWER, LOWER(ARM_SCAN_PHI), ARM_SCAN_TIME },
	{ ACT_MOVE, SERVO_ID_UPPER, UPPER(ARM_SCAN_PSI), ARM_SCAN_TIME },
	{ ACT_WAIT, ARM_SCAN_WAIT_MS, 0, 0 },
	{ ACT_END, 0, 0, 0 },
};

/* 見回す: ファンを止め、腕を上げて吸着ユニットを後ろへ倒す（腕がカメラの前をふさがない） */
static const step_t SEQ_SCAN[] = {
	{ ACT_TORQUE_ON, 0, 0, 0 },
	{ ACT_FAN, 0, 0, 0 },
	{ ACT_MOVE, SERVO_ID_UPPER, UPPER(ARM_SCAN_PSI), ARM_SCAN_TIME },
	{ ACT_MOVE, SERVO_ID_LOWER, LOWER(ARM_SCAN_PHI), ARM_SCAN_TIME },
	{ ACT_WAIT, ARM_SCAN_WAIT_MS, 0, 0 },
	{ ACT_END, 0, 0, 0 },
};

/* サーボが動ける範囲に収める（ZERO の合わせ方がまちがっていても、範囲の外へは送らない） */
static int16_t clamp_angle(int v) {
	if (v > ARM_SERVO_LIMIT) {
		return ARM_SERVO_LIMIT;
	}
	if (v < -ARM_SERVO_LIMIT) {
		return -ARM_SERVO_LIMIT;
	}
	return (int16_t)v;
}

/* 決まった動作の角度のうち、サーボが動ける範囲の外にあるものの数（起動のときに確かめる） */
int arm_out_of_range(void) {
	const step_t *all[] = { SEQ_CATCH, SEQ_HOME, SEQ_THROW, SEQ_CARRY, SEQ_SCAN, SEQ_LOOK, SEQ_WIGGLE, SEQ_THROW_HOME };
	int n = 0;
	for (unsigned i = 0; i < sizeof(all) / sizeof(all[0]); i++) {
		for (const step_t *s = all[i]; s->action != ACT_END; s++) {
			if (s->action == ACT_MOVE && (s->b > ARM_SERVO_LIMIT || s->b < -ARM_SERVO_LIMIT)) {
				n++;
			}
		}
	}
	return n;
}

static const step_t *seq = NULL;
static int step_index = 0;
static uint32_t wait_until = 0;
static int waiting = 0;

void arm_init(void) {
	fan_init();
	seq = NULL;
}

static int at_catch = 0;   /* 最後に終わった動作が、つかむ・上げ下げ（腕がつかむ姿勢にある） */

static int start(const step_t *s) {
	if (seq != NULL) {
		return 0;
	}
	seq = s;
	step_index = 0;
	waiting = 0;
	at_catch = 0;
	return 1;
}

int arm_catch(void) { return start(SEQ_CATCH); }
int arm_home(void)  { return start(SEQ_HOME); }
int arm_throw(void) { return start(SEQ_THROW); }
int arm_throw_home(void) { return start(SEQ_THROW_HOME); }
int arm_look(void) { return start(SEQ_LOOK); }
int arm_carry(void) { return start(SEQ_CARRY); }
int arm_scan(void) { return start(SEQ_SCAN); }

int arm_wiggle(void) {
	/* つかむ姿勢でないときは動かさない（構えを通らずに下ろすと、吸着ユニットの縁がボールを横から押す） */
	if (!at_catch) {
		return 0;
	}
	return start(SEQ_WIGGLE);
}

int arm_is_busy(void) {
	return seq != NULL;
}

void arm_update(void) {
	while (seq != NULL) {
		const step_t *s = &seq[step_index];

		if (waiting) {
			if ((int32_t)(time_ms() - wait_until) < 0) {
				return;   /* まだ待つ */
			}
			waiting = 0;
			step_index++;
			continue;
		}

		switch (s->action) {
		case ACT_TORQUE_ON:
			servo_torque(SERVO_ID_LOWER, 1);
			servo_torque(SERVO_ID_UPPER, 1);
			break;
		case ACT_MOVE:
			servo_move((uint8_t)s->a, clamp_angle(s->b), (uint16_t)s->c);
			break;
		case ACT_WAIT:
			wait_until = time_ms() + (uint32_t)s->a;
			waiting = 1;
			return;
		case ACT_FAN:
			fan_set(s->a);
			break;
		case ACT_END:
			at_catch = (seq == SEQ_CATCH || seq == SEQ_WIGGLE);
			seq = NULL;
			return;
		}
		step_index++;
	}
}
