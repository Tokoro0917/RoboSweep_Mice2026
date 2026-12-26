/*
 * app.c
 *
 * リモコン操作（受信用 ESP32 の robot-receiver.ino と組み合わせて使う）
 *   X / B   : 押している間、前進 / 後退（前進は横の壁で補正）
 *   Y / A   : 押している間、左 / 右にその場で回る
 *   F       : アームを下ろしてつかむ（ファン ON）
 *   R       : ホームポジション（ファン OFF）
 *   L       : 投げる
 *   Back    : ファン ON / OFF
 * リモコンの信号が LINK_TIMEOUT_MS 途切れたら止まる。
 *
 * 迷路の探索（app_explore.h。リモコンのモードで、config.h の EXPLORE_ENABLE が 1 のときだけ）
 *   前のセンサ 2 つに手をかざし、LED_1 がとても速く点滅したら離すと、1 秒後に走り出す。
 *   走っている間にリモコンのボタンを押すと止まる。
 *
 * config.h の ROBOT_MODE を ROBOT_MODE_AUTO にすると、リモコンの代わりに自律で動く（app_auto.c）。
 *
 * LED
 *   LED_1  : 動作中は 1 秒ごとに点滅。電池が少ないと速く点滅
 *            （探索: 手を離せば走り出すときは とても速く点滅、走り出す直前と走行中は点灯）
 *   LED_2  : リモコンの信号が届いている間は点灯
 *            （自律のとき: ゲート待ちは点灯、走行中は消灯、終わったら速く点滅、行き詰まったらゆっくり点滅）
 *   LED_T1 : モーターを励磁している間は点灯
 *
 * ログ（USART2、115200bps、LOG_INTERVAL_MS ごと）
 *   ms,電池[mV],前右,右,左,前左,x[mm],y[mm],角度[0.1deg],速さ[mm/s],回転[deg/s],ボタン,
 *   ボール（0 = 見えない / 1 = 見えた / 2 = 端で切れている / - = カメラから届いていない）,向き[deg],距離[cm]
 *   （CubeIDE の初期設定では printf で小数を出せないので、すべて整数で出す）
 */

#include "app.h"

#include <stdio.h>
#include "main.h"
#include "tim.h"
#include "config.h"
#include "drv_time.h"
#include "drv_stepper.h"
#include "drv_ir.h"
#include "drv_fan.h"
#include "drv_link.h"
#include "drv_led.h"
#include "ctl_motion.h"
#include "app_arm.h"
#include "app_auto.h"
#include "app_explore.h"
#include "app_console.h"

static uint32_t battery_low_ms = 0;
static int battery_low = 0;

void app_init(void) {
	time_init();
	ir_init();
	stepper_init();
	motion_init();
	arm_init();
	link_init();
	console_init();   /* USB シリアルからのコマンド（アームの角度を合わせる） */
#if ROBOT_MODE == ROBOT_MODE_AUTO
	auto_init();
#elif EXPLORE_ENABLE
	app_explore_init();
#endif
#if LOG_ENABLE
	printf("\r\nMySWEEP1 start (%s)\r\n", AUTO_PRACTICE ? "catch practice" : ROBOT_MODE == ROBOT_MODE_AUTO ? "auto" : EXPLORE_ENABLE ? "remote + explore" : "remote");
	printf("robot settings: %s\r\n", ROBOT_BODY == ROBOT_BODY_AUTO ? "robot_auto.h" : "robot_remote.h");
	if (arm_out_of_range() > 0) {
		printf("WARN: arm angles out of servo range (%d). Check ARM_LOWER_ZERO / ARM_UPPER_ZERO in robot_*.h\r\n", arm_out_of_range());
	}
	printf("ms,batt_mv,ir_fr,ir_r,ir_l,ir_fl,x_mm,y_mm,theta_x10,v,w,btn,ball,ball_deg,ball_cm\r\n");
#endif
	/* 1ms ごとの制御割り込み（TIM6 → app_control_tick）を動かし始める。
	 * これがないと壁センサも走行の制御も動かない。準備がすべて終わってから最後に呼ぶ */
	HAL_TIM_Base_Start_IT(&htim6);
}

void app_control_tick(void) {
	ir_tick();
	motion_tick();
}

/* ------------------------------------------------------------------ */
/* リモコン                                                             */
/* ------------------------------------------------------------------ */
#if ROBOT_MODE != ROBOT_MODE_AUTO
static uint8_t prev_buttons = 0;

static int is_drive(uint8_t b) {
	return b == LINK_BTN_UP || b == LINK_BTN_DOWN || b == LINK_BTN_LEFT || b == LINK_BTN_RIGHT;
}

static void remote_control(uint8_t b) {
	switch (b) {
	case LINK_BTN_UP:
		motion_drive(REMOTE_SPEED, REMOTE_ACCEL, 0, REMOTE_TURN_ACCEL, REMOTE_WALL_CONTROL);
		break;
	case LINK_BTN_DOWN:
		motion_drive(-REMOTE_SPEED, REMOTE_ACCEL, 0, REMOTE_TURN_ACCEL, 0);
		break;
	case LINK_BTN_LEFT:
		motion_drive(0, REMOTE_ACCEL, REMOTE_TURN_SPEED, REMOTE_TURN_ACCEL, 0);
		break;
	case LINK_BTN_RIGHT:
		motion_drive(0, REMOTE_ACCEL, -REMOTE_TURN_SPEED, REMOTE_TURN_ACCEL, 0);
		break;
	default:
		motion_drive(0, REMOTE_ACCEL, 0, REMOTE_TURN_ACCEL, 0);
		break;
	}

	/* アームとファンは押した瞬間だけ */
	if (b != prev_buttons) {
		switch (b) {
		case LINK_BTN_F:    arm_catch(); break;
		case LINK_BTN_R:    arm_home(); break;
		case LINK_BTN_L:    arm_throw(); break;
		case LINK_BTN_BACK: arm_wiggle(); break;   /* つかむ姿勢のとき、腕を上げ下げして吸い付きやすくする */
		default: break;
		}
	}
	prev_buttons = b;

	/* 走行のボタンを離して止まったら、励磁を切る。
	 * 最後に走行のボタンを離してから REMOTE_IDLE_LOCK_MS 経ったら、REMOTE_LOCK_MS だけ励磁をかけて、
	 * 勢いで転がっている車輪を止める */
	static uint32_t last_drive_ms = 0;
	static uint32_t lock_until = 0;
	static int lock_done = 1;
	uint32_t now = time_ms();
	if (is_drive(b)) {
		last_drive_ms = now;
		lock_done = 0;
	} else if (motion_is_stopped()) {
		if (!lock_done && now - last_drive_ms >= REMOTE_IDLE_LOCK_MS) {
			lock_done = 1;
			lock_until = now + REMOTE_LOCK_MS;
			stepper_enable();
		}
		if (stepper_is_enabled() && (int32_t)(now - lock_until) >= 0) {
			stepper_disable();
		}
	}
}
#endif

/* ------------------------------------------------------------------ */
/* 状態の表示                                                           */
/* ------------------------------------------------------------------ */
static void update_battery(uint32_t now) {
	static uint32_t last = 0;
	static float filtered = 0.0f;
	uint32_t dt = now - last;
	last = now;
	float v = battery_voltage();
	if (v <= 1.0f) {   /* 電池がつながっていない（USB だけ）ときは知らせない */
		filtered = 0.0f;
		battery_low_ms = 0;
		return;
	}
	if (filtered <= 1.0f) {
		filtered = v;
	} else {
		filtered += (v - filtered) * ((float)dt / (BATTERY_FILTER_MS + (float)dt));
	}
	if (filtered <= BATTERY_LOW_V) {
		battery_low_ms += dt;
	} else {
		battery_low_ms = 0;
	}
	if (battery_low_ms >= 1000) {
		battery_low = 1;   /* 止まると電圧が戻るので、一度知らせたら点滅を続ける */
	}
}

static void update_leds(uint32_t now) {
	if (battery_low) {   /* 電池が少ない: LED を全部いっしょに点滅させる */
		int on = (now % 200) < 100;
		led_set(LED_1, on);
		led_set(LED_2, on);
		led_set(LED_T1, on);
		return;
	}
	led_set(LED_1, (now % 1000) < 500);
#if ROBOT_MODE == ROBOT_MODE_AUTO
	switch (auto_status()) {
	case AUTO_WAIT_GATE: led_set(LED_2, 1); break;
	case AUTO_RUNNING:   led_set(LED_2, 0); break;
	case AUTO_DONE:      led_set(LED_2, (now % 200) < 100); break;
	case AUTO_STUCK:     led_set(LED_2, (now % 1000) < 500); break;
	}
#else
	led_set(LED_2, link_is_alive());
#if EXPLORE_ENABLE
	if (app_explore_state() == EXPLORE_READY) {
		led_set(LED_1, (now % 100) < 50);
	} else if (app_explore_is_active()) {
		led_set(LED_1, 1);
	}
#endif
#endif
	led_set(LED_T1, stepper_is_enabled());
}

static void log_status(uint32_t now) {
#if LOG_ENABLE
	static uint32_t last = 0;
	if (now - last < LOG_INTERVAL_MS || !console_log_enabled()) {
		return;
	}
	last = now;
	pose_t p = motion_pose();
	link_ball_t b;
	int have_ball = link_ball(&b);
	printf("%lu,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%02X,",
			(unsigned long)now, (long)(battery_voltage() * 1000.0f),
			(long)ir_get(IR_FRONT_RIGHT), (long)ir_get(IR_RIGHT),
			(long)ir_get(IR_LEFT), (long)ir_get(IR_FRONT_LEFT),
			(long)p.x, (long)p.y, (long)(p.theta * 10.0f),
			(long)motion_speed(), (long)motion_turn_speed(),
			link_buttons());
	if (have_ball) {
		printf("%u,%d,%u\r\n", b.found, b.deg, b.cm);
	} else {
		printf("-,,\r\n");
	}
#else
	(void)now;
#endif
}

void app_loop(void) {
	uint32_t now = time_ms();

#if ROBOT_MODE == ROBOT_MODE_AUTO
#if AUTO_PRACTICE
	auto_practice_update(now, link_buttons());
#endif
	auto_loop();
#else
#if EXPLORE_ENABLE
	uint8_t buttons = link_buttons();
	int was_active = app_explore_is_active();
	app_explore_update(now, buttons);
	if (was_active && !app_explore_is_active()) {
		prev_buttons = buttons;   /* 探索を止めたボタンで、アームなどが動かないようにする */
	}
	if (!app_explore_is_active()) {
		remote_control(buttons & (uint8_t)~LINK_BTN_BACK);   /* Back は探索のスタートに使う */
	}
#else
	remote_control(link_buttons());
#endif
#endif
	arm_update();

	update_battery(now);
	update_leds(now);
	console_update();
	log_status(now);
}
