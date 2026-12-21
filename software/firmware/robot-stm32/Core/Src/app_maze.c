/*
 * app_maze.c
 *
 * 迷路の自律走行（使い方は app_maze.h）。
 *
 * ログ（USART2）
 *   区画ごと: maze,移った回数,x,y,向き(0=北 1=東 2=南 3=西),前,左,右,動き
 *   終わったとき: 地図（ctl_maze.h の maze_print）
 */
#include "app_maze.h"

#include <stdio.h>
#include "config.h"
#include "drv_ir.h"
#include "drv_stepper.h"
#include "ctl_motion.h"
#include "ctl_wall.h"
#include "ctl_maze.h"
#include "ctl_search.h"
#include "app_arm.h"

typedef enum {
	RUN_SETTLE,          /* 止まって揺れが収まるのを待つ → 壁を見て次を決める */
	RUN_TURN,            /* その場で回っている */
	RUN_PAUSE,           /* 回り終わって、進み出す前に少し待つ */
	RUN_STRAIGHT,        /* 1 区画進んでいる */
} run_step_t;

static app_maze_state_t state = APP_MAZE_IDLE;
static run_step_t step;
static int forward_after_turn;
static uint32_t mark;   /* 今の状態に入った時刻 [ms] */

static const char *const cmd_names[] = {
	"forward", "left", "right", "back", "look_back", "done", "failed",
};

void app_maze_init(void) {
	state = APP_MAZE_IDLE;
}

app_maze_state_t app_maze_state(void) {
	return state;
}

int app_maze_is_active(void) {
	return state == APP_MAZE_COUNTDOWN || state == APP_MAZE_RUNNING;
}

static int hand_detected(void) {
	return ir_get(IR_FRONT_LEFT) >= IR_HAND && ir_get(IR_FRONT_RIGHT) >= IR_HAND;
}

static void print_map(void) {
#if LOG_ENABLE
	maze_print(search_x(), search_y(), search_heading());
#endif
}

void app_maze_abort(void) {
	if (state == APP_MAZE_RUNNING) {
		motion_stop();
#if LOG_ENABLE
		printf("maze abort\r\n");
#endif
		print_map();
	}
	state = APP_MAZE_IDLE;
}

static void go_straight(void) {
	motion_straight(CELL_MM, MAZE_SPEED, 0.0f, MAZE_ACCEL, MAZE_WALL_CONTROL);
	step = RUN_STRAIGHT;
}

static void turn(float angle, int then_forward) {
	motion_turn(angle, MAZE_TURN_SPEED, MAZE_TURN_ACCEL);
	forward_after_turn = then_forward;
	step = RUN_TURN;
}

static void finish(search_cmd_t cmd) {
	motion_stop();
	stepper_disable();
#if LOG_ENABLE
	printf("maze %s moves=%d\r\n", cmd == SEARCH_DONE ? "done" : "failed", search_moves());
#endif
	print_map();
	state = APP_MAZE_IDLE;
}

/* 区画の中央で止まっているとき: 壁を見て、次の動きを始める */
static void decide(void) {
	int front = wall_front();
	int left = wall_left();
	int right = wall_right();
	search_cmd_t cmd = search_step(front, left, right);
#if LOG_ENABLE
	/* x, y, 向きは、この動きを終えたあとの値 */
	printf("maze,%d,%d,%d,%d,%d,%d,%d,%s\r\n", search_moves(), search_x(), search_y(),
			search_heading(), front, left, right, cmd_names[cmd]);
#endif
	switch (cmd) {
	case SEARCH_FORWARD:   go_straight(); break;
	case SEARCH_LEFT:      turn(90.0f, 1); break;
	case SEARCH_RIGHT:     turn(-90.0f, 1); break;
	case SEARCH_BACK:      turn(180.0f, 1); break;
	case SEARCH_LOOK_BACK: turn(180.0f, 0); break;
	default:               finish(cmd); break;
	}
}

static void run(uint32_t now) {
	switch (step) {
	case RUN_SETTLE:
		if (now - mark >= MAZE_SETTLE_MS) {
			decide();
		}
		break;
	case RUN_TURN:
		if (!motion_is_busy()) {
			step = forward_after_turn ? RUN_PAUSE : RUN_SETTLE;
			mark = now;
		}
		break;
	case RUN_PAUSE:
		if (now - mark >= MAZE_SETTLE_MS) {
			go_straight();
		}
		break;
	case RUN_STRAIGHT:
		if (!motion_is_busy()) {
			step = RUN_SETTLE;
			mark = now;
		}
		break;
	}
}

void app_maze_update(uint32_t now, uint8_t buttons) {
	/* リモコンのボタンが押されたら、いつでもやめる */
	if (buttons != 0 && state != APP_MAZE_IDLE) {
		app_maze_abort();
		return;
	}

	switch (state) {
	case APP_MAZE_IDLE:
		if (buttons == 0 && motion_is_stopped() && !arm_is_busy() && hand_detected()) {
			state = APP_MAZE_ARMED;
			mark = now;
		}
		break;

	case APP_MAZE_ARMED:
		if (!hand_detected()) {
			state = APP_MAZE_IDLE;           /* すぐ離した: 何もしない */
		} else if (now - mark >= MAZE_HAND_HOLD_MS) {
			state = APP_MAZE_READY;
		}
		break;

	case APP_MAZE_READY:
		if (!hand_detected()) {
			state = APP_MAZE_COUNTDOWN;
			mark = now;
		}
		break;

	case APP_MAZE_COUNTDOWN:
		if (now - mark >= MAZE_START_DELAY_MS) {
			search_start();
			stepper_enable();
#if LOG_ENABLE
			printf("maze start x=%d y=%d dir=%d\r\n", search_x(), search_y(), search_heading());
			printf("maze,moves,x,y,dir,front,left,right,cmd\r\n");
#endif
			state = APP_MAZE_RUNNING;
			step = RUN_SETTLE;
			mark = now;
		}
		break;

	case APP_MAZE_RUNNING:
		run(now);
		break;
	}
}
