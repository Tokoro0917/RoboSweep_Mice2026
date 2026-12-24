/*
 * app_explore.c
 *
 * 迷路の探索（使い方は app_explore.h）。
 *
 * ログ（USART2）
 *   区画ごと: maze,移った回数,x,y,向き(0=+x 1=+y 2=-x 3=-y),左,前,右,動き
 *   終わったとき・止めたとき: 覚えた地図
 */
#include "app_explore.h"

#include <stdio.h>
#include "config.h"
#include "drv_ir.h"
#include "drv_stepper.h"
#include "ctl_motion.h"
#include "ctl_wall.h"
#include "ctl_search.h"
#include "app_arm.h"

typedef enum {
	RUN_SETTLE,          /* 止まって揺れが収まるのを待つ → 壁を見て次を決める */
	RUN_TURN,            /* その場で回っている */
	RUN_PAUSE,           /* 回り終わって、進み出す前に少し待つ */
	RUN_STRAIGHT,        /* 1 区画進んでいる */
} run_step_t;

static app_explore_state_t state = EXPLORE_IDLE;
static run_step_t step;
static int forward_after_turn;
static uint32_t mark;   /* 今の状態に入った時刻 [ms] */

#if LOG_ENABLE
static const char *const cmd_names[] = {
	"forward", "left", "right", "back", "look_back", "done", "failed",
};
#endif

void app_explore_init(void) {
	state = EXPLORE_IDLE;
}

app_explore_state_t app_explore_state(void) {
	return state;
}

int app_explore_is_active(void) {
	return state == EXPLORE_COUNTDOWN || state == EXPLORE_RUNNING;
}

static int hand_detected(void) {
	return ir_get_median(IR_FRONT_LEFT) >= IR_HAND && ir_get_median(IR_FRONT_RIGHT) >= IR_HAND;
}

static void print_map(void) {
#if LOG_ENABLE
	/* +y を上にして描く。壁は - と |、まだ見ていない所は .、機体は向き（> ^ < v） */
	cell_t me = search_cell();
	for (int y = MAZE_SIZE - 1; y >= 0; y--) {
		for (int x = 0; x < MAZE_SIZE; x++) {
			cell_t c = { (int8_t)x, (int8_t)y };
			printf("+%s", !maze_known(c, DIR_N) ? " . " : maze_wall(c, DIR_N) ? "---" : "   ");
		}
		printf("+\r\n|");
		for (int x = 0; x < MAZE_SIZE; x++) {
			cell_t c = { (int8_t)x, (int8_t)y };
			char robot = (x == me.x && y == me.y) ? ">^<v"[search_heading()] : ' ';
			printf(" %c %c", robot, !maze_known(c, DIR_E) ? '.' : maze_wall(c, DIR_E) ? '|' : ' ');
		}
		printf("\r\n");
	}
	for (int x = 0; x < MAZE_SIZE; x++) {
		printf("+---");
	}
	printf("+\r\n");
#endif
}

void app_explore_abort(void) {
	if (state == EXPLORE_RUNNING) {
		motion_stop();
#if LOG_ENABLE
		printf("maze abort\r\n");
#endif
		print_map();
	}
	state = EXPLORE_IDLE;
}

static void go_straight(void) {
	motion_straight(CELL_MM, EXPLORE_SPEED, 0.0f, EXPLORE_ACCEL, EXPLORE_WALL_CONTROL);
	step = RUN_STRAIGHT;
}

static void turn(float angle, int then_forward) {
	motion_turn(angle, EXPLORE_TURN_SPEED, EXPLORE_TURN_ACCEL);
	forward_after_turn = then_forward;
	step = RUN_TURN;
}

static void finish(search_cmd_t cmd) {
	(void)cmd;   /* ログを出さないときは使わない */
	motion_stop();
	stepper_disable();
#if LOG_ENABLE
	printf("maze %s moves=%d\r\n", cmd == SEARCH_DONE ? "done" : "failed", search_moves());
#endif
	print_map();
	state = EXPLORE_IDLE;
}

/* 区画の中央で止まっているとき: 壁を見て、次の動きを始める */
static void decide(void) {
	int front = wall_front();
	int left = wall_left();
	int right = wall_right();
	search_cmd_t cmd = search_step(left, front, right);
#if LOG_ENABLE
	/* x, y, 向きは、この動きを終えたあとの値 */
	printf("maze,%d,%d,%d,%d,%d,%d,%d,%s\r\n", search_moves(), search_cell().x, search_cell().y,
			(int)search_heading(), left, front, right, cmd_names[cmd]);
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
		if (now - mark >= EXPLORE_SETTLE_MS) {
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
		if (now - mark >= EXPLORE_SETTLE_MS) {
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

void app_explore_update(uint32_t now, uint8_t buttons) {
	/* リモコンのボタンが押されたら、いつでもやめる */
	if (buttons != 0 && state != EXPLORE_IDLE) {
		app_explore_abort();
		return;
	}

	switch (state) {
	case EXPLORE_IDLE:
		if (buttons == 0 && motion_is_stopped() && !arm_is_busy() && hand_detected()) {
			state = EXPLORE_ARMED;
			mark = now;
		}
		break;

	case EXPLORE_ARMED:
		if (!hand_detected()) {
			state = EXPLORE_IDLE;           /* すぐ離した: 何もしない */
		} else if (now - mark >= EXPLORE_HAND_HOLD_MS) {
			state = EXPLORE_READY;
		}
		break;

	case EXPLORE_READY:
		if (!hand_detected()) {
			state = EXPLORE_COUNTDOWN;
			mark = now;
		}
		break;

	case EXPLORE_COUNTDOWN:
		if (now - mark >= EXPLORE_START_DELAY_MS) {
			search_start((cell_t){ AUTO_START_X, AUTO_START_Y }, (dir_t)AUTO_START_DIR);
			stepper_enable();
#if LOG_ENABLE
			printf("maze start x=%d y=%d dir=%d\r\n", AUTO_START_X, AUTO_START_Y, AUTO_START_DIR);
			printf("maze,moves,x,y,dir,left,front,right,cmd\r\n");
#endif
			state = EXPLORE_RUNNING;
			step = RUN_SETTLE;
			mark = now;
		}
		break;

	case EXPLORE_RUNNING:
		run(now);
		break;
	}
}
