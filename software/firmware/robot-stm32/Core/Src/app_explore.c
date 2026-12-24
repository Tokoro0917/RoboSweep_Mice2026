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
#include "drv_link.h"
#include "drv_stepper.h"
#include "ctl_motion.h"
#include "ctl_wall.h"
#include "ctl_search.h"
#include "app_arm.h"

typedef enum {
	RUN_LOOK,            /* スタートの区画で、1 方向ずつ回って前のセンサで壁を見る */
	RUN_SETTLE,          /* 止まって揺れが収まるのを待つ → 壁を見て次を決める */
	RUN_TURN,            /* その場で回っている */
	RUN_PAUSE,           /* 回り終わって、進み出す前に少し待つ */
	RUN_STRAIGHT,        /* 1 区画進んでいる */
} run_step_t;

static app_explore_state_t state = EXPLORE_IDLE;
static run_step_t step;
static int forward_after_turn;
static uint32_t mark;   /* 今の状態に入った時刻 [ms] */

/* 今いる区画の横の壁。区画の中央では柱が見えて間違えるので、入ってくる途中で読んでおく */
static int side_left, side_right;
static float straight_from;   /* 進み始めたときの motion_distance() */
static int side_read;         /* 1 = 今の 1 区画で、もう読んだ */

/* 境目で読んだ前の壁（1 / 0、読んでいなければ -1）。今は、中央で読んだ結果と比べるために記録するだけ */
static int far_front;

/* 走行の記録 */
typedef struct {
	int8_t x, y, dir, left, front, right, far;   /* 壁を見た区画と向き */
	int16_t side_l, side_r, far_l, far_r, mid_l, mid_r;   /* 途中で読んだ左右・前の左右、中央で読んだ前の左右 */
} record_t;
static record_t records[EXPLORE_RECORD_COUNT];
static int record_count;
static record_t reading;   /* 今の区画の分 */
static int finished;       /* 0 = 途中で止めた、1 = 失敗、2 = 終わった */
static int has_report;
static uint32_t report_at;

static int look_count;        /* スタートの区画で見た方向の数 */

/* リモコンの Back で始める。0 = いったん離すのを待つ、1 = 押すのを待つ、2 = 押した（離すと始まる） */
static int back_step;

#if LOG_ENABLE
static const char *const cmd_names[] = {
	"forward", "left", "right", "back", "look_back", "done", "failed",
};
#endif

void app_explore_init(void) {
	state = EXPLORE_IDLE;
	back_step = 0;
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
	back_step = 0;   /* 止めた Back を離したときに、また始まらないようにする */
}

/* 覚えた地図と、区画ごとの記録を出す */
static void report(void) {
#if LOG_ENABLE
	int differ = 0;
	printf("report moves=%d result=%s\r\n", search_moves(), finished == 2 ? "done" : finished == 1 ? "failed" : "abort");
	printf("rec,x,y,dir,left,front,right,far,side_l,side_r,far_l,far_r,mid_l,mid_r\r\n");
	for (int i = 0; i < record_count; i++) {
		const record_t *r = &records[i];
		differ += r->far >= 0 && r->far != r->front;
		printf("rec,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\r\n", r->x, r->y, r->dir, r->left, r->front, r->right,
				r->far, r->side_l, r->side_r, r->far_l, r->far_r, r->mid_l, r->mid_r);
	}
	printf("report end cells=%d far_differ=%d\r\n", record_count, differ);
#endif
	print_map();
}

static void go_straight(void) {
	motion_straight(CELL_MM, EXPLORE_SPEED, 0.0f, EXPLORE_ACCEL, EXPLORE_WALL_CONTROL);
	straight_from = motion_distance();
	side_read = 0;
	step = RUN_STRAIGHT;
}

static void turn(float angle, int then_forward) {
	motion_turn(angle, EXPLORE_TURN_SPEED, EXPLORE_TURN_ACCEL);
	forward_after_turn = then_forward;
	step = RUN_TURN;
}

static void finish(search_cmd_t cmd) {
	finished = cmd == SEARCH_DONE ? 2 : 1;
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
	int left = side_left;
	int right = side_right;
	reading.x = search_cell().x;
	reading.y = search_cell().y;
	reading.dir = (int8_t)search_heading();
	reading.left = (int8_t)left;
	reading.front = (int8_t)front;
	reading.right = (int8_t)right;
	reading.far = (int8_t)far_front;
	reading.mid_l = (int16_t)ir_get_median(IR_FRONT_LEFT);
	reading.mid_r = (int16_t)ir_get_median(IR_FRONT_RIGHT);
	if (record_count < EXPLORE_RECORD_COUNT) {
		records[record_count++] = reading;
	}
	far_front = -1;   /* 次に進むまでは、境目で読んだ値はない */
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
	case SEARCH_LOOK_BACK:
		side_left = right;   /* 後ろを向くと左右が入れ替わる */
		side_right = left;
		turn(180.0f, 0);
		break;
	default:               finish(cmd); break;
	}
}

/* スタートの区画: 左へ 90 度ずつ回りながら 4 方向を見て、元の向きに戻る */
static void look_around(uint32_t now) {
	if (motion_is_busy()) {
		mark = now;
		return;
	}
	if (now - mark < EXPLORE_SETTLE_MS) {
		return;
	}
	if (look_count == 4) {
		decide();
		return;
	}
	int wall = wall_front();
	switch (look_count) {
	case 0: break;   /* 前は、1 回転して戻ったあとに見る */
	case 1: side_left = wall; break;
	case 2: maze_set_wall(search_cell(), DIR_BACK(search_heading()), wall); break;
	default: side_right = wall; break;
	}
#if LOG_ENABLE
	printf("maze look %d %d\r\n", look_count, wall);
#endif
	look_count++;
	motion_turn(90.0f, EXPLORE_TURN_SPEED, EXPLORE_TURN_ACCEL);
	mark = now;
}

static void run(uint32_t now) {
	switch (step) {
	case RUN_LOOK:
		look_around(now);
		break;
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
		if (!side_read && motion_distance() - straight_from >= EXPLORE_SIDE_READ_MM) {
			side_left = wall_left();
			side_right = wall_right();
			far_front = wall_front_far();
			reading.side_l = (int16_t)ir_get_median(IR_LEFT);
			reading.side_r = (int16_t)ir_get_median(IR_RIGHT);
			reading.far_l = (int16_t)ir_get_median(IR_FRONT_LEFT);
			reading.far_r = (int16_t)ir_get_median(IR_FRONT_RIGHT);
			side_read = 1;
		}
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
		if (buttons == LINK_BTN_BACK) {
			back_step = back_step >= 1 ? 2 : 0;
			break;
		}
		if (buttons != 0) {
			back_step = 0;
			break;
		}
		if (!motion_is_stopped() || arm_is_busy()) {
			break;
		}
		if (back_step == 2) {
			back_step = 0;
			state = EXPLORE_COUNTDOWN;
			mark = now;
			break;
		}
		back_step = 1;
		if (has_report && now - report_at >= EXPLORE_REPORT_MS) {
			report_at = now;
			report();
		}
		if (hand_detected()) {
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
			step = RUN_LOOK;
			look_count = 0;
			record_count = 0;
			reading = (record_t){ 0 };
			far_front = -1;
			finished = 0;
			has_report = 1;
			mark = now;
		}
		break;

	case EXPLORE_RUNNING:
		run(now);
		break;
	}
}
