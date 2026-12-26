/*
 * app_explore.c / ctl_search.c を PC 上で動かすテスト（地図は本物の maze.c）。
 *   make -C test     （software/firmware/robot-stm32 で実行）
 *
 * でたらめな点対称の迷路の中で、にせの壁の判定と走行をつなぎ、次を確かめる。
 *   - 手をかざして離すまでは動かず、ボタンで止まる
 *   - 壁を通り抜けず、相手陣地にも入らない
 *   - 自分の陣地の壁をすべて正しく覚えて、スタートに戻って終わる
 */
#include <stdio.h>
#include <math.h>
#include "config.h"
#include "app_arm.h"
#include "app_explore.h"
#include "ctl_motion.h"
#include "ctl_search.h"
#include "ctl_wall.h"
#include "drv_ir.h"
#include "drv_link.h"
#include "drv_stepper.h"
#include "sim_maze.h"

#define TRIALS 300

static int failures = 0;
#define CHECK(ok, ...) do { if (!(ok)) { printf("NG: " __VA_ARGS__); printf("\n"); failures++; } } while (0)

/* ---- にせの機体: 走行の指令を受けたら、すぐ区画を移る。busy は 3 回だけ 1 を返す ---- */
static int rx, ry, rd;
static int busy, commands, bumped, enabled, hand;

static int see(int d) { return twall(rx, ry, d & 3); }
int wall_front(void) { return see(rd); }
/* 横の壁は、走っている途中でだけ正しく読める。止まって読んだら、柱を壁と間違えたことにする */
static int side_read_stopped;
static int side(int d) { if (busy == 0) { side_read_stopped++; return 1; } return see(d); }
int wall_left(void) { return side(rd + 1); }
int wall_right(void) { return side(rd + 3); }
static float dist_mm;
int wall_front_far(void) { if (busy == 0) side_read_stopped++; return see(rd); }
float motion_distance(void) { return dist_mm; }
static int going;
int32_t ir_get_median(int i) { (void)i; return hand ? IR_HAND : 0; }
int arm_is_busy(void) { return 0; }
void stepper_enable(void) { enabled = 1; }
void stepper_disable(void) { enabled = 0; }
int motion_is_busy(void) { if (busy > 0 && going) dist_mm += CELL_MM / 3; return busy > 0 ? busy-- : 0; }
int motion_is_stopped(void) { return busy == 0; }
void motion_stop(void) { busy = 0; }
void motion_turn(float angle, float v, float a) {
	(void)v; (void)a;
	going = 0;
	rd = (rd + (int)lroundf(angle / 90.0f) + 4) & 3;
	busy = 3;
	commands++;
}
void motion_straight(float distance, float v, float ve, float a, int wall) {
	(void)v; (void)ve; (void)a; (void)wall;
	if (distance != CELL_MM || !enabled || see(rd)) {
		bumped++;
		return;
	}
	rx += DX[rd];
	ry += DY[rd];
	going = 1;
	busy = 3;
	commands++;
}

static uint32_t now;
static void run_ms(int ms, uint8_t buttons) {
	for (int i = 0; i < ms; i += 10) {
		now += 10;
		app_explore_update(now, buttons);
	}
}

static void place(void) {
	rx = AUTO_START_X;
	ry = AUTO_START_Y;
	rd = AUTO_START_DIR;
	busy = commands = bumped = enabled = hand = 0;
	app_explore_init();
}

static void wave_hand(void) {
	hand = 1;
	run_ms(EXPLORE_HAND_HOLD_MS + 100, 0);
	hand = 0;
	run_ms(20, 0);
}

static void test_start_and_stop(void) {
	make_maze(1, 5);
	place();
	run_ms(3000, 0);
	CHECK(app_explore_state() == EXPLORE_IDLE && commands == 0, "手をかざす前に動いた");
	hand = 1;
	run_ms(EXPLORE_HAND_HOLD_MS / 2, 0);
	hand = 0;
	run_ms(3000, 0);
	CHECK(app_explore_state() == EXPLORE_IDLE && commands == 0, "すぐ手を離したのに動いた");
	hand = 1;
	run_ms(EXPLORE_HAND_HOLD_MS + 3000, 0);
	CHECK(app_explore_state() == EXPLORE_READY && commands == 0, "手をかざしている間に動いた");
	run_ms(10, 1);
	CHECK(app_explore_state() == EXPLORE_IDLE, "準備中にボタンで止まらない");
	hand = 0;
	run_ms(50, 0);
	wave_hand();
	CHECK(app_explore_state() == EXPLORE_COUNTDOWN && commands == 0, "手を離してすぐ動いた");
	run_ms(EXPLORE_START_DELAY_MS + 1000, 0);
	CHECK(app_explore_state() == EXPLORE_RUNNING && commands > 0, "走り出さない");
	run_ms(10, 1);
	int n = commands;
	run_ms(3000, 0);
	CHECK(app_explore_state() == EXPLORE_IDLE && commands == n, "走行中にボタンで止まらない");

	/* Back を押して離すと始まる。走っているときに Back で止めて離しても、また始まらない */
	place();
	run_ms(50, 0);
	run_ms(200, LINK_BTN_BACK);
	CHECK(app_explore_state() == EXPLORE_IDLE && commands == 0, "Back を離す前に動いた");
	run_ms(EXPLORE_START_DELAY_MS + 1000, 0);
	CHECK(app_explore_state() == EXPLORE_RUNNING && commands > 0, "Back で走り出さない");
	run_ms(200, LINK_BTN_BACK);
	n = commands;
	run_ms(3000, 0);
	CHECK(app_explore_state() == EXPLORE_IDLE && commands == n, "Back で止めたあと、また動いた");
}

int main(void) {
	int total = 0, most = 0;
	test_start_and_stop();
	for (int t = 0; t < TRIALS; t++) {
		make_maze(1000 + t, 5);
		place();
		wave_hand();
		int outside = 0;
		for (int i = 0; i < 200000 && app_explore_state() != EXPLORE_IDLE; i++) {
			run_ms(10, 0);
			outside += !ours[rx][ry];
		}
		CHECK(app_explore_state() == EXPLORE_IDLE && !enabled, "迷路 %d: 終わらない", t);
		CHECK(side_read_stopped == 0, "迷路 %d: 止まって横の壁を読んだ", t);
		CHECK(bumped == 0, "迷路 %d: 壁にぶつかった", t);
		CHECK(outside == 0, "迷路 %d: 相手陣地に入った", t);
		CHECK(rx == AUTO_START_X && ry == AUTO_START_Y, "迷路 %d: スタートに戻っていない", t);
		CHECK(search_step(0, 0, 0) == SEARCH_DONE, "迷路 %d: 探索が失敗で終わった", t);
		int wrong = 0;
		for (int x = 0; x < MAZE_SIZE; x++)
			for (int y = 0; y < MAZE_SIZE; y++)
				for (int d = 0; d < 4; d++) {
					cell_t c = { (int8_t)x, (int8_t)y };
					wrong += ours[x][y] && (!maze_known(c, (dir_t)d) || maze_wall(c, (dir_t)d) != twall(x, y, d));
				}
		CHECK(wrong == 0, "迷路 %d: 地図の間違い %d か所", t, wrong);
		total += search_moves();
		if (search_moves() > most) most = search_moves();
	}
	printf("探索: 迷路 %d 個、区画を移った回数 平均 %d・最大 %d\n", TRIALS, total / TRIALS, most);
	printf(failures ? "%d 件失敗\n" : "すべて OK\n", failures);
	return failures ? 1 : 0;
}
