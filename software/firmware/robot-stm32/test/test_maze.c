/*
 * ctl_maze.c / ctl_search.c を PC 上で動かすテスト。
 * 本物の迷路（乱数で作る）の中を、壁センサの値だけを渡して探索させ、
 *   - 壁にぶつからない
 *   - 行ける区画の壁をすべて正しく覚える
 *   - スタートに戻って終わる
 * を確かめる。
 *   make -C test     （software/firmware/robot-stm32 で実行）
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "config.h"
#include "ctl_maze.h"
#include "ctl_search.h"

static int failures = 0;

static void check(const char *name, int ok) {
	if (!ok) {
		printf("NG: %s\n", name);
		failures++;
	}
}

/* ------------------------------------------------------------------ */
/* 本物の迷路                                                            */
/* ------------------------------------------------------------------ */
static uint8_t truth[MAZE_SIZE_X][MAZE_SIZE_Y];   /* ビット = 向き、1 = 壁あり */

static int in_maze(int x, int y) {
	return x >= 0 && x < MAZE_SIZE_X && y >= 0 && y < MAZE_SIZE_Y;
}

static int truth_wall(int x, int y, int d) {
	if (!in_maze(x, y)) {
		return 1;
	}
	return (truth[x][y] >> d) & 1;
}

static void truth_set(int x, int y, int d, int on) {
	int nx = x + maze_dx(d), ny = y + maze_dy(d), b = maze_turn_dir(d, 2);
	if (on) {
		truth[x][y] |= (uint8_t)(1 << d);
		if (in_maze(nx, ny)) truth[nx][ny] |= (uint8_t)(1 << b);
	} else {
		truth[x][y] &= (uint8_t)~(1 << d);
		if (in_maze(nx, ny)) truth[nx][ny] &= (uint8_t)~(1 << b);
	}
}

/* 陣地（x の範囲）の中に、穴掘り法で迷路を作る。loops 個だけ壁を抜いて、ループも作る */
static void make_maze(unsigned seed, int x0, int x1, int loops) {
	static int stack_x[MAZE_SIZE_X * MAZE_SIZE_Y], stack_y[MAZE_SIZE_X * MAZE_SIZE_Y];
	static uint8_t seen[MAZE_SIZE_X][MAZE_SIZE_Y];
	srand(seed);
	memset(truth, 0x0F, sizeof truth);
	memset(seen, 0, sizeof seen);
	int top = 0;
	stack_x[top] = MAZE_START_X;
	stack_y[top] = MAZE_START_Y;
	top++;
	seen[MAZE_START_X][MAZE_START_Y] = 1;
	while (top > 0) {
		int x = stack_x[top - 1], y = stack_y[top - 1];
		int dirs[4], n = 0;
		for (int d = 0; d < 4; d++) {
			int nx = x + maze_dx(d), ny = y + maze_dy(d);
			if (nx >= x0 && nx < x1 && ny >= 0 && ny < MAZE_SIZE_Y && !seen[nx][ny]) {
				dirs[n++] = d;
			}
		}
		if (n == 0) {
			top--;
			continue;
		}
		int d = dirs[rand() % n];
		truth_set(x, y, d, 0);
		x += maze_dx(d);
		y += maze_dy(d);
		seen[x][y] = 1;
		stack_x[top] = x;
		stack_y[top] = y;
		top++;
	}
	for (int i = 0; i < loops; i++) {
		int x = x0 + rand() % (x1 - x0 - 1), y = rand() % (MAZE_SIZE_Y - 1);
		truth_set(x, y, (rand() & 1) ? MAZE_EAST : MAZE_NORTH, 0);
	}
}

/* ------------------------------------------------------------------ */
/* 探索させる                                                            */
/* ------------------------------------------------------------------ */
typedef struct {
	search_cmd_t result;
	int moves;
	int bumped;
} sim_result_t;

static sim_result_t simulate(void) {
	sim_result_t r = { SEARCH_FAILED, 0, 0 };
	search_start();
	for (int i = 0; i < 5000; i++) {
		int x = search_x(), y = search_y(), h = search_heading();
		search_cmd_t c = search_step(truth_wall(x, y, h), truth_wall(x, y, maze_turn_dir(h, -1)),
				truth_wall(x, y, maze_turn_dir(h, 1)));
		if (c == SEARCH_DONE || c == SEARCH_FAILED) {
			r.result = c;
			break;
		}
		if (c == SEARCH_LOOK_BACK) {
			continue;
		}
		/* 動いた先へ、本物の迷路で行けたか（壁を通り抜けていないか） */
		int d = search_heading();
		if (truth_wall(x, y, d) || search_x() != x + maze_dx(d) || search_y() != y + maze_dy(d)) {
			r.bumped++;
		}
	}
	r.moves = search_moves();
	return r;
}

/* スタートから行ける区画の壁を、地図が正しく覚えているか */
static int map_matches_truth(void) {
	static uint8_t reach[MAZE_SIZE_X][MAZE_SIZE_Y];
	static int qx[MAZE_SIZE_X * MAZE_SIZE_Y], qy[MAZE_SIZE_X * MAZE_SIZE_Y];
	memset(reach, 0, sizeof reach);
	int head = 0, tail = 0;
	qx[tail] = MAZE_START_X;
	qy[tail] = MAZE_START_Y;
	tail++;
	reach[MAZE_START_X][MAZE_START_Y] = 1;
	int ok = 1;
	while (head < tail) {
		int x = qx[head], y = qy[head];
		head++;
		for (int d = 0; d < 4; d++) {
			if (!maze_is_known(x, y, d) || maze_is_wall(x, y, d) != truth_wall(x, y, d)) {
				ok = 0;
			}
			int nx = x + maze_dx(d), ny = y + maze_dy(d);
			if (!truth_wall(x, y, d) && in_maze(nx, ny) && !reach[nx][ny]) {
				reach[nx][ny] = 1;
				qx[tail] = nx;
				qy[tail] = ny;
				tail++;
			}
		}
	}
	return ok;
}

static void test_flood_basics(void) {
	maze_init();
	maze_clear_targets();
	maze_add_target(3, 3);
	maze_flood();
	check("壁のない地図: 歩数はマンハッタン距離", maze_steps(0, 0) == 6);
	check("仕切りの向こうへは行けない", maze_steps(MAZE_DIVIDER_X, 0) == MAZE_UNREACHABLE);

	int dir = -1;
	check("同じ歩数ならまっすぐ", maze_next(0, 0, MAZE_NORTH, &dir) == MAZE_FORWARD && dir == MAZE_NORTH);
	maze_set_wall(0, 0, MAZE_NORTH, 1);
	maze_flood();
	check("前に壁があれば右（東）へ", maze_next(0, 0, MAZE_NORTH, &dir) == MAZE_RIGHT && dir == MAZE_EAST);
	check("となりの区画にも壁が入る", maze_is_wall(0, 1, MAZE_SOUTH) && maze_is_known(0, 1, MAZE_SOUTH));
	check("目標にいれば ARRIVED", maze_next(3, 3, MAZE_NORTH, &dir) == MAZE_ARRIVED);

	maze_observe(2, 2, MAZE_EAST, 1, 0, 1);   /* 東を向いて: 前(東)=壁、左(北)=なし、右(南)=壁 */
	check("observe: 前", maze_is_wall(2, 2, MAZE_EAST));
	check("observe: 左", maze_is_known(2, 2, MAZE_NORTH) && !maze_is_wall(2, 2, MAZE_NORTH));
	check("observe: 右", maze_is_wall(2, 2, MAZE_SOUTH));
	check("observe: 後ろはまだ分からない", !maze_is_known(2, 2, MAZE_WEST));
}

int main(void) {
	test_flood_basics();

	/* いろいろな迷路で探索 */
	int x0 = 0, x1 = (MAZE_DIVIDER_X > 0) ? MAZE_DIVIDER_X : MAZE_SIZE_X;
	int max_moves = 0, total = 0, n = 0;
	for (unsigned seed = 1; seed <= 200; seed++) {
		make_maze(seed, x0, x1, (int)(seed % 4) * 8);
		sim_result_t r = simulate();
		char name[80];
		snprintf(name, sizeof name, "seed %u: スタートに戻って終わる", seed);
		check(name, r.result == SEARCH_DONE && search_x() == MAZE_START_X && search_y() == MAZE_START_Y);
		snprintf(name, sizeof name, "seed %u: 壁にぶつからない", seed);
		check(name, r.bumped == 0);
		snprintf(name, sizeof name, "seed %u: 行ける区画の壁をすべて正しく覚えた", seed);
		check(name, map_matches_truth());
		if (r.moves > max_moves) max_moves = r.moves;
		total += r.moves;
		n++;
	}
	printf("迷路 %d 個: 区画を移った回数 平均 %d、最大 %d（陣地は %d 区画）\n",
			n, total / n, max_moves, (x1 - x0) * MAZE_SIZE_Y);

	/* 例を 1 つ表示 */
	make_maze(7, x0, x1, 8);
	simulate();
	printf("\n例（seed 7）の探索後の地図:\n");
	maze_print(search_x(), search_y(), search_heading());

	printf(failures ? "\n%d 件失敗\n" : "\nすべて OK\n", failures);
	return failures ? 1 : 0;
}
