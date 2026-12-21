/*
 * ctl_search.c
 *
 * 迷路の探索の進め方（説明は ctl_search.h）。
 */
#include "ctl_search.h"

#include "config.h"

static cell_t start_cell;
static cell_t pos;
static dir_t heading;
static int moves;
static int returning;   /* 1 = 全部見終わって、スタートへ戻っている */
static int finished;    /* 1 = 終わった（last_result を返し続ける） */
static search_cmd_t last_result;

void search_start(cell_t start, dir_t h) {
	maze_init();
	start_cell = start;
	pos = start;
	heading = h;
	moves = 0;
	returning = 0;
	finished = 0;
}

static search_cmd_t finish(search_cmd_t result) {
	finished = 1;
	last_result = result;
	return result;
}

/* 壁をまだ全部見ていない区画を行き先にして、歩数を計算する（相手陣地と分かっている区画は除く） */
static void flood_unknown(void) {
	static cell_t goals[MAZE_SIZE * MAZE_SIZE];
	int n = 0;
	for (int x = 0; x < MAZE_SIZE; x++) {
		for (int y = 0; y < MAZE_SIZE; y++) {
			cell_t c = { (int8_t)x, (int8_t)y };
			if (maze_is_opponent(c)) {
				continue;
			}
			for (int d = 0; d < 4; d++) {
				if (!maze_known(c, (dir_t)d)) {
					goals[n++] = c;
					break;
				}
			}
		}
	}
	maze_flood(goals, n);
}

search_cmd_t search_step(int left, int front, int right) {
	if (finished) {
		return last_result;
	}
	maze_update(pos, heading, left, front, right);

	if (!returning) {
		flood_unknown();
		if (maze_dist(pos) == 0) {
			/* 今いる区画の後ろをまだ見ていない（スタートの区画）。振り返れば 4 方向とも分かる */
			heading = DIR_BACK(heading);
			return SEARCH_LOOK_BACK;
		}
		if (maze_dist(pos) == MAZE_DIST_INF) {
			returning = 1;   /* 見ていない所には、もう行けない = 全部見た */
		}
	}
	if (returning) {
		maze_flood(&start_cell, 1);
		if (maze_dist(pos) == 0) {
			return finish(SEARCH_DONE);
		}
	}

	int d = maze_next_dir(pos, heading);
	if (d < 0 || moves >= EXPLORE_MAX_MOVES) {
		return finish(SEARCH_FAILED);
	}
	int turn = (d - (int)heading) & 3;   /* 左回りに 90 度の何倍か */
	heading = (dir_t)d;
	pos = maze_neighbor(pos, heading);
	moves++;

	switch (turn) {
	case 1:  return SEARCH_LEFT;
	case 2:  return SEARCH_BACK;
	case 3:  return SEARCH_RIGHT;
	default: return SEARCH_FORWARD;
	}
}

cell_t search_cell(void) { return pos; }
dir_t search_heading(void) { return heading; }
int search_moves(void) { return moves; }
