#include "ctl_search.h"

#include "config.h"
#include "ctl_maze.h"

static int pos_x;
static int pos_y;
static int heading;
static search_phase_t phase;
static int moves;
static int looked_back;   /* 動かずに後ろを向いた直後なら 1 */

void search_start(void) {
	maze_init();
	pos_x = MAZE_START_X;
	pos_y = MAZE_START_Y;
	heading = MAZE_START_DIR;
	phase = SEARCH_PHASE_EXPLORE;
	moves = 0;
	looked_back = 0;
}

/* 今の目標で歩数を計算し、次の動きを決める */
static maze_action_t plan(int *next_dir) {
	maze_clear_targets();
	if (phase == SEARCH_PHASE_EXPLORE) {
		maze_target_unknown();
	} else {
		maze_add_target(MAZE_START_X, MAZE_START_Y);
	}
	maze_flood();
	return maze_next(pos_x, pos_y, heading, next_dir);
}

search_cmd_t search_step(int front, int left, int right) {
	if (phase == SEARCH_PHASE_END) {
		return SEARCH_DONE;
	}
	maze_observe(pos_x, pos_y, heading, front, left, right);

	int next_dir = heading;
	maze_action_t a = plan(&next_dir);

	if (phase == SEARCH_PHASE_EXPLORE) {
		if (a == MAZE_ARRIVED) {
			/* 今いる区画に、まだ見ていない壁がある（スタートの区画の後ろ）。
			 * 後ろを向いて見る。向いても分からないときは、壁があることにする */
			if (!looked_back) {
				looked_back = 1;
				heading = maze_turn_dir(heading, 2);
				return SEARCH_LOOK_BACK;
			}
			for (int d = 0; d < 4; d++) {
				if (!maze_is_known(pos_x, pos_y, d)) {
					maze_set_wall(pos_x, pos_y, d, 1);
				}
			}
			a = plan(&next_dir);
		}
		if (a == MAZE_NO_PATH || a == MAZE_ARRIVED) {
			/* 見ていない所に行けない = 探索は終わり。スタートへ帰る */
			phase = SEARCH_PHASE_RETURN;
			a = plan(&next_dir);
		}
	}

	if (phase == SEARCH_PHASE_RETURN) {
		if (a == MAZE_ARRIVED) {
			phase = SEARCH_PHASE_END;
			return SEARCH_DONE;
		}
		if (a == MAZE_NO_PATH) {
			phase = SEARCH_PHASE_END;
			return SEARCH_FAILED;
		}
	}

	if (moves >= MAZE_MAX_MOVES) {
		phase = SEARCH_PHASE_END;
		return SEARCH_FAILED;
	}

	looked_back = 0;
	heading = next_dir;
	pos_x += maze_dx(heading);
	pos_y += maze_dy(heading);
	moves++;

	switch (a) {
	case MAZE_LEFT:  return SEARCH_LEFT;
	case MAZE_RIGHT: return SEARCH_RIGHT;
	case MAZE_BACK:  return SEARCH_BACK;
	default:         return SEARCH_FORWARD;
	}
}

int search_x(void) {
	return pos_x;
}

int search_y(void) {
	return pos_y;
}

int search_heading(void) {
	return heading;
}

search_phase_t search_phase(void) {
	return phase;
}

int search_moves(void) {
	return moves;
}
