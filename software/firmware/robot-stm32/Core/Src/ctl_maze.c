#include "ctl_maze.h"

#include <stdio.h>

/* 区画ごとに 1 バイト。下位 4 ビット = 壁あり、上位 4 ビット = 見たことがある（ビット番号 = 向き） */
static uint8_t cells[MAZE_SIZE_X][MAZE_SIZE_Y];
static uint8_t targets[MAZE_SIZE_X][MAZE_SIZE_Y];
static uint16_t steps[MAZE_SIZE_X][MAZE_SIZE_Y];

static int inside(int x, int y) {
	return x >= 0 && x < MAZE_SIZE_X && y >= 0 && y < MAZE_SIZE_Y;
}

/* となりの区画にも同じ壁を書く */
static void put_wall(int x, int y, int dir, int exists) {
	if (inside(x, y)) {
		uint8_t bit = (uint8_t)(1u << dir);
		cells[x][y] |= (uint8_t)(bit << 4);
		if (exists) {
			cells[x][y] |= bit;
		} else {
			cells[x][y] &= (uint8_t)~bit;
		}
	}
	int nx = x + maze_dx(dir);
	int ny = y + maze_dy(dir);
	if (inside(nx, ny)) {
		int back = maze_turn_dir(dir, 2);
		uint8_t bit = (uint8_t)(1u << back);
		cells[nx][ny] |= (uint8_t)(bit << 4);
		if (exists) {
			cells[nx][ny] |= bit;
		} else {
			cells[nx][ny] &= (uint8_t)~bit;
		}
	}
}

void maze_init(void) {
	for (int x = 0; x < MAZE_SIZE_X; x++) {
		for (int y = 0; y < MAZE_SIZE_Y; y++) {
			cells[x][y] = 0;
			targets[x][y] = 0;
			steps[x][y] = MAZE_UNREACHABLE;
		}
	}
	/* 外周 */
	for (int x = 0; x < MAZE_SIZE_X; x++) {
		put_wall(x, 0, MAZE_SOUTH, 1);
		put_wall(x, MAZE_SIZE_Y - 1, MAZE_NORTH, 1);
	}
	for (int y = 0; y < MAZE_SIZE_Y; y++) {
		put_wall(0, y, MAZE_WEST, 1);
		put_wall(MAZE_SIZE_X - 1, y, MAZE_EAST, 1);
	}
#if MAZE_DIVIDER_X > 0 && MAZE_DIVIDER_X < MAZE_SIZE_X
	/* 陣地の仕切り: x = MAZE_DIVIDER_X - 1 と MAZE_DIVIDER_X の間 */
	for (int y = 0; y < MAZE_SIZE_Y; y++) {
		put_wall(MAZE_DIVIDER_X - 1, y, MAZE_EAST, 1);
	}
#endif
}

void maze_set_wall(int x, int y, int dir, int exists) {
	put_wall(x, y, dir & 3, exists);
}

int maze_is_wall(int x, int y, int dir) {
	if (!inside(x, y)) {
		return 1;
	}
	return (cells[x][y] >> (dir & 3)) & 1;
}

int maze_is_known(int x, int y, int dir) {
	if (!inside(x, y)) {
		return 1;
	}
	return (cells[x][y] >> (4 + (dir & 3))) & 1;
}

int maze_cell_known(int x, int y) {
	if (!inside(x, y)) {
		return 1;
	}
	return (cells[x][y] & 0xF0) == 0xF0;
}

void maze_observe(int x, int y, int heading, int front, int left, int right) {
	put_wall(x, y, heading, front);
	put_wall(x, y, maze_turn_dir(heading, -1), left);
	put_wall(x, y, maze_turn_dir(heading, 1), right);
}

/* ------------------------------------------------------------------ */
/* 目標と歩数                                                            */
/* ------------------------------------------------------------------ */
void maze_clear_targets(void) {
	for (int x = 0; x < MAZE_SIZE_X; x++) {
		for (int y = 0; y < MAZE_SIZE_Y; y++) {
			targets[x][y] = 0;
		}
	}
}

void maze_add_target(int x, int y) {
	if (inside(x, y)) {
		targets[x][y] = 1;
	}
}

int maze_target_unknown(void) {
	int n = 0;
	for (int x = 0; x < MAZE_SIZE_X; x++) {
		for (int y = 0; y < MAZE_SIZE_Y; y++) {
			targets[x][y] = !maze_cell_known(x, y);
			n += targets[x][y];
		}
	}
	return n;
}

void maze_flood(void) {
	static uint8_t queue_x[MAZE_SIZE_X * MAZE_SIZE_Y];
	static uint8_t queue_y[MAZE_SIZE_X * MAZE_SIZE_Y];
	int head = 0;
	int tail = 0;

	for (int x = 0; x < MAZE_SIZE_X; x++) {
		for (int y = 0; y < MAZE_SIZE_Y; y++) {
			if (targets[x][y]) {
				steps[x][y] = 0;
				queue_x[tail] = (uint8_t)x;
				queue_y[tail] = (uint8_t)y;
				tail++;
			} else {
				steps[x][y] = MAZE_UNREACHABLE;
			}
		}
	}

	/* 目標から幅優先で広げる。まだ見ていない壁は通れるとみなす */
	while (head < tail) {
		int x = queue_x[head];
		int y = queue_y[head];
		head++;
		uint16_t next = (uint16_t)(steps[x][y] + 1);
		for (int d = 0; d < 4; d++) {
			if (maze_is_wall(x, y, d)) {
				continue;
			}
			int nx = x + maze_dx(d);
			int ny = y + maze_dy(d);
			if (inside(nx, ny) && steps[nx][ny] > next) {
				steps[nx][ny] = next;
				queue_x[tail] = (uint8_t)nx;
				queue_y[tail] = (uint8_t)ny;
				tail++;
			}
		}
	}
}

uint16_t maze_steps(int x, int y) {
	return inside(x, y) ? steps[x][y] : MAZE_UNREACHABLE;
}

maze_action_t maze_next(int x, int y, int heading, int *next_dir) {
	uint16_t here = maze_steps(x, y);
	if (here == MAZE_UNREACHABLE) {
		return MAZE_NO_PATH;
	}
	if (here == 0) {
		return MAZE_ARRIVED;
	}

	/* まっすぐ → 左 → 右 → 後ろ の順に調べ、歩数が小さいほうを選ぶ */
	static const int order[4] = { 0, -1, 1, 2 };
	static const maze_action_t actions[4] = { MAZE_FORWARD, MAZE_LEFT, MAZE_RIGHT, MAZE_BACK };
	int best = -1;
	uint16_t best_steps = here;
	for (int i = 0; i < 4; i++) {
		int d = maze_turn_dir(heading, order[i]);
		if (maze_is_wall(x, y, d)) {
			continue;
		}
		uint16_t s = maze_steps(x + maze_dx(d), y + maze_dy(d));
		if (s < best_steps) {
			best_steps = s;
			best = i;
		}
	}
	if (best < 0) {
		return MAZE_NO_PATH;   /* 歩数の計算と壁が合っていない（maze_flood を呼び忘れた） */
	}
	*next_dir = maze_turn_dir(heading, order[best]);
	return actions[best];
}

/* ------------------------------------------------------------------ */
/* 表示                                                                 */
/* ------------------------------------------------------------------ */
/*
 * 例（3 × 2）:
 *   +---+ . +---+
 *   | ^       :
 *   +   +---+   +
 *   |   |       |
 *   +---+---+---+
 * 「---」「|」= 壁あり、空白 = 壁なし、「 . 」「:」= まだ見ていない
 */
static const char *hwall(int x, int y, int dir) {
	if (!maze_is_known(x, y, dir)) {
		return " . ";
	}
	return maze_is_wall(x, y, dir) ? "---" : "   ";
}

static char vwall(int x, int y, int dir) {
	if (!maze_is_known(x, y, dir)) {
		return ':';
	}
	return maze_is_wall(x, y, dir) ? '|' : ' ';
}

void maze_print(int rx, int ry, int heading) {
	static const char robot[4] = { '^', '>', 'v', '<' };
	for (int y = MAZE_SIZE_Y - 1; y >= 0; y--) {
		for (int x = 0; x < MAZE_SIZE_X; x++) {
			printf("+%s", hwall(x, y, MAZE_NORTH));
		}
		printf("+\r\n");
		for (int x = 0; x < MAZE_SIZE_X; x++) {
			char c = (x == rx && y == ry) ? robot[heading & 3] : ' ';
			printf("%c %c ", vwall(x, y, MAZE_WEST), c);
		}
		printf("%c\r\n", vwall(MAZE_SIZE_X - 1, y, MAZE_EAST));
	}
	for (int x = 0; x < MAZE_SIZE_X; x++) {
		printf("+%s", hwall(x, 0, MAZE_SOUTH));
	}
	printf("+\r\n");
}
