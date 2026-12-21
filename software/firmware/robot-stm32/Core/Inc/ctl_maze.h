/*
 * ctl_maze.h
 *
 * 迷路の地図と、次にどちらへ進むかを決める計算（足立法）。
 * ハードウェアには触らないので、PC 上でテストできる（test/test_maze.c）。
 *
 * 座標: 区画 (x, y)。スタートの区画が (MAZE_START_X, MAZE_START_Y)。
 *       x は東（右）へ、y は北（前）へ増える。
 * 向き: MAZE_NORTH = 0, EAST = 1, SOUTH = 2, WEST = 3（右回りに 1 ずつ増える）
 *
 * 足立法
 *   1. 目標の区画からの歩数を、すべての区画に書き込む（まだ見ていない壁は「ない」とみなす）
 *   2. 今いる区画のとなりで、歩数がいちばん小さい区画へ進む
 *   3. 進んだ先で壁を見て地図に書き込み、1 に戻る
 */
#ifndef INC_CTL_MAZE_H_
#define INC_CTL_MAZE_H_

#include <stdint.h>
#include "config.h"

#define MAZE_NORTH  0
#define MAZE_EAST   1
#define MAZE_SOUTH  2
#define MAZE_WEST   3

/* 目標までの歩数がこの値なら、たどり着けない */
#define MAZE_UNREACHABLE  0xFFFF

typedef enum {
	MAZE_FORWARD,    /* まっすぐ 1 区画 */
	MAZE_LEFT,       /* 左を向いてから 1 区画 */
	MAZE_RIGHT,      /* 右を向いてから 1 区画 */
	MAZE_BACK,       /* 後ろを向いてから 1 区画 */
	MAZE_ARRIVED,    /* 今いる区画が目標 */
	MAZE_NO_PATH,    /* 目標へ行けない */
} maze_action_t;

/* 地図を消す。外周の壁と、陣地の仕切り（MAZE_DIVIDER_X）だけ入れておく */
void maze_init(void);

/* 壁を書き込む（となりの区画の側も同じにする）。exists: 1 = 壁あり、0 = 壁なし */
void maze_set_wall(int x, int y, int dir, int exists);

/* 1 = 壁あり（地図の外も壁あり）、0 = 壁なし、または まだ見ていない */
int maze_is_wall(int x, int y, int dir);
/* その壁を見たことがあるか（外周は最初から見たことにする） */
int maze_is_known(int x, int y, int dir);
/* 4 方向の壁をすべて見たか */
int maze_cell_known(int x, int y);

/* 区画 (x, y) で heading を向いて見た、前・左・右の壁を書き込む */
void maze_observe(int x, int y, int heading, int front, int left, int right);

/* 目標の区画 */
void maze_clear_targets(void);
void maze_add_target(int x, int y);
/* 壁をまだ全部見ていない区画を、すべて目標にする（探索用）。目標の数を返す */
int maze_target_unknown(void);

/* 目標からの歩数を計算し直す（目標を変えたとき・壁を書き込んだあとに呼ぶ） */
void maze_flood(void);
uint16_t maze_steps(int x, int y);

/*
 * (x, y) で heading を向いているとき、次の動き。
 * MAZE_FORWARD〜BACK のとき、*next_dir に進む方角を入れる。
 * 歩数が同じなら、まっすぐ → 左 → 右 → 後ろ の順に選ぶ（回る回数を減らすため）。
 */
maze_action_t maze_next(int x, int y, int heading, int *next_dir);

/* 向きの計算 */
static inline int maze_turn_dir(int dir, int quarter_turns_right) {
	return (dir + quarter_turns_right + 4) & 3;
}
static inline int maze_dx(int dir) { return dir == MAZE_EAST ? 1 : dir == MAZE_WEST ? -1 : 0; }
static inline int maze_dy(int dir) { return dir == MAZE_NORTH ? 1 : dir == MAZE_SOUTH ? -1 : 0; }

/* 地図を printf で出す。ロボットの位置と向きも描く（rx < 0 なら描かない） */
void maze_print(int rx, int ry, int heading);

#endif /* INC_CTL_MAZE_H_ */
