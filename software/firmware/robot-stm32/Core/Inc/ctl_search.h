/*
 * ctl_search.h
 *
 * 迷路の探索の進め方。ctl_maze（地図と足立法）を使って、
 *   1. 探索: 壁をまだ全部見ていない区画がなくなるまで走る
 *   2. 帰還: スタートの区画に戻る
 * を行う。ハードウェアには触らないので、PC 上でテストできる（test/test_maze.c）。
 *
 * 使い方
 *   search_start();
 *   区画の中央で止まるたびに:
 *     cmd = search_step(前の壁, 左の壁, 右の壁);
 *     cmd のとおりに動く（SEARCH_DONE / SEARCH_FAILED なら終わり）
 * search_step() は、cmd のとおりに動けたものとして位置と向きを進めておく。
 */
#ifndef INC_CTL_SEARCH_H_
#define INC_CTL_SEARCH_H_

typedef enum {
	SEARCH_FORWARD,     /* 1 区画進む */
	SEARCH_LEFT,        /* 左に 90 度回ってから 1 区画進む */
	SEARCH_RIGHT,       /* 右に 90 度回ってから 1 区画進む */
	SEARCH_BACK,        /* 180 度回ってから 1 区画進む */
	SEARCH_LOOK_BACK,   /* 180 度回るだけ（後ろの壁を見るため）。止まったらまた search_step() */
	SEARCH_DONE,        /* スタートに戻った */
	SEARCH_FAILED,      /* 行ける所がない・動いた回数が多すぎる */
} search_cmd_t;

typedef enum {
	SEARCH_PHASE_EXPLORE,
	SEARCH_PHASE_RETURN,
	SEARCH_PHASE_END,
} search_phase_t;

/* 地図を消して、スタートの区画（config.h の MAZE_START_*）から始める */
void search_start(void);

/* 区画の中央で、今の向きから見た壁（1 = あり）を渡すと、次の動きを返す */
search_cmd_t search_step(int front, int left, int right);

/* 今の位置と向き（search_step() が返した動きを終えたあとの値） */
int search_x(void);
int search_y(void);
int search_heading(void);
search_phase_t search_phase(void);
/* 区画を移った回数 */
int search_moves(void);

#endif /* INC_CTL_SEARCH_H_ */
