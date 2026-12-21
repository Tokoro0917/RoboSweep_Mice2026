/*
 * ctl_search.h
 *
 * 迷路の探索の進め方。地図と道順は maze.h（自律走行 app_auto.c と同じもの）を使う。
 *   1. 探索: 行ける区画の壁を全部見るまで走る
 *   2. 帰還: スタートの区画に戻る
 * ハードウェアには触らない。
 *
 * 使い方
 *   search_start(スタートの区画, 向き);
 *   区画の中央で止まるたびに:
 *     cmd = search_step(左の壁, 前の壁, 右の壁);
 *     cmd のとおりに動く（SEARCH_DONE / SEARCH_FAILED なら終わり）
 * search_step() は、cmd のとおりに動けたものとして位置と向きを進めておく。
 */
#ifndef INC_CTL_SEARCH_H_
#define INC_CTL_SEARCH_H_

#include "maze.h"

typedef enum {
	SEARCH_FORWARD,     /* 1 区画進む */
	SEARCH_LEFT,        /* 左に 90 度回ってから 1 区画進む */
	SEARCH_RIGHT,       /* 右に 90 度回ってから 1 区画進む */
	SEARCH_BACK,        /* 180 度回ってから 1 区画進む */
	SEARCH_LOOK_BACK,   /* 180 度回るだけ（後ろの壁を見るため）。止まったらまた search_step() */
	SEARCH_DONE,        /* 全部見て、スタートに戻った */
	SEARCH_FAILED,      /* スタートに戻れない・動いた回数が多すぎる */
} search_cmd_t;

/* 地図を消して、区画 start で heading を向いた状態から始める */
void search_start(cell_t start, dir_t heading);

/* 区画の中央で、今の向きから見た壁（1 = あり）を渡すと、次の動きを返す */
search_cmd_t search_step(int left, int front, int right);

/* 今の区画と向き（search_step() が返した動きを終えたあとの値） */
cell_t search_cell(void);
dir_t search_heading(void);
/* 区画を移った回数 */
int search_moves(void);

#endif /* INC_CTL_SEARCH_H_ */
