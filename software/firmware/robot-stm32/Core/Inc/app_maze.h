/*
 * app_maze.h
 *
 * 迷路の自律走行。ctl_search の決めた動きを、ctl_motion で実際に走らせる。
 *
 * 走り方（区画ごとに止まる）
 *   区画の中央で止まる → MAZE_SETTLE_MS 待つ → 前・左・右の壁を見る
 *   → 次の動きを決める → 必要ならその場で回る → 1 区画進む → くり返す
 *
 * スタートのしかた
 *   1. 機体をスタートの区画（config.h の MAZE_START_*）の中央に、決めた向きで置く
 *   2. 前のセンサ 2 つに手をかざし、LED_1 が速く点滅したら手を離す
 *   3. MAZE_START_DELAY_MS 後に走り出す
 * 走っている間にリモコンのボタンを押すと、すぐ止まってリモコン操作に戻る。
 *
 * main ループから app_maze_update() を呼び続ける。すぐに戻る（待たない）。
 */
#ifndef INC_APP_MAZE_H_
#define INC_APP_MAZE_H_

#include <stdint.h>

typedef enum {
	APP_MAZE_IDLE,       /* 走っていない（リモコン操作できる） */
	APP_MAZE_ARMED,      /* 手をかざしている（まだ MAZE_HAND_HOLD_MS たっていない） */
	APP_MAZE_READY,      /* 手を離せば走り出す */
	APP_MAZE_COUNTDOWN,  /* 手を離した。もうすぐ走り出す */
	APP_MAZE_RUNNING,    /* 走っている */
} app_maze_state_t;

void app_maze_init(void);

/* main ループから呼び続ける。buttons はリモコンのボタン（link_buttons()） */
void app_maze_update(uint32_t now, uint8_t buttons);

app_maze_state_t app_maze_state(void);

/* 走っている・走り出す直前なら 1（このときはリモコンで動かさない） */
int app_maze_is_active(void);

/* すぐ止まる */
void app_maze_abort(void);

#endif /* INC_APP_MAZE_H_ */
