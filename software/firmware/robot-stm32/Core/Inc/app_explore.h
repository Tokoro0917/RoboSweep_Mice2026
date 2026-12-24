/*
 * app_explore.h
 *
 * 迷路の探索。行ける区画の壁を全部見て、スタートに戻る。
 * リモコンのモード（ROBOT_MODE_REMOTE）で、EXPLORE_ENABLE が 1 のときだけ使う（練習用）。ボールは扱わない（それは app_auto.c）。
 * ctl_search の決めた動きを、ctl_motion で実際に走らせる。
 *
 * 走り方（区画ごとに止まる）
 *   1 区画進む途中で、入っていく区画の左・右の壁を読む（中央では柱が見えて間違えるため）
 *   → 区画の中央で止まる → EXPLORE_SETTLE_MS 待つ → 前の壁を見る
 *   → 次の動きを決める → 必要ならその場で回る → 1 区画進む → くり返す
 *
 * スタートのしかた
 *   1. 機体をスタートの区画（config.h の AUTO_START_*）の中央に、決めた向きで置く
 *   2. リモコンの Back を押して離す。または、前のセンサ 2 つに手をかざし、LED_1 が速く点滅したら手を離す
 *   3. EXPLORE_START_DELAY_MS 後に走り出す
 * 始めに、その場で左へ 1 回転して、スタートの区画の 4 方向の壁を前のセンサで見る。
 * 走っている間にリモコンのボタンを押すと、すぐ止まってリモコン操作に戻る。
 *
 * main ループから app_explore_update() を呼び続ける。すぐに戻る（待たない）。
 */
#ifndef INC_APP_EXPLORE_H_
#define INC_APP_EXPLORE_H_

#include <stdint.h>

typedef enum {
	EXPLORE_IDLE,       /* 走っていない（リモコン操作できる） */
	EXPLORE_ARMED,      /* 手をかざしている（まだ EXPLORE_HAND_HOLD_MS たっていない） */
	EXPLORE_READY,      /* 手を離せば走り出す */
	EXPLORE_COUNTDOWN,  /* 手を離した。もうすぐ走り出す */
	EXPLORE_RUNNING,    /* 走っている */
} app_explore_state_t;

void app_explore_init(void);

/* main ループから呼び続ける。buttons はリモコンのボタン（link_buttons()） */
void app_explore_update(uint32_t now, uint8_t buttons);

app_explore_state_t app_explore_state(void);

/* 走っている・走り出す直前なら 1（このときはリモコンで動かさない） */
int app_explore_is_active(void);

/* すぐ止まる */
void app_explore_abort(void);

#endif /* INC_APP_EXPLORE_H_ */
