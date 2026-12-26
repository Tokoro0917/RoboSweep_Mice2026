/*
 * app_auto.h
 *
 * 自律走行（config.h の ROBOT_MODE が ROBOT_MODE_AUTO のとき）。
 *
 * 流れ
 *   1. スタート区画でゲートの方を向いて置く。ゲートが開いたら走り出す。
 *   2. 1 つ目のボールの区画の隣まで、区画ごとに止まって壁を見ながら進む（足立法）。
 *   3. ボールの方を向いて少し進み、つかむ → 持ち上げる → 区画の中央へ戻る。
 *   4. 投げる場所（相手陣地との壁の 1 マス手前）へ行き、壁の方を向いて投げる。
 *      投げる場所がまだ分からなければ、探しに行く（maze.h）。
 *   5. 投げたら腕を上げてその場で 4 方向を見回し、カメラで見えたボール（相手が投げ込んだものなど）を
 *      ねらうボールに足す（AUTO_SCAN_ENABLE）。
 *   6. 次のボールへ。全部終わったら止まる。
 *
 * 壁の判定（ctl_wall.c）と車輪の向き（config.h）は、実機で確かめてから使うこと。
 */
#ifndef INC_APP_AUTO_H_
#define INC_APP_AUTO_H_

#include <stdint.h>
#include "maze.h"

typedef enum {
	AUTO_WAIT_GATE = 0,   /* ゲートが開くのを待っている */
	AUTO_RUNNING,         /* 動いている */
	AUTO_DONE,            /* 全部終わった */
	AUTO_STUCK,           /* 行ける所がなくて止まった */
} auto_status_t;

void auto_init(void);

/* main ループから呼び続ける（arm_update() も別に呼ぶこと） */
void auto_loop(void);

auto_status_t auto_status(void);

/* 今いる区画と向き（ログ・テスト用） */
cell_t auto_cell(void);
dir_t auto_heading(void);

/* 投げた回数 */
int auto_throw_count(void);

/* 今ねらっているボールの番号（AUTO_BALLS の順。ログ用） */
int auto_ball_index(void);

/* 見回してカメラで見つけ、ねらうボールに足した数 */
int auto_found_count(void);
int auto_catch_retry_count(void);   /* つかみ損ねて、つかみ直した回数 */
int auto_catch_given_up(void);      /* つかめずにあきらめたボールの数 */
int auto_found_rejected(void);      /* 見回しで見つけたが、近くで見るとなかったボールの数 */

/* 練習（AUTO_PRACTICE が 1 のときだけ。make flash-catch）: 本体のスイッチを押して離すと 3 秒後に出発、走行中に押すと止まる。
 * pressed は switch_pressed() の値。S5 で始めると速い走り方（FAST_*）、S6 で始めると今までの走り方。
 * 前に壁（大会のスタートゲート）があれば、3 秒たっても、なくなるまで待ってから出発する。
 * auto_loop() の前に呼ぶ */
void auto_practice_update(uint32_t now, int pressed);
/* スイッチを離したあと: 前に壁がなければ 1（AUTO_START_DELAY_MS 後に出発）、ゲートが開くのを待っていれば 2（LED 用） */
int auto_practice_is_counting(void);

#endif /* INC_APP_AUTO_H_ */
