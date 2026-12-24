/*
 * sensor_remote.h
 *
 * リモコン機の壁センサのしきい値（make flash-remote で使われる）。config.h から読み込む。
 * 壁に近いほど値が大きい。この機体を実際に置いて、ログ（USART2）の ir_fr, ir_r, ir_l, ir_fl を見て決める。
 *
 * 横は 2026-12-24 に測った（区画の真ん中で左右に壁あり：左 約 2010・右 約 460、壁なし：左 約 545・右 約 27）。
 * 右のセンサは左より反応が弱い（約 1/4）。前はまだ仮の値。
 * 測ったときのプログラムは ir_l と ir_r の名前が実物と逆だったので、ここでは左右を入れ替えて書いてある。
 * 横のセンサは車軸の約 77mm 前を見るので、区画の真ん中では柱の近くを見ている。
 * software/firmware/README.md の置き方で測り直すとよい。
 */
#ifndef INC_SENSOR_REMOTE_H_
#define INC_SENSOR_REMOTE_H_

/* 壁があるとみなす値。壁があるときとないときの、中間くらいにする */
#define IR_WALL_LEFT            1250    /* 左（ir_l）。壁なし 360〜760、壁あり 1870〜2190 */
#define IR_WALL_RIGHT           210     /* 右（ir_r）。壁なし 0〜170、壁あり 240〜590 */
#define IR_WALL_FRONT           450     /* 前（ir_fl, ir_fr）。まだ仮の値 */

/* 区画の境目を 13mm 過ぎたところで、入っていく区画の前の壁があるとみなす値（まだ測っていない） */
#define IR_WALL_FRONT_FAR       280

/* 左右に壁がある区画の中央に置いたときの、横のセンサの値 */
#define IR_CENTER_LEFT          2010    /* ir_l */
#define IR_CENTER_RIGHT         460     /* ir_r */

/* 前の壁にこれより近いときは、横の壁を見た補正をしない（ir_fl, ir_fr） */
#define IR_FRONT_TOO_NEAR       2500

/* 前のセンサに手をかざしたとみなす値。前の壁では届かない値にする（練習用の探索だけで使う） */
#define IR_HAND                 3000

#endif /* INC_SENSOR_REMOTE_H_ */
