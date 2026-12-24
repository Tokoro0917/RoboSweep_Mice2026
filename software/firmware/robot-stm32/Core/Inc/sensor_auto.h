/*
 * sensor_auto.h
 *
 * 自律機の壁センサのしきい値（make flash-auto で使われる）。config.h から読み込む。
 * 壁に近いほど値が大きい。この機体を実際に置いて、ログ（USART2）の ir_fr, ir_r, ir_l, ir_fl を見て決める。
 *
 * まだ測っていない。今は 2 台とも同じ仮の値。
 */
#ifndef INC_SENSOR_AUTO_H_
#define INC_SENSOR_AUTO_H_

/* 壁があるとみなす値。壁があるときとないときの、中間くらいにする */
#define IR_WALL_SIDE            1500    /* 横（ir_l, ir_r） */
#define IR_WALL_FRONT           450     /* 前（ir_fl, ir_fr） */

/* 区画の境目を 13mm 過ぎたところで、入っていく区画の前の壁があるとみなす値（まだ測っていない） */
#define IR_WALL_FRONT_FAR       280

/* 左右に壁がある区画の中央に置いたときの、横のセンサの値 */
#define IR_CENTER_LEFT          2500    /* ir_l */
#define IR_CENTER_RIGHT         2500    /* ir_r */

/* 前の壁にこれより近いときは、横の壁を見た補正をしない（ir_fl, ir_fr） */
#define IR_FRONT_TOO_NEAR       2500

/* 前のセンサに手をかざしたとみなす値。前の壁では届かない値にする（練習用の探索だけで使う） */
#define IR_HAND                 3000

#endif /* INC_SENSOR_AUTO_H_ */
