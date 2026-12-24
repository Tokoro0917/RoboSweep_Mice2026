/*
 * sensor_auto.h
 *
 * 自律機の壁センサのしきい値（make flash-auto と make flash-explore で使われる）。config.h から読み込む。
 * 壁に近いほど値が大きい。この機体を実際に置いて、ログ（USART2）の ir_fr, ir_r, ir_l, ir_fl を見て決める。
 *
 * 2026-12-24 に、受信機が XIAO ESP32S3 の機体で測った。横の値は、車軸が柱の中心の線から 13mm 前にあるとき
 * （横のセンサが壁の真ん中を見ているとき）の中央値。
 *           壁あり        壁なし（柱だけ）
 *   ir_l    1780          164
 *   ir_r    1080          0
 *   ir_fl   3557          61     （区画の中央）
 *   ir_fr   3401          113    （同上）
 */
#ifndef INC_SENSOR_AUTO_H_
#define INC_SENSOR_AUTO_H_

/* 壁があるとみなす値。壁があるときとないときの、中間くらいにする */
#define IR_WALL_LEFT            600     /* 左（ir_l） */
#define IR_WALL_RIGHT           600     /* 右（ir_r） */
#define IR_WALL_FRONT           1500    /* 前（ir_fl, ir_fr） */

/* 区画の境目を 13mm 過ぎたところ（EXPLORE_SIDE_READ_MM）で、入っていく区画の前の壁があるとみなす値。
 * 実測: 壁あり ir_fl 756・ir_fr 465、なし 約 100 */
#define IR_WALL_FRONT_FAR       280

/* 左右に壁がある区画で、左右の真ん中に置いたときの、横のセンサの値 */
#define IR_CENTER_LEFT          1780    /* ir_l */
#define IR_CENTER_RIGHT         1080    /* ir_r */

/* 前の壁にこれより近いときは、横の壁を見た補正をしない（ir_fl, ir_fr） */
#define IR_FRONT_TOO_NEAR       1000

/* 前のセンサに手をかざしたとみなす値。前の壁では届かない値にする（練習用の探索だけで使う）。
 * 区画の中央では前の壁だけで 3600 近くになり、手と見分けにくいので、スタートはリモコンの Back を使う */
#define IR_HAND                 3800

#endif /* INC_SENSOR_AUTO_H_ */
