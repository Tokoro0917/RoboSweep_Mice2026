/*
 * robot_remote.h
 *
 * リモコン機だけの設定（受信機が XIAO ESP32C3 の機体）。config.h から読み込む。
 * make flash-remote で使われる。
 *
 * 壁センサ: 壁に近いほど値が大きい。この機体を実際に置いて、ログ（USART2）の ir_fr, ir_r, ir_l, ir_fl を見て決める。
 *
 * 横は 2026-12-24 に測った（区画の真ん中で左右に壁あり：左 約 2010・右 約 460、壁なし：左 約 545・右 約 27）。
 * 右のセンサは左より反応が弱い（約 1/4）。前はまだ仮の値。
 * 測ったときのプログラムは ir_l と ir_r の名前が実物と逆だったので、ここでは左右を入れ替えて書いてある。
 * 横のセンサは車軸の約 77mm 前を見るので、区画の真ん中では柱の近くを見ている。
 * software/firmware/README.md の置き方で測り直すとよい。
 */
#ifndef INC_ROBOT_REMOTE_H_
#define INC_ROBOT_REMOTE_H_

/* ---- 車輪の向き ---- */
/* 前進のときの、向きのピンの値。前進で後ろに回る車輪は、0 と 1 を入れ替える */
#define STEPPER_LEFT_DIR_FORWARD_HIGH   1   /* 左の車輪 */
#define STEPPER_RIGHT_DIR_FORWARD_HIGH  0   /* 右の車輪。要確認: 自律機では 1 が正しかった。車輪を浮かせて確かめる */

/* 左右の車輪の進み方の差。同じパルス数で、右が左よりこの割合だけ短く進む（まっすぐのはずが右へ曲がるとき +）。
 * 壁の補正なしで L [mm] 進んで右へ y [mm] ずれたら、2 * y * TREAD_MM / (L * L) */
#define WHEEL_DIFF              0.0f    /* まだ測っていない */

/* ---- サーボの基準（合わせ方は docs/arm-tuning.md） ---- */
#define ARM_LOWER_ZERO          850   /* φ = 0（腕が前に水平）のときのサーボ1 の角度。2026-12-24 に合わせた（真上 A1 = -50） */
#define ARM_LOWER_SIGN          (-1)  /* 腕を上げるとサーボ1 の角度が減るなら -1（確認済み） */
#define ARM_UPPER_ZERO          (-800)  /* ψ = 0（口が腕に直角）のときのサーボ2 の角度。同じ日（口が真上 A2 = 100） */
#define ARM_UPPER_SIGN          1     /* 口が前・上へ回るとサーボ2 の角度が増えるなら 1（確認済み） */

/* ---- 壁センサ ---- */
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

/* ---- カメラの位置（車軸の真ん中からレンズまで [mm]） ---- */
/* この機体にはカメラがない。腕に付けたときの CAD の値を入れてある（付けたら測り直す） */
#define AUTO_CAM_AHEAD_MM       46.0f   /* 前へ */
#define AUTO_CAM_LEFT_MM        0.0f    /* 左へ（右にあるときは負の値） */

#endif /* INC_ROBOT_REMOTE_H_ */
