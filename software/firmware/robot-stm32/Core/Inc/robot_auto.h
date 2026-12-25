/*
 * robot_auto.h
 *
 * 自律機だけの設定（受信機が XIAO ESP32S3 の機体）。config.h から読み込む。
 * make flash-auto / flash-explore / flash-remote-on-auto で使われる。
 *
 * 壁センサ: 壁に近いほど値が大きい。この機体を実際に置いて、ログ（USART2）の ir_fr, ir_r, ir_l, ir_fl を見て決める。
 *
 * 2026-12-24 に、受信機が XIAO ESP32S3 の機体で測った。横の値は、車軸が柱の中心の線から 13mm 前にあるとき
 * （横のセンサが壁の真ん中を見ているとき）の中央値。
 *           壁あり        壁なし（柱だけ）
 *   ir_l    1780          164
 *   ir_r    1080          0
 *   ir_fl   3557          61     （区画の中央）
 *   ir_fr   3401          113    （同上）
 */
#ifndef INC_ROBOT_AUTO_H_
#define INC_ROBOT_AUTO_H_

/* ---- 車輪の向き ---- */
/* 前進のときの、向きのピンの値。前進で後ろに回る車輪は、0 と 1 を入れ替える */
#define STEPPER_LEFT_DIR_FORWARD_HIGH   1   /* 左の車輪 */
#define STEPPER_RIGHT_DIR_FORWARD_HIGH  1   /* 右の車輪。2026-12-24 に実機で確認 */

/* 左右の車輪の進み方の差。同じパルス数で、右が左よりこの割合だけ短く進む（まっすぐのはずが右へ曲がるとき +）。
 * 壁の補正なしで L [mm] 進んで右へ y [mm] ずれたら、2 * y * TREAD_MM / (L * L) */
#define WHEEL_DIFF              0.0017f /* 2026-12-25: 540mm を 8 回走らせて決めた（補正なしで右へ平均 約 3mm、1 回ごとに ±3mm ばらつく） */

/* ---- サーボの基準（合わせ方は docs/arm-tuning.md） ---- */
#define ARM_LOWER_ZERO          700   /* φ = 0（腕が前に水平）のときのサーボ1 の角度。2026-12-24 に合わせた（真上 A1 = -200） */
#define ARM_LOWER_SIGN          (-1)  /* 腕を上げるとサーボ1 の角度が減るなら -1（確認済み） */
#define ARM_UPPER_ZERO          (-1000)  /* ψ = 0（口が腕に直角）のときのサーボ2 の角度。同じ日（口が真上 A2 = -100） */
#define ARM_UPPER_SIGN          1     /* 口が前・上へ回るとサーボ2 の角度が増えるなら 1（確認済み） */

/* ---- 壁センサ ---- */
/* 壁があるとみなす値。壁があるときとないときの、中間くらいにする */
#define IR_WALL_LEFT            600     /* 左（ir_l） */
#define IR_WALL_RIGHT           600     /* 右（ir_r） */
#define IR_WALL_FRONT           1500    /* 前（ir_fl, ir_fr） */

/* 区画の境目を 13mm 過ぎたところ（WALL_SIDE_READ_MM）で、入っていく区画の前の壁があるとみなす値。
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

/* ---- カメラの位置（車軸の真ん中からレンズまで [mm]） ---- */
/* 上基板の左前に固定してある。2026-12-25 に測った（床からの高さは約 72mm） */
#define AUTO_CAM_AHEAD_MM       70.0f   /* 前へ */
#define AUTO_CAM_LEFT_MM        27.0f   /* 左へ（右にあるときは負の値） */

#endif /* INC_ROBOT_AUTO_H_ */
