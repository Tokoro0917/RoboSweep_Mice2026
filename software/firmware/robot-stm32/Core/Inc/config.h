/*
 * config.h
 *
 * 機体のパラメータ。調整するときは、基本的にこのファイルだけを書き換える。
 * 壁センサのしきい値だけは、機体ごとの sensor_auto.h / sensor_remote.h に書く。
 *
 * 単位: 距離 mm / 速度 mm/s / 加速度 mm/s^2 / 角度 deg / 角速度 deg/s / 時間 ms
 * 向き: 前が +、左回りが +
 */

#ifndef INC_CONFIG_H_
#define INC_CONFIG_H_

/* ================================================================== */
/* 動かし方（自律機とリモコン機はハードが同じ。プログラムだけ変える）       */
/* make flash-auto / flash-remote なら、ここを書き換えなくてよい            */
/* ================================================================== */
#define ROBOT_MODE_REMOTE       0   /* リモコンで操作する */
#define ROBOT_MODE_AUTO         1   /* 自律で動く（app_auto.c） */
#ifndef ROBOT_MODE   /* make flash-auto などで外から決められる */
#define ROBOT_MODE              ROBOT_MODE_REMOTE
#endif

/* ================================================================== */
/* 制御周期                                                            */
/* ================================================================== */
/* TIM6 の割り込み周期（tim.c / MySWEEP1.ioc で 1kHz に設定） */
#define CONTROL_HZ              1000
#define CONTROL_DT              (1.0f / CONTROL_HZ)

/* ================================================================== */
/* 機体の寸法（要確認：実機で測る）                                      */
/* ================================================================== */
#define TIRE_DIAMETER_MM        53.0f
#define TREAD_MM                85.0f   /* 左右のタイヤの間隔 */
#define CELL_MM                 180.0f  /* 迷路 1 区画 */

/* ================================================================== */
/* ステッピングモーター（PKE243A-L + SLA7073MPRT）                       */
/* ================================================================== */
/* 1 パルスで回る角度（PKE243A は 1.8deg。SLA7073 をハーフステップと想定） */
#define STEP_ANGLE_DEG          0.9f

/* パルス用タイマーのクロック
 *   TIM3: APB1 タイマー 90MHz  / 8  = 11.25MHz
 *   TIM8: APB2 タイマー 180MHz / 16 = 11.25MHz */
#define STEP_TIMER_HZ           11250000.0f

/* 出せるいちばん遅い速度（ARR=65535 のとき約 71.5mm/s）。これより遅いと止める */
#define WHEEL_MIN_SPEED         72.0f

/*
 * 車輪とピンの組み合わせ（要確認）
 * ------------------------------------------------------------
 * .ioc のピン名は PC8 = MOTOR_CLOCK_R、PC9 = MOTOR_CLOCK_L。
 * 動作していた前のプログラムは PC8 側を「左」と呼んでいたが、旋回と壁制御の
 * 向きから考えると、前のプログラムの左右の名前がそっくり逆で、実物は
 * .ioc のピン名どおりと思われる。
 *
 * このプログラムでは .ioc のピン名どおり（PC8 = 右、PC9 = 左）にしている。
 * パルスと回転方向ピンの組み合わせは、前のプログラムと同じ
 * （右 = PC8 + PB15、左 = PC9 + PB14）。
 * 実機で「前進で両輪が前に回る」「左回りの指令で左に回る」を確かめ、
 * 違っていたら下の値を変える。
 */
#define STEPPER_SWAP_WHEELS             0   /* 1 にすると左右を入れ替える */
#define STEPPER_RIGHT_DIR_FORWARD_HIGH  0   /* 右（PB15）: 前進のときの値 */
#define STEPPER_LEFT_DIR_FORWARD_HIGH   1   /* 左（PB14）: 前進のときの値 */

/* ================================================================== */
/* 走行                                                                */
/* ================================================================== */
/* 止まった状態からいきなり出してよい速さ（脱調しない範囲） */
#define MOTION_START_SPEED      100.0f  /* mm/s */
#define MOTION_TURN_START_SPEED 100.0f  /* deg/s（車輪では約 74mm/s） */

/* ================================================================== */
/* 赤外線の壁センサ                                                     */
/* ================================================================== */
/* ADC の並び: [0]=電池(PC4) [1]=SENSOR_1(PC3) [2]=SENSOR_2(PC2) [3]=SENSOR_3(PC1) [4]=SENSOR_4(PC0)
 * SENSORLED_1 で SENSOR_1,2、SENSORLED_2 で SENSOR_3,4 の LED が光る。
 * 前のプログラムは SENSOR_2 を「左」、SENSOR_3 を「右」と呼んでいたが、
 * 車輪と同じ理由で実物は逆（SENSOR_2 = 右）と思われる。要確認。 */
#define IR_FRONT_RIGHT          0   /* SENSOR_1 */
#define IR_RIGHT                1   /* SENSOR_2 */
#define IR_LEFT                 2   /* SENSOR_3 */
#define IR_FRONT_LEFT           3   /* SENSOR_4 */

/* LED を切り替えてから ADC で測るまでの待ち時間 [us] */
#define IR_SETTLE_US            20

/* センサの値は機体ごとに違うので、しきい値（IR_WALL_*、IR_CENTER_*、IR_FRONT_TOO_NEAR、IR_HAND）は
 * 機体ごとのファイルに書く。書き込むプログラム（ROBOT_MODE）で自動で切り替わる */
#if ROBOT_MODE == ROBOT_MODE_AUTO
#include "sensor_auto.h"
#else
#include "sensor_remote.h"
#endif

/* 1 回の測定でこれ以上増えたら、壁の切れ目などで値が跳ねたとみなして使わない */
#define IR_JUMP_LIMIT           100

/* 横の壁制御（PD）。出力は左右の車輪の速度差の半分 [mm/s] */
#define WALL_KP                 0.02f
#define WALL_KD                 0.0f
#define WALL_REF_SPEED          300.0f  /* この速度のときにゲインが 1 倍 */
#define WALL_MAX_CORRECTION     60.0f   /* 補正の上限 [mm/s] */

/* ================================================================== */
/* 電池                                                                */
/* ================================================================== */
/* 分圧比（回路図・ネットリストで R4 = 100k、R5 = 22k を確認済み） */
#define BATTERY_DIVIDER         ((100.0f + 22.0f) / 22.0f)
/* ならした電圧がこれ以下の状態が 1 秒続いたら、LED を全部点滅させて知らせる
 * （3S Li-Po を想定）。一度知らせたら、電源を切るまで点滅を続ける。 */
#define BATTERY_LOW_V           11.1f
/* 電圧をならす時間 [ms]。ADC の値は 1 回ごとに 0.5V ほどぶれるため */
#define BATTERY_FILTER_MS       1000.0f

/* ================================================================== */
/* リモコン                                                            */
/* ================================================================== */
#define REMOTE_SPEED            300.0f  /* mm/s */
#define REMOTE_ACCEL            1000.0f /* mm/s^2 */
#define REMOTE_TURN_SPEED       200.0f  /* deg/s */
#define REMOTE_TURN_ACCEL       1000.0f /* deg/s^2 */
#define REMOTE_WALL_CONTROL     1       /* 前進中に横の壁で補正する */

/* カメラの結果がこれより古ければ使わない [ms] */
#define BALL_TIMEOUT_MS         300

/* 受信用 ESP32 から何も届かない時間がこれを超えたら止まる。0 で無効 */
#define LINK_TIMEOUT_MS         500

/* ================================================================== */
/* 自律走行（ROBOT_MODE_AUTO のときだけ使う）                           */
/* ================================================================== */
/*
 * 区画の座標 (x, y) は 0〜15。フィールドの角の 1 つを (0, 0) にし、
 * そこから x 方向・y 方向に数える（相手陣地は (15-x, 15-y) の点対称になる）。
 * 向きの番号: 0 = +x、1 = +y、2 = -x、3 = -y（左回りで 1 増える）。
 * 試合ごとに、公表されたスタート位置・ゲートの向き・ボールの位置に合わせて書き換える（規程 3-1、4-5）。
 */
/*
 * 自律機の台数と、この機体の番号。最終的には 2 台とも自律にする。
 *   1 台のとき: その 1 台がボールを全部取る
 *   2 台のとき: 1 台目（ID 0）と 2 台目（ID 1）で、スタート位置とボールを分ける。
 *               ESP32 どうしで今いる区画を伝え合い、もう 1 台がいる区画には入らない（app_auto.c）
 */
#ifndef AUTO_ROBOT_COUNT   /* テストで外から変えられるようにしている */
#define AUTO_ROBOT_COUNT        1
#endif
#ifndef AUTO_ROBOT_ID
#define AUTO_ROBOT_ID           0
#endif

/* スタート区画と、そこでゲートの方を向いた向き（要設定） */
#ifndef AUTO_START_X
#if AUTO_ROBOT_ID == 0
#define AUTO_START_X            0
#define AUTO_START_Y            0
#define AUTO_START_DIR          1
#else
#define AUTO_START_X            0
#define AUTO_START_Y            15
#define AUTO_START_DIR          3
#endif
#endif

/* 自分の陣地のボールの区画（要設定）。どの機体もボールの区画は通らない（ボールを押さないため） */
#define AUTO_BALL_COUNT         2
#define AUTO_BALLS              { { 2, 5 }, { 5, 2 } }
/* 2 台のとき、それぞれのボールを取る機体の番号（AUTO_BALLS と同じ順）。1 台のときは全部取る */
#define AUTO_BALL_OWNER         { 1, 0 }

/* 投げたあとに見回す（サーボ2 に付けたカメラで、相手が投げ込んだボールなどを探す） */
#define AUTO_SCAN_ENABLE        1
#define AUTO_SCAN_LOOK_MS       600   /* 1 方向でカメラの結果を集める時間 */
#define AUTO_CAM_AHEAD_MM       52.0f /* 見回す姿勢で、カメラが車軸より前にある距離（CAD から。要確認） */
#define AUTO_MAX_BALLS          8     /* ねらうボールの数の上限（最初のボール + 見つけたボール） */

/* もう 1 台の自律機（AUTO_ROBOT_COUNT が 2 のとき） */
#define PEER_TIMEOUT_MS         500   /* これより長く位置が届かなければ、もう 1 台はいないものとする */
#define AUTO_SEND_INTERVAL_MS   100   /* 自分の位置を送る間隔（変わったときはすぐ送る） */
#define AUTO_PEER_WAIT_MS       3000  /* 行きたい区画にもう 1 台がいるとき、これだけ待っても空かなければ回り道する */

/* スタートゲート: 前に壁（ゲート）が見えている状態から、見えなくなってこの時間たったら走り出す */
#define AUTO_GATE_SEEN_MS       500   /* まずゲートがこの時間見えていること */
#define AUTO_GATE_OPEN_MS       300

/* 区画を走る速さ */
#define AUTO_SPEED              300.0f  /* mm/s */
#define AUTO_ACCEL              1000.0f /* mm/s^2 */
#define AUTO_TURN_SPEED         270.0f  /* deg/s */
#define AUTO_TURN_ACCEL         1500.0f /* deg/s^2 */

/*
 * ボールの区画の隣の区画の中央から、ボールの方へ進んでからつかむ距離（要確認）。
 * CAD では、つかむ姿勢のボールの中心は車軸から約 119mm 前 → 180 - 119 = 61mm。
 */
#define AUTO_APPROACH_MM        61.0f

/* ================================================================== */
/* 迷路の探索（ROBOT_MODE_REMOTE で EXPLORE_ENABLE が 1 のとき。app_explore.c） */
/* ================================================================== */
/* 1 = 手をかざすと探索を始める（練習用。make flash-explore）。
 * 試合では必ず 0 にする。スタートゲートが開いたときに、手を離したと間違えて走り出すことがある */
#ifndef EXPLORE_ENABLE
#define EXPLORE_ENABLE          0
#endif

/* スタートの区画と向きは AUTO_START_* を使う */

/* 区画を移る回数の上限（地図がおかしくなって走り続けるのを防ぐ） */
#define EXPLORE_MAX_MOVES       1000

/* 1 区画進むとき（区画ごとに止まる） */
#define EXPLORE_SPEED           250.0f  /* mm/s */
#define EXPLORE_ACCEL           1000.0f /* mm/s^2 */
#define EXPLORE_WALL_CONTROL    1       /* 横の壁で補正する */
/* その場で回るとき */
#define EXPLORE_TURN_SPEED      180.0f  /* deg/s */
#define EXPLORE_TURN_ACCEL      720.0f  /* deg/s^2 */
/* 止まってから壁を見るまでの待ち時間（車体の揺れが収まるのを待つ） */
#define EXPLORE_SETTLE_MS       100

/* スタートの合図: 前のセンサ 2 つに手をかざして EXPLORE_HAND_HOLD_MS 待ち、手を離すと、
 * EXPLORE_START_DELAY_MS 後に走り出す。手が近いときの値 IR_HAND は sensor_remote.h */
#define EXPLORE_HAND_HOLD_MS    500
#define EXPLORE_START_DELAY_MS  1000

/* ================================================================== */
/* アーム（RS204MD）  角度は 0.1deg 単位、時間は 10ms 単位               */
/* ================================================================== */
#define SERVO_ID_LOWER          1   /* 根元 */
#define SERVO_ID_UPPER          2   /* 先端 */

/* 腕をまっすぐ上に伸ばした姿勢を 0 度にするための補正 [0.1deg]。
 * サーボに送るときに足す。ホーンの歯の刻みで合わせきれないずれを、ここで合わせる。
 * 先端はプラスで後ろへ倒れる。0 度で前に傾くなら増やし、後ろに傾くなら減らす。 */
#define SERVO_OFFSET_LOWER      -50   /* 0 度で約 5 度前に倒れた。根元はプラスで前へ倒れる */
#define SERVO_OFFSET_UPPER      100   /* 0 度で約 10 度前に傾いた */

/* つかむ: 先端・根元を下ろす → 待つ → ファン ON */
#define ARM_CATCH_UPPER         500
#define ARM_CATCH_LOWER         1500
#define ARM_CATCH_TIME          50
#define ARM_CATCH_WAIT_MS       1000

/* ホーム: 根元を少し上げる → 待つ → 先端 0 度・根元 45 度（後ろへ寝かせない）、ファン OFF */
#define ARM_HOME_LOWER_FIRST    450
#define ARM_HOME_FIRST_WAIT_MS  500
#define ARM_HOME_UPPER          0
#define ARM_HOME_LOWER          450   /* 腕を後ろへ寝かせると、上基板のバッテリーケースに当たる（CAD での推定）。45° 以上にする */
#define ARM_HOME_TIME           150
#define ARM_HOME_WAIT_MS        1500

/* 見回す: 腕を約 85° に上げ、吸着ユニットを後ろへ倒す（CAD からの推定。要確認） */
#define ARM_SCAN_UPPER          1000
#define ARM_SCAN_LOWER          900
#define ARM_SCAN_TIME           75
#define ARM_SCAN_WAIT_MS        1000

/* 投げる: 構える → 待つ → 先端を振る → 少し待つ → 根元を振る */
#define ARM_THROW_READY_UPPER   1000
#define ARM_THROW_READY_LOWER   450
#define ARM_THROW_READY_TIME    75
#define ARM_THROW_READY_WAIT_MS 1000
#define ARM_THROW_UPPER         800
#define ARM_THROW_UPPER_WAIT_MS 50
#define ARM_THROW_LOWER         1200
#define ARM_THROW_TIME          10
#define ARM_THROW_END_WAIT_MS   300

/* ================================================================== */
/* 吸引ファン（TIM4_CH4 = PB9）                                         */
/* ================================================================== */
/* ON のときの強さ [%]（0〜100）。全力（100）にはしない */
#define FAN_POWER_PERCENT       10

/* PB9 が High のときファンが回る（上基板の Q5 は N-MOSFET、IRLML6344）。
 * PWM は 1kHz（TIM4 は 90MHz ÷ 900 ÷ 100）。1 周期 100 カウントなので、比較値 = % になる。
 * 速くしすぎると、上基板（初版）のゲートの抵抗 4.7k で MOSFET の切り替えが間に合わず熱を持つ */
#define FAN_PWM_PRESCALER       899
#define FAN_PWM_PERIOD          100
#define FAN_PWM_ON              FAN_POWER_PERCENT
#define FAN_PWM_OFF             0

/* ================================================================== */
/* ログ（USART2、115200bps）                                           */
/* ================================================================== */
#ifndef LOG_ENABLE   /* テストで外から変えられるようにしている */
#define LOG_ENABLE              1
#endif
#define LOG_INTERVAL_MS         100

#endif /* INC_CONFIG_H_ */
