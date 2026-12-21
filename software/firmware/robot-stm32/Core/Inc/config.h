/*
 * config.h
 *
 * 機体のパラメータ。調整するときは、基本的にこのファイルだけを書き換える。
 *
 * 単位: 距離 mm / 速度 mm/s / 加速度 mm/s^2 / 角度 deg / 角速度 deg/s / 時間 ms
 * 向き: 前が +、左回りが +
 */

#ifndef INC_CONFIG_H_
#define INC_CONFIG_H_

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

/* 壁があるとみなす値（要調整：ログを見て決める） */
#define IR_WALL_SIDE            1500
#define IR_WALL_FRONT           450

/* 区画の中央にいるときの横センサの値（要調整） */
#define IR_CENTER_LEFT          2500
#define IR_CENTER_RIGHT         2500

/* 1 回の測定でこれ以上増えたら、壁の切れ目などで値が跳ねたとみなして使わない */
#define IR_JUMP_LIMIT           100

/* 横の壁制御（PD）。出力は左右の車輪の速度差の半分 [mm/s] */
#define WALL_KP                 0.02f
#define WALL_KD                 0.0f
#define WALL_REF_SPEED          300.0f  /* この速度のときにゲインが 1 倍 */
#define WALL_MAX_CORRECTION     60.0f   /* 補正の上限 [mm/s] */
/* 前壁にこれより近いときは横の壁制御をしない */
#define IR_FRONT_TOO_NEAR       2500

/* ================================================================== */
/* 迷路の探索（app_maze.c / ctl_search.c / ctl_maze.c）                  */
/* ================================================================== */
/* 迷路の大きさ [区画] */
#define MAZE_SIZE_X             16
#define MAZE_SIZE_Y             16

/* 陣地の仕切り。x = MAZE_DIVIDER_X - 1 と MAZE_DIVIDER_X の間に、最初から壁があることにする。
 * 16 × 16 を左右半分に分けるなら 8。仕切りを入れないなら 0 */
#define MAZE_DIVIDER_X          8

/* スタートの区画と向き（MAZE_NORTH / EAST / SOUTH / WEST）。
 * 機体は、この区画の中央に、この向きで置く。左の陣地の左下なら (0, 0) で北向き */
#define MAZE_START_X            0
#define MAZE_START_Y            0
#define MAZE_START_DIR          MAZE_NORTH

/* 区画を移る回数の上限（地図がおかしくなって回り続けるのを防ぐ） */
#define MAZE_MAX_MOVES          1000

/* 1 区画進むとき（区画ごとに止まる） */
#define MAZE_SPEED              250.0f  /* mm/s */
#define MAZE_ACCEL              1000.0f /* mm/s^2 */
#define MAZE_WALL_CONTROL       1       /* 横の壁で補正する */

/* その場で回るとき */
#define MAZE_TURN_SPEED         180.0f  /* deg/s */
#define MAZE_TURN_ACCEL         720.0f  /* deg/s^2 */

/* 止まってから壁を見るまでの待ち時間（車体の揺れが収まるのを待つ） */
#define MAZE_SETTLE_MS          100

/* スタートの合図: 前のセンサ 2 つに手をかざして MAZE_HAND_HOLD_MS 待ち、手を離すと、
 * MAZE_START_DELAY_MS 後に探索を始める。IR_HAND は手が近いときの値（要調整） */
#define IR_HAND                 3000
#define MAZE_HAND_HOLD_MS       500
#define MAZE_START_DELAY_MS     1000

/* ================================================================== */
/* 電池                                                                */
/* ================================================================== */
/* 分圧比（回路図・ネットリストで R4 = 100k、R5 = 22k を確認済み） */
#define BATTERY_DIVIDER         ((100.0f + 22.0f) / 22.0f)
/* これより低い状態が 1 秒続いたら LED で知らせる（3S Li-Po を想定） */
#define BATTERY_LOW_V           10.8f

/* ================================================================== */
/* リモコン                                                            */
/* ================================================================== */
#define REMOTE_SPEED            300.0f  /* mm/s */
#define REMOTE_ACCEL            1000.0f /* mm/s^2 */
#define REMOTE_TURN_SPEED       200.0f  /* deg/s */
#define REMOTE_TURN_ACCEL       1000.0f /* deg/s^2 */
#define REMOTE_WALL_CONTROL     1       /* 前進中に横の壁で補正する */

/* 受信用 ESP32 から何も届かない時間がこれを超えたら止まる。0 で無効 */
#define LINK_TIMEOUT_MS         500

/* ================================================================== */
/* アーム（RS204MD）  角度は 0.1deg 単位、時間は 10ms 単位               */
/* ================================================================== */
#define SERVO_ID_LOWER          1   /* 根元 */
#define SERVO_ID_UPPER          2   /* 先端 */

/* つかむ: 先端・根元を下ろす → 待つ → ファン ON */
#define ARM_CATCH_UPPER         500
#define ARM_CATCH_LOWER         1500
#define ARM_CATCH_TIME          50
#define ARM_CATCH_WAIT_MS       1000

/* ホーム: 根元を少し上げる → 待つ → 両方 0 度、ファン OFF */
#define ARM_HOME_LOWER_FIRST    450
#define ARM_HOME_FIRST_WAIT_MS  500
#define ARM_HOME_UPPER          0
#define ARM_HOME_LOWER          0
#define ARM_HOME_TIME           150
#define ARM_HOME_WAIT_MS        1500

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
#define LOG_ENABLE              1
#define LOG_INTERVAL_MS         100

#endif /* INC_CONFIG_H_ */
