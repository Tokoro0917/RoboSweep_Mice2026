/*
 * config.h
 *
 * 機体のパラメータ。調整するときは、基本的にこのファイルだけを書き換える。
 * 機体ごとに違う値（車輪の向き・サーボの基準・壁センサのしきい値）だけは、robot_auto.h / robot_remote.h に書く。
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
/* 1 = 迷路の探索（app_explore.c）を使う。練習用で、make flash-explore なら外から決まる。
 * 試合では必ず 0 にする。スタートゲートが開いたときに、手を離したと間違えて走り出すことがある */
#ifndef EXPLORE_ENABLE
#define EXPLORE_ENABLE          0
#endif

/* 1 = 自律走行の練習（make flash-catch）。本体のスイッチ（S5 か S6）で出発し、ボール 1 個をつかんだら、持ったまま止まる。
 * どのボタンでも止まる。試合では必ず 0 にする */
#ifndef AUTO_PRACTICE
#define AUTO_PRACTICE           0
#endif

/* どの機体に書き込むか。機体ごとに違う値を、robot_auto.h / robot_remote.h から読み込む。
 * 指定しなければ、自律と探索は自律機、リモコンはリモコン機。
 * 自律機をリモコンで動かすとき（make flash-remote-on-auto）は、外から ROBOT_BODY_AUTO に決める */
#define ROBOT_BODY_REMOTE       0
#define ROBOT_BODY_AUTO         1
#ifndef ROBOT_BODY
#if ROBOT_MODE == ROBOT_MODE_AUTO || EXPLORE_ENABLE
#define ROBOT_BODY              ROBOT_BODY_AUTO
#else
#define ROBOT_BODY              ROBOT_BODY_REMOTE
#endif
#endif
#if ROBOT_BODY == ROBOT_BODY_AUTO
#include "robot_auto.h"
#else
#include "robot_remote.h"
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
/* 2026-12-24 に、受信機が XIAO ESP32S3 の機体で測った（床で 540mm 前進、左右 2 回転ずつ） */
#define TIRE_DIAMETER_MM        51.8f
#define TREAD_MM                85.0f   /* 左右のタイヤの間隔（計算で使う値。左に回る角度から決めた） */
#define TREAD_RIGHT_TURN_MM     86.3f   /* その場で右に回るときだけ使う値。右は左より約 2% 回り足りないため */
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
 * 車輪とピンの組み合わせ（下基板のネットリストと部品の配置から決めた。実機で要確認）
 * ------------------------------------------------------------
 *   左の車輪 = PC8（パルス）+ PB14（向き）→ IC4 → J2（機体を上から見て、前を上にしたとき左）
 *   右の車輪 = PC9（パルス）+ PB15（向き）→ IC3 → J1（同じく右）
 * 注意: 基板と .ioc のピン名は PC8 = MOTOR_CLOCK_R、PC9 = MOTOR_CLOCK_L で、実物の左右と逆。
 * 前進のときの向きのピンの値（STEPPER_*_DIR_FORWARD_HIGH）は、機体ごとに robot_auto.h / robot_remote.h に書く。
 * 実機で「前進で両輪が前に回る」「左回りの指令で左に回る」を確かめ、違っていたら直す。
 */
#define STEPPER_SWAP_WHEELS             0   /* 1 にすると左右を（パルスと向きのピンを組にしたまま）入れ替える */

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
 * 左右と向きは、下基板の部品の配置と、機体全体の CAD のセンサーホルダーの向きから決めた。実機で要確認
 * （機体の左横だけに壁を置いて、ログの ir_l が増えれば正しい）。 */
#define IR_FRONT_LEFT           0   /* SENSOR_1 */
#define IR_LEFT                 1   /* SENSOR_2 */
#define IR_RIGHT                2   /* SENSOR_3 */
#define IR_FRONT_RIGHT          3   /* SENSOR_4 */

/* LED を切り替えてから ADC で測るまでの待ち時間 [us] */
#define IR_SETTLE_US            20

/* 壁があるかを、直近の何回の中央値で決めるか（奇数。1 回 2ms なので 11 で 22ms。
 * 自律走行で止まってから壁を見るまでの待ち時間 30ms より短くする） */
#define IR_MEDIAN_COUNT         11

/* 横のセンサは、車軸よりこれだけ前の壁を見ている（実機で測った）。
 * そのため、区画の中央で止まると、壁ではなく前の柱（中央から 90mm 先）の近くを見てしまう。
 * 柱は壁がなくても見えるので、柱の前後 IR_POST_SKIP_MM の間は、横の壁による補正をしない */
#define IR_SIDE_AHEAD_MM        77.0f
#define IR_POST_SKIP_MM         30.0f
/* 1 区画進む途中、これだけ進んだところで、入っていく区画の横の壁を読む（探索と自律走行）。
 * 横のセンサが、壁の真ん中を見ているとき */
#define WALL_SIDE_READ_MM       (CELL_MM - IR_SIDE_AHEAD_MM)

/* しきい値（IR_WALL_*、IR_CENTER_*、IR_FRONT_TOO_NEAR、IR_HAND）は、機体ごとに robot_auto.h / robot_remote.h に書く */

/* 1 回の測定でこれ以上増えたら、壁の切れ目などで値が跳ねたとみなして使わない */
#define IR_JUMP_LIMIT           100

/* 横の壁制御（PD）。出力は左右の車輪の速度差の半分 [mm/s] */
/* 横のずれは、真ん中の値がこの大きさになるようにそろえてから使う（WALL_KP はこの大きさのときの値） */
#define IR_CENTER_REF           2500.0f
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

/* 1 = ボールの区画を教えずに、迷路を回ってカメラで探す（make flash-search）。
 * PRACTICE_ENEMY_Y: y がこれ以上の区画を相手陣地とみなす。0 なら、本番と同じ点対称 */
#ifndef PRACTICE_SEARCH
#define PRACTICE_SEARCH         0
#endif
#ifndef PRACTICE_ENEMY_Y
#define PRACTICE_ENEMY_Y        0
#endif
/*
 * 練習版の速い走り方（S5 で始めたとき。S6 は今までどおり）。1 区画進む速さと、区画ごとに待つ時間だけを変える。
 * まっすぐ走ってきたときは、走っている間のカメラの結果で次の区画の先も見えているので、ボールらしいものが
 * なければ、右を向いて見直すのを省く。
 */
#define FAST_SPEED              400.0f  /* mm/s */
#define FAST_SETTLE_MS          50      /* 止まってから壁を見るまで */
#define FAST_LOOK_SETTLE_MS     80      /* まっすぐ走ってきたとき、止まってからカメラの結果を使い始めるまで */
#define FAST_LOOK_TURNED_MS     250     /* 回ったあと（回っている途中の画像の結果を捨てる） */
#define FAST_LOOK_FRAMES        3       /* この枚数を見て決める */
#define FAST_LOOK_MAX_MS        250     /* 枚数がそろわなくても、これだけ待ったら進む */
#define FAST_AHEAD_FROM_MM      60.0f   /* 走り始めてからこれだけ進んだあとの結果を使う */
#define FAST_AHEAD_FRAMES       4       /* 走っている間に、この枚数以上見えていれば信用する */
#define FAST_AHEAD_CM           45      /* これより近くに何か見えたら、省かずに見直す */

/*
 * スラローム（速い走り方で、通ったことのある区画を、止まらずに曲がる）
 * 区画の中央の SLALOM_IN_MM 手前で曲がり始め、曲がった向きの SLALOM_OUT_MM 先で曲がり終わる（下の速さと加速で模擬した値）。
 * 実機の合わせ方: 曲がったあと、曲がる前の向きで見て奥にずれるなら IN を増やす（早く曲がり始める）。
 * 曲がったあとに進みすぎて止まるなら OUT を増やす。どちらも 90 より小さくする
 */
#define SLALOM_ENABLE           1
/* 投げる場所: 未知の区画の先にあるかもしれない場所のほうが、（その道のり × 2 + この区画数）が
 * 知っている場所までより短いときだけ、そちらを試す（行き止まりのことも多いので、少し近いだけでは試さない） */
#define THROW_UNKNOWN_EXTRA     3
#define SLALOM_SPEED            250.0f  /* mm/s */
#define SLALOM_TURN_SPEED       200.0f  /* deg/s。内側の車輪は約 100mm/s になる */
#define SLALOM_TURN_ACCEL       1800.0f /* deg/s^2 */
#define SLALOM_ANGLE_DEG        90.0f
#define SLALOM_END_DEG          0.2f    /* 残りがこれ以下になったら曲がり終わり（1 パルスで約 0.3°） */
#define SLALOM_IN_MM            (86.8f - SLALOM_LATE_MM)   /* SLALOM_LATE_MM は、実機に合わせて遅らせる量（robot_*.h） */
#define SLALOM_OUT_MM           81.7f
#define SLALOM_ARC_MM           (SLALOM_SPEED * (SLALOM_ANGLE_DEG / SLALOM_TURN_SPEED + SLALOM_TURN_SPEED / SLALOM_TURN_ACCEL))   /* 曲がる間に進む道のり */
#define SLALOM_MAX_TURNS        3       /* これだけ続けて曲がったら、次の、前に壁がある曲がり角では止まって、壁に当てて位置を合わせる */
#define SLALOM_HARD_TURNS       6       /* 前に壁がなくても、これだけ曲がったら止まる */

#define AUTO_REST_MS            60    /* 止まってカメラで見る間、これだけたったら車輪の電流を切る（熱と電池のため）。次に動くときに自動で入る */
#define AUTO_START_DELAY_MS     3000  /* 本体のスイッチを離してから動き出すまで（手を離す時間） */
#define AUTO_SEARCH_LOOK_MS     400   /* 初めて入る区画の前で、カメラの結果を集める時間（AUTO_SCAN_SETTLE_MS 待ってから） */
#define AUTO_SEARCH_TURN_DEG    20.0f /* 正面に見えなければ、これだけ右を向いてもう一度見る（カメラが左前にあり、手前の右のボールが画面から外れるため） */
#define AUTO_SEARCH_HITS        2     /* この回数以上見えたら、ボールがあるとする */

/* 自分の陣地のボールの区画（要設定）。どの機体もボールの区画は通らない（ボールを押さないため） */
#if AUTO_PRACTICE
#ifndef PRACTICE_BALL_X   /* make flash-catch BALL_X=3 BALL_Y=5 のように外から決める */
#define PRACTICE_BALL_X         2
#define PRACTICE_BALL_Y         2
#endif
#ifndef PRACTICE_THROW_X  /* つかんだあと、この区画から PRACTICE_THROW_DIR の向きへ投げる。-1 なら投げずに持ったまま止まる */
#define PRACTICE_THROW_X        (-1)
#define PRACTICE_THROW_Y        (-1)
#define PRACTICE_THROW_DIR      1
#endif
#define AUTO_BALL_COUNT         1
#define AUTO_BALLS              { { PRACTICE_BALL_X, PRACTICE_BALL_Y } }
#else
#define AUTO_BALL_COUNT         2
#define AUTO_BALLS              { { 2, 5 }, { 5, 2 } }
#endif
/* 2 台のとき、それぞれのボールを取る機体の番号（AUTO_BALLS と同じ順）。1 台のときは全部取る */
#if AUTO_PRACTICE
#define AUTO_BALL_OWNER         { 0 }
#else
#define AUTO_BALL_OWNER         { 1, 0 }
#endif

/* 投げたあとに見回す（カメラで、相手が投げ込んだボールなどを探す） */
#define AUTO_SCAN_ENABLE        1
#define AUTO_SCAN_LOOK_MS       600   /* 1 方向でカメラの結果を集める時間 */
#define AUTO_SCAN_SETTLE_MS     300   /* 回り終わってから結果を使い始めるまで（回っている途中の画像の結果と、腕の揺れを捨てる） */
#define AUTO_SCAN_STEP_DEG      45    /* 見回すときに 1 回で回る角度。90 だと斜めの区画が画角（約 ±35°）に入らない。90 の約数にする */
/*
 * つかめたかの確かめ: つかんで区画の中央へ下がったら、ボールを持ったまま（ファン ON）見回す姿勢にして前を見る。
 * 前の区画にボールがまだ見えたら、つかみ損ねたので、腕をホームへ戻して（ファン OFF）つかみ直す。
 * 持っているボールと吸着ユニットがカメラの見える範囲に入ると、つかめたのに「つかみ損ねた」と間違える。
 * カメラを上基板の左前に付けた機体（robot_auto.h）では、写り込まないことを 2026-12-25 に確かめた
 */
#define AUTO_CATCH_CHECK        1
#define AUTO_CATCH_CHECK_MS     500   /* 結果を集める時間（AUTO_SCAN_SETTLE_MS 待ってから） */
#define AUTO_CATCH_CHECK_CM     20    /* これより近くに見えたら、つかみ損ねた。前の区画のボールはカメラから約 11cm、その先の区画は約 29cm なので、その間 */
#define AUTO_CATCH_CHECK_SIDE_MM 80.0f /* 機体の中心の線から左右にこれより近いとき [mm]。区画の半分（90mm）より少し内側 */
/* 見回しで見つけたボールは、隣の区画でボールの方を向いたら、近づく前に腕を上げて前の区画にボールがあるか見る。
 * 見えなければ見間違い（区画の取り違えなど）として、あきらめる（あとの見回しでまた見つけたら拾う） */
#define AUTO_FOUND_CONFIRM      1
/*
 * 壁当てでの位置合わせ（AUTO_ALIGN）: 機体の前後の縁（上下の基板）はまっすぐなので、壁に軽く押し当てると、
 * 向きと距離が同時に合う。当てたら、決まった距離だけ戻って区画の中央に着く。
 *   いつ: スタート（後ろの壁）、前に壁がある区画に着いたとき、つかんだあと、投げる前
 * センサの値は、壁があるかと、壁までのおおよその距離だけに使う（右前の値は変わりやすく、向き合わせに使うと 10° ずれたことがある）
 */
#define WALL_HALF_MM            6.0f    /* 壁の厚さの半分 */
#define BODY_FRONT_MM           65.0f   /* 車軸から前の縁まで（CAD。幅 50mm） */
#define BODY_REAR_MM            53.0f   /* 車軸から後ろの縁まで（CAD。幅 90mm） */
#define TOUCH_FRONT_MM          (CELL_MM / 2.0f - WALL_HALF_MM - BODY_FRONT_MM)   /* 区画の中央から、前の壁に当たるまで */
#define TOUCH_REAR_MM           (CELL_MM / 2.0f - WALL_HALF_MM - BODY_REAR_MM)    /* 同じく、後ろの壁に当たるまで */
#define ALIGN_SPEED             150.0f  /* 当てるときの速さ [mm/s]。80 だとモーターが共振しやすい速さに入る */
#define ALIGN_PUSH_MM           15.0f   /* 前の壁に当たってから、さらに押す距離（向きをそろえる）。押す間は空回りするので短くする */
#define ALIGN_PUSH_TILT_MM      15.0f   /* 傾いて見えるときに、前の壁へ押す量を足す上限 */
#define ALIGN_PUSH_REAR_MM      30.0f   /* 後ろにはセンサがないので、多めに押す */
#define ALIGN_TRIES             3       /* 中央に戻って前のセンサの値が低ければ、当て直す回数 */
#define ALIGN_NO_WALL           450     /* 左前がこれより小さければ、壁がない（壁がないときは 390 以下） */
#define ALIGN_OK_LEFT           3300    /* 中央に着いていれば、左前はこれより大きい */
/* 中央より大きく手前で止まると、壁があっても IR_WALL_FRONT に届かない。左右ともこの値以上なら、壁があるとみなす（約 75mm 手前まで）。
 * 実機: 約 70mm 手前で 698〜964 / 403〜595、壁がないときは 340 / 200 以下 */
#define ALIGN_FAR_LEFT          520
#define ALIGN_FAR_RIGHT         280
/* 運ぶ間はファンを止める。構える姿勢では口が上を向いていて、ボールは吸い口に載っている。0 なら回し続ける */
#define AUTO_CARRY_FAN_OFF      1
/* 投げる前に、区画の中央からこれだけ前（投げる向き）へ進み、投げたら中央へ戻る。壁まで近づいて、壁を越えやすくする。
 * 投げるとき、腕の先は車軸の 104mm 前まで出る（CAD）。120mm なら、先の壁の手前に約 40mm 残り、相手陣地の上には出ない */
#define AUTO_THROW_AHEAD_MM     120.0f
#define AUTO_THROW_FAN_MS       800   /* 投げる前に、もう一度ファンを回して待つ時間 */
#define AUTO_CATCH_RETRY        2     /* つかみ直す回数。それでもだめならそのボールはあきらめる */
#define AUTO_MAX_BALLS          8     /* ねらうボールの数の上限（最初のボール + 見つけたボール） */

/* もう 1 台の自律機（AUTO_ROBOT_COUNT が 2 のとき） */
#define PEER_TIMEOUT_MS         500   /* これより長く位置が届かなければ、もう 1 台はいないものとする */
#define AUTO_SEND_INTERVAL_MS   100   /* 自分の位置を送る間隔（変わったときはすぐ送る） */
#define AUTO_PEER_WAIT_MS       3000  /* 行きたい区画にもう 1 台がいるとき、これだけ待っても空かなければ回り道する */

/* スタートゲート: 前に壁（ゲート）が見えている状態から、見えなくなってこの時間たったら走り出す */
#define AUTO_GATE_SEEN_MS       500   /* まずゲートがこの時間見えていること */
#define AUTO_GATE_OPEN_MS       300

/* 区画を走る速さ */
#if AUTO_PRACTICE   /* 練習では、実機で確かめた探索と同じ速さにする */
#define AUTO_SPEED              EXPLORE_SPEED
#define AUTO_ACCEL              EXPLORE_ACCEL
#define AUTO_TURN_SPEED         EXPLORE_TURN_SPEED
#define AUTO_TURN_ACCEL         EXPLORE_TURN_ACCEL
#define AUTO_SETTLE_MS          EXPLORE_SETTLE_MS
#else
#define AUTO_SPEED              300.0f  /* mm/s */
#define AUTO_ACCEL              1000.0f /* mm/s^2 */
#define AUTO_TURN_SPEED         270.0f  /* deg/s */
#define AUTO_TURN_ACCEL         1500.0f /* deg/s^2 */
#define AUTO_SETTLE_MS          30      /* 止まってからセンサの値が落ち着くのを待つ時間 */
#endif

/*
 * ボールの区画の隣の区画の中央から、ボールの方へ進んでからつかむ距離（要確認）。
 * CAD では、つかむ姿勢（腕 30°・吸着ユニット -19°）のボールの中心は車軸から約 114mm 前 → 180 - 114 = 66mm。
 * 機体の前の端は車軸から 65mm なので、ボール（後ろの端が車軸から約 76mm）とは約 11mm あく。
 */
/* 吸い口は、車軸から CELL_MM - AUTO_APPROACH_MM 前に下りるとみなす。吸い口がボールより奥に下りる（ボールが機体に近すぎる）なら減らす。
 * 2026-12-26: 実測では車軸から約 115mm 前（腕 30°）、腕 26° ではそれより約 3mm 手前（計算）= 68。
 * 走らせると奥に下りていたので、6mm 減らしてある */
#define AUTO_APPROACH_MM        62.0f
/* ボールは区画の真ん中からずれていることが多いので、隣の区画で止まってカメラで位置を測り、
 * 吸い口の正面に来るように回って、測った距離だけ進む。0 なら、いつも AUTO_APPROACH_MM だけまっすぐ進む */
#define AUTO_AIM                1
#define AUTO_AIM_OK_DEG         2.0f    /* 向きのずれがこれより小さければ、回らずに進む */
#define AUTO_AIM_TRIES          3       /* 測って回るのをくり返す回数の上限 */
#define AUTO_AIM_SEARCH_DEG     20.0f   /* 見えないとき、右・左へこれだけ向いて探す（カメラが左前にあるので、手前の右にあるボールは画面から外れる） */
#define AUTO_AIM_MAX_DEG        30.0f   /* 回る角度の上限（合計） */
#define AUTO_AIM_MIN_MM         30.0f   /* 進む距離の下限と上限 */
#define AUTO_AIM_MAX_MM         115.0f
/* ボールまでの距離の計算。robot-receiver/ball_detect.h の画角（71°）と BALL_SIZE_EXTRA_PX に合わせる */
#define CAM_FOCAL_PX            112.2f
#define CAM_SIZE_EXTRA_PX       4.5f
#define BALL_RADIUS_MM          35.0f
/* ボールの引き込み: ファンを回したまま少し下がって、ボールを吸い口の真ん中に寄せる。
 * AUTO_PULL_DEG を 0 より大きくすると、そのあと左右にその角度だけ揺らす（6° で左右に約 12mm）。
 * 2026-12-26: 左右の位置が合うようになり、揺らすと吸い付いたボールがはがれることがあるので、0 にした */
#define AUTO_PULL_MM            (-8.0f) /* 前へ進むのが + */
#define AUTO_PULL_DEG           0.0f
#define AUTO_PULL_SPEED         100.0f  /* mm/s */
#define AUTO_PULL_TURN_SPEED    100.0f  /* deg/s */
#define AUTO_PULL_PAUSE_MS      100     /* 1 つの動きごとに止まる時間 */
#define AUTO_PULL_END_MS        500     /* 引き込みが終わってから持ち上げるまで */

/* ================================================================== */
/* 迷路の探索（ROBOT_MODE_REMOTE で EXPLORE_ENABLE が 1 のとき。app_explore.c） */
/* ================================================================== */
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
 * EXPLORE_START_DELAY_MS 後に走り出す。手が近いときの値 IR_HAND は robot_auto.h */
#define EXPLORE_HAND_HOLD_MS    500
#define EXPLORE_START_DELAY_MS  1000

/* 終わったあと・止めたあと、覚えた地図と走行の記録を、この間隔でくり返しログに出す
 * （ケーブルなしで走らせて、あとからつないで読めるように） */
#define EXPLORE_REPORT_MS       10000
#define EXPLORE_RECORD_COUNT    300     /* 記録する区画の数。超えた分は残さない */

/* ================================================================== */
/* アーム（RS204MD）  角度は 0.1deg 単位、時間は 10ms 単位               */
/* ================================================================== */
#define SERVO_ID_LOWER          1   /* 根元 */
#define SERVO_ID_UPPER          2   /* 先端 */

/*
 * 姿勢は CAD の角度で書く（0.1° 単位）。どれも、機体全体の CAD（hardware/cad/Mice_Sweep_full.step）で、
 * 姿勢と、姿勢から姿勢へ動く途中で、どこにも当たらないことを確かめた値（tools は hardware/arm/tools/check_arm_poses.py）。
 *   PHI（φ）: 腕の角度。サーボ1 の軸 → サーボ2 の軸 の向きが、前の水平から上へ何度か（900 = 真上、1800 = 後ろの水平）
 *   PSI（ψ）: 吸着ユニットの角度。腕に対する、吸着ユニットの口の向き。
 *             0 = 腕に直角（腕を前に水平にしたとき、口が真下を向く）。+ は口が前・上へ回る向き（+900 で口が腕の先を向く）
 * サーボに送る角度 = ZERO + SIGN × 姿勢の角度。ZERO と SIGN は機体ごとに 1 回合わせて、
 * robot_auto.h / robot_remote.h に書く（docs/arm-tuning.md）。
 */
#define ARM_LOWER(phi)          (ARM_LOWER_ZERO + ARM_LOWER_SIGN * (phi))
#define ARM_UPPER(psi)          (ARM_UPPER_ZERO + ARM_UPPER_SIGN * (psi))
#define ARM_SERVO_LIMIT         1500  /* サーボが動ける範囲 ±150° */

/* つかむ: ボールの上（構え）へ → 待つ → 吸着ユニットの向きはそのままで、腕を下ろしてボールにかぶせる → 待つ → ファン ON。
 * 構えを通らずに下ろすと、吸着ユニットの縁がボールを横から押す（CAD） */
#define ARM_CATCH_PRE_PHI       700
/* 腕を下ろす角度 ARM_CATCH_PHI は、機体ごとに robot_auto.h / robot_remote.h に書く。CAD では 30° で、吸着ユニットの口が
 * 機体の前 約 1.4cm の床のボールにかぶさる（後ろ側を 11° 下げた向き） */
#define ARM_CATCH_PSI           (-190)  /* -22.5° より下へ回すと、吸着ユニットがカメラの台に当たる（CAD。余裕 3.5°） */
#define ARM_CATCH_PRE_TIME      50
#define ARM_CATCH_PRE_WAIT_MS   500
#define ARM_CATCH_TIME          50
#define ARM_CATCH_WAIT_MS       1000
#define ARM_CATCH_SUCK_MS       1000  /* ファンを回してから、吸い付くのを待つ時間。ないと、吸い付く前に持ち上げてしまう（2026-12-25 実機） */

/* ホーム（走るとき）: 腕をほぼ真上に立て、吸着ユニットの口を上へ。床から 55mm より下に、機体の外へ出る物がない
 * （その場で回っても壁に当たらない）。先に腕だけをホームの角度へ動かし、待ってから吸着ユニットを回す。ファン OFF */
#define ARM_HOME_PHI            900
#define ARM_HOME_PSI            900
#define ARM_HOME_TIME           100
#define ARM_HOME_FIRST_WAIT_MS  800
#define ARM_HOME_WAIT_MS        800

/* 見回す: 腕を 85° に上げ、吸着ユニットを後ろへ倒す。サーボ1 の下に付けたカメラ（下向き 10° の台）は、
 * 水平から 15° 下を向く（1 区画先のボールが画像に収まる）。吸着ユニットはカメラの見える範囲に入らない */
#define ARM_SCAN_PHI            850
#define ARM_SCAN_PSI            1000
#define ARM_SCAN_TIME           75
#define ARM_SCAN_WAIT_MS        1000

/* 運ぶ: 腕を後ろへ 45° 倒し、口をほぼ真上に向けてボールを載せる（140° より後ろへ倒すと、腕がバッテリーケースに当たる） */
#define ARM_CARRY_PHI           1350
#define ARM_CARRY_PSI           500
/* 投げる: 構える → 待つ → 先端と根元を同時に振る（先の速さが足し算になる）
 * 角度（ARM_THROW_READY_PHI / READY_PSI / PSI / PHI）は、機体ごとに robot_auto.h / robot_remote.h に書く */
#define ARM_THROW_READY_TIME    75
#define ARM_THROW_READY_WAIT_MS 1000
#define ARM_THROW_UPPER_WAIT_MS 0     /* 先端を振り始めてから、根元を振るまで。前は 50ms */
#define ARM_THROW_TIME          0     /* 0 = サーボの最高速（RS204MD）。前は 10（0.1 秒）。遠くへ飛ばすため（2026-12-24） */
#define ARM_THROW_END_WAIT_MS   300
/* 根元を振り始めてから、ファンを切るまで [ms]。ファンを回したままだとボールが離れない。
 * 切ってもインペラはすぐには止まらないので、まずは振り始めと同時（0）。
 * 振る前にボールが落ちるなら増やす（ARM_THROW_END_WAIT_MS まで） */
#define ARM_THROW_FAN_OFF_MS    0

/* ================================================================== */
/* 吸引ファン（TIM4_CH4 = PB9）                                         */
/* ================================================================== */
/* ON のときの強さ [%]（0〜100）。全力（100）にはしない */
#define FAN_POWER_PERCENT       20   /* 10% では吸う力が足りなかった（2026-12-24 リモコン機）。モーターは 7.4V 用なので、3S（最大 12.6V）では 55% 以下にする */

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
