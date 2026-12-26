/*
 * app_auto.c
 *
 * 自律走行（説明は app_auto.h）。
 * 待つ処理（motion_wait など）は使わず、auto_loop() を呼ぶたびに少しずつ進める。
 * こうすると、待っている間も arm_update() やログが止まらない。
 */
#include "app_auto.h"

#include "config.h"
#include "drv_time.h"
#include "ctl_motion.h"
#include "ctl_wall.h"
#include "app_arm.h"
#include "drv_link.h"
#include "drv_switch.h"
#include "drv_fan.h"
#include "drv_ir.h"
#include "drv_stepper.h"
#include <math.h>
#if AUTO_PRACTICE
#include <stdio.h>
#endif

/* 何をしているか */
#if AUTO_SCAN_STEP_DEG <= 0 || 90 % AUTO_SCAN_STEP_DEG != 0
#error "AUTO_SCAN_STEP_DEG は 90 の約数（45 や 90）にする"
#endif

typedef enum {
	ST_WAIT_GATE,
	ST_PLAN,        /* 次にすることを決める */
	ST_TURN,        /* その場で回っている */
	ST_MOVE,        /* 1 区画進んでいる */
	ST_SETTLE,      /* 止まってからセンサの値が落ち着くのを待つ */
	ST_WAIT_PEER,   /* 次の区画にもう 1 台がいるので待っている */
	ST_APPROACH,    /* ボールの方へ少し進んでいる */
	ST_CATCH,       /* つかんでいる */
	ST_PULL,        /* 少し前へ進み、左右に揺らして、ボールを吸い口に寄せている */
	ST_LIFT,        /* 持ち上げている */
	ST_BACK,        /* 区画の中央へ戻っている */
	ST_UNAIM,       /* ボールの方へ回った分を、元の向きに戻している */
	ST_CONFIRM_ARM, /* 近づく前に、腕を上げて前の区画のボールを見る（位置を測る） */
	ST_CONFIRM_UP,
	ST_CONFIRM_LOOK,
	ST_AIM_TURN,    /* 測った位置を見て、ボールの方へ回っている */
	ST_CONFIRM_DONE,
	ST_CHECK_ARM,   /* つかめたかを見るために、ボールを持ったまま腕を上げている */
	ST_CHECK_LOOK,  /* 前の区画にボールが残っていないか、カメラで見ている */
	ST_CHECK_DONE,  /* 腕を戻している（つかめた: 構える姿勢へ / つかみ損ねた: ホームへ） */
	ST_THROW_READY, /* 投げる向きで止まり、ファンを回して待っている */
	ST_THROW,       /* 投げている */
	ST_HOME,        /* アームを戻している */
	ST_SCAN_ARM,    /* 見回す姿勢へ腕を上げている */
	ST_SCAN_LOOK,   /* カメラの結果を集めている */
	ST_SCAN_TURN,   /* 次の向きへ回っている */
	ST_SCAN_ALIGN,  /* 見回し終わって、区画の向きにそろえている */
	ST_SCAN_END,    /* 腕をホームへ戻している */
	ST_ALIGN_START, /* 壁当てでの位置合わせ: 壁に当て始める */
	ST_ALIGN_LOOK,  /* 壁に押し当てている */
	ST_ALIGN_END,   /* 区画の中央へ戻っている */
	ST_SEARCH_ARM,  /* ボールを探すために、見回す姿勢へ腕を上げている */
	ST_SEARCH_LOOK, /* 初めて入る区画の前で、ボールがないかカメラで見ている */
	ST_START_BACK,  /* スタート: 後ろの壁に当てている */
	ST_START_FWD,   /* スタート: 区画の中央へ出ている */
	ST_DONE,
	ST_STUCK,
	ST_THROW_END,   /* 投げ終わって、壁に当てるために腕を上げている */
} state_t;

/* 投げたあと、壁に当てて合わせてから次へ進む。1 個だけ投げて終わる練習（flash-catch）ではしない */
#define THROW_TOUCH     (AUTO_ALIGN && (!AUTO_PRACTICE || PRACTICE_SEARCH))

/* 何を目指しているか */
typedef enum {
	GOAL_BALL,      /* ボールの区画の隣へ */
	GOAL_THROW,     /* 投げる場所へ */
	GOAL_SEARCH,    /* まだ通っていない区画へ（ボールを探す） */
} goal_t;

static const int8_t BALLS[AUTO_BALL_COUNT][2] = AUTO_BALLS;
static const uint8_t BALL_OWNER[AUTO_BALL_COUNT] = AUTO_BALL_OWNER;

/* ねらうボール。最初は AUTO_BALLS、見回して見つけたボールを後ろに足していく */
static cell_t balls[AUTO_MAX_BALLS];
static uint8_t ball_by_camera[AUTO_MAX_BALLS];   /* 1 = カメラで見つけた（行けなければあきらめる） */
static int ball_count;
static int scan_k;             /* 見回しの何方向目か */
static int scan_off;           /* 見回しで、heading からさらに左へ回っている角度 [deg]（0 か AUTO_SCAN_STEP_DEG の倍数、90 未満） */
static float scan_angle0;      /* 見回しを始めたときの motion_angle() */
static int scan_turned;        /* 見回しで、ここまでに回るはずの角度 [deg] */
static int catch_retries;      /* つかみ直した回数（全部で。確認用） */
static int catch_given_up;     /* つかめずにあきらめたボールの数（確認用） */
static int found_rejected;     /* 見回しで見つけたが、近くで見るとなかったボールの数（確認用） */
static int catch_tries;        /* 今のボールをつかみ直した回数 */
static int fast;              /* 1 = 速い走り方（FAST_*。練習版を S5 で始めたとき） */
static int ahead_frames;      /* 今の区画へ走ってくる間に届いた、カメラの結果の数。回ったら 0 に戻す */
static int ahead_near;        /* そのうち、近くにボールらしいものが見えた数 */
static int look_frames;       /* 止まって見ている間に届いた数 */
static uint8_t look_seq;      /* 最後に数えた結果の番号 */
static int catch_missed;       /* つかみ損ねた（前の区画にボールが見えた） */
static int scan_seen;          /* この方向でボールが見えた */
static int8_t scan_deg;
static uint8_t scan_cm;
static int found_count;        /* カメラで見つけて足したボールの数 */

static state_t state;
static goal_t goal;
static int ball_index;
static uint8_t ball_done[AUTO_MAX_BALLS];
static int throws;
static cell_t pos;
static dir_t heading;
static dir_t turn_target;     /* ST_TURN のあと向く向き */
static state_t after_turn;    /* ST_TURN のあとにすること */
static uint32_t t0;
static cell_t next_cell;      /* 次に入る区画（もう 1 台に伝える） */
static cell_t temp_avoid;     /* もう 1 台をよけるために、しばらく通らない区画 */
static int temp_avoid_on;
static uint32_t retry_at;     /* ST_WAIT_PEER で、次に回り道を試してよい時刻 */
static uint32_t last_send;
static link_peer_t last_sent;
static int gate_seen;
static float move_from;       /* 1 区画進み始めたときの motion_distance() */
static float aim_angle0;      /* 測り始めたときの motion_angle()（区画の向き） */
static float aim_mm;          /* ボールの方へ進む距離 */
static int aim_seen;          /* ボールの位置を 1 回でも測れた */
static int aim_tries;
static uint32_t throw_at;     /* 投げる前に、最後に動いていた時刻 */
static int throw_step;        /* 投げる位置へ進む動きの、何番目か */
static float throw_ahead;     /* 投げるために、区画の中央から前へ進んだ距離 [mm] */
static int search_armed;      /* 探す姿勢への動きを始めた */
static int search_hits;       /* 前の区画にボールが見えた回数 */
static int search_step;       /* 0 = 正面を見ている、1 = 右を見ている、2 = 向きを戻している */
static float search_angle0;   /* 見始めたときの motion_angle() */
static cell_t search_clear;   /* カメラで見て、ボールがなかった区画（次に入ってよい） */
static int push_ok;           /* 1 = ほかに道がないので、投げ終わるまで、ボールを押して通ってもよい（見直さない） */
static int align_tries;
static int align_back;        /* 1 = 後ろの壁に当てる */
static float align_push;      /* 当てるために進んだ距離 */
static int recentered;        /* 今の区画で、もう位置合わせをした（または、する壁がない） */
static int align_next;        /* 位置合わせのあと、次に向いて合わせる向き（-1 = なし） */
static state_t align_then;    /* 位置合わせが全部終わったあとにすること（いつもは ST_PLAN） */
static int aim_search;        /* 見えないときに探した向きの数 */
static float aim_fwd, aim_left;   /* 車軸から見たボールの位置の合計（aim_n で割ると平均） */
static int aim_n;
static int pull_step;         /* ST_PULL の何番目の動きか */
static float pull_angle0;     /* 揺らし始めたときの motion_angle() */
static int side_read;         /* 入っていく区画の横の壁を読んだ */
static int path_cells;        /* 止まらずに進む区画の数。2 以上なら motion_path() で走っている */
static motion_seg_t path_segs[MOTION_PATH_MAX];
static int path_n;
static float ahead_from;      /* これだけ進んだあとのカメラの結果を、次の区画の確認に使う */
static cell_t path_end;       /* 止まる区画と、そのときの向き */
static dir_t path_dir;
/* つかんだあと（または出発のとき）、壁に当てて位置を合わせた向き。1 = 横（右・左の壁）、2 = 縦（前・後ろの壁）、3 = 両方 */
#define ALIGNED_BOTH    3
static int aligned;

static cell_t ball_cell(int i) {
	return balls[i];
}

void auto_init(void) {
	maze_init();
	pos.x = AUTO_START_X;
	pos.y = AUTO_START_Y;
	heading = (dir_t)(AUTO_START_DIR & 3);
	ball_index = 0;
	throws = 0;
	ball_count = AUTO_BALL_COUNT;
#if AUTO_PRACTICE
#if PRACTICE_SEARCH
	ball_count = 0;   /* どこにあるか知らない */
#endif
	maze_set_opponent_y(PRACTICE_ENEMY_Y);
	/* 相手陣地との間は、必ず壁で塞がれている（規程 2-4）。見に行かなくても、投げる場所を決められるようにする */
	for (int x = 0; PRACTICE_ENEMY_Y > 0 && x < MAZE_SIZE; x++) {
		maze_set_wall((cell_t){ (int8_t)x, PRACTICE_ENEMY_Y - 1 }, DIR_N, 1);
	}
#endif
	search_clear.x = search_clear.y = -1;
	found_count = 0;
	catch_retries = 0;
	catch_given_up = 0;
	found_rejected = 0;
	for (int i = 0; i < ball_count; i++) {
		balls[i].x = BALLS[i][0];
		balls[i].y = BALLS[i][1];
		ball_by_camera[i] = 0;
		/* 2 台のときは、もう 1 台が取るボールは最初から「済み」にしておく */
		ball_done[i] = (AUTO_ROBOT_COUNT >= 2 && BALL_OWNER[i] != AUTO_ROBOT_ID);
	}
	next_cell = pos;
	aligned = AUTO_ALIGN ? 0 : ALIGNED_BOTH;
	align_then = ST_PLAN;
	ahead_frames = ahead_near = 0;   /* 前の走行の分を使わない */
	recentered = 0;
	align_back = 0;
	throw_ahead = 0.0f;
	push_ok = 0;
	temp_avoid_on = 0;
	retry_at = 0;
	catch_tries = 0;
	last_send = 0;
	goal = GOAL_BALL;
	gate_seen = 0;
	t0 = time_ms();
	state = ST_WAIT_GATE;
	arm_home();   /* 電源を入れたあと、サーボのトルクを入れてアームをホームポジションにする */
	for (int i = 0; i < ball_count; i++) {
		maze_set_avoid(ball_cell(i), 1);   /* ボールを押さないように、ボールの区画は通らない */
	}
}

auto_status_t auto_status(void) {
	switch (state) {
	case ST_WAIT_GATE: return AUTO_WAIT_GATE;
	case ST_DONE:      return AUTO_DONE;
	case ST_STUCK:     return AUTO_STUCK;
	default:           return AUTO_RUNNING;
	}
}

cell_t auto_cell(void) { return pos; }
dir_t auto_heading(void) { return heading; }
int auto_throw_count(void) { return throws; }
int auto_ball_index(void) { return ball_index; }
int auto_found_count(void) { return found_count; }
int auto_catch_retry_count(void) { return catch_retries; }
int auto_catch_given_up(void) { return catch_given_up; }
int auto_found_rejected(void) { return found_rejected; }

static int same(cell_t a, cell_t b) {
	return a.x == b.x && a.y == b.y;
}

/* もう 1 台が今いる区画を返す（いなければ 0） */
static int peer_cell(cell_t *c, cell_t *next, uint8_t *id) {
	link_peer_t p;
	if (AUTO_ROBOT_COUNT < 2 || !link_peer(&p) || p.id == AUTO_ROBOT_ID) {
		return 0;
	}
	c->x = p.x;
	c->y = p.y;
	next->x = p.nx;
	next->y = p.ny;
	*id = p.id;
	return 1;
}

/*
 * 区画 n に入ってはいけないか。
 *   もう 1 台が n にいる、または n に入ろうとしていて、その機体の番号が小さい（番号が小さいほうが先）
 */
static int peer_blocks(cell_t n) {
	cell_t pc, pn;
	uint8_t id;
	if (!peer_cell(&pc, &pn, &id)) {
		return 0;
	}
	return same(pc, n) || (same(pn, n) && (int)id + 1 <= AUTO_ROBOT_ID);
}

/* 正面同士でにらみ合っている（相手が自分の区画に入ろうとし、自分は相手の区画に入ろうとしている） */
static int peer_head_on(cell_t n) {
	cell_t pc, pn;
	uint8_t id;
	return peer_cell(&pc, &pn, &id) && same(pc, n) && same(pn, pos);
}

/*
 * 壁を地図に書く。もう 1 台がいる隣の区画の側は、機体を壁と見間違えるので、壁に見えても書き込まない
 * （壁かもしれないし、もう 1 台かもしれない。分からないままにする）
 */
static void note_wall(cell_t c, dir_t d, int wall) {
	cell_t pc, pn;
	uint8_t id;
	if (wall && peer_cell(&pc, &pn, &id) && same(maze_neighbor(c, d), pc)) {
		return;
	}
	maze_set_wall(c, d, wall);
}

/*
 * 区画の中央で止まっているとき: 前の壁だけを見る。
 * 横のセンサは車軸の IR_SIDE_AHEAD_MM 前を見ていて、中央では柱の近くを見てしまうので、
 * 横の壁は区画に入る途中で読む（sense_sides()）。
 * スタートの区画など、横を読んでいない区画では「分からない」ままで、行くときに向いて確かめる（look()）。
 */
static void sense_front(void) {
	/* 中央より手前で止まると、壁があっても値が低い（壁当てで中央に合わせる） */
	int far = AUTO_ALIGN && ir_get_median(IR_FRONT_LEFT) >= ALIGN_FAR_LEFT && ir_get_median(IR_FRONT_RIGHT) >= ALIGN_FAR_RIGHT;
	note_wall(pos, heading, wall_front() || far);
	maze_mark_visited(pos);
}

/* 1 区画進む途中（WALL_SIDE_READ_MM 進んだところ）: 入っていく区画 next_cell の横の壁を見る */
static void sense_sides(void) {
	note_wall(next_cell, DIR_LEFT(heading), wall_left());
	note_wall(next_cell, DIR_RIGHT(heading), wall_right());
}

/* 自分の位置を送る（変わったとき、または AUTO_SEND_INTERVAL_MS ごと） */
static void send_self(uint32_t now) {
	if (AUTO_ROBOT_COUNT < 2) {
		return;
	}
	link_peer_t me = { AUTO_ROBOT_ID, pos.x, pos.y, next_cell.x, next_cell.y, (uint8_t)auto_status() };
	int changed = me.x != last_sent.x || me.y != last_sent.y || me.nx != last_sent.nx
			|| me.ny != last_sent.ny || me.status != last_sent.status;
	if ((changed || now - last_send >= AUTO_SEND_INTERVAL_MS) && link_send_self(&me)) {
		last_sent = me;
		last_send = now;
	}
}

static void start_state(state_t s);
static void aim_reset(void);
static void recenter(void);
static void face(dir_t d, state_t next);

/* ボールの場所を知らずに走っているとき、c に入る前にカメラで確かめる必要があるか（持っているボールは写らない） */
static int must_check(cell_t c) {
	return AUTO_PRACTICE && PRACTICE_SEARCH && !push_ok && !maze_visited(c) && !same(c, search_clear);
}

/* 投げる区画に着いた。先に、この区画の壁で位置と向きを合わせてから、向き d に投げる */
static void throw_to(dir_t d) {
	cell_t n = maze_neighbor(pos, d);
	if (AUTO_ALIGN && !recentered) {
		recenter();
	} else if (must_check(n) && !maze_avoided(n)) {
		face(d, ST_SEARCH_LOOK);   /* 前へ進んで投げるので、ボールがないか先に見る */
	} else {
		face(d, ST_THROW_READY);
	}
}

/* 向き d を向いてから next を始める。もう向いていればすぐ始める */
static void face(dir_t d, state_t next) {
	int diff = (d - heading) & 3;
	turn_target = d;
	after_turn = next;
	if (diff == 0) {
		start_state(next);
		return;
	}
	float angle = diff == 1 ? 90.0f : (diff == 3 ? -90.0f : 180.0f);
	motion_turn(angle, AUTO_TURN_SPEED, AUTO_TURN_ACCEL);
	ahead_frames = 0;   /* 向きが変わるので、走っている間に見た結果は使えない */
	state = ST_TURN;
}

/*
 * まだ見ていない側（スタート区画の後ろや、もう 1 台がいて見られなかった側）へ行きたいとき。
 * 向いて壁を見てから決め直す。もう 1 台がいるなら、いなくなるまで待つ（ST_MOVE が待つ）。
 */
static float push_distance(void);
static int peer_blocks(cell_t n);
static void look(dir_t d) {
	if (peer_blocks(maze_neighbor(pos, d))) {
		face(d, ST_MOVE);
	} else {
		face(d, ST_SETTLE);
	}
}

/*
 * 速い走り方で、通ったことのある区画が続くときの、止まらずに走る道のりを path_segs に作る。区画の数を返す。
 * 道順は、直前の plan() の maze_flood() の結果。1 なら、今までどおり 1 区画だけ進む。
 * つかんだあとは、腕の反動で傾いていることがあるので、壁に当てて合わせるまで（aligned が 0 の間）は 1 区画ずつ進む。
 * 曲がり終わりの位置は、曲がる前の進む向きのずれがそのまま残るので、縦と横の両方を合わせるまではスラロームをせず、曲がる区画で止まる。
 */
static int plan_path(void) {
	cell_t c = maze_neighbor(pos, heading);
	dir_t h = heading;
	float len = CELL_MM, phase = 0.0f;
	int cells = 1, turns = 0;
	path_n = 0;
	ahead_from = FAST_AHEAD_FROM_MM;
	if (!fast || !aligned || AUTO_ROBOT_COUNT > 1 || !maze_visited(c)) {
		return 1;
	}
	for (;;) {
		int d = maze_next_dir(c, h);
		if (d < 0 || d == (int)DIR_BACK(h) || !maze_open(c, (dir_t)d)) {
			break;
		}
		cell_t next = maze_neighbor(c, (dir_t)d);
		if (!maze_visited(next) || maze_avoided(next) || (goal == GOAL_BALL && same(next, ball_cell(ball_index)))) {
			break;   /* ねらうボールの区画には入らず、手前で止まる */
		}
		if (d == (int)h) {
			len += CELL_MM;
		} else {
			if (!SLALOM_ENABLE || aligned != ALIGNED_BOTH || turns >= SLALOM_HARD_TURNS || path_n + 3 > MOTION_PATH_MAX
					|| (turns >= SLALOM_MAX_TURNS && maze_wall(c, h))) {
				break;
			}
			path_segs[path_n++] = (motion_seg_t){ 0, len - SLALOM_IN_MM, phase };
			path_segs[path_n++] = (motion_seg_t){ d == (int)DIR_LEFT(h) ? 1 : -1, 0.0f, 0.0f };
			len = CELL_MM - SLALOM_OUT_MM;
			phase = SLALOM_OUT_MM;
			h = (dir_t)d;
			turns++;
		}
		c = next;
		cells++;
	}
	path_segs[path_n++] = (motion_seg_t){ 0, len, phase };
	/* 止まる区画へ、まっすぐ 1 区画以上走って着くときだけ、走っている間に見た結果を使う */
	ahead_from = 1.0e9f;
	if (len >= CELL_MM) {
		ahead_from = FAST_AHEAD_FROM_MM - CELL_MM + SLALOM_ARC_MM * (float)turns;
		for (int i = 0; i < path_n; i++) {
			ahead_from += path_segs[i].mm;
		}
	}
	path_end = c;
	path_dir = h;
	return cells;
}

static void start_state(state_t s) {
	switch (s) {
	case ST_MOVE: {
		cell_t n = maze_neighbor(pos, heading);
		if (peer_blocks(n)) {
			t0 = time_ms();   /* もう 1 台がいる。空くまで待つ */
			state = ST_WAIT_PEER;
			return;
		}
		next_cell = n;
		recentered = 0;
		path_cells = plan_path();
		if (path_cells > 1) {
			motion_path(path_segs, path_n, FAST_SPEED, AUTO_ACCEL);
		} else {
			motion_straight(CELL_MM, fast ? FAST_SPEED : AUTO_SPEED, 0, AUTO_ACCEL, 1);
		}
		ahead_frames = ahead_near = 0;
		move_from = motion_distance();
		side_read = 0;
		break;
	}
	case ST_APPROACH:
		if (!AUTO_AIM && !ball_by_camera[ball_index]) {
			aim_reset();   /* 測らないとき */
		}
		motion_straight(aim_mm, AUTO_SPEED, 0, AUTO_ACCEL, 0);
		break;
	case ST_THROW_READY:
		throw_step = 0;
		throw_ahead = 0.0f;
		fan_set(1);
		t0 = time_ms();
		break;
	case ST_ALIGN_START:
		align_push = align_back ? -(TOUCH_REAR_MM + ALIGN_PUSH_REAR_MM) : push_distance();
		motion_straight(align_push, ALIGN_SPEED, 0, AUTO_ACCEL, 0);
		t0 = time_ms();
		state = ST_ALIGN_LOOK;
		return;
	case ST_SEARCH_LOOK:
		search_hits = 0;
		look_frames = 0;
		search_step = 0;
		search_angle0 = motion_angle();
		t0 = time_ms();
		break;
	case ST_SETTLE:
		t0 = time_ms();
		break;
	default:
		break;
	}
	state = s;
}

/*
 * 前の区画のボール（つかむ位置のボール）が見えたか。AUTO_CATCH_CHECK_CM より近く、
 * 機体の中心の線から左右に AUTO_CATCH_CHECK_SIDE_MM 以内（カメラは中心から AUTO_CAM_LEFT_MM 左にある）
 */
static int front_ball_seen(const link_ball_t *b) {
	float left = AUTO_CAM_LEFT_MM + (float)b->cm * 10.0f * sinf((float)b->deg * 3.14159265f / 180.0f);
	return b->found && b->cm < AUTO_CATCH_CHECK_CM && fabsf(left) <= AUTO_CATCH_CHECK_SIDE_MM;
}

/* 見えたボールの、車軸の真ん中からの位置 [mm]（前が +、左が +）。写った大きさから計算する */
static void ball_position(const link_ball_t *b, float *fwd, float *left) {
	float px = (float)b->size - CAM_SIZE_EXTRA_PX;
	if (px < 1.0f) {
		px = 1.0f;
	}
	float z = CAM_FOCAL_PX * 2.0f * BALL_RADIUS_MM / px;
	z = sqrtf(z * z + BALL_RADIUS_MM * BALL_RADIUS_MM);   /* 近いボールは、中心より手前の縁が見えて大きく写る */
	*fwd = AUTO_CAM_AHEAD_MM + z;
	*left = AUTO_CAM_LEFT_MM + z * tanf((float)b->deg * 3.14159265f / 180.0f);
}

/*
 * 見えたボールが、前の区画にあるか。turned は、区画の向きから機体が回っている角度 [deg]（左が +）。
 * 右や左を向いて探すと、壁の向こうの斜め前の区画のボールも近くに見えるので、区画の向きに直して確かめる。
 */
static int in_front_cell(const link_ball_t *b, float turned) {
	float fwd, left, a = turned * 3.14159265f / 180.0f;
	ball_position(b, &fwd, &left);
	return fabsf(fwd * sinf(a) + left * cosf(a)) <= CELL_MM / 2.0f
			&& fwd * cosf(a) - left * sinf(a) <= CELL_MM * 1.5f;
}

/* つかむ前に、いつもの距離・今の向きに戻しておく */
static void aim_reset(void) {
	aim_mm = AUTO_APPROACH_MM;
	aim_angle0 = motion_angle();
	aim_seen = 0;
	aim_tries = 0;
	aim_search = 0;
}

static float limit(float v, float lo, float hi) {
	return v < lo ? lo : (v > hi ? hi : v);
}

/*
 * 測った位置の平均から、進む距離 aim_mm を決める。回る必要があれば回り始めて 1 を返す。
 * 吸い口は車軸から CELL_MM - AUTO_APPROACH_MM 前にある。
 */
static int aim_solve(void) {
	float fwd = aim_fwd / (float)aim_n, left = aim_left / (float)aim_n;
	float turned = motion_angle() - aim_angle0;
	float target = limit(turned + atan2f(left, fwd) * 180.0f / 3.14159265f, -AUTO_AIM_MAX_DEG, AUTO_AIM_MAX_DEG);
	float turn = target - turned;
	aim_mm = limit(sqrtf(fwd * fwd + left * left) - (CELL_MM - AUTO_APPROACH_MM), AUTO_AIM_MIN_MM, AUTO_AIM_MAX_MM);
	aim_seen = 1;
	if (fabsf(turn) < AUTO_AIM_OK_DEG || aim_tries >= AUTO_AIM_TRIES) {
		return 0;
	}
	aim_tries++;
	motion_turn(turn, AUTO_PULL_TURN_SPEED, AUTO_TURN_ACCEL);
	return 1;
}

/* 前のセンサの値を、表（IR_FRONT_TABLE）で区画の中央からの位置 [mm] にする。side: 1 = 左、2 = 右 */
static float front_position(int32_t v, int side) {
	static const float t[][3] = IR_FRONT_TABLE;
	const int n = (int)(sizeof(t) / sizeof(t[0]));
	if ((float)v >= t[0][side]) {
		return t[0][0];
	}
	for (int i = 1; i < n; i++) {
		if ((float)v >= t[i][side]) {
			float k = ((float)v - t[i][side]) / (t[i - 1][side] - t[i][side]);
			return t[i][0] + k * (t[i - 1][0] - t[i][0]);
		}
	}
	return t[n - 1][0];
}

/*
 * 今いる所から、前の壁に当てて押すまでに進む距離。おおよその位置は、値が安定している左前のセンサで見る。
 * 右を向いて傾いていると、左前は壁に近く、押し足りなくなる。右前のほうが遠く見えたら、その分を ALIGN_PUSH_TILT_MM まで足す
 * （右前の値は低く出ることがあるので、足すだけにして、上限を付ける）
 */
static float push_distance(void) {
	float left = front_position(ir_get_median(IR_FRONT_LEFT), 1);
	float tilt = left - front_position(ir_get_median(IR_FRONT_RIGHT), 2);
	if (tilt < 0.0f) {
		tilt = 0.0f;
	} else if (tilt > ALIGN_PUSH_TILT_MM) {
		tilt = ALIGN_PUSH_TILT_MM;
	}
	return TOUCH_FRONT_MM - left + ALIGN_PUSH_MM + tilt;
}

static int known_wall(int d) {
	return maze_known(pos, (dir_t)d) && maze_wall(pos, (dir_t)d);
}

/*
 * 分かっている壁に当てて、向きと位置を合わせてから、次の行き先を決める。
 * 前か後ろに壁があれば、先に回らずに当てる（ずれたまま回ると、角が壁に当たるため）。次に、横の壁を向いて当てる。
 */
static void recenter(void) {
	align_next = -1;
	recentered = 1;
	state = ST_PLAN;
	if (!AUTO_ALIGN) {
		return;
	}
	int side = known_wall(DIR_LEFT(heading)) ? (int)DIR_LEFT(heading) : (known_wall(DIR_RIGHT(heading)) ? (int)DIR_RIGHT(heading) : -1);
	int front = known_wall(heading), back = known_wall(DIR_BACK(heading));
	align_tries = 0;
	if (front || back) {
		align_back = !front;
		align_next = side;
		start_state(ST_ALIGN_START);
	} else if (side >= 0) {
		align_back = 0;
		face((dir_t)side, ST_ALIGN_START);
	}
}

/* ボールが見えないとき: 右 → 左 → 元の向き の順に向いて探す。次の向きへ回り始めたら 1 を返す */
static int aim_search_next(void) {
	static const float dirs[] = { -AUTO_AIM_SEARCH_DEG, AUTO_AIM_SEARCH_DEG, 0.0f };
	if (aim_seen || aim_search >= (int)(sizeof(dirs) / sizeof(dirs[0]))) {
		return 0;
	}
	motion_turn(dirs[aim_search++] - (motion_angle() - aim_angle0), AUTO_PULL_TURN_SPEED, AUTO_TURN_ACCEL);
	return 1;
}

/* つかめた: 投げる場所へ向かう */
static void catch_done(void) {
	catch_tries = 0;
	maze_set_avoid(ball_cell(ball_index), 0);   /* もうボールはない */
	if (AUTO_CARRY_FAN_OFF) {
		fan_set(0);   /* つかめたことをカメラで確かめ、構える姿勢に戻ったあと */
	}
	goal = GOAL_THROW;
	push_ok = 0;
#if AUTO_PRACTICE && !PRACTICE_SEARCH
	if (PRACTICE_THROW_X < 0) {
		state = ST_DONE;   /* 練習: 投げずに、持ったまま止まる */
		return;
	}
#endif
	recenter();
}

/* 見回し: 今の向きでカメラの結果を集め始める */
static void scan_start(uint32_t now) {
	scan_seen = 0;
	t0 = now;
	state = ST_SCAN_LOOK;
}

/*
 * 見回しで左へ deg 回る。1 回ごとに少し回りすぎる（0.4° くらい）ので、見回しを始めてから
 * 本当に回った角度（motion_angle()）を見て、合計が「回るはずの角度」になるように回る（何回回ってもずれがたまらない）
 */
static void scan_turn(int deg) {
	scan_turned += deg;
	float rest = (float)scan_turned - (motion_angle() - scan_angle0);
	motion_turn(rest, AUTO_TURN_SPEED, AUTO_TURN_ACCEL);
}

/*
 * カメラで見えたボール（向き deg [deg、左が +]、カメラからの距離 cm）を、ねらうボールに足す。
 * 区画の中央にいて heading からさらに scan_off 左を向き、カメラは車軸の真ん中から AUTO_CAM_AHEAD_MM 前・
 * AUTO_CAM_LEFT_MM 左にあるとして、区画を求める。
 * 相手陣地と分かっている区画・自分の区画・もう入っている区画・もう 1 台が取りに行くボールの区画には足さない。
 */
static void add_found_ball(int deg, int cm) {
	float a0 = ((float)heading * 90.0f + (float)scan_off) * 3.14159265f / 180.0f;
	float a1 = ((float)heading * 90.0f + (float)scan_off + (float)deg) * 3.14159265f / 180.0f;
	float d = (float)cm * 10.0f;
	float x = ((float)pos.x + 0.5f) * CELL_MM + AUTO_CAM_AHEAD_MM * cosf(a0) - AUTO_CAM_LEFT_MM * sinf(a0) + d * cosf(a1);
	float y = ((float)pos.y + 0.5f) * CELL_MM + AUTO_CAM_AHEAD_MM * sinf(a0) + AUTO_CAM_LEFT_MM * cosf(a0) + d * sinf(a1);
	cell_t c = { (int8_t)floorf(x / CELL_MM), (int8_t)floorf(y / CELL_MM) };
	if (!maze_in_field(c.x, c.y) || maze_is_opponent(c) || same(c, pos)) {
		return;
	}
	for (int i = 0; i < ball_count; i++) {
		if (same(balls[i], c) && !ball_done[i]) {
			return;   /* もう入っている */
		}
	}
	for (int i = 0; i < AUTO_BALL_COUNT; i++) {
		if (same(balls[i], c) && AUTO_ROBOT_COUNT >= 2 && BALL_OWNER[i] != AUTO_ROBOT_ID) {
			return;   /* もう 1 台が取りに行くボール（取り合いにならないように、こちらは拾わない） */
		}
	}
	if (ball_count >= AUTO_MAX_BALLS) {
		return;
	}
	balls[ball_count] = c;
	ball_by_camera[ball_count] = 1;
	ball_done[ball_count] = 0;
	maze_set_avoid(c, 1);
	ball_count++;
	found_count++;
}

/*
 * 次にねらうボールを選ぶ。まだ投げていないボールのうち、AUTO_BALLS の順で最初に行けそうなもの。
 * ほかのボールの区画を通らないと行けないボールは後回しになる（そのボールを取ると通れるようになる）。
 */
static int pick_ball(void) {
	for (int i = 0; i < ball_count; i++) {
		if (ball_done[i]) {
			continue;
		}
		cell_t b = ball_cell(i);
		maze_flood(&b, 1);
		if (maze_dist(pos) != MAZE_DIST_INF) {
			if (ball_index != i) {
				catch_tries = 0;
			}
			ball_index = i;
			return 1;
		}
	}
	return 0;
}

static void next_ball(void) {
	goal = GOAL_BALL;
	int left = 0;
	for (int i = 0; i < ball_count; i++) {
		left += !ball_done[i];
	}
	if (left == 0) {
#if AUTO_PRACTICE && PRACTICE_SEARCH
		/* 投げたあとも、続けて次のボールを探す。見ていない区画がなくなったら終わる（plan_search()） */
		goal = GOAL_SEARCH;
		search_armed = 0;
		state = ST_SEARCH_ARM;
#else
		state = ST_DONE;
#endif
		return;
	}
	if (pick_ball()) {
		state = ST_PLAN;
		return;
	}
	/* カメラで見つけたボールに行けないなら、見間違い（相手陣地など）かもしれないので、あきらめる */
	int initial_left = 0;
	for (int i = 0; i < ball_count; i++) {
		if (!ball_done[i] && ball_by_camera[i]) {
			ball_done[i] = 1;
			maze_set_avoid(ball_cell(i), 0);
		}
		initial_left += !ball_done[i];
	}
	if (initial_left == 0) {
		state = ST_DONE;
		return;
	}
	/*
	 * どのボールにも行けない。ほかのボールの区画を通らないと行けないのかもしれないので、
	 * ボールを押してもよいことにして、もう一度選ぶ。それでもだめなら止まる。
	 */
	for (int i = 0; i < ball_count; i++) {
		maze_set_avoid(ball_cell(i), 0);
	}
	if (pick_ball()) {
		maze_set_avoid(ball_cell(ball_index), 0);
		state = ST_PLAN;
		return;
	}
	state = ST_STUCK;   /* 残っているボールに行けない */
}

/*
 * 投げ終わって、腕を上げたあと。投げる反動でずれているので、壁に当てて合わせてから次へ進む。
 * 投げる向きの先には、必ず相手陣地との壁がある。前へ進んで投げたときは、もう先の区画に入っているので、
 * 下がらずに、そのまま前の壁に当てる。横の壁も分かっていれば、続けて当てる（recenter()）。
 */
static void after_throw(void) {
	if (throw_ahead > 0.0f) {
		pos = next_cell;   /* 先の区画（throw_step 1 で入れた） */
		throw_ahead = 0.0f;
		maze_mark_visited(pos);
	}
	aligned = 0;
	ahead_frames = ahead_near = 0;
	for (int i = 0; push_ok && i < ball_count; i++) {
		if (!ball_done[i]) {
			maze_set_avoid(ball_cell(i), 1);   /* 投げ終わったので、またよける */
		}
	}
	push_ok = 0;
#if AUTO_SCAN_ENABLE && !AUTO_PRACTICE
	state_t then = ST_SCAN_ARM;
#else
	next_ball();
	if (state != ST_SEARCH_ARM && state != ST_PLAN) {
		return;   /* もうすることがない */
	}
	state_t then = state;
#endif
	recenter();
	if (state == ST_PLAN) {
		state = then;   /* 当てる壁がない */
	} else {
		align_then = then;
	}
}

static void plan_goal(void);

/* もう 1 台に道をゆずるため、来た道などへ 1 区画下がる。下がれる所がなければ 0 */
static int retreat(void) {
	cell_t pc, pn;
	uint8_t id;
	int have_peer = peer_cell(&pc, &pn, &id);
	const dir_t order[4] = { DIR_BACK(heading), DIR_LEFT(heading), DIR_RIGHT(heading), heading };
	for (int i = 0; i < 4; i++) {
		cell_t c = maze_neighbor(pos, order[i]);
		if (!maze_open(pos, order[i]) || maze_avoided(c) || maze_is_opponent(c)) {
			continue;
		}
		if (have_peer && (same(c, pc) || same(c, pn))) {
			continue;
		}
		face(order[i], ST_MOVE);
		return 1;
	}
	return 0;
}

static void plan(void) {
	plan_goal();
	if (temp_avoid_on && state == ST_STUCK) {
		/* もう 1 台をよけると行ける所がない。よけるのをやめる */
		maze_set_avoid(temp_avoid, 0);
		temp_avoid_on = 0;
		cell_t n = maze_neighbor(pos, heading);
		if (peer_head_on(n) && AUTO_ROBOT_ID > 0 && retreat()) {
			return;   /* 番号が大きいほうが下がって道をゆずる */
		}
		state = ST_PLAN;
		plan_goal();   /* 同じ向きに行こうとして、また待つ */
	}
}

/*
 * ボールを探す: いちばん近い、まだ通っていない区画へ行く。初めて入る区画は、その前で止まってカメラで見て、
 * ボールがなければ入る（あれば、つかみに行く）。腕は見回す姿勢のまま走る。
 */
static void plan_search(void) {
	static cell_t goals[MAZE_SIZE * MAZE_SIZE];
	int n = 0;
	for (int x = 0; x < MAZE_SIZE; x++) {
		for (int y = 0; y < MAZE_SIZE; y++) {
			cell_t c = { (int8_t)x, (int8_t)y };
			if (!maze_visited(c) && !maze_is_opponent(c) && !maze_avoided(c)) {
				goals[n++] = c;
			}
		}
	}
	maze_flood(goals, n);
	int d = maze_next_dir(pos, heading);
	if (d < 0) {
		state = throws > 0 ? ST_DONE : ST_STUCK;   /* 行ける区画を全部見た。STUCK = ボールが 1 個もなかった */
		return;
	}
	cell_t to = maze_neighbor(pos, (dir_t)d);
	if (!maze_known(pos, (dir_t)d)) {
		look((dir_t)d);
	} else if (!maze_visited(to) && !same(to, search_clear)) {
		face((dir_t)d, ST_SEARCH_LOOK);
	} else {
		face((dir_t)d, ST_MOVE);
	}
}

/* 投げる場所の候補のうち、いちばん近いものまでの区画数（goals は作業用） */
static int spots_dist(const throw_spot_t *s, int n, cell_t *goals) {
	if (n <= 0) {
		return MAZE_DIST_INF;
	}
	for (int i = 0; i < n; i++) {
		goals[i] = s[i].from;
	}
	maze_flood(goals, n);
	return maze_dist(pos);
}

static void plan_goal(void) {
	if (goal == GOAL_SEARCH) {
		plan_search();
		return;
	}
	if (goal == GOAL_BALL) {
		cell_t b = ball_cell(ball_index);
		maze_flood(&b, 1);
		int d = maze_next_dir(pos, heading);
		if (d < 0) {
			if (temp_avoid_on) {
				state = ST_STUCK;   /* もう 1 台をよけたせいで行けない。plan() がよけるのをやめる */
				return;
			}
			next_ball();   /* このボールには今は行けない。行けるボールに変える（なければ止まる） */
			return;
		}
		if (!maze_known(pos, (dir_t)d)) {
			look((dir_t)d);
			return;
		}
		cell_t n = maze_neighbor(pos, (dir_t)d);
		if (n.x == b.x && n.y == b.y) {
			/* 隣に着いた。ボールの方を向いてつかみに行く（見回しで見つけたボールは、先に見て確かめる） */
			face((dir_t)d, (AUTO_AIM || (AUTO_FOUND_CONFIRM && ball_by_camera[ball_index])) ? ST_CONFIRM_ARM : ST_APPROACH);
		} else {
			face((dir_t)d, ST_MOVE);
		}
		return;
	}

	/* GOAL_THROW */
#if AUTO_PRACTICE && !PRACTICE_SEARCH
	{
		cell_t from = { PRACTICE_THROW_X, PRACTICE_THROW_Y };
		if (same(from, pos)) {
			throw_to((dir_t)PRACTICE_THROW_DIR);
			return;
		}
		maze_flood(&from, 1);
		int pd = maze_next_dir(pos, heading);
		if (pd < 0) {
			state = ST_STUCK;
		} else if (!maze_known(pos, (dir_t)pd)) {
			look((dir_t)pd);
		} else {
			face((dir_t)pd, ST_MOVE);
		}
		return;
	}
#endif
	static throw_spot_t spots[16], maybe[16];
	static cell_t goals[MAZE_SIZE * MAZE_SIZE];
	int ns = maze_find_throw_spots(spots, 16);
	if (ns > 16) {
		ns = 16;
	}
	/* 前へ進む区画にほかのボールがある場所は、ほかになければ使う */
	int free_spots = 0;
	for (int i = 0; i < ns; i++) {
		if (!maze_avoided(maze_neighbor(spots[i].from, spots[i].dir))) {
			spots[free_spots++] = spots[i];
		}
	}
	if (free_spots > 0) {
		ns = free_spots;
	}
	/* 知っている場所が遠いとき、まだ見ていない所を通れば近いかもしれない場所を試す */
	int nm = maze_maybe_throw_spots(maybe, 16);
	if (nm > 16) {
		nm = 16;
	}
	if (nm > 0) {
		int known_dist = spots_dist(spots, ns, goals), maybe_dist = spots_dist(maybe, nm, goals);
		if (maybe_dist != MAZE_DIST_INF && 2 * maybe_dist + THROW_UNKNOWN_EXTRA <= known_dist) {
			for (int i = 0; i < nm; i++) {
				if (same(maybe[i].from, pos)) {
					look(maybe[i].dir);   /* 投げる向きに壁がないか、向いて確かめる */
					return;
				}
				spots[i] = maybe[i];
			}
			ns = nm;
		}
	}
	for (int i = 0; i < ns; i++) {
		if (spots[i].from.x == pos.x && spots[i].from.y == pos.y) {
			throw_to(spots[i].dir);   /* 投げる場所に着いた */
			return;
		}
	}
	int ng;
	if (ns > 0) {
		for (int i = 0; i < ns; i++) {
			goals[i] = spots[i].from;
		}
		ng = ns;
	} else {
		ng = maze_throw_search_goals(pos, goals, MAZE_SIZE * MAZE_SIZE);
		if (ng > MAZE_SIZE * MAZE_SIZE) {
			ng = MAZE_SIZE * MAZE_SIZE;
		}
	}
	int d = -1;
	if (ng > 0) {
		maze_flood(goals, ng);
		d = maze_next_dir(pos, heading);
	}
	if (d < 0) {
		/*
		 * 投げる場所に行けない。ほかのボールの区画を通らないと行けないのかもしれないので、
		 * ボールを押してもよいことにして、もう一度探す。それでもだめなら止まる。
		 */
		int cleared = 0;
		for (int i = 0; i < ball_count; i++) {
			if (maze_avoided(ball_cell(i))) {
				maze_set_avoid(ball_cell(i), 0);
				cleared = 1;
				push_ok = 1;
			}
		}
		if (!cleared) {
			state = ST_STUCK;
		}
		return;   /* cleared なら、次の auto_loop() でもう一度 plan() する */
	}
	if (!maze_known(pos, (dir_t)d)) {
		look((dir_t)d);
		return;
	}
	face((dir_t)d, must_check(maze_neighbor(pos, (dir_t)d)) ? ST_SEARCH_LOOK : ST_MOVE);
}

/* 出発。後ろに壁があれば、先に当てて、置いたときの向きと前後のずれを直す */
static void depart(void) {
	if (AUTO_ALIGN && known_wall(DIR_BACK(heading))) {
		motion_straight(-(TOUCH_REAR_MM + ALIGN_PUSH_REAR_MM), ALIGN_SPEED, 0, AUTO_ACCEL, 0);
		state = ST_START_BACK;
		return;
	}
	sense_front();
	next_ball();
}

/*
 * 止まって待っているだけの間は、車輪のモーターの電流を切る。次の motion_straight() / motion_turn() で自動で入る。
 * 腕が動いている間と、つかむ・投げる間は、反動で機体が動かないように切らない。
 */
static void rest_wheels(uint32_t now) {
	static uint32_t still;
	int waiting = state == ST_SEARCH_ARM || state == ST_SEARCH_LOOK || state == ST_CONFIRM_LOOK || state == ST_CHECK_LOOK
			|| state == ST_SCAN_LOOK || state == ST_WAIT_PEER;
	if (!waiting || motion_is_busy() || arm_is_busy()) {
		still = now;
	} else if (now - still >= AUTO_REST_MS && stepper_is_enabled()) {
		stepper_disable();
	}
}

void auto_loop(void) {
	uint32_t now = time_ms();
	rest_wheels(now);
	send_self(now);

	/* よけていた区画から、もう 1 台がいなくなったら、よけるのをやめる */
	if (temp_avoid_on) {
		cell_t pc, pn;
		uint8_t id;
		if (!peer_cell(&pc, &pn, &id) || (!same(pc, temp_avoid) && !same(pn, temp_avoid))) {
			maze_set_avoid(temp_avoid, 0);
			temp_avoid_on = 0;
		}
	}

	switch (state) {
	case ST_WAIT_GATE:
#if AUTO_PRACTICE
		break;   /* auto_practice_update() が出発させる */
#endif
		/* ゲートが見えている状態が続いたあと、見えなくなって AUTO_GATE_OPEN_MS たったら走り出す */
		if (wall_front()) {
			if (!gate_seen && now - t0 >= AUTO_GATE_SEEN_MS) {
				gate_seen = 1;
			}
			if (!gate_seen) {
				break;
			}
			t0 = now;
		} else if (!gate_seen) {
			t0 = now;   /* まだゲートを見ていない。見えるまで待つ */
		} else if (now - t0 >= AUTO_GATE_OPEN_MS && !arm_is_busy()) {
			depart();
		}
		break;

	case ST_PLAN:
		plan();
		break;

	case ST_TURN:
		if (!motion_is_busy()) {
			heading = turn_target;
			start_state(after_turn);
		}
		break;

	case ST_MOVE:
		if (path_cells <= 1 && !side_read && motion_distance() - move_from >= WALL_SIDE_READ_MM) {
			sense_sides();
			side_read = 1;
		}
		if (fast && motion_distance() - move_from >= ahead_from) {
			link_ball_t b;
			if (link_ball(&b) && b.seq != look_seq) {
				look_seq = b.seq;
				ahead_frames++;
				ahead_near += b.found && b.cm < FAST_AHEAD_CM;
			}
		}
		if (!motion_is_busy()) {
			if (path_cells > 1) {
				pos = path_end;
				heading = path_dir;
			} else {
				pos = next_cell;
			}
			next_cell = pos;
			t0 = now;
			state = ST_SETTLE;
		}
		break;

	case ST_WAIT_PEER: {
		cell_t n = maze_neighbor(pos, heading);
		if (!peer_blocks(n)) {
			t0 = now;            /* 空いた。壁を見直してから決め直す（もう 1 台がいて見られなかった側かもしれない） */
			state = ST_SETTLE;
			break;
		}
		/*
		 * 正面同士でにらみ合っていて自分の番号が大きいとき、または長く待っても空かないときは、
		 * その区画をしばらく通らないことにして、回り道を探す（plan() の中）。
		 */
		int yield = peer_head_on(n) ? (AUTO_ROBOT_ID > 0) : (now - t0 >= AUTO_PEER_WAIT_MS);
		if (yield && (int32_t)(now - retry_at) >= 0 && !maze_avoided(n)) {
			retry_at = now + AUTO_PEER_WAIT_MS;
			maze_set_avoid(n, 1);
			temp_avoid = n;
			temp_avoid_on = 1;
			state = ST_PLAN;
		}
		break;
	}

	case ST_SETTLE:
		if (now - t0 >= (fast ? FAST_SETTLE_MS : AUTO_SETTLE_MS)) {
			sense_front();
			state = ST_PLAN;
			if (AUTO_ALIGN && known_wall(heading)) {
				align_next = -1;
				align_tries = 0;
				align_back = 0;
				start_state(ST_ALIGN_START);
			}
		}
		break;

	case ST_APPROACH:
		if (!motion_is_busy() && arm_catch()) {
			aligned = AUTO_ALIGN ? 0 : ALIGNED_BOTH;   /* 腕の反動で傾くことがある */
			state = ST_CATCH;
		}
		break;

	case ST_CATCH:
		if (!arm_is_busy()) {
			pull_step = 0;
			pull_angle0 = motion_angle();
			t0 = now;
			state = ST_PULL;
		}
		break;

	case ST_PULL: {
		/* 揺らす向き（始めの向きから [deg]、左が +）。最後は始めの向きに戻す */
		static const float swing[] = { AUTO_PULL_DEG, -AUTO_PULL_DEG, AUTO_PULL_DEG, 0.0f };
		const int swings = AUTO_PULL_DEG > 0.0f ? (int)(sizeof(swing) / sizeof(swing[0])) : 0;
		if (motion_is_busy()) {
			t0 = now;
			break;
		}
		if (pull_step > swings) {
			if (now - t0 >= AUTO_PULL_END_MS && arm_carry()) {
				state = ST_LIFT;
			}
			break;
		}
		if (now - t0 < AUTO_PULL_PAUSE_MS) {
			break;
		}
		if (pull_step == 0) {
			motion_straight(AUTO_PULL_MM, AUTO_PULL_SPEED, 0, AUTO_ACCEL, 0);
		} else {
			/* 回りすぎた分がたまらないように、始めからの角度で決める */
			motion_turn(swing[pull_step - 1] - (motion_angle() - pull_angle0), AUTO_PULL_TURN_SPEED, AUTO_TURN_ACCEL);
		}
		pull_step++;
		break;
	}

	case ST_LIFT:
		if (!arm_is_busy()) {
			motion_straight(-(aim_mm + AUTO_PULL_MM), AUTO_SPEED, 0, AUTO_ACCEL, 0);
			state = ST_BACK;
		}
		break;

	case ST_BACK:
		if (!motion_is_busy()) {
			motion_turn(aim_angle0 - motion_angle(), AUTO_PULL_TURN_SPEED, AUTO_TURN_ACCEL);
			state = ST_UNAIM;
		}
		break;

	case ST_UNAIM:
		if (!motion_is_busy()) {
#if AUTO_CATCH_CHECK
			if (arm_look()) {
				state = ST_CHECK_ARM;
			}
#else
			catch_done();
#endif
		}
		break;

	case ST_CONFIRM_ARM:
		if (!arm_is_busy() && arm_scan()) {
			state = ST_CONFIRM_UP;
		}
		break;

	case ST_CONFIRM_UP:
		if (!arm_is_busy()) {
			aim_reset();
			aim_fwd = aim_left = 0.0f;
			aim_n = 0;
			t0 = now;
			state = ST_CONFIRM_LOOK;
		}
		break;

	case ST_CONFIRM_LOOK: {
		link_ball_t b;
		int got = link_ball(&b);
		if (now - t0 < AUTO_SCAN_SETTLE_MS) {
			break;
		}
		if (got && front_ball_seen(&b) && in_front_cell(&b, motion_angle() - aim_angle0)) {
			float fwd, left;
			ball_position(&b, &fwd, &left);
			aim_fwd += fwd;
			aim_left += left;
			aim_n++;
		}
		if (now - t0 >= AUTO_SCAN_SETTLE_MS + AUTO_CATCH_CHECK_MS) {
			if (AUTO_AIM && (aim_n > 0 ? aim_solve() : aim_search_next())) {
				state = ST_AIM_TURN;
			} else if (arm_home()) {
				aim_seen |= aim_n > 0;
				state = ST_CONFIRM_DONE;
			}
		}
		break;
	}

	case ST_AIM_TURN:
		if (!motion_is_busy()) {
			aim_fwd = aim_left = 0.0f;   /* 回ったあとの位置を、もう一度測る */
			aim_n = 0;
			t0 = now;
			state = ST_CONFIRM_LOOK;
		}
		break;

	case ST_CONFIRM_DONE:
		if (!arm_is_busy()) {
			if (aim_seen || !ball_by_camera[ball_index]) {
				/* ボールがある。つかみに行く（置いてあるはずのボールが見えないときは、いつもの距離だけまっすぐ進む） */
				start_state(ST_APPROACH);
			} else {
				found_rejected++;
				ball_done[ball_index] = 1;   /* 見間違い。あきらめる */
				maze_set_avoid(ball_cell(ball_index), 0);
				next_ball();
			}
		}
		break;

	case ST_CHECK_ARM:
		if (!arm_is_busy()) {
			catch_missed = 0;
			t0 = now;
			state = ST_CHECK_LOOK;
		}
		break;

	case ST_CHECK_LOOK: {
		link_ball_t b;
		int got = link_ball(&b);
		if (now - t0 < AUTO_SCAN_SETTLE_MS) {
			break;
		}
		if (got && front_ball_seen(&b)) {
			catch_missed = 1;   /* 前の区画にボールが残っている */
		}
		if (now - t0 >= AUTO_SCAN_SETTLE_MS + AUTO_CATCH_CHECK_MS) {
			if (catch_missed ? arm_home() : arm_carry()) {   /* つかみ損ねたら、ファンを止めてホームへ */
				state = ST_CHECK_DONE;
			}
		}
		break;
	}

	case ST_CHECK_DONE:
		if (!arm_is_busy()) {
			if (!catch_missed) {
				catch_done();
			} else if (catch_tries < AUTO_CATCH_RETRY) {
				catch_tries++;
				catch_retries++;
				goal = GOAL_BALL;   /* 同じボールをつかみ直す（隣の区画にいるので、向いて近づく） */
				state = ST_PLAN;
			} else {
				catch_tries = 0;
				catch_given_up++;
				ball_done[ball_index] = 1;   /* あきらめる。区画は通らないまま */
				next_ball();
			}
		}
		break;

	case ST_THROW_READY:
		if (motion_is_busy()) {
			throw_at = now;
			if (throw_step == 1 && !side_read && motion_distance() - move_from >= WALL_SIDE_READ_MM) {
				/*
				 * 投げたあと、先の区画の横の壁でも合わせられるように。つかんだときの滑りで傾いていると、壁があっても
				 * 見えないことがあるので、「ある」だけを書く（分からない側は、行くときに向いて確かめる）
				 */
				if (wall_left()) {
					note_wall(next_cell, DIR_LEFT(heading), 1);
				}
				if (wall_right()) {
					note_wall(next_cell, DIR_RIGHT(heading), 1);
				}
				side_read = 1;
			}
			break;
		}
		if (throw_step == 0) {
			if (now - t0 < AUTO_SETTLE_MS) {
				break;
			}
			if (!maze_known(pos, heading)) {
				sense_front();
			}
			cell_t n = maze_neighbor(pos, heading);
			int peer = peer_blocks(n);
			if (peer && now - t0 < AUTO_PEER_WAIT_MS) {
				break;   /* 前の区画にもう 1 台がいる。空くのを待つ */
			}
			throw_step = 4;
			/* 前が壁のとき、もう 1 台や、ほかのボールがあるときは、進まずに投げる */
			if (maze_known(pos, heading) && !maze_wall(pos, heading) && !peer && !maze_avoided(n)) {
				throw_ahead = AUTO_THROW_AHEAD_MM;
				if (AUTO_ALIGN && maze_known(n, heading) && maze_wall(n, heading)) {
					/* 先の壁に当ててから、投げる位置まで下がる（前後に壁のない区画でつかんだときの、前後のずれも直る） */
					next_cell = n;
					side_read = 0;
					move_from = motion_distance();
					motion_straight(CELL_MM - 40.0f, AUTO_SPEED, 0, AUTO_ACCEL, 0);
					throw_step = 1;
				} else {
					motion_straight(throw_ahead, AUTO_SPEED, 0, AUTO_ACCEL, 0);
				}
			}
			throw_at = now;
			break;
		}
		if (now - throw_at < AUTO_SETTLE_MS) {
			break;
		}
		if (throw_step == 1) {
			motion_straight(push_distance(), ALIGN_SPEED, 0, AUTO_ACCEL, 0);
			throw_step = 2;
			break;
		}
		if (throw_step == 2) {
			motion_straight(-(CELL_MM + TOUCH_FRONT_MM - throw_ahead), AUTO_SPEED, 0, AUTO_ACCEL, 0);
			throw_step = 3;
			break;
		}
		if (now - t0 >= (AUTO_CARRY_FAN_OFF ? AUTO_THROW_FAN_MS : 0) && arm_throw()) {
			state = ST_THROW;
		}
		break;

	case ST_THROW:
		if (THROW_TOUCH && !arm_is_busy() && !motion_is_busy() && (throw_ahead == 0.0f || !same(next_cell, pos))) {
			if (arm_scan()) {   /* 腕を上げて（ファンも止まる）、壁に当てられるようにする */
				throws++;
				ball_done[ball_index] = 1;
				state = ST_THROW_END;
			}
			break;
		}
		if (!arm_is_busy() && throw_ahead > 0.0f) {
			motion_straight(-throw_ahead, AUTO_SPEED, 0, AUTO_ACCEL, 0);   /* 区画の中央へ戻る */
			throw_ahead = 0.0f;
		} else if (!arm_is_busy() && !motion_is_busy()) {
#if AUTO_SCAN_ENABLE && !AUTO_PRACTICE
			if (arm_scan()) {   /* 投げたら、腕を上げて見回す */
				throws++;
				ball_done[ball_index] = 1;
				state = ST_SCAN_ARM;
			}
#else
			if (arm_home()) {
				throws++;
				state = ST_HOME;
			}
#endif
		}
		break;

	case ST_THROW_END:
		if (!arm_is_busy()) {
			after_throw();
		}
		break;

	case ST_HOME:
		if (!arm_is_busy()) {
			ball_done[ball_index] = 1;
			next_ball();
		}
		break;

	case ST_SCAN_ARM:
		if (!arm_is_busy()) {
			scan_k = 0;
			scan_off = 0;
			scan_angle0 = motion_angle();
			scan_turned = 0;
			scan_start(now);
		}
		break;

	case ST_SCAN_LOOK: {
		/* 回り終わってすぐは、回っている途中の画像の結果が届くことがあり、腕も揺れている。
		 * AUTO_SCAN_SETTLE_MS の間に届いた結果は使わない */
		link_ball_t b;
		int got = link_ball(&b);
		if (now - t0 < AUTO_SCAN_SETTLE_MS) {
			break;
		}
		if (got && b.found && (!scan_seen || b.cm < scan_cm)) {
			scan_seen = 1;   /* この向きで見えたボールのうち、いちばん近いもの */
			scan_deg = b.deg;
			scan_cm = b.cm;
		}
		if (now - t0 >= AUTO_SCAN_SETTLE_MS + AUTO_SCAN_LOOK_MS) {
			if (scan_seen) {
				add_found_ball(scan_deg, scan_cm);
			}
			if (++scan_k >= 360 / AUTO_SCAN_STEP_DEG) {
				if (scan_off != 0) {
					/* 斜めを向いているので、区画の向きにそろえてから終わる */
					scan_turn(90 - scan_off);
					state = ST_SCAN_ALIGN;
				} else {
					arm_home();
					state = ST_SCAN_END;
				}
			} else {
				scan_turn(AUTO_SCAN_STEP_DEG);   /* 左へ */
				state = ST_SCAN_TURN;
			}
		}
		break;
	}

	case ST_SCAN_TURN:
		if (!motion_is_busy()) {
			scan_off += AUTO_SCAN_STEP_DEG;
			if (scan_off >= 90) {
				scan_off -= 90;
				heading = DIR_LEFT(heading);
			}
			scan_start(now);
		}
		break;

	case ST_SCAN_ALIGN:
		if (!motion_is_busy()) {
			scan_off = 0;
			heading = DIR_LEFT(heading);
			arm_home();
			state = ST_SCAN_END;
		}
		break;

	case ST_SCAN_END:
		if (!arm_is_busy()) {
			sense_front();   /* 回ったので、今の向きで壁を見直す */
			next_ball();
		}
		break;

	case ST_ALIGN_START:
		break;   /* start_state() が ST_ALIGN_LOOK へ進める */

	case ST_ALIGN_LOOK:
		if (motion_is_busy()) {
			t0 = now;
		} else if (now - t0 >= AUTO_PULL_PAUSE_MS) {
			motion_straight(align_back ? TOUCH_REAR_MM : -TOUCH_FRONT_MM, AUTO_SPEED, 0, AUTO_ACCEL, 0);
			state = ST_ALIGN_END;
		}
		break;

	case ST_ALIGN_END: {
		if (motion_is_busy()) {
			t0 = now;
			break;
		}
		if (now - t0 < AUTO_SETTLE_MS) {
			break;
		}
		int32_t v = ir_get_median(IR_FRONT_LEFT);
		if (!align_back && v < ALIGN_NO_WALL && align_tries < ALIGN_TRIES) {
			align_tries = ALIGN_TRIES;   /* 壁がなかった。進んだ分を戻る */
			motion_straight(-(align_push - TOUCH_FRONT_MM), AUTO_SPEED, 0, AUTO_ACCEL, 0);
			break;
		}
		if (!align_back && v < ALIGN_OK_LEFT && align_tries < ALIGN_TRIES) {
			align_tries++;   /* まだ手前にいる（壁に届かなかった）。当て直す */
			start_state(ST_ALIGN_START);
			break;
		}
		if (align_back || v >= ALIGN_OK_LEFT) {
			aligned |= 1 << ((int)heading & 1);
		}
		align_back = 0;
		align_tries = 0;
		if (align_next >= 0) {
			int d = align_next;
			align_next = -1;
			face((dir_t)d, ST_ALIGN_START);
		} else {
			state = align_then;
			align_then = ST_PLAN;
		}
		break;
	}

	case ST_START_BACK:
		if (motion_is_busy()) {
			t0 = now;
		} else if (now - t0 >= AUTO_PULL_PAUSE_MS) {
			motion_straight(TOUCH_REAR_MM, AUTO_SPEED, 0, AUTO_ACCEL, 0);
			state = ST_START_FWD;
		}
		break;

	case ST_START_FWD:
		if (motion_is_busy()) {
			t0 = now;
		} else if (now - t0 >= AUTO_SETTLE_MS) {
			aligned = ALIGNED_BOTH;   /* 横は、人が区画の真ん中に置いている */
			sense_front();
			next_ball();
		}
		break;

	case ST_SEARCH_ARM:
		if (!search_armed) {
			search_armed = arm_scan();
		} else if (!arm_is_busy()) {
			state = ST_PLAN;
		}
		break;

	case ST_SEARCH_LOOK: {
		link_ball_t b;
		int got = link_ball(&b);
		if (motion_is_busy()) {
			t0 = now;
			break;
		}
		if (search_step < 2 && fast) {
			uint32_t settle = ahead_frames > 0 && search_step == 0 ? FAST_LOOK_SETTLE_MS : FAST_LOOK_TURNED_MS;
			if (now - t0 < settle) {
				look_seq = got ? b.seq : look_seq;
				break;
			}
			if (got && b.seq != look_seq) {
				look_seq = b.seq;
				look_frames++;
				search_hits += front_ball_seen(&b) && in_front_cell(&b, motion_angle() - search_angle0);
			}
			if (search_hits < AUTO_SEARCH_HITS && look_frames < FAST_LOOK_FRAMES && now - t0 < settle + FAST_LOOK_MAX_MS) {
				break;
			}
			if (search_step == 0 && search_hits < AUTO_SEARCH_HITS && !(ahead_frames >= FAST_AHEAD_FRAMES && ahead_near == 0)) {
				search_hits = 0;
				look_frames = 0;
				search_step = 1;
				motion_turn(-AUTO_SEARCH_TURN_DEG, AUTO_TURN_SPEED, AUTO_TURN_ACCEL);
				t0 = now;
				break;
			}
			if (search_step == 1) {
				motion_turn(search_angle0 - motion_angle(), AUTO_TURN_SPEED, AUTO_TURN_ACCEL);
			}
			search_step = 2;
		} else if (search_step < 2) {
			if (now - t0 < AUTO_SCAN_SETTLE_MS) {
				break;
			}
			if (got && front_ball_seen(&b) && in_front_cell(&b, motion_angle() - search_angle0)) {
				search_hits++;
			}
			if (now - t0 < AUTO_SCAN_SETTLE_MS + AUTO_SEARCH_LOOK_MS) {
				break;
			}
			if (search_step == 0 && search_hits < AUTO_SEARCH_HITS) {
				search_hits = 0;
				search_step = 1;
				motion_turn(-AUTO_SEARCH_TURN_DEG, AUTO_TURN_SPEED, AUTO_TURN_ACCEL);
				t0 = now;
				break;
			}
			if (search_step == 1) {
				motion_turn(search_angle0 - motion_angle(), AUTO_TURN_SPEED, AUTO_TURN_ACCEL);
			}
			search_step = 2;
		} else {
			cell_t to = maze_neighbor(pos, heading);
			if (search_hits >= AUTO_SEARCH_HITS && ball_count < AUTO_MAX_BALLS) {
				int known = 0;
				for (int i = 0; i < ball_count; i++) {
					known |= !ball_done[i] && same(balls[i], to) && !(goal == GOAL_THROW && i == ball_index);
				}
				maze_set_avoid(to, 1);
				if (!known) {
					balls[ball_count] = to;
					ball_by_camera[ball_count] = 1;
					ball_done[ball_count] = 0;
					ball_count++;
					found_count++;
				}
				if (goal == GOAL_THROW) {
					state = ST_PLAN;   /* 持っているボールを先に投げる。見つけたボールはよけて通り、あとで取る */
				} else {
					next_ball();
				}
			} else {
				search_clear = to;
				state = ST_PLAN;
			}
		}
		break;
	}

	case ST_DONE:
	case ST_STUCK:
		if (!motion_is_busy() && stepper_is_enabled()) {
			stepper_disable();   /* 終わったら、車輪のモーターの電流を切る（熱と電池のため） */
		}
		break;
	}
}

#if AUTO_PRACTICE
/* ---- 練習（make flash-catch） ---- */
/* 何をしたかの記録。ケーブルなしで走らせて、止まったあとに読めるように、くり返しログに出す */
typedef struct {
	uint32_t ms;
	int8_t state, x, y, dir;
	int16_t ir_fl, ir_fr;
	int8_t ball, deg;
	uint8_t cm, size;
	int16_t aim_mm, aim_deg10;   /* 進む距離と、ボールの方へ回った角度 [0.1deg] */
} practice_record_t;
#define PRACTICE_RECORD_COUNT 1000    /* いっぱいになったら、古いものから消す */
#define PRACTICE_REPORT_MS    15000

static practice_record_t practice_log[PRACTICE_RECORD_COUNT];
static int practice_n;          /* 記録した数（消したものも数える） */
static int practice_prev = -1;
static uint32_t practice_report_at;
static int practice_abort;      /* 1 = 腕の動きが終わるのを待って、始めの状態に戻す */
/* 出発を待つ間のスイッチ: 0 = 離すのを待つ、1 = 押すのを待つ、2 = 押したあと離すのを待つ、3 = AUTO_START_DELAY_MS 待っている、
 * 4 = 前にゲートがある。なくなるのを待っている（大会） */
static int practice_start;
static uint32_t gate_last;       /* 最後にゲートが見えた時刻 */
static uint32_t practice_released;

static void practice_add(uint32_t now, int code, int mm);

/*
 * つなげて走っている間に、横の壁が見え始めた・切れた所と、スラロームの始めと終わりを残す（スラロームを合わせるための調査）。
 * state の列: 50 = 左が切れた、51 = 左が見えた、52 = 右が切れた、53 = 右が見えた、54 = 曲がり終わった、55 = 曲がり始めた、
 * 56 = 曲がり終わってから 80mm 進んだ。fl・fr の列: 横のセンサの左・右の値。aim_mm の列: 走り始めからの道のり [mm]
 */
static void practice_edges(uint32_t now) {
	static int was[2] = { -1, -1 }, turning;
	static float turn_end = -1.0f;
	if (state != ST_MOVE || path_cells <= 1) {
		was[0] = was[1] = -1;
		turning = 0;
		turn_end = -1.0f;
		return;
	}
	int mm = (int)(motion_distance() - move_from), t = motion_turn_speed() != 0.0f;
	if (t != turning) {
		turning = t;
		turn_end = t ? -1.0f : motion_distance();
		practice_add(now, 54 + t, mm);
	}
	if (turn_end >= 0.0f && motion_distance() - turn_end >= 80.0f) {
		turn_end = -1.0f;
		practice_add(now, 56, mm);
	}
	const int seen[2] = { wall_left(), wall_right() };
	for (int i = 0; i < 2; i++) {
		if (was[i] >= 0 && seen[i] != was[i]) {
			practice_add(now, 50 + 2 * i + seen[i], mm);
		}
		was[i] = seen[i];
	}
}

static void practice_record(uint32_t now) {
	practice_edges(now);
	if ((int)state == practice_prev) {
		return;
	}
	practice_prev = (int)state;
	practice_add(now, (int)state, (int)aim_mm);
}

static void practice_add(uint32_t now, int code, int mm) {
	link_ball_t b = { 0 };
	int got = link_ball(&b);
	practice_record_t *r = &practice_log[practice_n++ % PRACTICE_RECORD_COUNT];
	r->ms = now;
	r->state = (int8_t)code;
	r->x = pos.x;
	r->y = pos.y;
	r->dir = (int8_t)heading;
	r->ir_fl = (int16_t)ir_get_median(code >= 50 ? IR_LEFT : IR_FRONT_LEFT);
	r->ir_fr = (int16_t)ir_get_median(code >= 50 ? IR_RIGHT : IR_FRONT_RIGHT);
	r->ball = got ? (int8_t)b.found : -1;
	r->deg = b.deg;
	r->cm = b.cm;
	r->size = b.size;
	r->aim_mm = (int16_t)mm;
	r->aim_deg10 = (int16_t)((motion_angle() - aim_angle0) * 10.0f);
}

static void practice_report(void) {
	int b = ball_count - 1;   /* 探すときは、最後に見つけたボール */
	printf("practice fast=%d ball=(%d,%d) state=%d retry=%d given_up=%d\r\n", fast, b < 0 ? -1 : balls[b].x, b < 0 ? -1 : balls[b].y,
			(int)state, catch_retries, catch_given_up);
	printf("prec,ms,state,x,y,dir,fl,fr,ball,deg,cm,size,aim_mm,aim_deg10\r\n");
	for (int i = practice_n > PRACTICE_RECORD_COUNT ? practice_n - PRACTICE_RECORD_COUNT : 0; i < practice_n; i++) {
		const practice_record_t *r = &practice_log[i % PRACTICE_RECORD_COUNT];
		printf("prec,%lu,%d,%d,%d,%d,%d,%d,%d,%d,%u,%u,%d,%d\r\n", (unsigned long)r->ms, r->state, r->x, r->y, r->dir,
				r->ir_fl, r->ir_fr, r->ball, r->deg, r->cm, r->size, r->aim_mm, r->aim_deg10);
	}
	printf("practice end n=%d\r\n", practice_n);
}

/*
 * 前にゲート（壁）があるか。後ろの壁に付けて置くと約 30mm 手前から見るので、遠くても分かる値で見る。
 * 閉じている: 左右とも見える。開いた: 左右とも見えない（片方だけのときは、まだ開いていないとみなす）
 */
static int gate_closed(void) {
	return ir_get_median(IR_FRONT_LEFT) >= ALIGN_FAR_LEFT && ir_get_median(IR_FRONT_RIGHT) >= ALIGN_FAR_RIGHT;
}
static int gate_open(void) {
	return ir_get_median(IR_FRONT_LEFT) < ALIGN_FAR_LEFT && ir_get_median(IR_FRONT_RIGHT) < ALIGN_FAR_RIGHT;
}

int auto_practice_is_counting(void) {
	return practice_start == 3 ? 1 : (practice_start == 4 ? 2 : 0);
}

/* main ループから auto_loop() の前に呼ぶ */
void auto_practice_update(uint32_t now, int pressed) {
	if (practice_abort) {
		if (!arm_is_busy()) {
			practice_abort = 0;
			auto_init();   /* 腕をホームへ戻し（ファン OFF）、出発を待つ */
			practice_start = 0;
		}
		return;
	}
	if (state != ST_WAIT_GATE) {
		practice_record(now);
		if (pressed) {   /* もう一度押したら止める */
			motion_stop();
			stepper_disable();
			state = ST_DONE;
			practice_abort = 1;
			return;
		}
	} else if (practice_start >= 3) {
		if (practice_start == 3 && gate_closed()) {
			practice_start = 4;   /* 待っている間にゲートが閉まったときも、開くのを待つ */
		}
		if (!gate_open()) {
			gate_last = now;
		}
		if (pressed) {
			practice_start = 0;   /* 動き出す前にもう一度押したら、取りやめる */
		} else if (practice_start == 4 && now - gate_last < AUTO_GATE_OPEN_MS) {
			/* ゲートが開くのを待つ */
		} else if (now - practice_released >= AUTO_START_DELAY_MS && !arm_is_busy()) {
			practice_start = 0;
			practice_n = 0;
			practice_prev = -1;
			depart();
			return;
		}
	} else if (pressed) {
		if (practice_start == 1) {
			practice_start = 2;
			fast = pressed == SWITCH_S5;
		}
	} else if (practice_start == 2) {
		practice_start = 3;
		practice_released = now;
	} else {
		practice_start = 1;
	}
	int stopped = state == ST_WAIT_GATE || state == ST_DONE || state == ST_STUCK;
	/* 書き出しは約 3 秒止まるので、出発を待っている間はしない */
	if (stopped && practice_start < 2 && practice_n > 0 && now - practice_report_at >= PRACTICE_REPORT_MS) {
		practice_report_at = now;
		practice_report();
	}
}
#endif
