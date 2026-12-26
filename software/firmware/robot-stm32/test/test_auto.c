/*
 * app_auto.c を PC 上で動かすテスト（走行の計算 ctl_motion.c も本物を使う）。
 *   make -C test     （software/firmware/robot-stm32 で実行）
 *
 * でたらめな迷路の中で、にせの壁センサの値を機体の位置から作り、次を確かめる。
 *   - ゲートが開くまでは動かない
 *   - 壁を通り抜けず、相手陣地にも入らない
 *   - ボールの区画に入らない（ボールを押さない）
 *   - ボールの隣でボールの方を向いてつかみ、相手陣地との壁の 1 マス手前から、その壁に向けて投げる
 *   - config.h のボール（AUTO_BALLS）を全部投げて止まる
 */
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "config.h"
#include "app_auto.h"
#include "app_arm.h"
#include "ctl_motion.h"
#include "drv_time.h"
#include "fake_hw.h"
#include "sim_maze.h"
#include "drv_switch.h"

#ifndef TRIALS
#define TRIALS 300
#endif
#ifndef TEST_SWITCH
#define TEST_SWITCH SWITCH_S6   /* S5 = 速い走り方 */
#endif
#define GATE_OPEN_MS 2000
/* TEST_GATE: 大会と同じく、スイッチを押したときに前がゲートで塞がれていて、あとで開く。途中で一瞬だけ見えなくなる */
#ifdef TEST_GATE
#define GATE_SHUT(t) ((t) < 9000 && !((t) >= 6000 && (t) < 6150))
#define GATE_GO_MS 9000
#else
#define GATE_SHUT(t) ((t) < GATE_OPEN_MS)
#define GATE_GO_MS GATE_OPEN_MS
#endif
#define TIME_LIMIT_MS ((PRACTICE_SEARCH ? 30 : 10) * 60 * 1000)

static int failures = 0;
#define FAIL(...) do { printf("NG: " __VA_ARGS__); printf("\n"); failures++; } while (0)

/* ---- にせの時間とアーム ---- */
static uint32_t now_ms;
uint32_t time_ms(void) { return now_ms; }
void time_init(void) {}
void time_delay_us(uint32_t us) { (void)us; }

typedef enum { ARM_NONE, ARM_CATCH, ARM_CARRY, ARM_THROW, ARM_HOME, ARM_SCAN } arm_act_t;
static arm_act_t arm_last;
static uint32_t arm_until;
static int arm_start(arm_act_t a, uint32_t ms) {
	if (now_ms < arm_until) return 0;
	arm_last = a;
	arm_until = now_ms + ms;
	return 1;
}
void arm_init(void) {}
void arm_update(void) {}
int arm_is_busy(void) { return now_ms < arm_until; }
/* 下の 4 つは、呼ばれたときに機体の位置が正しいかを調べる */
static int catch_ok(void);
static int throw_ok(void);
static int catches, bad_catch, bad_throw;
static int pushed;   /* ボールを押してもよいことにした迷路の数 */
static int blocked_ok;   /* もう 1 台が唯一の道をふさいでいて、待ち続けた迷路の数 */
static int extra_got, extra_total;   /* 相手が投げ込んだボールのうち、拾って投げた数 / 置いた数 */
static int caught[AUTO_BALL_COUNT];
/*
 * つかみ損ね: TEST_CATCH_FAIL_PCT % の割合で、つかむ位置が正しくてもボールが吸い付かず、床に残る
 */
#ifndef TEST_CATCH_FAIL_PCT
#define TEST_CATCH_FAIL_PCT 0
#endif
static int holding;      /* ボールを持っている */
static int held_init = -1, held_extra = -1;   /* 持っているボール（最初からあるボールの番号 / 投げ込まれたボールの番号） */
static void drop_ball(void);
static int empty_throw;  /* ボールを持たずに投げた回数 */
static int missed_total, given_up_total, retried_total, rejected_total;
static int scanning;   /* 腕を上げて見回す姿勢（カメラが前を向く） */
static int arm_catched;
int arm_catch(void) { if (!arm_start(ARM_CATCH, 1500)) return 0; arm_catched = 1; scanning = 0; catches++; if (!catch_ok()) bad_catch++; return 1; }
static int slip_pending;
/*
 * 周りに壁が 1 枚もない区画でつかんで滑ると、次に壁に当てるまで直せない。このときの「回るときに当たった」
 * 「投げる位置のずれ」は分けて数え、全体の 1% を超えたら失敗にする
 */
static int slip_open, open_total, rub_total;
int arm_carry(void) { if (!arm_start(ARM_CARRY, 1000)) return 0; if (arm_catched) { arm_catched = 0; slip_pending = 1; } scanning = 1; return 1; }   /* 運ぶ姿勢でも、カメラは前が見える */
int arm_look(void) { if (!arm_start(ARM_SCAN, 1500)) return 0; scanning = 1; return 1; }
int arm_scan(void) { if (!arm_start(ARM_SCAN, 1500)) return 0; scanning = 1; drop_ball(); return 1; }
static void report_throw(void);
static void after_throw_slip(void);
int arm_throw(void) { if (!arm_start(ARM_THROW, 1500)) return 0; scanning = 0; if (!holding) empty_throw++; holding = 0; held_init = held_extra = -1; if (!throw_ok()) { bad_throw++; report_throw(); } after_throw_slip(); return 1; }
static int homed;
static uint32_t arm_until_home;
int arm_home(void) { if (!arm_start(ARM_HOME, 1500)) return 0; scanning = 0; drop_ball(); if (!homed) arm_until_home = arm_until; homed = 1; return 1; }

/*
 * ---- にせのもう 1 台 ----
 * TEST_PEER のとき、ボールまでの道の途中の区画に、もう 1 台が止まったままいる（故障した、など）。
 * 機体はその区画に入らず、回り道があれば回り道をする。壁センサには、もう 1 台が壁のように見える。
 */
#include "drv_link.h"
#include "drv_fan.h"
static int fan_on;
void fan_init(void) {}
void fan_set(int on) { fan_on = on; }
int fan_is_on(void) { return fan_on; }
static int peer_on;
static int peer_x = -1, peer_y = -1;
static int peer_entered;
int link_peer(link_peer_t *out) {
	if (!peer_on) return 0;
	out->id = AUTO_ROBOT_ID == 0 ? 1 : 0;
	out->x = out->nx = (int8_t)peer_x;
	out->y = out->ny = (int8_t)peer_y;
	out->status = 1;
	return 1;
}
static int sent_count;
int link_send_self(const link_peer_t *self) { (void)self; sent_count++; return 1; }

/*
 * ---- 相手が投げ込んだボールと、にせのカメラ ----
 * TEST_EXTRA_BALLS のとき、自分の陣地のでたらめな区画にボールを置く（機体は最初は知らない）。
 * 見回す姿勢のとき、カメラの左右 ±30°・4 区画以内にあれば、いちばん近いものを返す
 * （ボールは壁より高いので、壁の向こうでも上の部分が見えるとする）。
 */
#ifndef TEST_EXTRA_BALLS
#define TEST_EXTRA_BALLS 0
#endif
#define EXTRA_MAX 4
#ifndef CAM_DEG_ERR
#define CAM_DEG_ERR 3.0
#endif
#ifndef CAM_DIST_ERR
#define CAM_DIST_ERR 0.10
#endif
/* カメラの結果の遅れ [ms]。画像を撮ってから STM32 に届くまで（その間に機体が回っていると、古い向きの結果になる） */
#ifndef CAM_LAG_MS
#define CAM_LAG_MS 150
#endif
/* ボールが区画の真ん中からずれている量の上限 [mm]（前後・左右それぞれ） */
#ifndef TEST_BALL_OFF
#define TEST_BALL_OFF 0
#endif
static double off_x[8], off_y[8];   /* 最初からあるボール、投げ込まれたボールの順 */
#define HIST_N 512
static double hist_x[HIST_N], hist_y[HIST_N], hist_deg[HIST_N];
static const int8_t BALLS[AUTO_BALL_COUNT][2] = AUTO_BALLS;
static int extra_n;
static int extra_x[EXTRA_MAX], extra_y[EXTRA_MAX], extra_caught[EXTRA_MAX];
static void field_pose(void);
static double fx, fy, fdeg;
static uint8_t cam_seq;
static int link_ball_now(link_ball_t *out);
#define CAM_FRAME_MS 50
/* 実機と同じく、結果は CAM_FRAME_MS ごとに 1 つ届き、次が届くまで同じものが読める */
int link_ball(link_ball_t *out) {
	static uint32_t frame = 0xFFFFFFFF;
	static link_ball_t last;
	static int got;
	if (now_ms / CAM_FRAME_MS != frame) {
		frame = now_ms / CAM_FRAME_MS;
		got = link_ball_now(&last);
	}
	if (got) *out = last;
	return got;
}
static int link_ball_now(link_ball_t *out) {
	if (!scanning || now_ms < arm_until + CAM_LAG_MS) return 0;
	/* CAM_LAG_MS 前の機体の位置で撮った画像の結果 */
	double px, py, pdeg;
	if (CAM_LAG_MS == 0) {
		field_pose();
		px = fx; py = fy; pdeg = fdeg;
	} else {
		int h = (int)((now_ms - CAM_LAG_MS) % HIST_N);   /* hist は auto_loop() のあとに書くので、1ms 以上前のものを読む */
		px = hist_x[h]; py = hist_y[h]; pdeg = hist_deg[h];
	}
	double a = pdeg * M_PI / 180.0;
	double camx = px + AUTO_CAM_AHEAD_MM * cos(a) - AUTO_CAM_LEFT_MM * sin(a);
	double camy = py + AUTO_CAM_AHEAD_MM * sin(a) + AUTO_CAM_LEFT_MM * cos(a);
	int best = -1; double bd = 1e9, bdeg = 0;
	for (int i = 0; i < extra_n + AUTO_BALL_COUNT; i++) {
		int bxc, byc;
		if (i < extra_n) {
			if (extra_caught[i]) continue;
			bxc = extra_x[i]; byc = extra_y[i];
		} else {
			if (caught[i - extra_n]) continue;   /* 最初からあるボール（まだ床にある） */
			bxc = BALLS[i - extra_n][0]; byc = BALLS[i - extra_n][1];
		}
		int k = i < extra_n ? AUTO_BALL_COUNT + i : i - extra_n;
		double bx = (bxc + 0.5) * CELL_MM + off_x[k] - camx, by = (byc + 0.5) * CELL_MM + off_y[k] - camy;
		double d = hypot(bx, by);
		double deg = atan2(by, bx) * 180.0 / M_PI - pdeg;
		deg -= 360.0 * floor((deg + 180.0) / 360.0);
		if (fabs(deg) > 30.0 || d > 4 * CELL_MM) continue;
		if (d < bd) { bd = d; best = i; bdeg = deg; }
	}
	out->found = best >= 0;
	/* カメラの誤差: 向き ±CAM_DEG_ERR°、距離 ±CAM_DIST_ERR（割合） */
	double ed = ((rand() % 2001) / 1000.0 - 1.0) * CAM_DEG_ERR;
	double er = 1.0 + ((rand() % 2001) / 1000.0 - 1.0) * CAM_DIST_ERR;
	out->deg = (int8_t)lround(bdeg + ed);
	out->cm = (uint8_t)(best >= 0 ? lround(bd * er / 10.0) : 0);
	out->size = 0;
	if (best >= 0) {
		/* 写る大きさ（±1 画素の誤差） */
		double z = bd * cos(bdeg * M_PI / 180.0);
		if (z < 40) z = 40;
		double px = 2 * CAM_FOCAL_PX * BALL_RADIUS_MM / sqrt(z * z - BALL_RADIUS_MM * BALL_RADIUS_MM) + CAM_SIZE_EXTRA_PX;
		out->size = (uint8_t)lround(px + (rand() % 2001) / 1000.0 - 1.0);
	}
	out->seq = cam_seq++;
	return 1;
}

/* つかんだあとの滑り: 向き ±TEST_SLIP_DEG、前後 ±TEST_SLIP_MM（でたらめ） */
#ifndef TEST_SLIP_DEG
#define TEST_SLIP_DEG 0
#define TEST_SLIP_MM 0
#endif
/* 投げた反動の滑り: 向き ±TEST_THROW_SLIP_DEG、前後 ±TEST_THROW_SLIP_MM */
#ifndef TEST_THROW_SLIP_DEG
#define TEST_THROW_SLIP_DEG 0
#define TEST_THROW_SLIP_MM 0
#endif
static void slip(double deg, double mm);
static uint32_t first_throw;   /* 1 個目を投げた時刻 */
static int left_total;         /* 見つけられずに終わったボール */
/* ---- 機体の位置（フィールドの座標 [mm]） ---- */
static double base_x, base_y, base_deg;   /* 計算の原点が、本当はどこにあるか */
static void field_pose(void) {
	pose_t p = motion_pose();
	double a0 = base_deg * M_PI / 180.0, cx = base_x, cy = base_y;
	fx = cx + p.x * cos(a0) - p.y * sin(a0);
	fy = cy + p.x * sin(a0) + p.y * cos(a0);
	fdeg = base_deg + p.theta;
}
/* 車輪が滑って、計算に入らないまま、その場で deg 回り、向いている方へ mm ずれる */
static void slip(double deg, double mm) {
	field_pose();
	double r = deg * M_PI / 180.0, dx = base_x - fx, dy = base_y - fy;
	base_x = fx + dx * cos(r) - dy * sin(r) + mm * cos(fdeg * M_PI / 180.0 + r);
	base_y = fy + dx * sin(r) + dy * cos(r) + mm * sin(fdeg * M_PI / 180.0 + r);
	base_deg += deg;
	field_pose();
}
static void after_throw_slip(void) {
	if (!first_throw) first_throw = now_ms;
	if (TEST_THROW_SLIP_DEG > 0)
		slip(((rand() % 2001) / 1000.0 - 1.0) * TEST_THROW_SLIP_DEG, ((rand() % 2001) / 1000.0 - 1.0) * TEST_THROW_SLIP_MM);
}
static int cur_cell_x(void);
static int cur_cell_y(void);
static int cur_dir(void);
/*
 * 機体の前後の縁が壁に当たると、それ以上進まず（車輪だけ滑る）、押されて向きが壁にそろう。
 * ずれたまま回ると、角（中心から約 70mm）が壁に当たる: turn_hit に、めり込んだ量の最大を残す
 */
static double turn_hit;
static double slalom_hit = -1e9, slalom_worst = -1e9;   /* 進みながら曲がるとき、機体の縁が壁や柱にめり込んだ量（負ならすき間） */
static cell_t slip_cell;
static int slipped;   /* つかんだあとに滑って、まだその区画にいる（2 面に当て終わるまでは直っていないので、この間の旋回は数えない） */
static void contact(void) {
	field_pose();
	int x = cur_cell_x(), y = cur_cell_y(), d = cur_dir();
	if (!in(x, y)) return;
	double ox = fx - (x + 0.5) * CELL_MM, oy = fy - (y + 0.5) * CELL_MM;
	const double face = CELL_MM / 2 - WALL_HALF_MM;
	double err = fdeg - lround(fdeg / 90.0) * 90.0;
	if (fabs(motion_turn_speed()) > 0 && fabs(motion_speed()) >= 1) {
		double a = fdeg * M_PI / 180.0;
		for (int i = 0; i <= 24; i++) for (int s = -1; s <= 1; s += 2) {
			/* 機体の形: 後ろ 53mm から前 20mm までは幅 90mm、その先は前 65mm・幅 50mm へ細くなるとみなす */
			double u = -BODY_REAR_MM + (BODY_REAR_MM + BODY_FRONT_MM) * i / 24.0;
			double w = s * (u < 20 ? 45.0 : 45.0 - 20.0 * (u - 20) / (BODY_FRONT_MM - 20));
			double px = fx + u * cos(a) - w * sin(a), py = fy + u * sin(a) + w * cos(a);
			int cx = (int)floor(px / CELL_MM), cy = (int)floor(py / CELL_MM);
			if (!in(cx, cy)) continue;
			double qx = px - (cx + 0.5) * CELL_MM, qy = py - (cy + 0.5) * CELL_MM;
			for (int k = 0; k < 4; k++) if (twall(cx, cy, k)) slalom_hit = fmax(slalom_hit, qx * DX[k] + qy * DY[k] - face);
			slalom_hit = fmax(slalom_hit, fmin(fabs(qx), fabs(qy)) - face);   /* 柱 */
		}
		return;
	}
	if (fabs(motion_turn_speed()) > 0 && fabs(motion_speed()) < 1) {
		if (fabs(err) > 25 && !slipped)
			for (int k = 0; k < 4; k++)
				if (twall(x, y, k)) turn_hit = fmax(turn_hit, ox * DX[k] + oy * DY[k] + 70.0 - face);
		return;
	}
	for (int s = 1; s >= -1; s -= 2) {
		int wd = s > 0 ? d : (d + 2) & 3;
		if (!twall(x, y, wd)) continue;
		double ext = s > 0 ? BODY_FRONT_MM : BODY_REAR_MM, half = s > 0 ? 25 : 45, e = fabs(err) * M_PI / 180.0;
		double over = ox * DX[wd] + oy * DY[wd] + ext * cos(e) + half * sin(e) - face;
		if (over <= 0) continue;
		base_x -= over * DX[wd]; base_y -= over * DY[wd];
		slip(-copysign(fmin(fabs(err), over / half * 180.0 / M_PI), err), 0);
	}
}
static int cur_cell_x(void) { return (int)floor(fx / CELL_MM); }
static int cur_cell_y(void) { return (int)floor(fy / CELL_MM); }
static int cur_dir(void) { return ((int)lround(fdeg / 90.0) % 4 + 4) % 4; }

/* 区画の中央からのずれ（進む向きと横）。つかむ・投げるときに確かめる */
static double off_center(void) {
	double dx = fx - (cur_cell_x() + 0.5) * CELL_MM, dy = fy - (cur_cell_y() + 0.5) * CELL_MM;
	return sqrt(dx * dx + dy * dy);
}

/* つかむとき: 吸い口（車軸から CELL_MM - AUTO_APPROACH_MM 前）が、ボールの真上（20mm 以内）にある */
static double catch_err;   /* つかめたときの、吸い口とボールのずれの最大 [mm] */
static int catch_ok(void) {
	field_pose();
	double bx = fx + (180.0 - AUTO_APPROACH_MM) * cos(fdeg * M_PI / 180.0), by = fy + (180.0 - AUTO_APPROACH_MM) * sin(fdeg * M_PI / 180.0);
	for (int i = PRACTICE_SEARCH ? AUTO_BALL_COUNT : 0; i < AUTO_BALL_COUNT; i++) {
		double cx = (BALLS[i][0] + 0.5) * CELL_MM + off_x[i], cy = (BALLS[i][1] + 0.5) * CELL_MM + off_y[i];
		if (hypot(bx - cx, by - cy) < 20) {
			catch_err = fmax(catch_err, hypot(bx - cx, by - cy));
			if (caught[i]) return 0;   /* 同じボールを 2 回つかもうとした */
			if (rand() % 100 < TEST_CATCH_FAIL_PCT) { missed_total++; return 1; }   /* 吸い付かなかった */
			caught[i] = 1;
			holding = 1; held_init = i; held_extra = -1;
			return 1;
		}
	}
	for (int i = 0; i < extra_n; i++) {
		double cx = (extra_x[i] + 0.5) * CELL_MM + off_x[AUTO_BALL_COUNT + i], cy = (extra_y[i] + 0.5) * CELL_MM + off_y[AUTO_BALL_COUNT + i];
		if (hypot(bx - cx, by - cy) < 20 && !extra_caught[i]) {
			catch_err = fmax(catch_err, hypot(bx - cx, by - cy));
			if (rand() % 100 < TEST_CATCH_FAIL_PCT) { missed_total++; return 1; }
			extra_caught[i] = 1;
			holding = 1; held_extra = i; held_init = -1;
			return 1;
		}
	}
	return 0;
}

/*
 * 持っているボールを、投げずにファンを止めた（つかみ損ねたと思い違えた）: ボールは元の区画の床に戻るとする
 */
static int dropped_total;
static void drop_ball(void) {
	if (holding) {
		if (held_init >= 0) caught[held_init] = 0;
		if (held_extra >= 0) extra_caught[held_extra] = 0;
		dropped_total++;
	}
	holding = 0; held_init = held_extra = -1;
}

/* 投げるとき: 区画の中央にいて、前の区画とは壁がなく、その先が相手陣地との壁 */
static int throw_blocked;
static int throw_near;    /* 前へ進まずに、区画の中央から投げた回数 */
static int throw_ok_at(void);
static int throw_ok(void) {
	field_pose();
	double sx = fx, sy = fy, a = fdeg * M_PI / 180.0;
	fx -= AUTO_THROW_AHEAD_MM * cos(a);   /* 前へ進んだ分を引いて、区画の中央と比べる */
	fy -= AUTO_THROW_AHEAD_MM * sin(a);
	int ok = throw_ok_at();
	fx = sx;
	fy = sy;
	if (!ok && (ok = throw_ok_at()) && !twall(cur_cell_x(), cur_cell_y(), cur_dir())) {
		int nx = cur_cell_x() + DX[cur_dir()], ny = cur_cell_y() + DY[cur_dir()], ball = 0;
		for (int i = 0; i < extra_n; i++) ball |= !extra_caught[i] && extra_x[i] == nx && extra_y[i] == ny;
		if (ball) throw_blocked++;   /* 前の区画に別のボールがあり、ほかに投げる場所もない */
		else throw_near++;
	}
	return ok;
}
static int throw_ok_at(void) {
	int x = cur_cell_x(), y = cur_cell_y(), d = cur_dir();
	if (!fan_on) return 0;   /* 投げる前にファンを回し直していない */
	if (fabs(fdeg - lround(fdeg / 90.0) * 90.0) > 2) return 0;
	if (TEST_SLIP_MM > 0) {
		/* 滑らせるとき: その方向に壁がない区画では、ずれを直す手がかりがないので 35mm まで認める */
		int wx = twall(x, y, 0) || twall(x, y, 2), wy = twall(x, y, 1) || twall(x, y, 3);
		if (fabs(fx - (x + 0.5) * CELL_MM) > (wx ? 20 : 35) || fabs(fy - (y + 0.5) * CELL_MM) > (wy ? 20 : 35)) return 0;
	} else if (off_center() > 20) {
		return 0;
	}
#if AUTO_PRACTICE && !PRACTICE_SEARCH
	return x == PRACTICE_THROW_X && y == PRACTICE_THROW_Y && d == PRACTICE_THROW_DIR;
#endif
	int ax = x + DX[d], ay = y + DY[d], bx = ax + DX[d], by = ay + DY[d];
	if (!in(ax, ay) || !in(bx, by)) return 0;
	return ours[x][y] && ours[ax][ay] && !ours[bx][by] && !twall(x, y, d) && twall(ax, ay, d);
}

static void report_throw(void) {
	if (!getenv("SEED")) return;
	field_pose();
	int x = cur_cell_x(), y = cur_cell_y(), d = cur_dir();
	cell_t c = auto_cell();
	printf("  投げた: 本当 (%d,%d) 向き %d ずれ %.1fmm 角度 %.1f / 推定 (%d,%d) 向き %d\n",
			x, y, d, off_center(), fdeg, c.x, c.y, auto_heading());
	int ax = x + DX[d], ay = y + DY[d], bx = ax + DX[d], by = ay + DY[d];
	printf("  ours here %d, a(%d,%d) ours %d, b(%d,%d) ours %d, wall here→a %d, wall a→b %d\n",
			ours[x][y], ax, ay, in(ax, ay) ? ours[ax][ay] : -1, bx, by, in(bx, by) ? ours[bx][by] : -1,
			twall(x, y, d), in(ax, ay) ? twall(ax, ay, d) : -1);
}

/*
 * 機体の位置から、にせの壁センサの値を作る。
 * 横のセンサは、区画の中央にいるとき IR_CENTER_*、壁に 1mm 近づくごとに増える。増え方は反応の強さに比例し、
 * 中央の値が IR_CENTER_REF のセンサで IR_PER_MM。
 * 向きが傾くと、片方の壁に近づくのと同じように見える（センサは車軸より前にあるため）。
 * 横のセンサは車軸の IR_SIDE_AHEAD_MM 前を見る。区画の境目の前後 POST_SEEN_MM では、壁がなくても柱が見える
 * （区画の中央にいるときは境目の 13mm 手前を見るので、横の壁は分からない）。
 */
#define POST_SEEN_MM 15.0
#define IR_PER_MM 20.0
#define FRONT_SIDE_MM 50.0
/* 中央からの位置 at [mm]（手前が負）での前のセンサの値。side: 1 = 左、2 = 右 */
static int32_t front_value(double at, int side) {
	static const float t[][3] = IR_FRONT_TABLE;
	const int n = (int)(sizeof(t) / sizeof(t[0]));
	if (at >= t[0][0]) return (int32_t)t[0][side];
	for (int i = 1; i < n; i++)
		if (at >= t[i][0]) return (int32_t)(t[i][side] + (at - t[i][0]) / (t[i - 1][0] - t[i][0]) * (t[i - 1][side] - t[i][side]));
	double v = t[n - 1][side] * (1.0 - (t[n - 1][0] - at) / 100.0);
	return v > 0 ? (int32_t)v : 0;
}
static void set_ir(void) {
	field_pose();
	int x = cur_cell_x(), y = cur_cell_y(), d = cur_dir();
	if (!in(x, y)) return;
	int l = (d + 1) & 3, r = (d + 3) & 3;
	/* 進む向きに対して左がプラスの横ずれ（センサの位置で） */
	double cx = (x + 0.5) * CELL_MM, cy = (y + 0.5) * CELL_MM;
	double err_deg = fdeg - d * 90.0;
	err_deg -= 360.0 * floor((err_deg + 180.0) / 360.0);
	double lat = -(fx - cx) * DY[d] + (fy - cy) * DX[d] + IR_SIDE_AHEAD_MM * sin(err_deg * M_PI / 180.0);
	double vl = IR_CENTER_LEFT * (1.0 + IR_PER_MM * lat / IR_CENTER_REF);
	double vr = IR_CENTER_RIGHT * (1.0 - IR_PER_MM * lat / IR_CENTER_REF);
	/* 横のセンサが見ている所 */
	double sx = fx + IR_SIDE_AHEAD_MM * DX[d], sy = fy + IR_SIDE_AHEAD_MM * DY[d];
	int ax = (int)floor(sx / CELL_MM), ay = (int)floor(sy / CELL_MM);
	double along = DX[d] ? sx : sy;
	double from_edge = fabs(along - lround(along / CELL_MM) * CELL_MM);
	int post = from_edge < POST_SEEN_MM;
	int is_peer_l = peer_on && ax + DX[l] == peer_x && ay + DY[l] == peer_y;
	int is_peer_r = peer_on && ax + DX[r] == peer_x && ay + DY[r] == peer_y;
	int side_l = post || is_peer_l || (in(ax, ay) && twall(ax, ay, l));
	int side_r = post || is_peer_r || (in(ax, ay) && twall(ax, ay, r));
	int is_peer_f = peer_on && x + DX[d] == peer_x && y + DY[d] == peer_y;
	fake_ir[IR_LEFT] = side_l ? (int32_t)(vl < 0 ? 0 : vl) : 0;
	fake_ir[IR_RIGHT] = side_r ? (int32_t)(vr < 0 ? 0 : vr) : 0;
	int front = twall(x, y, d) || is_peer_f;
	if (GATE_SHUT(now_ms) && x == AUTO_START_X && y == AUTO_START_Y && d == AUTO_START_DIR) front = 1;   /* ゲート */
	/* 前の値は、実測の表（IR_FRONT_TABLE）から作る */
	double to_center = -((fx - cx) * DX[d] + (fy - cy) * DY[d]);   /* 中央まであと何 mm か */
	/* 傾いていると、左右で壁までの距離が変わる（センサは中心から FRONT_SIDE_MM 横） */
	double tilt = FRONT_SIDE_MM * tan(err_deg * M_PI / 180.0);
	fake_ir[IR_FRONT_LEFT] = front ? front_value(-to_center - tilt, 1) : 0;
	fake_ir[IR_FRONT_RIGHT] = front ? front_value(-to_center + tilt, 2) : 0;
}

static void reset_sim(void) {
	for (int i = 0; i < STEPPER_COUNT; i++) { fake_wheel_mm[i] = 0; fake_wheel_speed[i] = 0; }
	now_ms = 0;
	arm_until = 0;
	catches = bad_catch = bad_throw = 0;
	homed = 0;
	arm_until_home = 0;
	for (int i = 0; i < AUTO_BALL_COUNT; i++) caught[i] = 0;
	holding = 0;
	held_init = held_extra = -1;
	empty_throw = 0;
	throw_near = 0;
	turn_hit = 0;
	slip_open = 0;
	slalom_hit = -1e9;
	slipped = 0;
	motion_init();
	motion_reset_pose();
	base_x = (AUTO_START_X + 0.5) * CELL_MM; base_y = (AUTO_START_Y + 0.5) * CELL_MM; base_deg = AUTO_START_DIR * 90.0;
}

/* 本当の迷路で a から b への最短の歩数（区画 skip は通らない）。行けなければ -1 */
static int skip_balls;   /* 1 のとき、行き先以外のボールの区画も通らない */
static int true_dist(int ax, int ay, int bx, int by, int skip_x, int skip_y, int path[][2], int *plen) {
	static int dist[MAZE_SIZE][MAZE_SIZE], prev[MAZE_SIZE][MAZE_SIZE];
	static int q[MAZE_SIZE * MAZE_SIZE][2];
	for (int x = 0; x < MAZE_SIZE; x++) for (int y = 0; y < MAZE_SIZE; y++) dist[x][y] = -1;
	int h = 0, t = 0;
	dist[ax][ay] = 0; q[t][0] = ax; q[t][1] = ay; t++;
	while (h < t) {
		int x = q[h][0], y = q[h][1]; h++;
		for (int d = 0; d < 4; d++) {
			int nx = x + DX[d], ny = y + DY[d];
			if (!in(nx, ny) || twall(x, y, d) || !ours[nx][ny] || dist[nx][ny] >= 0) continue;
			if (nx == skip_x && ny == skip_y) continue;
			if (skip_balls && !(nx == bx && ny == by)) {
				int is_ball = 0;
				for (int i = 0; i < AUTO_BALL_COUNT; i++) if (BALLS[i][0] == nx && BALLS[i][1] == ny) is_ball = 1;
				if (is_ball) continue;
			}
			dist[nx][ny] = dist[x][y] + 1; prev[nx][ny] = d;
			q[t][0] = nx; q[t][1] = ny; t++;
		}
	}
	if (dist[bx][by] < 0) return -1;
	if (path) {
		int n = dist[bx][by], x = bx, y = by;
		*plen = n + 1;
		for (int i = n; i >= 0; i--) {
			path[i][0] = x; path[i][1] = y;
			if (i > 0) { int d = prev[x][y]; x -= DX[d]; y -= DY[d]; }
		}
	}
	return dist[bx][by];
}

/* 今いる区画から、もう 1 台とボールの区画を通らずに、投げられる場所のどれかへ行けるか */
static int throw_spot_reachable(void) {
	field_pose();
	int cx = cur_cell_x(), cy = cur_cell_y(), ok = 0;
	skip_balls = 1;
	for (int x = 0; x < MAZE_SIZE && !ok; x++) for (int y = 0; y < MAZE_SIZE && !ok; y++) for (int d = 0; d < 4 && !ok; d++) {
		int ax = x + DX[d], ay = y + DY[d], bx = ax + DX[d], by = ay + DY[d];
		if (!in(ax, ay) || !in(bx, by)) continue;
		if (!ours[x][y] || !ours[ax][ay] || ours[bx][by] || twall(x, y, d) || !twall(ax, ay, d)) continue;
		ok = true_dist(cx, cy, x, y, peer_x, peer_y, NULL, NULL) >= 0;
	}
	skip_balls = 0;
	return ok;
}

#ifdef TEST_MAZE46
/* 実物の 4×6 の迷路（2026-12-25 に実機で探索した地図。相手陣地とみなす y=5 との間は全部塞いだ）。上の行ほど y が大きい */
static void make_maze46(unsigned seed) {
	static const char *m[] = {
		"+---+---+---+---+", "|               |", "+---+---+---+---+", "|       |       |",
		"+   +   +   +   +", "|   |       |   |", "+   +---+---+   +", "|   |       |   |",
		"+   +   +   +   +", "|   |   |   |   |", "+   +   +---+   +", "|   |           |", "+---+---+---+---+" };
	srand(seed);
	for (int x = 0; x < MAZE_SIZE; x++) for (int y = 0; y < MAZE_SIZE; y++) { truth[x][y] = 15; ours[x][y] = x < 4 && y < PRACTICE_ENEMY_Y; }
	for (int x = 0; x < 4; x++) for (int y = 0; y < 6; y++) {
		int r = 11 - 2 * y, c = 4 * x + 2;
		truth[x][y] = (uint8_t)((m[r][c + 2] == '|') | (m[r - 1][c] == '-') << 1 | (m[r][c - 2] == '|') << 2 | (m[r + 1][c] == '-') << 3);
	}
}
#endif
#ifdef TEST_FIELD_H
/* 自分の陣地が横 16 × 縦 TEST_FIELD_H の、でたらめな迷路。相手陣地との間は全部壁。どの区画にも行ける */
static void make_field(unsigned seed) {
	static int q[MAZE_SIZE * MAZE_SIZE][2];
	static uint8_t seen[MAZE_SIZE][MAZE_SIZE];
	int n = 1;
	srand(seed);
	for (int x = 0; x < MAZE_SIZE; x++) for (int y = 0; y < MAZE_SIZE; y++) { truth[x][y] = 15; ours[x][y] = y < TEST_FIELD_H; seen[x][y] = 0; }
	q[0][0] = AUTO_START_X; q[0][1] = AUTO_START_Y; seen[AUTO_START_X][AUTO_START_Y] = 1;
	while (n > 0) {   /* 穴掘り法 */
		int x = q[n - 1][0], y = q[n - 1][1], r = rand() & 3, k;
		for (k = 0; k < 4; k++) {
			int d = (r + k) & 3, nx = x + DX[d], ny = y + DY[d];
			if (!in(nx, ny) || !ours[nx][ny] || seen[nx][ny]) continue;
			truth[x][y] &= (uint8_t)~(1 << d); truth[nx][ny] &= (uint8_t)~(1 << ((d + 2) & 3));
			seen[nx][ny] = 1; q[n][0] = nx; q[n][1] = ny; n++;
			break;
		}
		if (k == 4) n--;
	}
	for (int i = 0; i < 25; i++) {   /* 壁をいくつか抜いて、回り道を作る */
		int x = rand() % MAZE_SIZE, y = rand() % TEST_FIELD_H, d = rand() & 3, nx = x + DX[d], ny = y + DY[d];
		if (!in(nx, ny) || !ours[nx][ny]) continue;
		truth[x][y] &= (uint8_t)~(1 << d); truth[nx][ny] &= (uint8_t)~(1 << ((d + 2) & 3));
	}
}
#endif
static int64_t run_ms, on_ms;   /* 全部の時間と、車輪に電流を流した時間 */
static int64_t carry_ms;   /* つかんでから投げるまでの時間 */
static uint32_t catch_at;
static uint32_t longest_ms;   /* いちばん長くかかった時間 */
static int over_5min;
static int64_t all_ms;   /* 全部の区画を見終わるまで */
static int true_dist(int ax, int ay, int bx, int by, int skip_x, int skip_y, int path[][2], int *plen);

static void run_trial(unsigned seed, int *done, int64_t *total_ms) {
#ifdef TEST_MAZE46
	make_maze46(seed);
#elif defined(TEST_FIELD_H)
	make_field(seed);
	sim_open(AUTO_START_X, AUTO_START_Y, AUTO_START_DIR);   /* スタートの前はゲートで、開けば必ず通れる */
#else
	make_maze(seed, 6);   /* AUTO_BALLS（x < 6）が自分の陣地に入るようにする */
	sim_open(AUTO_START_X, AUTO_START_Y, AUTO_START_DIR);   /* ゲートの先は通れる */
	sim_open(AUTO_START_X, AUTO_START_Y, (AUTO_START_DIR + 2) & 3);   /* 後ろが内側なら通れるようにする（見ていない側） */
#endif
	reset_sim();
	catch_at = first_throw = 0;
#if PRACTICE_SEARCH
	caught[0] = 1;   /* AUTO_BALLS のボールは置かない（TEST_EXTRA_BALLS を探す） */
#endif
	peer_on = 0;
	peer_entered = 0;
	scanning = 0;
	extra_n = 0;
	for (int i = 0; i < TEST_EXTRA_BALLS && i < EXTRA_MAX; i++) {
		int x, y, ok;
		do {
			x = rand() % MAZE_SIZE; y = rand() % MAZE_SIZE;
			ok = ours[x][y] && !(x == AUTO_START_X && y == AUTO_START_Y);
			for (int j = 0; j < AUTO_BALL_COUNT; j++) if (!PRACTICE_SEARCH && BALLS[j][0] == x && BALLS[j][1] == y) ok = 0;
			if (PRACTICE_SEARCH && ok) ok = true_dist(AUTO_START_X, AUTO_START_Y, x, y, -1, -1, NULL, NULL) > 0;
			for (int j = 0; j < extra_n; j++) if (extra_x[j] == x && extra_y[j] == y) ok = 0;
		} while (!ok);
		extra_x[extra_n] = x; extra_y[extra_n] = y; extra_caught[extra_n] = 0; extra_n++;
	}
#ifdef TEST_PEER
	{
		/* 自分のボールのうち最初のものへの道の、4 区画目に置く（ボールの区画のすぐ隣は避ける） */
		static const uint8_t owner[AUTO_BALL_COUNT] = AUTO_BALL_OWNER;
		int bi = 0;
		while (bi < AUTO_BALL_COUNT && AUTO_ROBOT_COUNT >= 2 && owner[bi] != AUTO_ROBOT_ID) bi++;
		static int path[MAZE_SIZE * MAZE_SIZE][2];
		int plen = 0;
		if (true_dist(AUTO_START_X, AUTO_START_Y, BALLS[bi][0], BALLS[bi][1], -1, -1, path, &plen) >= 6) {
			peer_x = path[3][0];
			peer_y = path[3][1];
			peer_on = 1;
		}
	}
#endif
	for (int i = 0; i < 8; i++) {
		off_x[i] = ((rand() % 2001) / 1000.0 - 1.0) * TEST_BALL_OFF;
		off_y[i] = ((rand() % 2001) / 1000.0 - 1.0) * TEST_BALL_OFF;
	}
	set_ir();
	slip_pending = 0;
	auto_init();
	int px = AUTO_START_X, py = AUTO_START_Y;
#ifdef TEST_GATE
	int gate_moved = 0;
	base_y -= 31;   /* 後ろの壁に付けて置く */
	set_ir();
#endif
	int moved_before_gate = 0, moved_before_home = 0, pushed_noted = 0;
	for (now_ms = 1; now_ms < TIME_LIMIT_MS; now_ms++) {
		if (slip_pending) {
			slip_pending = 0;
			slipped = 1;
			field_pose();
			int open = 1;
			for (int k = 0; k < 4; k++) if (twall(cur_cell_x(), cur_cell_y(), k)) open = 0;
			slip_open |= open;
			slip_cell = auto_cell();
			slip(((rand() % 2001) / 1000.0 - 1.0) * TEST_SLIP_DEG, ((rand() % 2001) / 1000.0 - 1.0) * TEST_SLIP_MM);
		}
		if (holding && !catch_at) catch_at = now_ms;
		run_ms++; on_ms += stepper_is_enabled() != 0;
		if (motion_is_busy() && !stepper_is_enabled()) { FAIL("迷路 %u: 電流を切ったまま動こうとした", seed); return; }
		set_ir();
		motion_tick();
		fake_advance_1ms();
		contact();
#if AUTO_PRACTICE
		auto_practice_update(now_ms, now_ms >= GATE_OPEN_MS && now_ms < GATE_OPEN_MS + 100 ? TEST_SWITCH : 0);
		if (now_ms < GATE_OPEN_MS + 100 + AUTO_START_DELAY_MS && (fabs(motion_speed()) > 0 || fabs(motion_turn_speed()) > 0)) { FAIL("迷路 %u: スイッチを離してすぐ動いた", seed); return; }
#endif
		auto_loop();
		if (slipped && (auto_cell().x != slip_cell.x || auto_cell().y != slip_cell.y)) slipped = 0;
		field_pose();
		hist_x[now_ms % HIST_N] = fx; hist_y[now_ms % HIST_N] = fy; hist_deg[now_ms % HIST_N] = fdeg;
		int x = cur_cell_x(), y = cur_cell_y();
		int moving = fabs(motion_speed()) > 0 || fabs(motion_turn_speed()) > 0;
		if (now_ms < GATE_GO_MS && moving) moved_before_gate = 1;
#ifdef TEST_GATE
		if (moving && !gate_moved) {
			gate_moved = 1;
			if (now_ms > GATE_GO_MS + 500) FAIL("迷路 %u: ゲートが開いてから動くまで %u ms", seed, (unsigned)(now_ms - GATE_GO_MS));
		}
#endif
		if (moving && (!homed || now_ms < arm_until_home)) moved_before_home = 1;
		if (x != px || y != py) {
			int d = -1;
			for (int k = 0; k < 4; k++) if (px + DX[k] == x && py + DY[k] == y) d = k;
			if (d < 0 || !in(x, y)) { FAIL("迷路 %u: 区画を飛ばした (%d,%d)→(%d,%d)", seed, px, py, x, y); return; }
			if (twall(px, py, d)) { FAIL("迷路 %u: 壁を通り抜けた (%d,%d)→(%d,%d)", seed, px, py, x, y); return; }
			if (!maze_open((cell_t){ (int8_t)px, (int8_t)py }, (dir_t)d)) { FAIL("迷路 %u: 見ていない壁の所を通った (%d,%d)→(%d,%d)", seed, px, py, x, y); return; }
			if (!ours[x][y]) { FAIL("迷路 %u: 相手陣地に入った", seed); return; }
			if (peer_on && x == peer_x && y == peer_y) { FAIL("迷路 %u: もう 1 台がいる区画 (%d,%d) に入った", seed, x, y); return; }
			px = x; py = y;
		}
		/* ボールの区画には入らない。ただし、つかむときは奥のボールに届くように、車軸が少し（40mm まで）入ってよい */
		double ex = fabs(fx / CELL_MM - floor(fx / CELL_MM) - 0.5) * CELL_MM, ey = fabs(fy / CELL_MM - floor(fy / CELL_MM) - 0.5) * CELL_MM;
		if (90.0 - fmax(ex, ey) > 40.0) {
			for (int i = 0; i < AUTO_BALL_COUNT; i++)
				if (BALLS[i][0] == x && BALLS[i][1] == y && !caught[i] && maze_avoided((cell_t){ BALLS[i][0], BALLS[i][1] }))
					{ FAIL("迷路 %u: ボールの区画 (%d,%d) に入った", seed, x, y); return; }
			for (int i = 0; i < extra_n; i++)
				if (extra_x[i] == x && extra_y[i] == y && !extra_caught[i] && maze_avoided((cell_t){ (int8_t)x, (int8_t)y }))
					{ FAIL("迷路 %u: 見つけたボールの区画 (%d,%d) に入った", seed, x, y); return; }
		}
		for (int i = 0; i < AUTO_BALL_COUNT; i++)
			if (!caught[i] && !maze_avoided((cell_t){ BALLS[i][0], BALLS[i][1] }) && !pushed_noted) { pushed++; pushed_noted = 1; }
		auto_status_t st = auto_status();
		if (st == AUTO_DONE || st == AUTO_STUCK) break;
	}
	if (auto_status() == AUTO_DONE || auto_status() == AUTO_STUCK) {
		auto_loop();
		if (stepper_is_enabled()) FAIL("迷路 %u: 終わったあとも、車輪のモーターに電流が流れている", seed);
	}
	/* 滑らせるとき: 壁のない区画でつかむと、次に壁に当てるまで直せないので、浅いこすり（15mm まで）は認める */
	slalom_worst = fmax(slalom_worst, slalom_hit);
	if (slalom_hit > 0) FAIL("迷路 %u: スラロームで、壁か柱に %.0fmm めり込んだ", seed, slalom_hit);
	/* 投げた反動が大きいと、傾いたまま壁まで進んで横へ寄る。そのあと回るときの 15〜20mm のこすりは、数えて 1% まで認める */
	if (TEST_THROW_SLIP_DEG > 0 && turn_hit > 15 && turn_hit <= 20) { rub_total++; turn_hit = 0; }
	if (slip_open && (bad_throw || turn_hit > 15)) { open_total++; bad_throw = 0; turn_hit = 0; }
	if (AUTO_ALIGN && turn_hit > (TEST_SLIP_MM > 0 ? 15 : 0)) FAIL("迷路 %u: 回るときに、角が壁に %.0fmm めり込んだ", seed, turn_hit);
	if (moved_before_gate) FAIL("迷路 %u: ゲートが開く前に動いた", seed);
	if (moved_before_home) FAIL("迷路 %u: アームをホームにする前に動いた", seed);
	if (bad_catch) FAIL("迷路 %u: つかむ位置がずれている", seed);
	if (bad_throw) FAIL("迷路 %u: 投げる位置・向きが正しくない", seed);
	if (AUTO_PRACTICE && throw_near) FAIL("迷路 %u: 壁に近づかずに投げた", seed);
	if (empty_throw) FAIL("迷路 %u: ボールを持たずに投げた（つかみ損ねに気づかなかった）%d 回", seed, empty_throw);
	retried_total += auto_catch_retry_count();
	given_up_total += auto_catch_given_up();
	rejected_total += auto_found_rejected();
	if (auto_status() != AUTO_DONE && peer_on) {
		/* もう 1 台とボールの区画を通らずに、自分のボールまで行けるか */
		static const uint8_t owner2[AUTO_BALL_COUNT] = AUTO_BALL_OWNER;
		int ok_path = 1;
		skip_balls = 1;
		for (int i = 0; i < AUTO_BALL_COUNT; i++)
			if ((AUTO_ROBOT_COUNT < 2 || owner2[i] == AUTO_ROBOT_ID)
					&& true_dist(AUTO_START_X, AUTO_START_Y, BALLS[i][0], BALLS[i][1], peer_x, peer_y, NULL, NULL) < 0) ok_path = 0;
		skip_balls = 0;
		/* ボールを持っているなら、投げる場所への道がふさがれているときも待つのが正しい */
		if (holding && !throw_spot_reachable()) ok_path = 0;
		if (!ok_path) { blocked_ok++; return; }   /* もう 1 台が唯一の道をふさいでいる。待ち続けるのが正しい */
	}
	if (auto_status() != AUTO_DONE) { FAIL("迷路 %u: 終わらない（状態 %d、%d 回投げた）", seed, auto_status(), auto_throw_count()); return; }
#if AUTO_PRACTICE
	/* 練習: つかんだボールを、投げずに持ったまま止まる */
	if (PRACTICE_SEARCH) {
		int got = 0;
		for (int i = 0; i < extra_n; i++) got += extra_caught[i];
		if (auto_throw_count() != got || got < 1 || holding) { FAIL("迷路 %u: 投げた数が %d（つかんだ数 %d）", seed, auto_throw_count(), got); return; }
		if (extra_n == 1 && !extra_caught[0]) { FAIL("迷路 %u: 探したボールをつかんでいない", seed); return; }
		left_total += extra_n - got;
		extra_got += got;
		extra_total += extra_n;
		/* 時間は、1 個目を投げるまでで比べる */
		carry_ms += first_throw - catch_at;
		if (first_throw - GATE_OPEN_MS > longest_ms) longest_ms = first_throw - GATE_OPEN_MS;
		if (first_throw - GATE_OPEN_MS > 5 * 60 * 1000) over_5min++;
		all_ms += now_ms - GATE_OPEN_MS;
		(*done)++;
		*total_ms += first_throw - GATE_OPEN_MS;
		return;
	}
	if (PRACTICE_THROW_X < 0 && TEST_CATCH_FAIL_PCT == 0 && !holding) { FAIL("迷路 %u: ボールを持っていない", seed); return; }
	if (auto_throw_count() != (PRACTICE_THROW_X >= 0)) { FAIL("迷路 %u: 投げた数が %d", seed, auto_throw_count()); return; }
	if (holding && fan_on) { FAIL("迷路 %u: 運ぶ間もファンが回っている", seed); return; }
	(*done)++;
	*total_ms += now_ms - GATE_OPEN_MS;
	return;
#endif
	{
		static const uint8_t owner[AUTO_BALL_COUNT] = AUTO_BALL_OWNER;
		int mine = 0;
		for (int i = 0; i < AUTO_BALL_COUNT; i++) if (AUTO_ROBOT_COUNT < 2 || owner[i] == AUTO_ROBOT_ID) mine++;
		int extra = 0;
		for (int i = 0; i < extra_n; i++) extra += extra_caught[i];
		extra_got += extra;
		extra_total += extra_n;
		/* つかめずにあきらめたボールは床に残る（あとの見回しでまた見つけて拾うこともある）。床から無くなったボールの数だけ投げている */
		int got = extra;
		static const uint8_t owner3[AUTO_BALL_COUNT] = AUTO_BALL_OWNER;
		for (int i = 0; i < AUTO_BALL_COUNT; i++) if (AUTO_ROBOT_COUNT < 2 || owner3[i] == AUTO_ROBOT_ID) got += caught[i];
		if (TEST_CATCH_FAIL_PCT == 0 && got != mine + extra) { FAIL("迷路 %u: つかまなかったボールがある（%d 個中 %d 個）", seed, mine + extra, got); return; }
		if (auto_throw_count() != got) { FAIL("迷路 %u: 投げた数が %d（%d 個のはず）", seed, auto_throw_count(), got); return; }
	}
	(*done)++;
	*total_ms += now_ms - GATE_OPEN_MS;
}

#ifndef DBG_MAIN
int main(void) {
	int done = 0;
	int64_t total = 0;
	const char *one = getenv("SEED");   /* SEED=5294 ./test_auto で 1 つだけ */
	if (one) { run_trial((unsigned)atoi(one), &done, &total); }
	else for (unsigned t = 0; t < TRIALS; t++) run_trial(5000 + t, &done, &total);
	printf("スタート (%d,%d) 向き %d%s / ", AUTO_START_X, AUTO_START_Y, AUTO_START_DIR,
#ifdef TEST_PEER
			"、道の途中にもう 1 台が止まっている"
#else
			""
#endif
			);
	printf("迷路 %d 個: 全部投げて終わった %d（うち、ボールの区画を通らないと投げる場所に行けなかった %d）", TRIALS, done, pushed);
	if (done) printf("（ゲートが開いてから平均 %.0f 秒）", (double)total / done / 1000.0);
	if (longest_ms) printf("、最長 %.0f 秒、5 分を超えた %d", longest_ms / 1000.0, over_5min);
	if (blocked_ok) printf("、もう 1 台が唯一の道をふさいでいて待ち続けた %d", blocked_ok);
	if (extra_total) printf("\n  相手が投げ込んだボール %d 個のうち、見つけて投げた %d 個（近くで見るとなかったので、あきらめた %d 回）", extra_total, extra_got, rejected_total);
	if (TEST_CATCH_FAIL_PCT) printf("\n  つかみ損ね %d 回（%d%%）: つかみ直した %d 回（うち、つかめていたのに落とした %d 回）、あきらめたボール %d 個", missed_total, TEST_CATCH_FAIL_PCT, retried_total, dropped_total, given_up_total);
	if (open_total) printf("\n  壁のない区画でつかんで滑り、直せないまま当たったかずれた: %d", open_total);
	if (rub_total) printf("\n  投げた反動のあと、回るときに 15〜20mm こすった: %d", rub_total);
	if (rub_total * 100 > TRIALS) FAIL("投げた反動のあとのこすりが 1%% を超えた（%d）", rub_total);
	if (open_total * 100 > TRIALS) FAIL("壁のない区画で滑ったあとの失敗が 1%% を超えた（%d）", open_total);
	if (done && carry_ms) printf("\n  つかんでから投げ終わるまで: 平均 %.1f 秒", (double)carry_ms / done / 1000.0);
	if (throw_blocked) printf("\n  前の区画に別のボールがあり、壁に近づかずに投げた: %d 回", throw_blocked);
	if (all_ms) printf("\n  全部の区画を見て終わるまで: 平均 %.0f 秒、見つけられなかったボール %d 個", (double)all_ms / done / 1000.0, left_total);
	if (slalom_worst > -1e8) printf("\n  スラロームで、壁や柱とのすき間: 最小 %.0fmm", -slalom_worst);
	if (run_ms) printf("\n  車輪に電流を流していた時間: %.0f%%", 100.0 * (double)on_ms / (double)run_ms);
	printf("\n  つかむときの、吸い口とボールのずれ: 最大 %.1fmm", catch_err);
	printf("\n");
	printf(failures ? "\n%d 件失敗\n" : "\nすべて OK\n", failures);
	return failures ? 1 : 0;
}
#endif
