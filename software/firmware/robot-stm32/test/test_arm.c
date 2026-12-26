/*
 * test_arm.c
 *
 * app_arm.c（アームの決まった動作）のテスト。
 * サーボに送る角度が config.h の姿勢（CAD の角度）から正しく作られるか、
 * 順番（つかむときは構えを通る、ホームは腕を先に動かす）と、範囲の外へ送らないことを確かめる。
 */
#include <stdio.h>
#include <stdint.h>
#include "config.h"
#include "app_arm.h"

static uint32_t now;
uint32_t time_ms(void) { return now; }
void time_init(void) {}

#define LOG_MAX 64
static struct { int id; int angle; uint32_t t; } moves[LOG_MAX];
static int n_moves;
static int fan;
void servo_torque(uint8_t id, int on) { (void)id; (void)on; }
void servo_move(uint8_t id, int16_t angle_x10, uint16_t time_x10ms) {
	(void)time_x10ms;
	if (n_moves < LOG_MAX) { moves[n_moves].id = id; moves[n_moves].angle = angle_x10; moves[n_moves].t = now; n_moves++; }
}
void fan_init(void) { fan = 0; }
void fan_set(int on) { fan = on; }
int fan_is_on(void) { return fan; }

static int fails;
#define CHECK(c, ...) do { if (!(c)) { printf("NG: " __VA_ARGS__); printf("\n"); fails++; } } while (0)

static int clampv(int v) { return v > ARM_SERVO_LIMIT ? ARM_SERVO_LIMIT : v < -ARM_SERVO_LIMIT ? -ARM_SERVO_LIMIT : v; }

static void run(int (*start)(void)) {
	n_moves = 0;
	CHECK(start(), "動作を始められない");
	for (int i = 0; i < 20000 && arm_is_busy(); i++) { arm_update(); now++; }
	CHECK(!arm_is_busy(), "動作が終わらない");
}

static int last_angle(int id) {
	for (int i = n_moves - 1; i >= 0; i--) if (moves[i].id == id) return moves[i].angle;
	return 99999;
}

int main(void) {
	arm_init();

	run(arm_catch);
	CHECK(n_moves == 3, "つかむ: サーボへの指令が 3 回でない (%d)", n_moves);
	CHECK(moves[1].id == SERVO_ID_LOWER && moves[1].angle == clampv(ARM_LOWER(ARM_CATCH_PRE_PHI)), "つかむ: 先に構えの角度へ動かしていない");
	CHECK(moves[2].id == SERVO_ID_LOWER && moves[2].angle == clampv(ARM_LOWER(ARM_CATCH_PHI)), "つかむ: 腕を下ろす角度がちがう");
	CHECK(moves[2].t >= moves[1].t + ARM_CATCH_PRE_WAIT_MS, "つかむ: 構えで待っていない");
	CHECK(last_angle(SERVO_ID_UPPER) == clampv(ARM_UPPER(ARM_CATCH_PSI)), "つかむ: 吸着ユニットの角度がちがう");
	CHECK(fan == 1, "つかむ: ファンが ON にならない");

	run(arm_home);
	CHECK(n_moves == 2 && moves[0].id == SERVO_ID_LOWER && moves[1].id == SERVO_ID_UPPER, "ホーム: 腕（サーボ1）を先に動かしていない");
	CHECK(moves[1].t >= moves[0].t + ARM_HOME_FIRST_WAIT_MS, "ホーム: 腕が上がるのを待っていない");
	CHECK(last_angle(SERVO_ID_LOWER) == clampv(ARM_LOWER(ARM_HOME_PHI)) && last_angle(SERVO_ID_UPPER) == clampv(ARM_UPPER(ARM_HOME_PSI)), "ホーム: 角度がちがう");
	CHECK(fan == 0, "ホーム: ファンが OFF にならない");

	run(arm_scan);
	CHECK(last_angle(SERVO_ID_LOWER) == clampv(ARM_LOWER(ARM_SCAN_PHI)) && last_angle(SERVO_ID_UPPER) == clampv(ARM_UPPER(ARM_SCAN_PSI)), "見回す: 角度がちがう");
	CHECK(fan == 0, "見回す: ファンが OFF にならない");

	/* ボールを持ったまま見る: 見回す姿勢で、ファンは ON のまま */
	run(arm_catch);
	run(arm_look);
	CHECK(last_angle(SERVO_ID_LOWER) == clampv(ARM_LOWER(ARM_SCAN_PHI)) && last_angle(SERVO_ID_UPPER) == clampv(ARM_UPPER(ARM_SCAN_PSI)), "持ったまま見る: 角度がちがう");
	CHECK(fan == 1, "持ったまま見る: ファンが止まった（ボールを落とす）");

	run(arm_carry);
	CHECK(last_angle(SERVO_ID_LOWER) == clampv(ARM_LOWER(ARM_CARRY_PHI)) && last_angle(SERVO_ID_UPPER) == clampv(ARM_UPPER(ARM_CARRY_PSI)), "運ぶ: 角度がちがう");

	run(arm_throw);
	CHECK(last_angle(SERVO_ID_LOWER) == clampv(ARM_LOWER(ARM_THROW_PHI)) && last_angle(SERVO_ID_UPPER) == clampv(ARM_UPPER(ARM_THROW_PSI)), "投げる: 最後の角度がちがう");

	/* どの指令も ±150° の中 */
	run(arm_catch);
	for (int i = 0; i < n_moves; i++) CHECK(moves[i].angle <= ARM_SERVO_LIMIT && moves[i].angle >= -ARM_SERVO_LIMIT, "範囲の外へ送った (%d)", moves[i].angle);

	/* config.h の姿勢が、ZERO / SIGN でサーボの範囲（±150°）の中に収まる（範囲の外は端で止められ、姿勢が変わる） */
	CHECK(arm_out_of_range() == 0, "範囲（±150°）の外になる角度が %d 個ある（姿勢か ZERO を直す）", arm_out_of_range());
	printf(fails ? "NG\n" : "すべて OK\n");
	return fails ? 1 : 0;
}
