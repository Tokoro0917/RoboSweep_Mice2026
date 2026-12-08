/*
 * app_console.c（PC のシリアルターミナルからのコマンド）を PC 上で動かすテスト。
 */
#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include "config.h"
#include "app_console.h"

/* にせのサーボ・ファン・アーム */
static int moved_id = -1, moved_angle, torque_on = -1, fan = 0, last_seq = 0;
void servo_move(uint8_t id, int16_t a, uint16_t t) { (void)t; moved_id = id; moved_angle = a; }
void servo_torque(uint8_t id, int on) { (void)id; torque_on = on; }
void fan_set(int on) { fan = on; }
int fan_is_on(void) { return fan; }
int arm_catch(void) { last_seq = 1; return 1; }
int arm_home(void) { last_seq = 2; return 1; }
int arm_throw(void) { last_seq = 3; return 1; }
int arm_carry(void) { last_seq = 4; return 1; }
int arm_scan(void) { last_seq = 5; return 1; }
void drv_console_init(void) {}
int drv_console_getc(void) { return -1; }

static int failures = 0;
static void expect(const char *name, int cond) { printf("%-40s %s\n", name, cond ? "OK" : "NG"); if (!cond) failures++; }
static void type(const char *s) { while (*s) console_feed(*s++); }

int main(void) {
	console_init();
	type("s1 900\r");
	expect("s1 900 → 根元を 90.0°", moved_id == SERVO_ID_LOWER && moved_angle == 900);
	type("s2 1000\n");
	expect("s2 1000 → 先端を 100.0°", moved_id == SERVO_ID_UPPER && moved_angle == 1000);
	type("s1 +50\r");
	expect("s1 +50 → 根元を 95.0°", moved_id == SERVO_ID_LOWER && moved_angle == 950);
	type("s1 -100\r");
	expect("s1 -100 → 根元を 85.0°", moved_angle == 850);
	type("s2 9999\r");
	expect("範囲外は 150.0° で止める", moved_angle == 1500);
	type("s1 9x\b00\r");
	expect("1 文字消す（9x → 9 → 900）", moved_angle == 900);
	type("s1 =-100\r");
	expect("s1 =-100 → 根元を -10.0°", moved_angle == -100);
	type("t 0\r");
	expect("t 0 → トルクを切る", torque_on == 0);
	type("f 1\r");
	expect("f 1 → ファン ON", fan == 1);
	type("scan\r");
	expect("scan → 見回す姿勢", last_seq == 5);
	type("log 0\r");
	expect("log 0 → ログを止める", console_log_enabled() == 0);
	type("hello\r");
	expect("知らないコマンドでも止まらない", 1);
	printf(failures ? "\n%d 件失敗\n" : "\nすべて OK\n", failures);
	return failures ? 1 : 0;
}
