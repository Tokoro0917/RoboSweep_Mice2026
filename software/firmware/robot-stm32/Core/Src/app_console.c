/*
 * app_console.c
 *
 * PC のシリアルターミナルからのコマンド（説明は app_console.h）。
 * 文字を受け取る部分は drv_console.c、ここはコマンドを読んで実行する部分（PC でテストできる）。
 */
#include "app_console.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "config.h"
#include "drv_servo.h"
#include "drv_fan.h"
#include "drv_console.h"
#include "app_arm.h"

#define LINE_MAX 32
#define ANGLE_MIN (-1500)   /* RS204MD は ±150° */
#define ANGLE_MAX 1500
#define MOVE_TIME 50        /* 指令してから動き終わるまで 0.5 秒（x10ms） */

static char line[LINE_MAX];
static int len;
static int log_on = LOG_ENABLE;
static int16_t angle[3] = { 0, 0, 0 };   /* [1] 根元、[2] 先端。最後に指令した角度 */

void console_init(void) {
	len = 0;
	drv_console_init();
}

int console_log_enabled(void) {
	return log_on;
}

static void help(void) {
	printf("\r\n--- arm tuning ---\r\n"
			"s1 900 / s2 1000 : servo1 (base) / servo2 (tip) to 90.0 / 100.0 deg\r\n"
			"s1 +50 / s1 -50  : move by +/-5.0 deg  (s1 =-100 : to -10.0 deg)\r\n"
			"t 1 / t 0        : torque on / off\r\n"
			"f 1 / f 0        : fan on / off\r\n"
			"catch home throw carry scan : run a motion (config.h)\r\n"
			"log 1 / log 0    : periodic log on / off\r\n"
			"a                : show angles\r\n");
}

static void show(void) {
	printf("servo1(base)=%d servo2(tip)=%d (x0.1deg)\r\n", angle[1], angle[2]);
}

static void move(int id, const char *arg) {
	if (arg == NULL || *arg == '\0') {
		printf("? angle\r\n");
		return;
	}
	int target;
	if (arg[0] == '=') {
		target = atoi(arg + 1);              /* =-100 のように、マイナスの角度をそのまま指定 */
	} else if (arg[0] == '+' || arg[0] == '-') {
		target = angle[id] + atoi(arg);      /* 今の角度から足す・引く */
	} else {
		target = atoi(arg);
	}
	if (target < ANGLE_MIN) target = ANGLE_MIN;
	if (target > ANGLE_MAX) target = ANGLE_MAX;
	servo_torque((uint8_t)id, 1);
	servo_move((uint8_t)id, (int16_t)target, MOVE_TIME);
	angle[id] = (int16_t)target;
	show();
}

static void run(char *cmd) {
	char *arg = strchr(cmd, ' ');
	if (arg) {
		*arg++ = '\0';
		while (*arg == ' ') arg++;
	}
	if (strcmp(cmd, "s1") == 0) {
		move(SERVO_ID_LOWER, arg);
	} else if (strcmp(cmd, "s2") == 0) {
		move(SERVO_ID_UPPER, arg);
	} else if (strcmp(cmd, "t") == 0 && arg) {
		int on = atoi(arg) != 0;
		servo_torque(SERVO_ID_LOWER, on);
		servo_torque(SERVO_ID_UPPER, on);
		printf("torque %s\r\n", on ? "on" : "off");
	} else if (strcmp(cmd, "f") == 0 && arg) {
		fan_set(atoi(arg) != 0);
		printf("fan %s\r\n", fan_is_on() ? "on" : "off");
	} else if (strcmp(cmd, "log") == 0 && arg) {
		log_on = atoi(arg) != 0;
		printf("log %s\r\n", log_on ? "on" : "off");
	} else if (strcmp(cmd, "catch") == 0) {
		printf(arm_catch() ? "catch\r\n" : "busy\r\n");
	} else if (strcmp(cmd, "home") == 0) {
		printf(arm_home() ? "home\r\n" : "busy\r\n");
	} else if (strcmp(cmd, "throw") == 0) {
		printf(arm_throw() ? "throw\r\n" : "busy\r\n");
	} else if (strcmp(cmd, "carry") == 0) {
		printf(arm_carry() ? "carry\r\n" : "busy\r\n");
	} else if (strcmp(cmd, "scan") == 0) {
		printf(arm_scan() ? "scan\r\n" : "busy\r\n");
	} else if (strcmp(cmd, "a") == 0) {
		show();
	} else if (strcmp(cmd, "?") == 0 || strcmp(cmd, "help") == 0) {
		help();
	} else if (cmd[0] != '\0') {
		printf("? %s  (type ? for help)\r\n", cmd);
	}
}

void console_feed(char c) {
	if (c == '\r' || c == '\n') {
		line[len] = '\0';
		if (len > 0) {
			run(line);
		}
		len = 0;
		return;
	}
	if (c == '\b' || c == 0x7F) {   /* 1 文字消す */
		if (len > 0) len--;
		return;
	}
	if (len < LINE_MAX - 1) {
		line[len++] = c;
	}
}

void console_update(void) {
	int c;
	while ((c = drv_console_getc()) >= 0) {
		console_feed((char)c);
	}
}
