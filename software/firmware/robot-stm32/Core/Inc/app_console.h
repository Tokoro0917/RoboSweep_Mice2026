/*
 * app_console.h
 *
 * PC のシリアルターミナル（USB シリアル = USART2、115200bps、改行は CR か LF）から
 * コマンドを打って、アームのサーボを 1 つずつ動かす。角度を実機で合わせるために使う。
 *
 * コマンド（1 行ずつ。角度は 0.1° 単位、500 = 50.0°）
 *   s1 900      根元（サーボ1）を 90.0° へ
 *   s2 1000     先端（サーボ2）を 100.0° へ
 *   s1 +50      根元を今の角度から +5.0°（- で戻す）
 *   s1 =-100    根元を -10.0° へ（マイナスの角度は = を付ける）
 *   t 1 / t 0   両方のサーボのトルクを入れる / 切る（切ると手で動かせる）
 *   f 1 / f 0   吸引ファンを ON / OFF
 *   catch / home / throw / carry / scan   config.h の角度で、決まった動作をする
 *   log 1 / log 0   0.1 秒ごとのログを出す / 止める（角度を合わせるときは止めると見やすい）
 *   a           今の指令の角度を表示
 *   ?           使い方を表示
 *
 * 合ったら、表示された角度を config.h の ARM_* に書き写す。
 */
#ifndef INC_APP_CONSOLE_H_
#define INC_APP_CONSOLE_H_

void console_init(void);

/* main ループから呼び続ける（届いた文字を読んで、1 行そろったら実行する） */
void console_update(void);

/* 1 文字ずつ渡す（console_update の中で使う。テスト用にも出している） */
void console_feed(char c);

/* 0.1 秒ごとのログを出すか（log コマンドで変わる） */
int console_log_enabled(void);

#endif /* INC_APP_CONSOLE_H_ */
