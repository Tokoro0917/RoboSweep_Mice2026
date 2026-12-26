# PC 上でテストする
#   test_motion: ctl_motion.c / ctl_wall.c
#   test_maze:   maze.c
#   test_explore: app_explore.c / ctl_search.c（迷路の探索。maze.c も本物を使う）
#   test_auto:   app_auto.c（maze.c と ctl_motion.c も本物を使う）
#   test_ir:     drv_ir.c（壁センサの値と、その中央値）
#   test_link:   drv_link.c（ESP32 とのやりとり）
#   test_console: app_console.c（PC のシリアルターミナルからのコマンド）
#   test_arm:    app_arm.c（アームの決まった動作。config.h の姿勢から作るサーボの角度と順番）
CFLAGS = -std=gnu11 -Wall -Wextra -O0 -g -Istub -I. -I../Core/Inc -DSLALOM_LATE_MM=0.0f   # 模擬の機体は計算どおりに曲がる
MOTION_SRCS = test_motion.c fake_hw.c ../Core/Src/ctl_motion.c ../Core/Src/ctl_wall.c
MAZE_SRCS = test_maze.c sim_maze.c ../Core/Src/maze.c
# 自律機の壁センサの値（robot_auto.h）でテストする
AUTO_DEFS = -DROBOT_MODE=1
AUTO_SRCS = test_auto.c sim_maze.c fake_hw.c ../Core/Src/app_auto.c ../Core/Src/maze.c ../Core/Src/ctl_motion.c ../Core/Src/ctl_wall.c
EXPLORE_SRCS = test_explore.c sim_maze.c ../Core/Src/app_explore.c ../Core/Src/ctl_search.c ../Core/Src/maze.c

all: test_ir test_arm test_explore test_console test_link test_motion test_maze test_auto test_auto_mid test_auto_2nd test_auto_peer test_auto_scan test_auto_catch test_auto_practice test_auto_practice_throw test_auto_search test_auto_search46 test_auto_search168 test_auto_search168_fast test_auto_search46_fast test_auto_search46_multi test_auto_search168_multi test_auto_gate
	./test_ir
	./test_arm
	./test_explore
	./test_console
	./test_link
	./test_motion
	./test_maze
	./test_auto
	./test_auto_mid
	./test_auto_2nd
	./test_auto_peer
	./test_auto_scan
	./test_auto_catch
	./test_auto_practice
	./test_auto_practice_throw
	./test_auto_search
	./test_auto_search46
	./test_auto_search168
	./test_auto_search168_fast
	./test_auto_search46_fast
	./test_auto_search46_multi
	./test_auto_search168_multi
	./test_auto_gate

test_motion: $(MOTION_SRCS)
	$(CC) $(CFLAGS) $(MOTION_SRCS) -lm -o $@

test_maze: $(MAZE_SRCS) sim_maze.h ../Core/Inc/maze.h
	$(CC) $(CFLAGS) $(MAZE_SRCS) -o $@

test_explore: $(EXPLORE_SRCS) sim_maze.h ../Core/Inc/maze.h ../Core/Inc/ctl_search.h ../Core/Inc/app_explore.h ../Core/Inc/config.h
	$(CC) $(CFLAGS) -DLOG_ENABLE=0 $(EXPLORE_SRCS) -lm -o $@

test_auto: $(AUTO_SRCS) ../Core/Inc/maze.h ../Core/Inc/app_auto.h ../Core/Inc/config.h
	$(CC) $(CFLAGS) $(AUTO_DEFS) $(AUTO_SRCS) -lm -o $@

# スタート区画の後ろが内側（壁がない）の場合
test_auto_mid: $(AUTO_SRCS) ../Core/Inc/maze.h ../Core/Inc/app_auto.h ../Core/Inc/config.h
	$(CC) $(CFLAGS) $(AUTO_DEFS) -DAUTO_START_X=2 -DAUTO_START_Y=2 -DAUTO_START_DIR=1 $(AUTO_SRCS) -lm -o $@

# 自律機 2 台のうちの 2 台目（左上のスタート、ボール 1 個）
test_auto_2nd: $(AUTO_SRCS) ../Core/Inc/maze.h ../Core/Inc/app_auto.h ../Core/Inc/config.h
	$(CC) $(CFLAGS) $(AUTO_DEFS) -DAUTO_ROBOT_COUNT=2 -DAUTO_ROBOT_ID=1 $(AUTO_SRCS) -lm -o $@

# 自律機 2 台のうちの 1 台目。道の途中に、もう 1 台が止まっている
test_auto_peer: $(AUTO_SRCS) ../Core/Inc/maze.h ../Core/Inc/app_auto.h ../Core/Inc/config.h
	$(CC) $(CFLAGS) $(AUTO_DEFS) -DAUTO_ROBOT_COUNT=2 -DAUTO_ROBOT_ID=0 -DTEST_PEER $(AUTO_SRCS) -lm -o $@

test_ir: test_ir.c ../Core/Src/drv_ir.c ../Core/Inc/drv_ir.h ../Core/Inc/config.h stub_ir/adc.h stub_ir/main.h
	$(CC) -std=gnu11 -Wall -Wextra -O0 -g -Istub_ir -I../Core/Inc test_ir.c ../Core/Src/drv_ir.c -o $@

test_link: test_link.c ../Core/Src/drv_link.c ../Core/Inc/drv_link.h stub_link/usart.h
	$(CC) -std=gnu11 -Wall -Wextra -O0 -g -Istub_link -I../Core/Inc test_link.c ../Core/Src/drv_link.c -o $@

# 相手が投げ込んだボールが 2 個ある。投げたあとに見回して見つけ、拾って投げる
test_auto_scan: $(AUTO_SRCS) ../Core/Inc/maze.h ../Core/Inc/app_auto.h ../Core/Inc/config.h
	$(CC) $(CFLAGS) $(AUTO_DEFS) -DTEST_EXTRA_BALLS=2 $(AUTO_SRCS) -lm -o $@

# 5 回に 1 回つかみ損ねる（ボールが吸い付かず床に残る）。カメラで気づいて、つかみ直すか
test_auto_catch: $(AUTO_SRCS) ../Core/Inc/maze.h ../Core/Inc/app_auto.h ../Core/Inc/config.h
	$(CC) $(CFLAGS) $(AUTO_DEFS) -DTEST_CATCH_FAIL_PCT=20 -DTEST_EXTRA_BALLS=2 $(AUTO_SRCS) -lm -o $@

# 練習（make flash-catch）: ボールをつかんで、持ったまま止まる
test_auto_practice: $(AUTO_SRCS) ../Core/Inc/maze.h ../Core/Inc/app_auto.h ../Core/Inc/config.h
	$(CC) $(CFLAGS) $(AUTO_DEFS) -DAUTO_PRACTICE=1 -DPRACTICE_BALL_X=3 -DPRACTICE_BALL_Y=5 -DTEST_BALL_OFF=30 $(AUTO_SRCS) -lm -o $@

# 練習で、指定した区画から投げる。つかんだあとに車輪が滑って、向きが最大 ±16°、前後に ±10mm ずれる
test_auto_practice_throw: $(AUTO_SRCS) ../Core/Inc/maze.h ../Core/Inc/app_auto.h ../Core/Inc/config.h
	$(CC) $(CFLAGS) $(AUTO_DEFS) -DAUTO_PRACTICE=1 -DPRACTICE_BALL_X=3 -DPRACTICE_BALL_Y=5 -DTEST_BALL_OFF=30 -DPRACTICE_THROW_X=1 -DPRACTICE_THROW_Y=3 -DPRACTICE_THROW_DIR=1 -DTEST_SLIP_DEG=16 -DTEST_SLIP_MM=10 $(AUTO_SRCS) -lm -o $@

# 練習（make flash-search）: ボールの場所を知らずに、探して、つかんで、相手陣地へ投げる
test_auto_search: $(AUTO_SRCS) ../Core/Inc/maze.h ../Core/Inc/app_auto.h ../Core/Inc/config.h
	$(CC) $(CFLAGS) $(AUTO_DEFS) -DAUTO_PRACTICE=1 -DPRACTICE_SEARCH=1 -DTEST_EXTRA_BALLS=1 -DTEST_BALL_OFF=30 -DTEST_SLIP_DEG=16 -DTEST_SLIP_MM=10 $(AUTO_SRCS) -lm -o $@

# 同じことを、実物の 4×6 の迷路で（y=5 を相手陣地とみなす）。つかんだあとに、前後に ±40mm まで滑る
test_auto_search46: $(AUTO_SRCS) ../Core/Inc/maze.h ../Core/Inc/app_auto.h ../Core/Inc/config.h
	$(CC) $(CFLAGS) $(AUTO_DEFS) -DAUTO_PRACTICE=1 -DPRACTICE_SEARCH=1 -DTEST_EXTRA_BALLS=1 -DTEST_BALL_OFF=30 -DTEST_SLIP_DEG=16 -DTEST_SLIP_MM=40 -DPRACTICE_ENEMY_Y=5 -DTEST_MAZE46 $(AUTO_SRCS) -lm -o $@

# 速い走り方（S5）
test_auto_search46_fast: $(AUTO_SRCS) ../Core/Inc/maze.h ../Core/Inc/app_auto.h ../Core/Inc/config.h
	$(CC) $(CFLAGS) $(AUTO_DEFS) -DTEST_SWITCH=SWITCH_S5 -DAUTO_PRACTICE=1 -DPRACTICE_SEARCH=1 -DTEST_EXTRA_BALLS=1 -DTEST_BALL_OFF=30 -DTEST_SLIP_DEG=16 -DTEST_SLIP_MM=40 -DPRACTICE_ENEMY_Y=5 -DTEST_MAZE46 $(AUTO_SRCS) -lm -o $@

# 同じことを、実物の大きさ（自分の陣地が横 16 × 縦 8 区画）のでたらめな迷路で
test_auto_search168: $(AUTO_SRCS) ../Core/Inc/maze.h ../Core/Inc/app_auto.h ../Core/Inc/config.h
	$(CC) $(CFLAGS) $(AUTO_DEFS) -DAUTO_PRACTICE=1 -DPRACTICE_SEARCH=1 -DTEST_EXTRA_BALLS=1 -DTEST_BALL_OFF=30 -DTEST_SLIP_DEG=16 -DTEST_SLIP_MM=10 -DPRACTICE_ENEMY_Y=8 -DTEST_FIELD_H=8 $(AUTO_SRCS) -lm -o $@

# 速い走り方（S5）
test_auto_search168_fast: $(AUTO_SRCS) ../Core/Inc/maze.h ../Core/Inc/app_auto.h ../Core/Inc/config.h
	$(CC) $(CFLAGS) $(AUTO_DEFS) -DTEST_SWITCH=SWITCH_S5 -DAUTO_PRACTICE=1 -DPRACTICE_SEARCH=1 -DTEST_EXTRA_BALLS=1 -DTEST_BALL_OFF=30 -DTEST_SLIP_DEG=16 -DTEST_SLIP_MM=10 -DPRACTICE_ENEMY_Y=8 -DTEST_FIELD_H=8 $(AUTO_SRCS) -lm -o $@

# ボールが何個もあるとき: 投げるたびに反動でずれても、境の壁で合わせて、次のボールを探しに行く
test_auto_search46_multi: $(AUTO_SRCS) ../Core/Inc/maze.h ../Core/Inc/app_auto.h ../Core/Inc/config.h
	$(CC) $(CFLAGS) $(AUTO_DEFS) -DTEST_SWITCH=SWITCH_S5 -DAUTO_PRACTICE=1 -DPRACTICE_SEARCH=1 -DTEST_BALL_OFF=30 -DTEST_SLIP_DEG=16 -DTEST_SLIP_MM=10 -DTEST_THROW_SLIP_DEG=16 -DTEST_THROW_SLIP_MM=20 -DTEST_EXTRA_BALLS=2 -DPRACTICE_ENEMY_Y=5 -DTEST_MAZE46 $(AUTO_SRCS) -lm -o $@

test_auto_search168_multi: $(AUTO_SRCS) ../Core/Inc/maze.h ../Core/Inc/app_auto.h ../Core/Inc/config.h
	$(CC) $(CFLAGS) $(AUTO_DEFS) -DTEST_SWITCH=SWITCH_S5 -DAUTO_PRACTICE=1 -DPRACTICE_SEARCH=1 -DTEST_BALL_OFF=30 -DTEST_SLIP_DEG=16 -DTEST_SLIP_MM=10 -DTEST_THROW_SLIP_DEG=16 -DTEST_THROW_SLIP_MM=20 -DTEST_EXTRA_BALLS=3 -DPRACTICE_ENEMY_Y=8 -DTEST_FIELD_H=8 $(AUTO_SRCS) -lm -o $@

# 大会と同じく、スタートのとき前がゲートで塞がれている: 開くまで動かず、開いたらすぐ出発する
test_auto_gate: $(AUTO_SRCS) ../Core/Inc/maze.h ../Core/Inc/app_auto.h ../Core/Inc/config.h
	$(CC) $(CFLAGS) $(AUTO_DEFS) -DTEST_GATE -DTEST_SWITCH=SWITCH_S5 -DAUTO_PRACTICE=1 -DPRACTICE_SEARCH=1 -DTEST_EXTRA_BALLS=1 -DTEST_BALL_OFF=30 -DPRACTICE_ENEMY_Y=5 -DTEST_MAZE46 $(AUTO_SRCS) -lm -o $@

test_arm: test_arm.c ../Core/Src/app_arm.c ../Core/Inc/app_arm.h ../Core/Inc/config.h
	$(CC) $(CFLAGS) test_arm.c ../Core/Src/app_arm.c -o $@

test_console: test_console.c ../Core/Src/app_console.c ../Core/Inc/app_console.h
	$(CC) $(CFLAGS) test_console.c ../Core/Src/app_console.c -o $@

clean:
	rm -f *.exe test_ir test_arm test_explore test_console test_link test_motion test_maze test_auto test_auto_mid test_auto_2nd test_auto_peer test_auto_scan test_auto_catch test_auto_practice test_auto_practice_throw test_auto_search test_auto_search46 test_auto_search168 test_auto_search168_fast test_auto_search46_fast test_auto_search46_multi test_auto_search168_multi test_auto_gate
.PHONY: all clean
