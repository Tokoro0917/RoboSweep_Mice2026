# PC 上でテストする
#   test_motion … ctl_motion.c / ctl_wall.c（走行の計算・壁の補正）
#   test_maze   … ctl_maze.c / ctl_search.c（迷路の探索）
CFLAGS = -std=gnu11 -Wall -Wextra -O0 -g -Istub -I. -I../Core/Inc

all: test_motion test_maze

test_motion: test_motion.c fake_hw.c ../Core/Src/ctl_motion.c ../Core/Src/ctl_wall.c
	$(CC) $(CFLAGS) $^ -lm -o $@
	./$@

test_maze: test_maze.c ../Core/Src/ctl_maze.c ../Core/Src/ctl_search.c
	$(CC) $(CFLAGS) $^ -o $@
	./$@

clean:
	rm -f test_motion test_maze test_motion.exe test_maze.exe
.PHONY: all clean test_motion test_maze
