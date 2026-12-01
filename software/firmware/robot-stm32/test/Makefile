# PC 上で ctl_motion.c / ctl_wall.c をテストする
ifeq ($(OS),Windows_NT)
SHELL := cmd.exe
RUN    = .\$@.exe
RM     = del /q
EXE    = .exe
else
RUN    = ./$@
RM     = rm -f
endif
ifeq ($(origin CC),default)
CC = gcc
endif
CFLAGS = -std=gnu11 -Wall -Wextra -O0 -g -Istub -I. -I../Core/Inc
SRCS = test_motion.c fake_hw.c ../Core/Src/ctl_motion.c ../Core/Src/ctl_wall.c
test_motion: $(SRCS)
	$(CC) $(CFLAGS) $(SRCS) -lm -o $@
	$(RUN)
clean:
	-$(RM) test_motion$(EXE)
.PHONY: clean
