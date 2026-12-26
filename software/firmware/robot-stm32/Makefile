# 機体のプログラムをビルドする Makefile（VS Code のタスクもこれを使う）
#   make        … build/MySWEEP1.elf と .bin を作る
#   make flash  … ビルドして ST-LINK で書き込む（STM32_Programmer_CLI が必要）
#   make clean  … build/ を消す
# 機体ごとのプログラム（機体ごとに違う値は Core/Inc/robot_auto.h と robot_remote.h から入る）
#   make flash-auto     … 自律機に書き込む
#   make flash-remote   … リモコン機に書き込む
#   make flash-explore  … 練習用。自律機に、迷路を探索するプログラムを書き込む
#   make flash-remote-on-auto … 確認用。自律機に、リモコンのプログラムを書き込む
#   make flash-catch BALL_X=3 BALL_Y=5 … 練習用。自律機に、指定した区画のボールをつかみに行くプログラムを書き込む
#     THROW_X=1 THROW_Y=3 THROW_DIR=1 も付けると、その区画から、その向きへ投げる
#   make flash-search … 練習用。自律機が、ボールを探してつかみ、相手陣地へ投げる。自分の陣地は横 16 × 縦 8 区画
#     小さい迷路では、ENEMY_Y=5 のように相手陣地とみなす行（y がこれ以上）を付ける
#   make auto / remote / explore / remote-on-auto / search … ビルドだけ（build/auto/ などにできる）
#   何も付けない make / make flash は、config.h の ROBOT_MODE のとおり
# 必要なもの: arm-none-eabi-gcc（Ubuntu: apt install gcc-arm-none-eabi libnewlib-arm-none-eabi）
# 設定は、以前使っていた STM32CubeIDE の Debug 構成に合わせています。

TARGET  = MySWEEP1
ROBOT   =
ifeq ($(ROBOT),)
BUILD   = build
else ifeq ($(ROBOT),auto)
BUILD   = build/auto
ROBOT_DEFS = -DROBOT_MODE=1 -DEXPLORE_ENABLE=0
else ifeq ($(ROBOT),remote)
BUILD   = build/remote
ROBOT_DEFS = -DROBOT_MODE=0 -DEXPLORE_ENABLE=0
else ifeq ($(ROBOT),explore)
BUILD   = build/explore
ROBOT_DEFS = -DROBOT_MODE=0 -DEXPLORE_ENABLE=1
else ifeq ($(ROBOT),remote-on-auto)
BUILD   = build/remote-on-auto
ROBOT_DEFS = -DROBOT_MODE=0 -DEXPLORE_ENABLE=0 -DROBOT_BODY=1
else ifeq ($(ROBOT),catch)
# ボールの区画。区画ごとにフォルダを分ける（値を変えたのに、前のものが書き込まれないように）
BALL_X ?= 2
BALL_Y ?= 2
# 投げる区画と向き（0 = 右、1 = 前、2 = 左、3 = 後ろ。スタートの向きが前）。-1 なら投げずに止まる
THROW_X ?= -1
THROW_Y ?= -1
THROW_DIR ?= 1
BUILD   = build/catch-$(BALL_X)-$(BALL_Y)-throw$(THROW_X)-$(THROW_Y)-$(THROW_DIR)
ROBOT_DEFS = -DROBOT_MODE=1 -DEXPLORE_ENABLE=0 -DAUTO_PRACTICE=1 -DPRACTICE_BALL_X=$(BALL_X) -DPRACTICE_BALL_Y=$(BALL_Y) '-DPRACTICE_THROW_X=($(THROW_X))' '-DPRACTICE_THROW_Y=($(THROW_Y))' -DPRACTICE_THROW_DIR=$(THROW_DIR)
else ifeq ($(ROBOT),search)
# y がこれ以上の区画を相手陣地とみなす。8 = 自分の陣地が縦 8 区画（4×6 の迷路なら 5 = いちばん奥の列）
ENEMY_Y ?= 8
BUILD   = build/search-$(ENEMY_Y)
ROBOT_DEFS = -DROBOT_MODE=1 -DEXPLORE_ENABLE=0 -DAUTO_PRACTICE=1 -DPRACTICE_SEARCH=1 -DPRACTICE_ENEMY_Y=$(ENEMY_Y)
else
$(error ROBOT は auto / remote / explore / remote-on-auto / catch / search のどれか)
endif
PREFIX  = arm-none-eabi-
CC      = $(PREFIX)gcc
OBJCOPY = $(PREFIX)objcopy
SIZE    = $(PREFIX)size

MCU     = -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
DEFS    = -DUSE_HAL_DRIVER -DSTM32F446xx -DDEBUG
INCS    = -ICore/Inc \
          -IDrivers/STM32F4xx_HAL_Driver/Inc \
          -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy \
          -IDrivers/CMSIS/Device/ST/STM32F4xx/Include \
          -IDrivers/CMSIS/Include
CFLAGS  = $(MCU) $(DEFS) $(INCS) $(ROBOT_DEFS) $(CFLAGS_EXTRA) -std=gnu11 -g3 -O0 -Wall \
          -ffunction-sections -fdata-sections -MMD -MP
LDFLAGS = $(MCU) -TSTM32F446RETX_FLASH.ld --specs=nosys.specs --specs=nano.specs \
          -Wl,--gc-sections -Wl,-Map=$(BUILD)/$(TARGET).map -u _printf_float -lm

CSRC    = $(wildcard Core/Src/*.c) $(wildcard Drivers/STM32F4xx_HAL_Driver/Src/*.c)
ASRC    = Core/Startup/startup_stm32f446retx.s
OBJS    = $(addprefix $(BUILD)/,$(CSRC:.c=.o) $(ASRC:.s=.o))

all: $(BUILD)/$(TARGET).elf $(BUILD)/$(TARGET).bin compile_commands.json

# Windows でも動かすための設定、make flash、コード補完用のファイル
include helpers.mk

$(BUILD)/%.o: %.c
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD)/%.o: %.s
	$(CC) $(MCU) -x assembler-with-cpp -c $< -o $@

$(BUILD)/$(TARGET).elf: $(OBJS)
	$(CC) $(OBJS) $(LDFLAGS) -o $@
	$(SIZE) $@

$(BUILD)/$(TARGET).bin: $(BUILD)/$(TARGET).elf
	$(OBJCOPY) -O binary $< $@

# 機体ごとのビルドと書き込み
auto remote explore remote-on-auto catch search:
	$(MAKE) ROBOT=$@ all
flash-auto flash-remote flash-explore flash-remote-on-auto flash-catch flash-search:
	$(MAKE) ROBOT=$(patsubst flash-%,%,$@) flash

clean:
	$(call RMDIR,$(BUILD))

-include $(OBJS:.o=.d)
.PHONY: all clean auto remote explore remote-on-auto catch search flash-search flash-auto flash-remote flash-explore flash-remote-on-auto flash-catch
