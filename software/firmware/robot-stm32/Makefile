# 機体のプログラムをビルドする Makefile（VS Code のタスクもこれを使う）
#   make        … build/MySWEEP1.elf と .bin を作る
#   make flash  … ビルドして ST-LINK で書き込む（STM32_Programmer_CLI が必要）
#   make clean  … build/ を消す
# 機体ごとのプログラム（ハードは同じ。config.h は書き換えなくてよい）
#   make flash-auto     … 自律機に書き込む
#   make flash-remote   … リモコン機に書き込む
#   make flash-explore  … 練習用。リモコン機 + 手をかざすと迷路を探索する
#   make auto / remote / explore … ビルドだけ（build/auto/ などにできる）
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
else
$(error ROBOT は auto / remote / explore のどれか)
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
auto remote explore:
	$(MAKE) ROBOT=$@ all
flash-auto flash-remote flash-explore:
	$(MAKE) ROBOT=$(patsubst flash-%,%,$@) flash

clean:
	$(call RMDIR,$(BUILD))

-include $(OBJS:.o=.d)
.PHONY: all clean auto remote explore flash-auto flash-remote flash-explore
