# STM32CubeIDE がなくてもビルドできるようにするための Makefile（VS Code のタスクもこれを使う）
#   make        … build/MySWEEP1.elf と .bin を作る
#   make flash  … ビルドして ST-LINK で書き込む（STM32_Programmer_CLI が必要）
#   make clean  … build/ を消す
# 必要なもの: arm-none-eabi-gcc と make
#   Ubuntu : apt install gcc-arm-none-eabi libnewlib-arm-none-eabi
#   Windows: software/firmware/README.md の「VS Code で開発する」を参照
# 設定は STM32CubeIDE の Debug 構成（.cproject）に合わせています。

# Windows では cmd.exe でコマンドを動かす（Git Bash があってもなくても同じ動きにする）
ifeq ($(OS),Windows_NT)
SHELL   := cmd.exe
MKDIR    = if not exist "$(subst /,\,$1)" mkdir "$(subst /,\,$1)"
RMDIR    = if exist "$(subst /,\,$1)" rmdir /s /q "$(subst /,\,$1)"
else
MKDIR    = mkdir -p $1
RMDIR    = rm -rf $1
endif

TARGET  = MySWEEP1
BUILD   = build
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
CFLAGS  = $(MCU) $(DEFS) $(INCS) -std=gnu11 -g3 -O0 -Wall \
          -ffunction-sections -fdata-sections -MMD -MP
LDFLAGS = $(MCU) -TSTM32F446RETX_FLASH.ld --specs=nosys.specs --specs=nano.specs \
          -Wl,--gc-sections -Wl,-Map=$(BUILD)/$(TARGET).map -u _printf_float -lm

CSRC    = $(wildcard Core/Src/*.c) $(wildcard Drivers/STM32F4xx_HAL_Driver/Src/*.c)
ASRC    = Core/Startup/startup_stm32f446retx.s
OBJS    = $(addprefix $(BUILD)/,$(CSRC:.c=.o) $(ASRC:.s=.o))
OBJDIRS = $(patsubst %/,%,$(sort $(dir $(OBJS))))

all: $(BUILD)/$(TARGET).elf $(BUILD)/$(TARGET).bin compile_commands.json

# 出力先のフォルダは 1 回だけ作る（並列ビルドでぶつからないように）
$(OBJS): | $(OBJDIRS)
$(OBJDIRS):
	@$(call MKDIR,$@)

$(BUILD)/%.o: %.c
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD)/%.o: %.s
	$(CC) $(MCU) -x assembler-with-cpp -c $< -o $@

$(BUILD)/$(TARGET).elf: $(OBJS)
	$(CC) $(OBJS) $(LDFLAGS) -o $@
	$(SIZE) $@

$(BUILD)/$(TARGET).bin: $(BUILD)/$(TARGET).elf
	$(OBJCOPY) -O binary $< $@

# エディタ（VS Code の clangd など）に、コンパイルの設定を教えるファイル
# PC テスト（test/）のファイルは、PC の gcc の設定にする
TESTDIR   = $(CURDIR)/test
TESTSRC   = $(notdir $(wildcard test/*.c))
TESTFLAGS = -std=gnu11 -Wall -Wextra -O0 -g -Istub -I. -I../Core/Inc
compile_commands.json: Makefile $(CSRC) $(ASRC) $(wildcard test/*.c)
	$(file > $@,[)
	$(foreach f,$(CSRC),$(file >> $@,  {"directory": "$(CURDIR)", "file": "$(f)", "command": "$(CC) $(CFLAGS) -c $(f)"},))
	$(foreach f,$(TESTSRC),$(file >> $@,  {"directory": "$(TESTDIR)", "file": "$(f)", "command": "gcc $(TESTFLAGS) -c $(f)"},))
	$(file >> $@,  {"directory": "$(CURDIR)", "file": "$(ASRC)", "command": "$(CC) $(MCU) -x assembler-with-cpp -c $(ASRC)"})
	$(file >> $@,])
	@echo wrote $@

flash: $(BUILD)/$(TARGET).elf
	STM32_Programmer_CLI -c port=SWD -w $< -v -rst

clean:
	$(call RMDIR,$(BUILD))

-include $(OBJS:.o=.d)
.PHONY: all flash clean
