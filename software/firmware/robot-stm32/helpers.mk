# Makefile から読み込む補助の設定（VS Code のタスクもこれを使う）

# Windows では cmd.exe でコマンドを動かす（Git Bash があってもなくても同じ動きにする）
ifeq ($(OS),Windows_NT)
SHELL := cmd.exe
MKDIR  = if not exist "$(subst /,\,$1)" mkdir "$(subst /,\,$1)"
RMDIR  = if exist "$(subst /,\,$1)" rmdir /s /q "$(subst /,\,$1)"
else
MKDIR  = mkdir -p $1
RMDIR  = rm -rf $1
endif

# 出力先のフォルダは 1 回だけ作る（並列ビルドでぶつからないように）
OBJDIRS = $(patsubst %/,%,$(sort $(dir $(OBJS))))
$(OBJS): | $(OBJDIRS)
$(OBJDIRS):
	@$(call MKDIR,$@)

# ビルドして ST-LINK で書き込む
flash: $(BUILD)/$(TARGET).elf
	STM32_Programmer_CLI -c port=SWD -w $< -v -rst

# エディタ（VS Code の clangd など）に、コンパイルの設定を教えるファイル
# PC テスト（test/）のファイルは、PC の gcc の設定にする
TESTSRC   = $(notdir $(wildcard test/*.c))
TESTFLAGS = -std=gnu11 -Wall -Wextra -O0 -g -Istub -I. -I../Core/Inc
compile_commands.json: Makefile helpers.mk $(CSRC) $(ASRC) $(wildcard test/*.c)
	$(file > $@,[)
	$(foreach f,$(CSRC),$(file >> $@,  {"directory": "$(CURDIR)", "file": "$(f)", "command": "$(CC) $(CFLAGS) -c $(f)"},))
	$(foreach f,$(TESTSRC),$(file >> $@,  {"directory": "$(CURDIR)/test", "file": "$(f)", "command": "gcc $(TESTFLAGS) -c $(f)"},))
	$(file >> $@,  {"directory": "$(CURDIR)", "file": "$(ASRC)", "command": "$(CC) $(MCU) -x assembler-with-cpp -c $(ASRC)"})
	$(file >> $@,])
	@echo wrote $@

.PHONY: flash
