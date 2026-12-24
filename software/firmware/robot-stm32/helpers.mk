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

# Mac では、ST のツール（コンパイラーと書き込みツール）を自動で探して使う（PATH の設定は要らない）。
# PATH に arm-none-eabi-gcc などがあれば、そちらを使う。探す場所は次の 2 つ（上が優先、いちばん新しい版）
#   VS Code の STM32 拡張機能が入れたもの（~/Library/Application Support/stm32cube/bundles）
#   STM32CubeIDE に入っているもの（/Applications/STM32CubeIDE.app）
PROGRAMMER = STM32_Programmer_CLI
ifneq ($(OS),Windows_NT)
ifeq ($(shell uname -s),Darwin)
IS_MAC := 1
# $(call MAC_FIND,ツール名,拡張機能のフォルダ名,CubeIDE のフォルダ名) … ツールのあるフォルダ。PATH にあれば空
MAC_FIND = $(shell command -v $1 >/dev/null 2>&1 || { \
	ls -d /Applications/STM32CubeIDE.app/Contents/Eclipse/plugins/*.externaltools.$3.*macos64_*/tools/bin/$1 2>/dev/null | sort -V; \
	ls -d "$$HOME/Library/Application Support/stm32cube/bundles/$2"/*/bin/$1 2>/dev/null | sort -V; \
	} | tail -1 | sed 's|/[^/]*$$||')
MAC_GCC_DIR  := $(call MAC_FIND,arm-none-eabi-gcc,gnu-tools-for-stm32,gnu-tools-for-stm32)
MAC_PROG_DIR := $(call MAC_FIND,STM32_Programmer_CLI,programmer,cubeprogrammer)
# 場所に空白が入るので "" で囲む
ifneq ($(MAC_GCC_DIR),)
PREFIX := "$(MAC_GCC_DIR)"/arm-none-eabi-
endif
ifneq ($(MAC_PROG_DIR),)
PROGRAMMER := "$(MAC_PROG_DIR)"/STM32_Programmer_CLI
endif
endif
endif

# 出力先のフォルダは 1 回だけ作る（並列ビルドでぶつからないように）
OBJDIRS = $(patsubst %/,%,$(sort $(dir $(OBJS))))
$(OBJS): | $(OBJDIRS)
$(OBJDIRS):
	@$(call MKDIR,$@)

# ビルドして ST-LINK で書き込む
flash: $(BUILD)/$(TARGET).elf
	$(PROGRAMMER) -c port=SWD -w $< -v -rst

# エディタ（VS Code の clangd など）に、コンパイルの設定を教えるファイル
# PC テスト（test/）のファイルは、PC の gcc の設定にする
TESTSRC   = $(notdir $(wildcard test/*.c))
TESTFLAGS = -std=gnu11 -Wall -Wextra -O0 -g -Istub -I. -I../Core/Inc
ifeq ($(IS_MAC),1)
# Mac に最初から入っている make 3.81 は $(file ...) を使えないので、シェルで同じものを書く
# （コンパイラーの場所の空白は、JSON の中では "\\ " にする）
CDB_EMPTY :=
CDB_SPACE := $(CDB_EMPTY) $(CDB_EMPTY)
CDB_CC := $(if $(MAC_GCC_DIR),$(subst $(CDB_SPACE),\\$(CDB_SPACE),$(MAC_GCC_DIR))/)arm-none-eabi-gcc
compile_commands.json: Makefile helpers.mk $(CSRC) $(ASRC) $(wildcard test/*.c)
	@{ echo '['; \
	for f in $(CSRC); do \
	printf '  {"directory": "%s", "file": "%s", "command": "%s"},\n' '$(CURDIR)' "$$f" '$(CDB_CC) $(CFLAGS) -c '"$$f"; done; \
	for f in $(TESTSRC); do \
	printf '  {"directory": "%s", "file": "%s", "command": "%s"},\n' '$(CURDIR)/test' "$$f" 'gcc $(TESTFLAGS) -c '"$$f"; done; \
	printf '  {"directory": "%s", "file": "%s", "command": "%s"}\n' '$(CURDIR)' '$(ASRC)' '$(CDB_CC) $(MCU) -x assembler-with-cpp -c $(ASRC)'; \
	echo ']'; } > $@
	@echo wrote $@
else
compile_commands.json: Makefile helpers.mk $(CSRC) $(ASRC) $(wildcard test/*.c)
	$(file > $@,[)
	$(foreach f,$(CSRC),$(file >> $@,  {"directory": "$(CURDIR)", "file": "$(f)", "command": "$(CC) $(CFLAGS) -c $(f)"},))
	$(foreach f,$(TESTSRC),$(file >> $@,  {"directory": "$(CURDIR)/test", "file": "$(f)", "command": "gcc $(TESTFLAGS) -c $(f)"},))
	$(file >> $@,  {"directory": "$(CURDIR)", "file": "$(ASRC)", "command": "$(CC) $(MCU) -x assembler-with-cpp -c $(ASRC)"})
	$(file >> $@,])
	@echo wrote $@
endif

.PHONY: flash
