# ファームウェア

| フォルダ | 内容 | 開くソフト |
| --- | --- | --- |
| `robot-stm32/` | 機体のプログラム（STM32） | VS Code または STM32CubeIDE |
| `robot-receiver/` | 機体に載せる受信用 ESP32 | Arduino IDE |
| `remote-controller/` | リモコン（ESP32） | Arduino IDE |

## `robot-stm32/` — 機体のプログラム（STM32）

DOM-SWEEP 基板の STM32F446 で動くプログラムです。**VS Code** でも **STM32CubeIDE** でも開けます。

> STM32CubeIDE のプロジェクト名と `.ioc` の名前は、元のまま `MySWEEP1` です。

リモコンで走行・アーム・吸引ファンを動かせます。自律走行で使う関数（1区画進む、その場で回る、壁の判定）も入っています。

> ⚠️ 競技では、ロボットは自律で動かす必要があります（[ルールまとめ](../../docs/rules/robosweep-rules.md)）。今はリモコン操作だけなので、自律走行は Issue #6〜#12 で作っていきます。

| リモコン | 動作 |
| --- | --- |
| X / B | 押している間、前進 / 後退（前進は横の壁で補正） |
| Y / A | 押している間、その場で左 / 右に回る |
| F | アームを下ろしてボールをつかむ（吸引ファン ON） |
| R | アームをホームポジションに戻す（吸引ファン OFF） |
| L | ボールを投げる |
| Back | 吸引ファンの ON / OFF |

プログラムの構成、ピンの割り当て、通信の形式は [機体の仕様書](../../docs/machine-spec.md) にまとめてあります。調整する値（速度・しきい値・アームの角度など）は、すべて `Core/Inc/config.h` にあります。

### VS Code で開発する

ビルド・書き込み・デバッグの設定は、リポジトリの `.vscode/` に入っています。**リポジトリのいちばん上のフォルダ**（`RoboSweep_Mice2026`）を VS Code で開いてください。

#### 最初に 1 回だけやること（Windows）

1. VS Code に拡張機能 **STM32Cube for Visual Studio Code**（`stmicroelectronics.stm32-vscode-extension`）を入れる。フォルダを開くと「おすすめの拡張機能」として出てきます
2. 拡張機能の案内に従って、コンパイラー（GNU Tools for STM32）・ST-LINK GDB サーバー・STM32CubeProgrammer を入れる
3. `make` を入れる（PowerShell で次を実行して、VS Code を開き直す）
   ```powershell
   winget install ezwinports.make
   ```
4. PC でのテストもするなら、PC 用の `gcc` も入れる
   ```powershell
   winget install BrechtSanders.WinLibs.POSIX.UCRT
   ```

PowerShell で `arm-none-eabi-gcc --version`・`make --version`・`STM32_Programmer_CLI --version` がどれも動けば準備完了です。

#### 使い方

| やりたいこと | 操作 |
| --- | --- |
| ビルド | `Ctrl+Shift+B`（タスク「STM32: ビルド」） |
| 書き込み | 「ターミナル → タスクの実行」→「STM32: 書き込み（ST-LINK）」 |
| デバッグ | ST-LINK を J3 につないで `F5`。ビルド → 書き込みのあと、`main` で止まります |
| PC でテスト | 「ターミナル → タスクの実行」→「STM32: PC でテスト（走行の計算・壁の補正）」 |

- ビルドすると `build/`（`MySWEEP1.elf` など）と、コード補完用の `compile_commands.json` ができます（どちらも Git には入りません）。**最初に 1 回ビルドする**と、関数へのジャンプや補完が効くようになります
- CubeMX（`.ioc`）でピンの設定を変えたときは、STM32CubeMX か STM32CubeIDE でコードを作り直してください。Makefile はファイルを自動で拾うので、書き換えなくてかまいません

### STM32CubeIDE で開く

1. STM32CubeIDE で「File → Import → Existing Projects into Workspace」を選び、`robot-stm32` フォルダを指定する
2. ビルドすると `Debug/` フォルダができます（Git には入りません）
3. デバッグ設定（`.launch`）は各自の PC で作ってください（Git には入りません）

### コマンドでビルドする

VS Code のタスクも、中では次のコマンドを実行しています。`arm-none-eabi-gcc` と `make` があれば、どの OS でも動きます。

```bash
cd software/firmware/robot-stm32
make          # ビルド
make flash    # ビルドして ST-LINK で書き込む
make clean    # build/ を消す
```

走行の計算（`ctl_motion.c`）と壁を見た補正（`ctl_wall.c`）は、PC 上でテストできます。

```bash
make -C software/firmware/robot-stm32/test
# Windows（PowerShell）では、PC 用の gcc を使うように CC=gcc を付ける
make -C software/firmware/robot-stm32/test CC=gcc
```

## `remote-controller/` — リモコン（ESP32、Arduino）

ボタンの状態を **ESP-NOW** で機体に送るリモコンのプログラムです。Arduino IDE で開きます。

- ボタン 8 個（A / B / X / Y / L / R / F / Back）と、状態を表示する LCD（AQM0802A、I2C）
- 50ms ごとに送信
- 送り先の MAC アドレスは `receiverAddress` に書きます。機体を替えたら書き換えてください

## `robot-receiver/` — 機体に載せる受信用 ESP32（Arduino）

リモコンから ESP-NOW で届いたボタンの状態を、STM32 に UART で渡すプログラムです。

- XIAO ESP32C3 を想定しています。違うボードのときは、先頭の `PIN_UART_TX` を変えてください。
- 配線：ESP32 の TX（D6）を STM32 の UART4_RX（PA1、J4 の 3 番）に、GND 同士もつなぎます。
- 起動すると、USB シリアル（115200bps）にこの ESP32 の MAC アドレスを表示します。その値を、リモコンの `receiverAddress` に書いてください。
- どのボタンでどう動くかは、`to_stm32_buttons()` で変えられます。

| リモコン | 動作 |
| --- | --- |
| X / B | 前進 / 後退 |
| Y / A | 左旋回 / 右旋回 |
| F | つかむ |
| R | ホームポジション |
| L | 投げる |
| Back | 吸引ファン ON / OFF |
