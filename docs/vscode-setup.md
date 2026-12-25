# VS Code で機体のプログラムを開発する

機体のプログラム（`software/firmware/robot-stm32/`）は、**VS Code** でビルド・書き込み・デバッグします。
STM32CubeIDE は使いません。

| やりたいこと | VS Code での操作 |
| --- | --- |
| ビルドして書き込み | `Ctrl+Shift+B` →「自律機」か「リモコン機」を選ぶ（タスク「STM32: 書き込み（ST-LINK）」） |
| ビルドだけ | 「ターミナル → タスクの実行」→「STM32: ビルド」 |
| デバッグ | `F5`（ビルド → 書き込みのあと、`main` で止まる） |
| PC でテスト | 「ターミナル → タスクの実行」→「STM32: PC でテスト（走行の計算・壁の補正）」 |

## 1. 準備（Windows、PC ごとに最初の 1 回）

1. [Git](https://git-scm.com/downloads) または GitHub Desktop と、[VS Code](https://code.visualstudio.com/) を入れて、このリポジトリをクローンする（[README](../README.md#1-最初に-1-回だけやること)）
2. リポジトリのいちばん上のフォルダで PowerShell を開き、準備用のスクリプトを実行する
   ```powershell
   powershell -ExecutionPolicy Bypass -File software\firmware\setup-windows.ps1
   ```
   次のものが入ります（もう入っているものは飛ばします。何回実行しても大丈夫です）。
   - VS Code の拡張機能「STM32Cube for Visual Studio Code」
   - ST のツール：コンパイラー（arm-none-eabi-gcc）、書き込みツール（STM32_Programmer_CLI）、デバッグ用のサーバーと GDB
   - `make` と、PC でテストするための `gcc`
   - コンパイラーと書き込みツールの場所を PATH に追加

   途中で ST のライセンスの確認が出たら、読んで答えてください。最後に `OK` が 4 つ並べば準備完了です。
3. **VS Code をすべて閉じてから**、リポジトリのいちばん上のフォルダ（`RoboSweep_Mice2026`）を開く
   - 下の `software/firmware/robot-stm32` だけを開くと、`.vscode/` の設定が読まれません
4. 「ターミナル → タスクの実行」→「STM32: ビルド」でビルドする。ターミナルに `build/MySWEEP1.elf` の大きさが出れば成功です
   - `Ctrl+Shift+B` はビルドして**書き込みまで**します。ST-LINK をつなぐ前は、ビルドのあとの書き込みで止まります
   - 最初に 1 回ビルドすると、関数へのジャンプやコード補完が効くようになります（補完用の `compile_commands.json` ができるため）

## 2. ST-LINK をつなぐ

1. ST-LINK を PC に USB でつなぐ
2. ST-LINK を基板の **J3（SWD）** につなぎ、基板の電源を入れる
3. つながったか確かめる（PowerShell）
   ```powershell
   STM32_Programmer_CLI -l st-link
   ```
   `ST-Link Probe 0` と出れば OK です。続けて、次のコマンドで基板の STM32 が見えるか確かめられます（書き込みはしません）。
   ```powershell
   STM32_Programmer_CLI -c port=SWD
   ```
   `Device name : STM32F446xx` と出れば OK です。

`No ST-Link detected!` と出るとき:

- USB ケーブルを替えてみる（充電専用のケーブルでは通信できません）
- デバイスマネージャーで「ST-Link Debug」が「不明なデバイス」になっているなら、ドライバーが入っていません。ST のサイトから [STSW-LINK009（ST-LINK の USB ドライバー）](https://www.st.com/ja/development-tools/stsw-link009.html) を入れてください

`Voltage : 0.01V` や `No STM32 target found!` と出るときは、基板の電源が入っていないか、J3 のつなぎ方が違います。

## 3. 書き込みとデバッグ

- **書き込み**：`Ctrl+Shift+B`（タスク「STM32: 書き込み（ST-LINK）」）を押して機体を選ぶと、ビルドしてから書き込み、照合して、リセットします。ターミナルに `File download complete` と `Download verified successfully` が出れば成功です
  - 進み具合のバーが「ﾛﾛﾛ…」と文字化けしますが、書き込みには関係ありません
- **デバッグ**：`F5` を押すと、ビルド → 書き込みのあと `main()` の最初で止まります
  - 書き込まれるのは `config.h` の `ROBOT_MODE` のプログラム（初期設定はリモコン機）です。終わったら `Ctrl+Shift+B` で機体に合うものを書き直してください
  - 初めてのときは、ST の拡張機能が STM32F446 の部品データ（レジスタの一覧）をダウンロードするので、少し待ちます
  - 止まっている間はモーターの制御も止まります。機体は浮かせておいてください

| デバッグ中の操作 | キー |
| --- | --- |
| 続きを動かす | `F5` |
| 1 行ずつ進める（関数の中には入らない） | `F10` |
| 関数の中に入る | `F11` |
| 止めたい行に印（ブレークポイント）を付ける | 行番号の左をクリック |
| デバッグを終わる | `Shift+F5` |

## 4. ピンの設定（`.ioc`）を変えるとき

ピンやタイマーなどの設定は `software/firmware/robot-stm32/MySWEEP1.ioc` にあります。

1. [STM32CubeMX](https://www.st.com/ja/development-tools/stm32cubemx.html) で `MySWEEP1.ioc` を開いて設定を変え、「GENERATE CODE」を押す
2. VS Code でビルドし直す（Makefile は `.c` ファイルを自動で拾うので、書き換えなくてかまいません）

- 「Project Manager」の **Toolchain / IDE は「STM32CubeIDE」のままにしてください**。「Makefile」にすると、このリポジトリの Makefile が上書きされます
- コードを作り直すと `.project`・`.cproject`・`.settings/` ができますが、Git には入りません（`.gitignore` で除外しています）
- `/* USER CODE BEGIN */` と `/* USER CODE END */` の間に書いたコードは残ります。それ以外の場所に書いたコードは消えるので気をつけてください

## 5. Mac / Linux

### Mac

PATH の設定は要りません。`make` が ST のコンパイラーと書き込みツールを自動で探します（`helpers.mk`）。

1. ターミナルで `xcode-select --install` を実行する（`make` と、PC でテストするためのコンパイラーが入る。もう入っていれば何も起きない）
2. [VS Code](https://code.visualstudio.com/) に拡張機能「STM32Cube for Visual Studio Code」を入れる（ST のコンパイラー・書き込みツール・デバッグ用のサーバーが `~/Library/Application Support/stm32cube/bundles` に入る）。STM32CubeIDE が入っていれば、ビルドと書き込みはその中のツールでもできる
3. リポジトリのいちばん上のフォルダ（`RoboSweep_Mice2026`）を開き、`Cmd+Shift+B` で機体を選ぶとビルドして書き込む。ほかは Windows と同じ

- 「使っているツールの場所」は `make -n flash` で見られます
- ビルドと PC でのテストは Mac（Apple のコンパイラーと、ST の gcc 14.3.1）で確かめました。ST-LINK での書き込みと `F5` のデバッグは、Mac ではまだ確かめていません

### Linux

まだ試していません。`arm-none-eabi-gcc`・`make`・`STM32_Programmer_CLI` が PATH にあれば動くはずです。

- Ubuntu: `sudo apt install gcc-arm-none-eabi libnewlib-arm-none-eabi make gcc`
- 書き込みツールは [STM32CubeProgrammer](https://www.st.com/ja/development-tools/stm32cubeprog.html) を入れて、`bin` フォルダを PATH に追加します

## 6. 困ったとき

| こうなった | こうする |
| --- | --- |
| タスクで `make` や `arm-none-eabi-gcc` が見つからない | VS Code をすべて閉じて開き直す（PATH を読み直すため）。だめなら準備のスクリプトをもう一度実行する |
| 関数へのジャンプや補完が効かない | 1 回ビルドする。それでもだめなら、コマンドパレット（`Ctrl+Shift+P`）で「Developer: Reload Window」 |
| ビルドで `The syntax of the command is incorrect` と出る | 古い Makefile です。`main` を取り込んでください |
| 書き込みで `No ST-Link detected!` | 上の「2. ST-LINK をつなぐ」を見る |

コマンドだけでビルドしたいとき（VS Code のタスクも中でこれを実行しています）:

```powershell
cd software\firmware\robot-stm32
make          # ビルド
make flash-auto     # 自律機に書き込む
make flash-remote   # リモコン機に書き込む
make flash-remote-on-auto   # 確認用: 自律機に、リモコンのプログラムを書き込む
make clean    # build/ を消す
make -C test CC=gcc   # PC でテスト（Mac / Linux では CC=gcc はなくてよい）
```
