# VS Code で機体のプログラム（robot-stm32）をビルド・書き込み・デバッグするための準備（Windows）
#
# 使い方（リポジトリのいちばん上のフォルダで、PowerShell から）:
#   powershell -ExecutionPolicy Bypass -File software\firmware\setup-windows.ps1
#
# やること（もう入っているものは飛ばす。何回実行してもよい）:
#   1. VS Code に拡張機能「STM32Cube for Visual Studio Code」を入れる
#   2. ST のツール（コンパイラー、書き込みツール、デバッグ用のサーバーと GDB）を入れる
#   3. make と、PC でテストするための gcc を入れる（winget）
#   4. コンパイラーと書き込みツールの場所を、ユーザーの PATH に追加する
#   5. ちゃんと動くか確かめる
# 終わったら、VS Code をすべて閉じてから開き直してください（PATH を読み直すため）。

$ErrorActionPreference = 'Stop'

# このリポジトリで動作を確かめたバージョン（変えるときは、みんなでそろえる）
$Bundles = @(
    'gnu-tools-for-stm32@13.3.1+st.9',   # arm-none-eabi-gcc
    'programmer@2.24.0+st.1',            # STM32_Programmer_CLI（書き込み）
    'stlink-gdbserver@7.14.0+st.2',      # デバッグ用のサーバー
    'gnu-gdb-for-stm32@15.3.1+st.1'      # arm-none-eabi-gdb
)
$PathBundles = @('gnu-tools-for-stm32@13.3.1+st.9', 'programmer@2.24.0+st.1')

function Write-Step($text) { Write-Host "`n== $text" -ForegroundColor Cyan }

function Update-SessionPath {
    $env:Path = [Environment]::GetEnvironmentVariable('Path', 'Machine') + ';' +
                [Environment]::GetEnvironmentVariable('Path', 'User')
}

# 1. VS Code の拡張機能
Write-Step '1. VS Code の拡張機能'
if (-not (Get-Command code -ErrorAction SilentlyContinue)) {
    throw 'VS Code が見つかりません。https://code.visualstudio.com/ から入れて、もう一度実行してください。'
}
$ext = 'stmicroelectronics.stm32-vscode-extension'
if ((code --list-extensions) -contains $ext) {
    Write-Host '入っています'
} else {
    code --install-extension $ext
}

# 2. ST のツール（拡張機能に付いている cube コマンドで入れる）
Write-Step '2. ST のツール'
$core = Get-ChildItem "$env:USERPROFILE\.vscode\extensions" -Directory -Filter 'stmicroelectronics.stm32cube-ide-core-*' |
        Sort-Object Name -Descending | Select-Object -First 1
if (-not $core) {
    throw 'ST の拡張機能が見つかりません。VS Code を一度開いて、拡張機能の準備が終わってからもう一度実行してください。'
}
$cube = Join-Path $core.FullName 'resources\binaries\win32\x86_64\cube.exe'
$bundleRoot = "$env:LOCALAPPDATA\stm32cube\bundles"
foreach ($b in $Bundles) {
    $name, $ver = $b -split '@'
    if (Test-Path "$bundleRoot\$name\$ver") {
        Write-Host "$b は入っています"
    } else {
        Write-Host "$b を入れます（ライセンスの確認が出たら読んで答えてください）"
        & $cube bundle install $b
        if ($LASTEXITCODE -ne 0) { throw "$b を入れられませんでした" }
    }
}

# 3. make と PC 用の gcc
Write-Step '3. make と PC 用の gcc'
$wingetPkgs = @(
    @{ Command = 'make'; Id = 'ezwinports.make' },
    @{ Command = 'gcc';  Id = 'BrechtSanders.WinLibs.POSIX.UCRT' }
)
foreach ($p in $wingetPkgs) {
    if (Get-Command $p.Command -ErrorAction SilentlyContinue) {
        Write-Host "$($p.Command) は入っています"
    } else {
        winget install --id $p.Id -e --accept-source-agreements
        Update-SessionPath
    }
}

# 4. PATH に追加（同じツールの古いバージョンの場所は外す）
Write-Step '4. PATH に追加'
# %USERPROFILE% などを展開しないまま読み書きする
$envKey = Get-Item 'HKCU:\Environment'
$userPath = $envKey.GetValue('Path', '', 'DoNotExpandEnvironmentNames')
$items = @($userPath -split ';' | Where-Object { $_ })
$newItems = $items
foreach ($b in $PathBundles) {
    $name, $ver = $b -split '@'
    $bin = "$bundleRoot\$name\$ver\bin"
    $newItems = @($newItems | Where-Object { $_ -notlike "$bundleRoot\$name\*" -or $_ -eq $bin })
    if ($newItems -notcontains $bin) { $newItems += $bin }
    Write-Host $bin
}
if (($newItems -join ';') -eq ($items -join ';')) {
    Write-Host '変更なし'
} else {
    $kind = if ($userPath) { $envKey.GetValueKind('Path') } else { 'ExpandString' }
    New-ItemProperty -Path 'HKCU:\Environment' -Name Path -Value ($newItems -join ';') -PropertyType $kind -Force | Out-Null
    # ほかのアプリに、環境変数が変わったことを知らせる
    [Environment]::SetEnvironmentVariable('ROBOSWEEP_SETUP_TMP', '1', 'User')
    [Environment]::SetEnvironmentVariable('ROBOSWEEP_SETUP_TMP', $null, 'User')
    Write-Host 'PATH を更新しました'
}
Update-SessionPath

# 5. 確かめる
Write-Step '5. 確かめる'
$ok = $true
foreach ($c in @('arm-none-eabi-gcc', 'make', 'gcc', 'STM32_Programmer_CLI')) {
    if (Get-Command $c -ErrorAction SilentlyContinue) {
        Write-Host "OK  $c" -ForegroundColor Green
    } else {
        Write-Host "NG  $c が見つかりません" -ForegroundColor Red
        $ok = $false
    }
}
if ($ok) {
    Write-Host "`n準備できました。VS Code をすべて閉じてから、リポジトリのいちばん上のフォルダを開き直してください。" -ForegroundColor Green
} else {
    Write-Host "`n見つからないものがあります。VS Code と PowerShell を開き直して、もう一度実行してください。" -ForegroundColor Yellow
    exit 1
}
