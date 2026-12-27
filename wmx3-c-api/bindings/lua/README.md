# wmx3c_lua

標準 Lua 5.4 の C モジュールです。[公開ヘッダー](../../include/wmx3c.h) の全 29 関数を使えます。Lua は 64 ビット整数と倍精度浮動小数点を使う構成が必要です。

## ビルド

以下は `wmx3-c-api` ディレクトリで実行します。WMX3 3.7 と Lua 5.4 の実行ファイル・開発用ヘッダー・ライブラリを用意してください。`WMX3C_BUILD_LUA=ON` で共通ライブラリと Lua モジュールを一緒にビルドします。Lua が標準の検索先にない場合は `-DCMAKE_PREFIX_PATH=...` に Lua のインストール先を指定します。

### Linux x86-64

```bash
export WMX3_ROOT=/opt/wmx3
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DWMX3C_BUILD_LUA=ON -DWMX3_ROOT="$WMX3_ROOT"
cmake --build build --parallel
export LUA_CPATH="$PWD/build/?.so;;"
export LD_LIBRARY_PATH="$PWD/build:$WMX3_ROOT/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
ctest --test-dir build --output-on-failure
lua bindings/lua/examples/status.lua "$WMX3_ROOT"
```

実行ファイル名が `lua5.4` の環境ではコマンドの `lua` を読み替えてください。

### Windows x64

Lua 5.4 の DLL と同じビルドのインポートライブラリを使います。Lua の実行ファイルと DLL を PATH に含め、Developer PowerShell から実行します。

```powershell
$env:WMX3_ROOT = 'C:\Program Files\SoftServo\WMX3'
cmake -S . -B build -A x64 -DWMX3C_BUILD_LUA=ON "-DWMX3_ROOT=$env:WMX3_ROOT" "-DCMAKE_PREFIX_PATH=C:\Lua54"
cmake --build build --config Release
$env:Path = "$PWD\build\Release;$env:Path"
$env:LUA_CPATH = "$PWD\build\Release\?.dll;;"
ctest --test-dir build -C Release --output-on-failure
lua bindings/lua/examples/status.lua $env:WMX3_ROOT
```

## 呼び出し方

```lua
local wmx = require("wmx3c_lua")
local dev <close> = wmx.check(wmx.open(os.getenv("WMX3_ROOT"), 5000))
local status = wmx.check(dev:get_status({1, 0}))
print(status.cycle, status.axes[1].command_position) -- 軸 1
wmx.check(dev:close())
```

- `wmx.open(path, timeout_ms[, flags])` の既定は Simulation 専用です。フラグは `wmx.OPEN_KEEP_ENGINE` と `wmx.OPEN_ALLOW_HARDWARE` をビット OR で指定できます。開いた OS スレッドで操作と終了を行います。明示的な `close` で終了結果を取得でき、途中で処理を抜けると `<close>` が解放します。
- C ABI に対応するモジュール関数は `abi_version`、`error_message`、`open` です。ほかは C 関数名から `wmx3c_` を除いたメソッドです。軸番号とアドレスは 0 始まり、結果の配列は 1 始まりです。状態のフィールド名は C と共通で、フラグとビットは真偽値です。
- 成功時は取得値または `true`、C API の失敗時は `nil, message, code` を返します。ビット読み出しの `false` は正常値です。型や整数幅が不正な引数では Lua エラーになります。
- 移動プロファイルは `{velocity=1000, acceleration=10000, deceleration=10000}` の形式です。`dev:log_read(capacity)` は最大 100 件の配列とオーバーフローの真偽値を返します。サンプルの状態確認には補助関数 `wmx.sleep_ms(ms)` を使います。

## Lua 5.4 のスコープと反復処理

`wmx.check(...)` は先頭が `nil` のときだけ説明と番号を含むエラーを投げます。成功時は `false` を含むすべての戻り値をそのまま返します。エラー番号で分岐する場合は従来どおり `local value, message, code = dev:...` で受け取ります。

```lua
local check = wmx.check
local bit = check(dev:read_input_bit(0, 0)) -- false も有効
local idle = check(dev:wait_for_idle(1, 20))
```

`wait_for_idle(axis, timeout_ms)` は Idle で `true`、待機タイムアウトで `false` を返します。ほかの失敗は `nil, message, code` です。タイムアウト後も動作は続きます。元の `wait` の戻り値は変更していません。

### ログの記録

通信中の専用 Simulation で短時間記録する例です。

```lua
do
    local log <close> = wmx.check(dev:record(0, 1)) -- チャンネル 0、軸 1
    wmx.sleep_ms(20)
    wmx.check(log:stop())
    for batch in log:batches(100) do
        for _, sample in ipairs(batch) do
            print(sample.cycle, sample.actual_position)
        end
    end
    wmx.check(log:close())
end
```

- `log:batches(n)` は配列を順に返し、空読みでその反復を終えます。読み出し失敗とオーバーフローは Lua エラーです。自分で処理する場合は `local samples, overflow = wmx.check(log:read(n))` を使います。既定値と上限は 100 件です。
- 長い移動中は短い待機の間にも読み出します。記録中の空読みの後は再び `log:batches()` を呼べます。`log:stop()` は記録だけを停止します。停止後も空になるまで読み、最後に `log:close()` で解放します。未読分は解放時に破棄されます。
- 記録中は同じデバイスの `log_*` を併用できません。デバイスを閉じたり通信停止に成功したりすると、その記録とイテレータは無効になります。明示的に閉じた後の再度の `close()` は無害です。
- `<close>` はスコープを抜ける際に終了処理を行います。通常終了時に解放が失敗するとエラーになり、既存の例外を処理中なら元の例外を優先して `lua_warning` に通知します。警告を表示するには `lua -W` を使います。明示的な `close()` は従来の戻り値で結果を通知します。`__gc` は最後の保険です。
- `<close>` だけで軸が停止する保証はありません。[all_apis.lua](examples/all_apis.lua) では `xpcall` で例外を受け、スコープ終了時に軸停止、サーボ OFF、通信停止を順に試みます。

## 全 API の確認

CTest はエンジンを起動せずに Lua のロード、ABI、引数、エラー処理、公開関数とサンプル中の呼び出しの対応を確認します。Linux では終了処理の失敗をモックで再現し、明示的な終了の戻り値、通常のスコープ終了時の例外、既存の例外の保持も検査します。

[all_apis.lua](examples/all_apis.lua) は通信停止中の専用 Simulation で実行してください。[C 版](../../examples/all_apis.c) と同じく仮想軸 1 の原点復帰、相対移動、負方向ジョグ、停止、絶対移動、一時停止・再開を行います。軸 0 と 1、出力バイト 0、ログチャンネル 0 を使います。原点復帰により座標と原点復帰状態が変わります。ログの連続性と復帰位置を確認し、後処理まで成功すると `PASS` を表示します。

```bash
lua bindings/lua/examples/all_apis.lua "$WMX3_ROOT"
```

```powershell
lua bindings/lua/examples/all_apis.lua $env:WMX3_ROOT
```

Linux の [非 root 環境](../../../wmx3-single-axis/README.md#without-root) では、PATH 上の `lua` が 5.4 のときに次のように実行できます。

```bash
../wmx3-single-axis/run-unprivileged.sh ./bindings/lua/examples/all_apis.lua "$WMX3_ROOT"
```


## ログの異常系テスト

[tests/simulation.lua](tests/simulation.lua) は通信停止中の専用 Simulation で、例外、早期リターン、GC 後のチャンネル再利用と、古いイテレータの無効化を確認します。チャンネル 0 と軸 1 を使い、サーボや移動の指令は出しません。

```bash
../wmx3-single-axis/run-unprivileged.sh ./bindings/lua/tests/simulation.lua "$WMX3_ROOT"
```
