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
local dev <close> = assert(wmx.open(os.getenv("WMX3_ROOT"), 5000))
local status = assert(dev:get_status({1, 0}))
print(status.cycle, status.axes[1].command_position) -- 軸 1
assert(dev:close())
```

- `wmx.open(path, timeout_ms[, flags])` の既定は Simulation 専用です。フラグは `wmx.OPEN_KEEP_ENGINE` と `wmx.OPEN_ALLOW_HARDWARE` をビット OR で指定できます。開いた OS スレッドで操作と終了を行います。明示的な `close` で終了結果を取得でき、途中で処理を抜けると `<close>` が解放します。
- モジュール関数は `abi_version`、`error_message`、`open` です。ほかは C 関数名から `wmx3c_` を除いたメソッドです。軸番号とアドレスは 0 始まり、結果の配列は 1 始まりです。状態のフィールド名は C と共通で、フラグとビットは真偽値です。
- 成功時は取得値または `true`、C API の失敗時は `nil, message, code` を返します。ビット読み出しの `false` は正常値です。型や整数幅が不正な引数では Lua エラーになります。
- 移動プロファイルは `{velocity=1000, acceleration=10000, deceleration=10000}` の形式です。`dev:log_read(capacity)` は最大 100 件の配列とオーバーフローの真偽値を返します。サンプルの状態確認には補助関数 `wmx.sleep_ms(ms)` を使います。

## 全 API の確認

CTest はエンジンを起動せずに Lua のロード、ABI、引数、エラー処理、公開関数とサンプル中の呼び出しの対応を確認します。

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
