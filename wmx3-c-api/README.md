# wmx3c — WMX3 用 C ABI v1

WMX3 3.7 のデバイス操作、軸制御、デジタル I/O、メモリログをまとめた共有ライブラリです。
公開仕様は [include/wmx3c.h](include/wmx3c.h) に集約しています。呼び出し側は WMX3 の C++ ヘッダーを必要としません。

- [Rust で軸 0 の位置を読む例](examples/status.rs) は外部クレートなしで実行できます。
- [C で仮想軸を動かすテスト](tests/simulation.c) には、タイムアウトの判定、I/O の復元、ログの読み出し、エラー時の終了処理を含めています。

**既定の `flags = 0` では、ロード済みのプラットフォームが Simulation 1つのときだけハンドルを返します。**
`open` は SDK の `CreateDevice` でエンジンを起動することがあります。通信開始、サーボ ON、移動はすべて明示的に呼び出します。

## ビルド

このディレクトリで実行します。WMX3 SDK 本体は別途必要です。CMake 3.21 以降、C++17、テストには C11 を使用します。
`WMX3_ROOT` には `include` と `lib` の親ディレクトリを指定してください。SDK を切り替えるときは `-DWMX3_ROOT=...` で CMake のキャッシュを更新します。

### Linux x86-64

```bash
export WMX3_ROOT=/opt/wmx3
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DWMX3_ROOT="$WMX3_ROOT"
cmake --build build --parallel
ctest --test-dir build --output-on-failure
```

出力は `build/libwmx3c.so` です。別のアプリで使う場合は `cmake --install build --prefix "$PWD/install"` でヘッダーとライブラリを配置できます。実行時には `libwmx3c.so.1` と SDK の `libimdll.so` をライブラリ検索パスに含めます。

### Windows x64

Visual Studio 2022 の Developer PowerShell で実行します。

```powershell
$env:WMX3_ROOT = 'C:\Program Files\SoftServo\WMX3'
cmake -S . -B build -G "Visual Studio 17 2022" -A x64 "-DWMX3_ROOT=$env:WMX3_ROOT"
cmake --build build --config Release
ctest --test-dir build -C Release --output-on-failure
```

`build\Release` に `wmx3c.dll` とインポートライブラリ `wmx3c.lib` を生成し、SDK の `IMDll.dll` をコピーします。実行時には両方の DLL を検索可能な場所に置きます。

## 全 API を試すサンプル

[examples/all_apis.c](examples/all_apis.c) は ABI v1 の全 29 関数を呼びます。通常のビルドでコンパイルとリンクを確認できます。CMake は公開ヘッダーの関数名とサンプルの呼び出し箇所を文字列で照合し、漏れがあれば関数名を表示して構成を停止します。

```bash
cmake --build build --config Release --target wmx3c_all_apis
```

実行には、通信停止中の専用 Simulation を使ってください。既定の原点復帰設定で軸 0 と 1 を用意し、軸 1 のサーボは OFF にします。出力バイト 0 とログチャンネル 0 を使用します。原点復帰により軸 1 の座標と原点復帰状態が変わります。

```bash
./build/wmx3c_all_apis "$WMX3_ROOT"
```

```powershell
.\build\Release\wmx3c_all_apis.exe $env:WMX3_ROOT
```

Linux の非 root 環境では `../wmx3-single-axis/run-unprivileged.sh ./build/wmx3c_all_apis "$WMX3_ROOT"` で実行できます。

### 各言語で再現する手順

各バインディングの `examples/all_apis` でも以下の順に実行します。処理時間によってログ件数は変わるため、連続性と最終位置を比較します。

1. ABI 番号と待機タイムアウトのエラー文字列を取得し、Simulation に接続します。既存の通信があれば終了します。
2. 通信を開始し、軸 1 と 0 の状態をまとめて取得します。入力のビットとバイトを照合し、出力に 0x40 を書き、ビット 2 を立てて 0x44 を確認し、元の値に戻します。
3. 軸とアンプのアラーム解除を呼び、サーボ ON、原点復帰の順に進みます。原点復帰完了とエラーの有無を確認します。
4. ログを開始し、相対移動 +200 を指令します。20 ms ずつ待機しながらログを読み、停止後に残りを回収します。オーバーフローと周期の欠落がなく、目標位置に到達したことを確認します。
5. 負方向にジョグして減速停止し、原点復帰後の位置へ絶対移動します。途中で一時停止と再開を行い、Idle と指令位置を確認します。
6. サーボ OFF、通信停止、デバイス解放まで成功すると `PASS` を表示して終了コード 0 を返します。失敗時は後処理を試み、非ゼロで終了します。

## C から使う

通信やサーボ状態を変えずに指令位置とフィードバック位置を取得します。位置 0 と読み取り失敗は戻り値で区別できます。

```c
#include "wmx3c.h"
#include <stdio.h>

int main(int argc, char **argv) {
    if (argc != 2 || wmx3c_abi_version() != WMX3C_ABI_VERSION) return 2;

    wmx3c_device *dev = NULL;
    int32_t rc = wmx3c_open(argv[1], 0, 5000, &dev);
    if (rc == WMX3C_OK) {
        wmx3c_axis_status axis;
        rc = wmx3c_get_axis_status(dev, 0, &axis);
        if (rc == WMX3C_OK)
            printf("command=%f actual=%f\n", axis.command_position, axis.actual_position);
        int32_t closed = wmx3c_close(dev);
        if (rc == WMX3C_OK) rc = closed;
    }
    if (rc != WMX3C_OK) {
        char text[WMX3C_ERROR_CAPACITY] = {0};
        wmx3c_error_message(rc, text, sizeof text);
        fprintf(stderr, "%d %s\n", (int)rc, text);
        return 1;
    }
    return 0;
}
```

Linux で上記を `status.c` に保存した場合は `cc -std=c11 -Iinclude status.c -Lbuild -lwmx3c -o build/status-c` でリンクできます。

### 主な操作

以下の関数名は共通の `wmx3c_` を省略しています。

| 用途 | 関数 | 使い方 |
| --- | --- | --- |
| 接続 | `open`, `close` | SDK ディレクトリを UTF-8 の NUL 終端文字列で渡します。 |
| 通信 | `start_communication`, `stop_communication` | エンジン全体に影響します。共有時は開始・停止の担当を決めてください。 |
| 状態 | `get_status`, `get_axis_status` | 前者は 1 回の `CoreMotion::GetStatus` でエンジンと指定順の複数軸を読みます。 |
| サーボ・原点 | `set_servo`, `home` | ON は 1、OFF は 0。原点復帰は設定済みの方式を使い、結果を `home_done`, `home_error` で確認します。 |
| アラーム解除 | `clear_axis_alarm`, `clear_amp_alarm` | 軸側とアンプ側を区別します。アンプ側は解除指令後に `amp_alarm` も確認します。 |
| 位置決め | `move_absolute`, `move_relative` | `StartPos` と `StartMov` に対応します。相対移動の基準は WMX3 の指令位置で、移動中の再指令では前の目標位置が基準になります。 |
| 連続移動・停止 | `jog`, `pause`, `resume`, `stop` | ジョグの方向は速度の符号で指定します。`stop` は通常の減速停止です。 |
| 待機 | `wait` | 軸が Idle になるまで待ちます。位置決めの判定には `in_position` なども確認します。 |
| デジタル I/O | `read_input_bit`, `read_input_byte`, `read_output_bit`, `read_output_byte`, `write_output_bit`, `write_output_byte` | 0 始まりのバイトアドレスとビット番号 0～7 を指定します。ビット値は 0 または 1 です。 |
| メモリログ | `log_start`, `log_read`, `log_stop`, `log_close` | 1 ハンドルにつき 1 チャンネル、1 軸を記録します。 |

`wmx3c_profile` は台形速度プロファイルです。速度はユーザー単位/s、加減速度はユーザー単位/s² で指定します。
軸番号は 0 始まりです。SDK 3.7 の配列上限は 128 軸、入出力は各 8000 バイトです。使用可能な範囲は機器設定にも依存します。

移動指令の成功は指令の受理を表します。`wait` のタイムアウトは `WMX3C_WAIT_TIMEOUT`（65616）です。**待機がタイムアウトしても軸は自動停止しません。** 状態を読み、必要なら `stop` の後に改めて `wait` してください。通信・サーボの要求もタイムアウト後に反映されることがあります。すべての `timeout_ms` は 1～4294967294 ミリ秒です。

### 複数軸とログ

```c
const uint32_t axes[] = {2, 0};
wmx3c_status engine;
wmx3c_axis_status state[2];
int32_t rc = wmx3c_get_status(dev, &engine, axes, 2, state);
/* 成功時は state[0] が軸 2、state[1] が軸 0 */
```

エンジンだけを読むときは `wmx3c_get_status(dev, &engine, NULL, 0, NULL)` を使います。
`cycle` と `cycle_time_ms` は割り込み 0 の値です。毎周期の記録にはメモリログを使います。

1. 通信開始後に `wmx3c_log_start(dev, channel, axis)` を呼びます。チャンネルは 0～15 です。
2. `wmx3c_log_read(dev, samples, capacity, &count, &overflow)` を定期的に呼びます。`capacity` は要素数で 1 以上です。1 回で最大 100 件を返し、小さい配列に入りきらなかったデータは次回に持ち越します。記録中の `count == 0` は現在読み出せるデータがないことを表します。
3. `overflow != 0` はエンジン内のバッファでデータが上書きされたことを示します。連続性が必要な場合は `cycle` の欠落も確認します。
4. `wmx3c_log_stop` 後に `count == 0` まで読み、`wmx3c_log_close` で解放します。SDK の状態が通信周期の境目で追いつかない場合に備え、停止時の 69642、解放時の 69641、設定反映待ちの 1557 に対して、該当する SDK 呼び出しを 100 ms を上限に再試行します。記録中に直接 `log_close` すると記録を停止し未読分を破棄します。

WMX3 3.7 の既定のバッファで保持できるデータは約 1,000 周期分です。周期が 1 ms なら約 1 秒で埋まるため、たとえば 20 ms ごとに読み出し、溜まったデータを複数回の呼び出しで処理します。同じスレッドで移動完了を待つ場合は、短い `wait` の合間にログを読みます。次の例は、移動指令が受理されてから実行します。`consume_samples` は呼び出し側の記録処理です。

```c
wmx3c_log_sample samples[100];
uint32_t count, overflow;
int32_t wait_rc, read_rc;
do {
    wait_rc = wmx3c_wait(dev, axis, 20);
    do {
        read_rc = wmx3c_log_read(dev, samples, 100, &count, &overflow);
        if (read_rc != WMX3C_OK) break;
        consume_samples(samples, count, overflow);
    } while (count == 100);
} while (wait_rc == WMX3C_WAIT_TIMEOUT && read_rc == WMX3C_OK);
/* wait_rc と read_rc を確認し、成功時はログを停止して残りを読み切る。 */
```

`wmx3c_stop_communication` は同じハンドルのログを先に閉じ、解放に失敗した場合はそのエラーを返します。ログを残す場合は通信停止の前に読み切ってください。別のハンドルやエンジン側から先に通信が停止すると、SDK がログの解放を拒否し、チャンネルが占有されたままになる場合があります。通信停止前に、各ハンドルの所有スレッドでログを閉じてください。

## 他言語からの呼び出し規約

- 公開名は `wmx3c_*`、呼び出し規約は C（Windows は `__cdecl`）です。最初に `wmx3c_abi_version() == 1` を確認してください。v1 の既存関数と構造体レイアウトは固定し、互換性を壊す変更では ABI 番号を更新します。
- ハンドルは不透明なポインターです。開いたスレッドで使い、同時呼び出しを避けます。Rust では所有型を `Send` / `Sync` にせず、`Drop` または明示的な終了処理で一度だけ閉じます。`open` 失敗時は出力が NULL です。`close` はエラー時もハンドルを消費します。
- `close` は残っているログとデバイスを解放します。停止やサーボ OFF は呼び出し側で行います。既定では最後のデバイスを閉じるとエンジンも終了し得ます。常駐させるには `WMX3C_OPEN_KEEP_ENGINE` を指定します。プラットフォーム確認失敗時は既存エンジンの終了を要求しないため、起動したエンジンが残る場合があります。
- `WMX3C_OPEN_ALLOW_HARDWARE` を指定すると Simulation 限定の確認を省略します。フラグはビット OR で併用できます。実機の安全回路、可動範囲、原点設定は設備側で確認してください。
- 公開型は固定幅整数、`double`、ポインター、自然アラインメントの構造体です。Rust では `#[repr(C)]` を使います。x64 で `wmx3c_profile` と `wmx3c_status` は各 24 バイト、`wmx3c_axis_status` は 96 バイト、`wmx3c_log_sample` は 48 バイトです。配列・文字列・構造体の領域は呼び出し側が用意し、関数が戻るまで有効に保ちます。
- バージョン取得以外は `int32_t` で 0 が成功、正数が WMX3 の元のエラーコード、負数がラッパーのエラーです。出力値は成功時だけ読みます。`wmx3c_error_message` は接続前でも使えます。バッファには終端 NUL を含めて 256 バイトを確保してください。

## 言語別ラッパー

[共通の構成と追加手順](bindings/README.md) に従い、言語ごとに独立したパッケージを置きます。
[Rust クレート](bindings/rust/README.md)、[Python モジュール](bindings/python/README.md)、[Zig モジュール](bindings/zig/README.md)、[C#・F#](bindings/dotnet/README.md)、[Common Lisp](bindings/lisp/README.md)、[なでしこ3](bindings/nadesiko/README.md)、[Ada / SPARK](bindings/ada/README.md)、[Pharo Smalltalk](bindings/pharo/README.md)、[Go パッケージ](bindings/go/README.md)、[Blood パッケージ](bindings/blood/README.md) と [Lua 5.4 モジュール](bindings/lua/README.md) は ABI v1 の全 29 関数に対応しています。以下の単体の Rust 例では FFI の宣言と呼び出しを直接確認できます。

[Blockly エディタ](bindings/blockly/README.md) では日本語ブロックから Python のコードを生成し、全29関数の動作確認ができます。

## 実行例とテスト

`ctest` はエンジンを起動せずに型の配置、関数のリンク、引数検査、エラー処理を確認します。
下記の Rust 例は軸 0 を読みます。**C の結合テストは専用の Simulation でのみ実行してください。** 通信停止中に実行し、仮想軸 1 と出力バイト 0、ログチャンネル 0 を使用します。

```bash
rustc --edition=2021 examples/status.rs -L native=build -o build/status
export LD_LIBRARY_PATH="$PWD/build:$WMX3_ROOT/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
./build/status "$WMX3_ROOT"
./build/tests/wmx3c_simulation "$WMX3_ROOT"
```

```powershell
rustc --edition=2021 examples/status.rs -L native=build/Release -o build/Release/status.exe
.\build\Release\status.exe $env:WMX3_ROOT
.\build\Release\wmx3c_simulation.exe $env:WMX3_ROOT
```

Linux の非 root 環境での検証には、リポジトリの [Simulation 専用ランナー](../wmx3-single-axis/README.md#without-root) も使えます。上記の Linux 用ビルドと環境変数の設定後、実行部分だけを次のように置き換えます。実機制御やリアルタイム性能の評価には使えません。

```bash
../wmx3-single-axis/run-unprivileged.sh ./build/status "$WMX3_ROOT"
../wmx3-single-axis/run-unprivileged.sh ./build/tests/wmx3c_simulation "$WMX3_ROOT"
```

### 言語別の記事で共有する比較用の波形

Linux でビルド後、専用の停止中の Simulation で実行します。軸1と出力バイト0を変更します。
`WMX3C_TRACE_CSV` を付けると、相対移動中のメモリログを標準出力に追加します。
変換には rerun-sdk==0.47.0 を使います。実行に成功し、PASS が出た場合のみ変換します。

```sh
export WMX3_ROOT=/opt/wmx3
export LD_LIBRARY_PATH="$PWD/build:$WMX3_ROOT/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
cc -DWMX3C_TRACE_CSV -Iinclude examples/all_apis.c -Lbuild -lwmx3c -lm -o build/trace
../wmx3-single-axis/run-unprivileged.sh ./build/trace "$WMX3_ROOT" > build/trace.txt &&
  grep -qx PASS build/trace.txt &&
  sed -n 's/^TRACE,//p' build/trace.txt > build/relative.csv &&
  python3 examples/to_rrd.py build/relative.csv build/relative.rrd
```
