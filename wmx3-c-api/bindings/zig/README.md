# WMX3 Zig バインディング

Zig 0.14.1 で [wmx3c.h](../../include/wmx3c.h) を直接読み込み、ABI v1 の全 29 関数を利用できます。[C ABI をビルド](../../README.md#ビルド)してから、このディレクトリで実行してください。

## Linux x64

```sh
export WMX3_ROOT=/opt/wmx3
export LD_LIBRARY_PATH="$WMX3_ROOT/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
zig build
zig build test
../../../wmx3-single-axis/run-unprivileged.sh ./zig-out/bin/status "$WMX3_ROOT"
```

共有ライブラリの場所は `-Dlib-dir=/absolute/path`、環境変数 `WMX3C_LIB_DIR`、既定の `../../build` の順で決まります。`zig build test` は両サンプルをビルドし、エンジンを起動せずに ABI、エラー、引数、所有スレッドを検査します。

## 使い方

[build.zig](build.zig) で登録したモジュールを使う例です。

```zig
const w = @import("wmx3c");

fn position(dir: [:0]const u8) !f64 {
    var dev = try w.Device.open(dir, .{});
    errdefer dev.deinit();
    const axis = try dev.getAxisStatus(0);
    try dev.close();
    return axis.actual_position;
}
```

- 既定は Simulation 専用です。実機を許可する場合のみ `.allow_hardware = true` を指定します。
- 開いたスレッドで使用し、停止処理を済ませてから一度だけ閉じます。コピーは同一の接続を参照し、どれか一つを閉じると残りは `error.Closed` を返します。
- `error.Native` と `error.WaitTimeout` の詳細は同じスレッドで直後に `w.lastCode()` と `w.errorMessage()` で取得できます。待機のタイムアウト後も動作は継続します。
- `getStatus` には軸番号と同じ長さの出力スライスを渡します。`logRead` が返す `.samples` は渡したバッファの一部です。再利用前に読み取ってください。

## 記録と後処理

通信中の専用 Simulation で軸 1 を短時間記録する例です。

```zig
fn capture(dev: *w.Device) !usize {
    const log = try dev.record(0, 1);
    errdefer log.deinit();
    @import("std").Thread.sleep(20_000_000);
    try log.stop();

    var buf: [100]w.LogSample = undefined;
    var total: usize = 0;
    while (try log.next(&buf)) |samples| {
        total += samples.len;
    }
    try log.close();
    return total;
}
```

- `log.next` は呼び出し側のバッファを借用するスライス、空読みなら `null`、オーバーフローなら `error.LogOverflow` を返します。記録中に空になっても次の周期で再び読み出せます。`stop` は記録のみを停止します。
- 通常終了時に解放エラーを受け取るには `try log.close()` と `errdefer log.deinit()` を組み合わせます。解放エラーを扱わない場合は `defer log.deinit()` を使えます。`deinit` は元の `lastCode()` を維持します。
- `try dev.waitForIdle(axis, 20)` は `.idle` か `.timed_out` を返します。ほかの SDK エラーは伝播します。待機タイムアウトやログ解放だけでは軸は停止しません。
- 接続ごとに一意の ID を割り当て、開いている接続だけをスレッドローカルの表に保持します。表は `std.heap.c_allocator` で確保し、最後の接続を閉じると解放します。確保に失敗した場合はネイティブハンドルの解放を試み、`error.OutOfMemory` を返します。ログの読み出しごとに表を確保することはありません。
- `Device.open` など既存の操作は継続して使えます。構造体の内部フィールド `handle` は `id` に変更しました。フィールドを直接初期化せず `Device.open` を使ってください。

## 全 API の実行

[all_apis.zig](examples/all_apis.zig) は軸 1 を動かし、出力バイト 0 を変更します。通信停止中の専用 Simulation でのみ実行してください。

```sh
../../../wmx3-single-axis/run-unprivileged.sh ./zig-out/bin/all_apis "$WMX3_ROOT"
```

出力の復元、原点復帰、相対移動中のログの連続性、ジョグと停止、絶対移動の一時停止と再開、元の位置への復帰を確認し、終了処理後に `PASS` を表示します。

同じ専用 Simulation で、解放後のチャンネル再利用とデバイスのコピーの無効化も検査できます。

```sh
zig build-exe --dep wmx3c -Mroot=tests/simulation.zig -I../../include -Mwmx3c=wmx3c.zig \
  -L../../build -lwmx3c -lc -femit-bin=zig-out/bin/simulation
LD_LIBRARY_PATH="$PWD/../../build:$LD_LIBRARY_PATH" \
  ../../../wmx3-single-axis/run-unprivileged.sh ./zig-out/bin/simulation "$WMX3_ROOT"
```
