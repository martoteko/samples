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
    errdefer dev.close() catch {};
    const axis = try dev.getAxisStatus(0);
    try dev.close();
    return axis.actual_position;
}
```

- 既定は Simulation 専用です。実機を許可する場合のみ `.allow_hardware = true` を指定します。
- 開いたデバイスはコピーせず、同じスレッドで使用してください。停止処理を済ませてから一度だけ閉じます。
- `error.Native` と `error.WaitTimeout` の詳細は同じスレッドで直後に `w.lastCode()` と `w.errorMessage()` で取得できます。待機のタイムアウト後も動作は継続します。
- `getStatus` には軸番号と同じ長さの出力スライスを渡します。`logRead` が返す `.samples` は渡したバッファの一部です。再利用前に読み取ってください。

## 全 API の実行

[all_apis.zig](examples/all_apis.zig) は軸 1 を動かし、出力バイト 0 を変更します。通信停止中の専用 Simulation でのみ実行してください。

```sh
../../../wmx3-single-axis/run-unprivileged.sh ./zig-out/bin/all_apis "$WMX3_ROOT"
```

出力の復元、原点復帰、相対移動中のログの連続性、ジョグと停止、絶対移動の一時停止と再開、元の位置への復帰を確認し、終了処理後に `PASS` を表示します。
