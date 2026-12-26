# WMX3 Blood バインディング

[Blood 0.0.23](https://github.com/anomalyco/blood/releases/tag/v0.0.23) の `extern service` から [C ABI v1](../../include/wmx3c.h) の全 29 関数を呼び出します。対象は Linux x86-64 です。構造体には `@repr(C)` を使い、不透明ハンドルはポインターと同じ幅の非公開の `u64` に保持します。

## ビルドとテスト

Blood、Clang と LLD（検証は 19）、GNU Make、binutils を用意し、[C ABI をビルド](../../README.md#ビルド)してからこのディレクトリで実行します。

```sh
export WMX3_ROOT=/opt/wmx3
export WMX3C_LIB_DIR="$(cd ../../build && pwd)"
export LD_LIBRARY_PATH="$WMX3C_LIB_DIR:$WMX3_ROOT/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
make test
```

`make` はリンク用の共有ライブラリをパッケージ内の `lib/` にコピーし、両サンプルをビルドします。`make test` はさらにネイティブテストを実行し、C ヘッダーの関数一覧と `all_apis` の参照シンボルを照合します。エンジンは起動しません。

## Simulation で実行

```sh
../../../wmx3-single-axis/run-unprivileged.sh ./bin/status "$WMX3_ROOT"
```

[status.blood](examples/status.blood) は軸 0 の指令位置と実位置を読み取ります。[all_apis.blood](examples/all_apis.blood) は軸 1 を動かし、出力バイト 0 を書き換え、ログチャンネル 0 を使用します。**通信停止中の専用 Simulation でのみ**実行してください。

```sh
../../../wmx3-single-axis/run-unprivileged.sh ./bin/all_apis "$WMX3_ROOT"
```

出力の復元、原点復帰、相対移動中のログの連続性、ジョグと停止、絶対移動の一時停止と再開、開始位置への復帰を行い、終了処理まで成功すると `PASS` を表示します。

## API の使い方

- [wmx3c.blood](wmx3c.blood) の `Device.new()` で空のデバイスを作成し、`provide { Native }` の中で `d.open(path)` を呼びます。パスは UTF-8 の `std.ffi.CStr` です。
- 既定は Simulation、接続タイムアウトは 5000 ms です。実機を許可するには `open_with` で `Options { allow_hardware: true }` を明示します。
- 同じ OS スレッドで同期的に使用し、別タスクに渡さず、動作と通信を停止して一度だけ `d.close()` を呼んでください。自動解放はありません。
- 戻り値は C のエラー番号です。0 のときだけ出力を読みます。`wait` の 65616 はタイムアウトで、動作は継続します。サンプルの -101 ～ -109 は検証失敗を示す独自の番号です。
