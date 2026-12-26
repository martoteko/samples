# WMX3 Blood バインディング

[Blood 0.0.23](https://github.com/anomalyco/blood/releases/tag/v0.0.23) の `extern service` から [C ABI v1](../../include/wmx3c.h) の全 29 関数を呼び出します。対象は Linux x86-64 です。構造体には `@repr(C)` を使い、不透明ハンドルはポインターと同じ幅の非公開の `u64` に保持します。

## ビルドとテスト

Blood、Clang と LLD（検証は 19）、GNU Make、binutils を用意し、[C ABI をビルド](../../README.md#ビルド)してからこのディレクトリで実行します。

```sh
export WMX3_ROOT=/opt/wmx3
export WMX3C_LIB_DIR="$(cd ../../build && pwd)"
export LD_LIBRARY_PATH="$WMX3C_LIB_DIR:$WMX3_ROOT/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
blood pkg fetch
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

## Blood API への移行

この変更では Blood 側の呼び出し方が変わります。C ABI v1 はそのままです。

| 以前 | 現在 |
| --- | --- |
| `Device.new()` のあとに `d.open(path)` | `let d = Device.open(path)?` |
| `d.get_axis_status(0, mut s)` | `let s = d.axis_status(0)?` |
| `d.set_servo(1, 1, 5000)` | `d.set_servo(1, true, 5000)?` |
| `d.log_read(mut buf, mut count, mut overflow)` | `let batch = d.log_read(mut buf)?` |
| `d.close()` | `close(move d)?` |

[Device](device.blood) は `linear` 型です。成功時は終了の失敗も呼び出し元に伝え、読み取り失敗時は元のエラーを優先する例です。

```blood
fn position(path: std.ffi.CStr) -> f64 needs { Native } fails { WmxError } {
    let d = Device.open(path)?
    let state = {
        errdefer close_quiet(move d)
        d.axis_status(0)?
    }
    close(move d)?
    state.actual_position
}
```

- `Device.open` の既定は Simulation、接続待ちは 5000 ms です。実機への接続は `Device.open_with(path, Options { allow_hardware: true })?` と明示した場合だけ許可します。
- 同じ OS スレッドで同期的に使い、別タスクに渡さないでください。`linear` が検査するのは所有権の消費です。スレッドの固定、モーション停止、サーボ OFF は保証しません。動作と通信は明示的に停止してください。
- [エラー](error.blood) は `fails { WmxError }` で伝わります。`e.code()` で C の数値を取得できます。`WmxError.WaitTimeout` の後も動作は継続します。
- ビット番号は 0～7、タイムアウトは 1～4294967294 ms です。外部からの入力には `Bit.check(n)`、`TimeoutMs.check(n)` を使い、`.None` を処理してください。
- [Feedback](feedback.blood) は単発の状態取得専用です。利用側は `needs { Feedback }` だけを宣言します。起動時に `Feedback.Live`、テスト時に `FixedFeedback` を提供します。連続取得には開いたままのデバイスを使います。

## テストの範囲

`make test` は FFI をネイティブで、純粋な処理とモックを VM で検証します。テスト専用の公式パッケージ `verify` は [package.lock](package.lock) に固定しています。

- [プロパティテスト](tests/contract.blood) は符号付きエラー番号の保持、タイムアウトとビット番号の範囲を検査します。
- [モデル検査](tests/log_model.blood) はサンプルが実際に使う [LogPhase](log.blood) の遷移を有限状態で探索します。待機タイムアウトと移動完了、空読みとデータ取得を組み合わせ、移動完了前にログを停止しないこと、停止後に空読みするまで完了しないことを確認します。SDK の内部状態や実機の安全性は対象外です。
- [コンパイル失敗テスト](tests/ownership.sh) は閉じ忘れ、二重終了、終了後の利用について期待した診断が出ることを確認します。
