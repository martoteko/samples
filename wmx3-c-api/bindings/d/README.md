# D の Duration で待機時間の切り捨てを防ぐ

D では `20.msecs` と単位まで書けます。整数ミリ秒に変換して元の時間と一致しない値は、C に渡す前に例外にします。 待機結果は列挙型、失敗はコードを保持する `Failure` で表します。`final switch` は列挙型の全要素を扱うので、時間切れでもログの読み出しに進むことが分かります。

- [wmx.d](wmx.d) と [examples/all_apis.d](examples/all_apis.d)
- [テスト](test/contract.d)。テストの `axis.wait(1500.usecs)` は 1.5 ms です。1 ms に戻すと元の値と異なるため、未接続の軸でも C を呼ぶ前に拒否できます。
- 読み出したスライスを `map` と `maxElement` で集計し、最大指令速度1000を確認しました。元のバッファを再利用するので、後から全周期を参照するにはコピーが必要です。

## Linux x86-64 での確認

[共通 C API](../../README.md) を先にビルドします。確認環境は Debian 13、WMX3 3.7.0.0 Simulation、LDC 1.43.0。コンパイラ一式と binutils、システムリンカー を PATH に用意します。ライブラリの場所を変更した場合は WMX3C_LIB_DIR に絶対パスを指定します。

このディレクトリで実行します。build.sh は両方の例をビルドし、nm でヘッダーの29関数と照合してから、エンジンを起動せずにテストを実行します。

```sh
export WMX3_ROOT=/opt/wmx3
./build.sh
export LD_LIBRARY_PATH="${WMX3C_LIB_DIR:-$PWD/../../build}:$WMX3_ROOT/lib:${LD_LIBRARY_PATH:-}"
```

## 全 API の実行

専用の通信停止中の Simulation 限定です。軸0と1を読み、出力バイト0を書き換え、軸1のサーボ ON、原点復帰、相対移動、ジョグ、絶対移動、一時停止と再開を行います。チャンネル0を使用します。実機や共有環境では実行しないでください。異常終了時には停止や出力復元を保証できません。

```sh
../../../wmx3-single-axis/run-unprivileged.sh ./build/all_apis "$WMX3_ROOT"
```

一般ユーザーでの確認時は連続302周期で PASS。一度 `System is not running` で失敗し、同じバイナリの単独再実行で成功しました。 件数は実行ごとに変わります。実機やリアルタイム性能は未検証です。
