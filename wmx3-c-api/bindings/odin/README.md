# Odin の distinct で軸とチャンネルを区別する

Odin の `distinct` で軸番号と記録チャンネルを別の型にすると、引数の取り違えをビルド時に検出できます。 両方とも C では符号なし32ビット整数です。`record` の内側でだけ引数を整数に戻します。待機では時間切れを正常な結果に変え、他のエラーを `or_return` で返します。

- [wmx/motion.odin](wmx/motion.odin) と [examples/all_apis.odin](examples/all_apis.odin)
- [テスト](test/contract.odin)。例の定数は `AXIS :: wmx.Axis(1)` と `CHANNEL :: wmx.Channel(0)` です。別コピーで `wmx.record(d, AXIS, CHANNEL)` に入れ替えると、`odin check` が第2、第3引数の両方を拒否しました。付属テストでは空バッファも検査します。
- 型付き定数なら順序を検査できます。型のない整数リテラルはどちらの型にもなれるため、数字を直接書くとこの保護が効きません。

## Linux x86-64 での確認

[共通 C API](../../README.md) を先にビルドします。確認環境は Debian 13、WMX3 3.7.0.0 Simulation、Odin dev-2026-12-nightly (0cb00f8)。コンパイラ一式と binutils、Clang を PATH に用意します。ライブラリの場所を変更した場合は WMX3C_LIB_DIR に絶対パスを指定します。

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

一般ユーザーでの確認時は連続303周期で PASS。 件数は実行ごとに変わります。実機やリアルタイム性能は未検証です。
