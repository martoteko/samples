# Carbon から C ヘッダーを読み込んで待機結果を分解する

Carbon の実験版では C++ 相互運用で `wmx3c.h` を読み込み、待機結果を `idle` と `error` の2項目に分けます。 `import Cpp library "wmx3c.h";` で宣言を共有し、29関数を Carbon から直接呼びます。構造体の型に `WaitResult` と名付け、整数の解釈を1か所に集めました。

- [wmx.carbon](wmx.carbon) と [examples/all_apis.carbon](examples/all_apis.carbon)
- [テスト](test/contract.carbon)。0、65616、−1 を入力します。後者2つは両方とも `idle` が偽ですが、ログを読んで待機を続けるのは `error` が0のときだけです。
- 宣言の二重管理を避けられます。一方、例の記憶領域、時計、周期検査、表示は `examples/support.cpp` に依存し、同時に複数の接続を扱えません。

## Linux x86-64 での確認

[共通 C API](../../README.md) を先にビルドします。確認環境は Debian 13、WMX3 3.7.0.0 Simulation、Carbon nightly 2026.12.28 (410bd59)。コンパイラ一式と binutils、C++17 コンパイラ を PATH に用意します。ライブラリの場所を変更した場合は WMX3C_LIB_DIR に絶対パスを指定します。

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

一般ユーザーでの確認時は連続303周期で PASS。初回は待機中に 65552 で失敗しました。同じバイナリで2回成功し、再ビルド後も成功しました。 件数は実行ごとに変わります。実機やリアルタイム性能は未検証です。
