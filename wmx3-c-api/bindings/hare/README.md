# Hare の match で時間切れと停止を分ける

Hare の `?` はエラーだけを呼び出し元に返します。20 ms の時間切れは `match` に残るので、移動中もログを読めます。 C の関数名を `@symbol` で指定します。タグ付き共用体のうち `failure` だけを `!i32` と定義し、65616 は値を持たない `timedout` に変換します。

- [wmx/motion.ha](wmx/motion.ha) と [examples/all_apis.ha](examples/all_apis.ha)
- [テスト](test/contract.ha)。通常の検査関数 `check` に −1 を渡すと `failure` になります。待機にもそのまま使うと 65616 でも処理を抜けるので、待機専用の変換を先に行います。
- 分岐は型で確認できますが、`read_batch` のスライスは呼び出し側の領域を借ります。次の読み出しまでに周期を検査し、前回の末尾だけを保存します。

## Linux x86-64 での確認

[共通 C API](../../README.md) を先にビルドします。確認環境は Debian 13、WMX3 3.7.0.0 Simulation、Hare 0f21f48 / harec 9c99e33 / QBE adab209。コンパイラ一式と binutils、QBE と harec を PATH に用意します。ライブラリの場所を変更した場合は WMX3C_LIB_DIR に絶対パスを指定します。

このディレクトリで実行します。build.sh は両方の例をビルドし、nm でヘッダーの29関数と照合してから、エンジンを起動せずにテストを実行します。

```sh
export WMX3_ROOT=/opt/wmx3
export HAREPATH=/path/to/hare/stdlib
./build.sh
export LD_LIBRARY_PATH="${WMX3C_LIB_DIR:-$PWD/../../build}:$WMX3_ROOT/lib:${LD_LIBRARY_PATH:-}"
```

## 全 API の実行

専用の通信停止中の Simulation 限定です。軸0と1を読み、出力バイト0を書き換え、軸1のサーボ ON、原点復帰、相対移動、ジョグ、絶対移動、一時停止と再開を行います。チャンネル0を使用します。実機や共有環境では実行しないでください。異常終了時には停止や出力復元を保証できません。

```sh
../../../wmx3-single-axis/run-unprivileged.sh ./build/all_apis "$WMX3_ROOT"
```

一般ユーザーでの確認時は連続302周期で PASS。 件数は実行ごとに変わります。実機やリアルタイム性能は未検証です。
