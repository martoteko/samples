# JavaScript の非同期ジェネレーターでログを順に読む

JavaScript の `for await` で読み出した件数を足すと、移動中と停止後のログを同じループで集計できます。

[session.mjs](session.mjs) では次のように実装しています。Node.js の子プロセスで C の待機を実行します。応答を待つ間もイベントループは動きます。`batches` は0件なら次の待機に進み、停止確認後は最後の読み出しを終えてから反復を終了します。

[examples/all_apis.mjs](examples/all_apis.mjs) は共通の [sim-session](../sim-session/README.md) 経由で C ABI の29関数を使います。軸1・チャンネル0専用の比較例です。呼び出し側が次を要求するまで `yield` で止まります。その間も軸と記録は進むため、ループ内で重い処理をするとバッファがあふれます。処理と終了の両方が失敗したときは、`AggregateError` に両方のエラーを入れて投げます。

## ビルドと確認

Linux x86-64、Node.js 24.22.3 で確認しました。[共有ライブラリ](../../README.md) を先にビルドし、このディレクトリから実行します。gcc と binutils も必要です。標準以外の配置では WMX3C_LIB_DIR にライブラリのあるディレクトリの絶対パスを指定します。

```sh
export WMX3_ROOT=/opt/wmx3
../sim-session/check.sh javascript
```

[契約テスト](contract.mjs) はエンジンを起動しません。応答を模擬し、最初に10件、停止後に4件を返します。最初の0件で終了すると、後半の4件が失われます。

## all_apis

通信停止中の専用 Simulation に限ります。出力バイト0と軸1を操作します。実機や共有環境で実行しないでください。強制終了時の停止と出力復元は保証できません。

```sh
../sim-session/run.sh javascript
```

Debian 13、WMX3 3.7.0.0 Simulation、一般ユーザーで 303 周期の連続ログと PASS を確認しました。件数は実行ごとに変わります。
