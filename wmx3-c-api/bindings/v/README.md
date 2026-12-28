# V の Result と defer で移動中のエラーに備える

V の `!Wait` は失敗を呼び出し元に伝えます。時間切れは列挙値として残り、ログの読み出しを続けられます。

[wmx/session.v](wmx/session.v) では次のように実装しています。C の関数を `C.sim_poll` として呼びます。`match` で 0 と1を列挙値に変え、失敗は `error_with_code` で整数を保持します。

[examples/all_apis.v](examples/all_apis.v) は共通の [sim-session](../sim-session/README.md) 経由で C ABI の29関数を使います。軸1・チャンネル0専用の比較例です。接続直後の `defer` で、途中の `!` がエラーを返しても切断を試みます。終了処理自体が失敗するとこの例は `panic` で終了し、元のエラーが見えにくくなります。

## ビルドと確認

Linux x86-64、V 0.5.3 (c5e0272) で確認しました。[共有ライブラリ](../../README.md) を先にビルドし、このディレクトリから実行します。gcc と binutils も必要です。標準以外の配置では WMX3C_LIB_DIR にライブラリのあるディレクトリの絶対パスを指定します。

```sh
export WMX3_ROOT=/opt/wmx3
../sim-session/check.sh v
```

[契約テスト](contract.v) はエンジンを起動しません。待機中のエンジンエラー −65552 を入力し、`or` 節の `err.code()` から同じ値を取得します。時間切れならこの節には入りません。

## all_apis

通信停止中の専用 Simulation に限ります。出力バイト0と軸1を操作します。実機や共有環境で実行しないでください。強制終了時の停止と出力復元は保証できません。

```sh
../sim-session/run.sh v
```

Debian 13、WMX3 3.7.0.0 Simulation、一般ユーザーで 302 周期の連続ログと PASS を確認しました。件数は実行ごとに変わります。
