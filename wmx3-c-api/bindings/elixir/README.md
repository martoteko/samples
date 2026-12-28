# Elixir の Port とパターンマッチで待機を分ける

Elixir では Port の応答を照合し、時間切れならログを読み、エラーならその命令とコードを返します。

[session.exs](session.exs) では次のように実装しています。外部プロセスで C を呼び、所有者が1行ずつ応答を受け取ります。`with` の途中でエラータプルが届けば後続の移動を飛ばし、どの場合も最後に接続の終了を試みます。終了にも失敗したときは、元のエラーを返し、終了の失敗を標準エラー出力に書きます。

[examples/all_apis.exs](examples/all_apis.exs) は共通の [sim-session](../sim-session/README.md) 経由で C ABI の29関数を使います。軸1・チャンネル0専用の比較例です。BEAM の外に C の処理を分離できます。20 ms は軸の待機時間です。Port の応答が30秒途絶えた場合は切断として扱い、指令を再送しません。

## ビルドと確認

Linux x86-64、Elixir 1.18.3 / OTP 27 で確認しました。[共有ライブラリ](../../README.md) を先にビルドし、このディレクトリから実行します。gcc と binutils も必要です。標準以外の配置では WMX3C_LIB_DIR にライブラリのあるディレクトリの絶対パスを指定します。

```sh
export WMX3_ROOT=/opt/wmx3
../sim-session/check.sh elixir
```

[契約テスト](contract.exs) はエンジンを起動しません。待機中のエンジンエラーを表す −65552 を渡すと、`poll` という命令名が残ります。時間切れだけが再帰呼び出しに進みます。

## all_apis

通信停止中の専用 Simulation に限ります。出力バイト0と軸1を操作します。実機や共有環境で実行しないでください。強制終了時の停止と出力復元は保証できません。

```sh
../sim-session/run.sh elixir
```

Debian 13、WMX3 3.7.0.0 Simulation、一般ユーザーで 303 周期の連続ログと PASS を確認しました。件数は実行ごとに変わります。
