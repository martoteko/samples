# Haskell の Either と bracket_ で待機判定と後始末を分ける

Haskell は待機結果を純粋関数で判定し、途中で例外が起きたときの切断を `bracket_` に任せます。

[Session.hs](Session.hs) では次のように実装しています。`foreign import ccall safe` で C を呼びます。`decode` は接続なしで整数から `Either` を作り、`poll` が失敗を IO 例外に変えます。時間切れは正常な値なので接続が残ります。

[examples/all_apis.hs](examples/all_apis.hs) は共通の [sim-session](../sim-session/README.md) 経由で C ABI の29関数を使います。軸1・チャンネル0専用の比較例です。接続後の例外でも終了処理を試みます。終了処理も失敗すると、その例外が元の例外に置き換わり、最初の原因が見えなくなります。`safe` は他の Haskell スレッドの実行を許しますが、C の接続は1つです。並行して指令を送ることはできません。

## ビルドと確認

Linux x86-64、GHC 9.6.6 で確認しました。[共有ライブラリ](../../README.md) を先にビルドし、このディレクトリから実行します。gcc と binutils も必要です。標準以外の配置では WMX3C_LIB_DIR にライブラリのあるディレクトリの絶対パスを指定します。

```sh
export WMX3_ROOT=/opt/wmx3
../sim-session/check.sh haskell
```

[契約テスト](contract.hs) はエンジンを起動しません。0、1、−65552 に同じ関数を適用します。待機中のエンジンエラーだけが `Left` になることを確認できます。

## all_apis

通信停止中の専用 Simulation に限ります。出力バイト0と軸1を操作します。実機や共有環境で実行しないでください。強制終了時の停止と出力復元は保証できません。

```sh
../sim-session/run.sh haskell
```

Debian 13、WMX3 3.7.0.0 Simulation、一般ユーザーで 302 周期の連続ログと PASS を確認しました。件数は実行ごとに変わります。
