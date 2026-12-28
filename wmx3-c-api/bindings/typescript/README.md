# TypeScript の判別可能なユニオンで待機結果を絞り込む

TypeScript の `kind` で分岐すると、時間切れのときだけ待機幅 `ms` を参照できます。

[session.mts](session.mts) では次のように実装しています。JavaScript 版の子プロセス通信を再利用します。0 と1を別の型に変換し、未知の数値は例外にします。`ms` は設定した待機幅で、実測時間とは異なります。

[examples/all_apis.mts](examples/all_apis.mts) は共通の [sim-session](../sim-session/README.md) 経由で C ABI の29関数を使います。軸1・チャンネル0専用の比較例です。分岐を追加し忘れると `satisfies never` が型検査で失敗します。Node.js は型を除去して実行するため、別途 `tsc` を実行する必要があります。

## ビルドと確認

Linux x86-64、TypeScript 5.9.3 / Node.js 24.22.3 で確認しました。[共有ライブラリ](../../README.md) を先にビルドし、このディレクトリから実行します。gcc と binutils も必要です。標準以外の配置では WMX3C_LIB_DIR にライブラリのあるディレクトリの絶対パスを指定します。

```sh
export WMX3_ROOT=/opt/wmx3
../sim-session/check.sh typescript
```

[契約テスト](contract.mts) はエンジンを起動しません。Idle にも `ms` を追加すると `@ts-expect-error` に対応する型エラーが消え、テストが失敗します。さらに99を渡して実行時の拒否も確認します。

## all_apis

通信停止中の専用 Simulation に限ります。出力バイト0と軸1を操作します。実機や共有環境で実行しないでください。強制終了時の停止と出力復元は保証できません。

```sh
../sim-session/run.sh typescript
```

Debian 13、WMX3 3.7.0.0 Simulation、一般ユーザーで 302 周期の連続ログと PASS を確認しました。件数は実行ごとに変わります。
