# Common Lisp から WMX3 を使う

SBCL と CFFI を使う ASDF システム `wmx3c` です。[ffi.lisp](ffi.lisp) が ABI v1 の全 29 関数を宣言し、[api.lisp](api.lisp) が公開 API を実装します。Linux x86-64、SBCL 2.5.2、CFFI 0.24.1 で検証しました。

## 状態取得

Debian では `sbcl` と `cl-cffi` をインストールし、[C API](../../README.md) をビルドします。このディレクトリから実行します。

```sh
export WMX3_ROOT=/opt/wmx3
export LD_LIBRARY_PATH="$PWD/../../build:$WMX3_ROOT/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export CL_SOURCE_REGISTRY="$PWD//:${CL_SOURCE_REGISTRY:-}"
sbcl --script examples/tests.lisp
sbcl --script examples/status.lisp "$WMX3_ROOT"
```

引数なしのテストはエンジンを起動せず、構造体サイズとエラー処理を検査します。REPL でも同じ環境変数で次の式を順に評価できます。

```lisp
(require :asdf)
(asdf:load-system :wmx3c)
(wmx3c:with-device (d (uiop:getenv "WMX3_ROOT"))
  (multiple-value-bind (engine axes) (wmx3c:status d 0 1)
    (values (getf engine :engine-state)
            (mapcar (lambda (s) (getf s :actual-position)) axes))))
```

- 接続は既定で Simulation 専用です。実機許可は `:allow-hardware t`、終了時のエンジン維持は `:keep-engine t` で明示します。タイムアウトは `:timeout` でミリ秒指定します。既定は 5000 です。
- `with-device` と `with-recording` は `unwind-protect` で非局所脱出時にも解放します。操作と解放は接続したスレッドで行い、運動・サーボ・通信は明示的に停止してください。
- 状態はプロパティリストです。フラグは C と同じ 0 / 1 なので `zerop` や `plusp` で判定します。ビット I/O とサーボ指定は Lisp の t / nil です。
- `wmx-error` の番号は `error-code` で取得できます。`wait-for-idle` の時間切れはサブクラス `wait-timeout` を `handler-case` で扱えます。
- `read-log` はサンプルのリストとオーバーフローの有無を多値で返します。1 回の容量は 1～65536 件、既定は 100 件です。記録中も繰り返し読み、`stop-log` 後は空になるまで読み出します。

## Simulation での検証

**専用の停止中の Simulation 環境でのみ実行してください。** [追加テスト](examples/tests.lisp) は通信とログを使って別スレッドからの操作拒否と非局所脱出時の解放を確認します。[all_apis](examples/all_apis.lisp) は出力バイト 0 を一時変更し、軸 1 の原点復帰、相対移動、ジョグ、絶対移動、一時停止・再開、ログの連続性を検査します。各コマンドは前のエンジンが終了してから実行します。

```sh
../../../wmx3-single-axis/run-unprivileged.sh ./run.sh "$WMX3_ROOT" status
../../../wmx3-single-axis/run-unprivileged.sh ./run.sh "$WMX3_ROOT" tests
../../../wmx3-single-axis/run-unprivileged.sh ./run.sh "$WMX3_ROOT" all_apis
```
