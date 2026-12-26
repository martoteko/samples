# WMX3 Go バインディング

Go 1.20 以上と C コンパイラを使い、cgo から [C ABI v1](../../include/wmx3c.h) の全 29 関数を利用できます。先に [共有ライブラリをビルド](../../README.md#ビルド)してください。ヘッダーとライブラリを相対パスで参照するため、リポジトリ全体をチェックアウトして使用します。

## Linux x64

このディレクトリで実行します。

```sh
export CGO_ENABLED=1
export WMX3_ROOT=/opt/wmx3
export WMX3C_LIB_DIR="$(cd ../../build && pwd)"
export LD_LIBRARY_PATH="$WMX3C_LIB_DIR:$WMX3_ROOT/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
go test ./...
go build -o bin/ ./examples/...
../../../wmx3-single-axis/run-unprivileged.sh ./bin/status "$WMX3_ROOT"
```

ライブラリを既定の `../../build` 以外に置く場合は、ビルドとテストの前に `WMX3C_LIB_DIR` を変更し、`export CGO_LDFLAGS="-L$WMX3C_LIB_DIR"` も設定します。Git の worktree で Go が VCS 情報を取得できない場合は `go build -buildvcs=false` を使えます。

## 状態取得

[status](examples/status/main.go) の抜粋です。パッケージを `w "github.com/martoteko/samples/wmx3-c-api/bindings/go"` としてインポートします。

```go
func position(dir string) (pos float64, err error) {
    d, err := w.Open(dir, w.Options{})
    if err != nil {
        return 0, err
    }
    defer func() { err = errors.Join(err, d.Close()) }()
    s, err := d.GetAxisStatus(0)
    return s.ActualPosition, err
}
```

- 既定は Simulation 専用です。実機への接続には `AllowHardware: true` が必要です。
- デバイスごとに専用の goroutine を OS スレッドに固定します。各呼び出しは直列に実行されるため、長い `Wait` の間は別の goroutine からの `Stop` も待機します。短い待機を繰り返す例は下記を参照してください。
- タイムアウトはミリ秒単位です。`errors.Is(err, w.WaitTimeout)` で待機のタイムアウトを判定できます。動作は継続します。ネイティブエラー番号は `var code w.Error` と `errors.As(err, &code)` で取得できます。
- 開いたデバイスは動作と通信を停止してから必ず `Close` してください。終了後の呼び出しは `w.ErrClosed` を返します。

## 全 API の結合テスト

[all_apis](examples/all_apis/main.go) は軸 1 と出力バイト 0、ログチャンネル 0 を使用します。通信停止中の専用 Simulation でのみ実行してください。

```sh
../../../wmx3-single-axis/run-unprivileged.sh ./bin/all_apis "$WMX3_ROOT"
```

入出力、原点復帰、相対移動中のログの連続性、ジョグと停止、絶対移動の一時停止と再開、元の位置への復帰を検査します。出力を復元し、終了処理まで成功すると `PASS` を表示します。
