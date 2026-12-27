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
- デバイスごとに専用の goroutine を OS スレッドに固定します。各呼び出しは直列に実行されるため、長い `Wait` の間は別の goroutine からの `Stop` も待機します。並行して停止要求を送る場合は `WaitContext` を使います。
- タイムアウトはミリ秒単位です。`errors.Is(err, w.WaitTimeout)` で待機のタイムアウトを判定できます。動作は継続します。ネイティブエラー番号は `var code w.Error` と `errors.As(err, &code)` で取得できます。
- 開いたデバイスは動作と通信を停止してから必ず `Close` してください。終了後の呼び出しは `w.ErrClosed` を返します。

## context による待機

```go
ctx, cancel := context.WithTimeout(context.Background(), 5*time.Second)
defer cancel()
if err := d.WaitContext(ctx, 1); err != nil {
    return err
}
```

[WaitContext](wait.go) は SDK に指定する待機時間を最大 20 ms に分割し、その間に別の goroutine の要求を受け付けます。処理中の C 呼び出しは完了まで待つため、20 ms は応答時間の保証ではありません。期限のない context では Idle になるまで待機を続けます。

- `errors.Is(err, context.Canceled)` と `errors.Is(err, context.DeadlineExceeded)` で待機の終了理由を区別できます。SDK の短い待機タイムアウトは内部で再試行し、ほかの SDK エラーは呼び出し元に返します。
- **キャンセルしても軸は止まりません。** 停止が必要な場合は `d.Stop(axis)` を呼び、キャンセル済みの context を使わず停止を確認します。既存の `Wait(axis, timeoutMS)` の動作は変わりません。

## 記録とログの読み出し

[Recording](recording.go) は記録を開始した軸に対応します。以下は通信とサーボが有効な専用 Simulation 用の例です。呼び出し元で異常時の軸停止とサーボ OFF を行ってください。

```go
func recordMove(ctx context.Context, d *w.Device, p w.Profile) (err error) {
    log, err := d.Record(0, 1)
    if err != nil {
        return err
    }
    defer func() { err = errors.Join(err, log.Close()) }()
    if err = d.MoveRelative(1, 200, p); err != nil {
        return err
    }
    return log.WaitAndDrain(ctx, make([]w.LogSample, 100), func(batch []w.LogSample) error {
        fmt.Println(batch[0].Cycle, len(batch))
        return nil
    })
}
```

- `WaitAndDrain` は待機の合間にログを読み、Idle になったら記録を止めて空になるまで読み出します。オーバーフローは `w.ErrLogOverflow` です。キャンセルやコールバックのエラーで中断した場合も `defer` で解放してください。未読のデータは破棄されます。
- コールバックは呼び出し側の goroutine 上で同期実行されます。処理中のコールバックはキャンセルで中断されません。バッファを再利用するため、データを残す場合は `append([]w.LogSample(nil), batch...)` でコピーします。
- 手動で読む場合は `log.Read`、`log.Stop`、`log.Close` を使用します。`log.Stop` が止めるのはログ記録です。記録中は `Device.Log*` と混在させず、読み取り担当を 1 つにしてください。古い記録の `Close` は新しい記録を解放しません。

## 全 API の結合テスト

[all_apis](examples/all_apis/main.go) は軸 1 と出力バイト 0、ログチャンネル 0 を使用します。通信停止中の専用 Simulation でのみ実行してください。

```sh
../../../wmx3-single-axis/run-unprivileged.sh ./bin/all_apis "$WMX3_ROOT"
```

入出力、原点復帰、相対移動中のログの連続性、ジョグと停止、絶対移動の一時停止と再開、元の位置への復帰を検査します。出力を復元し、終了処理まで成功すると `PASS` を表示します。

## キャンセルと並行操作の結合テスト

[simulation_test.go](simulation_test.go) は軸 1 をジョグし、記録チャンネル 0 を使用します。通信停止中の専用 Simulation でのみ実行してください。通常の `go test -race ./...` ではスキップされます。

```sh
mkdir -p bin
go test -race -c -o bin/simulation
../../../wmx3-single-axis/run-unprivileged.sh ./tests/simulation.sh "$WMX3_ROOT"
```
