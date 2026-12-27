# WMX3 Python バインディング

Python 3.10 以上の標準ライブラリ `ctypes` から [C ABI v1](../../include/wmx3c.h) の全 29 関数を呼び出せます。先に [共有ライブラリをビルド](../../README.md#ビルド) してください。wheel に SDK と共有ライブラリは含まれません。

## Linux での実行

このディレクトリで、仮想環境を有効にして実行します。

```sh
export WMX3_ROOT=/opt/wmx3
export WMX3C_LIB_DIR="$(cd ../../build && pwd)"
export LD_LIBRARY_PATH="$WMX3_ROOT/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
python -m pip install .
python -m unittest discover -s tests -v
python examples/status.py "$WMX3_ROOT"
```

ソースから直接試す場合はインストールを省き、`export PYTHONPATH="$PWD"` を設定します。Windows x64 では `$env:WMX3C_LIB_DIR = (Resolve-Path ..\..\build\Release).Path` を指定し、依存 DLL も同じ場所に用意してください。

## 状態取得

```python
import os
from wmx3c import Device

with Device(os.environ["WMX3_ROOT"]) as dev:
    status, axes = dev.get_status([1, 0])
    for axis in axes:
        print(axis.command_position, axis.actual_position)
```

- 既定は Simulation です。実機への接続には `allow_hardware=True` が必要です。
- 開いたスレッドで操作し、`with` または明示的な `close()` で終了します。GC による解放は行いません。
- C API のエラー番号は `wmx3c.WmxError.code` で取得できます。`wait()` が `wmx3c.WAIT_TIMEOUT` になっても動作は続きます。停止が必要な場合は `stop(axis)` を呼び出してください。
- `log_read()` は取得したサンプル列を `.samples`、オーバーフローの有無を `.overflow` に格納して返します。

## スコープ付きのログ記録

通信中の専用 Simulation で軸 1 を短時間記録する例です。

```python
from time import sleep

with dev.recording(channel=0, axis=1) as log:
    sleep(0.02)
    log.stop()
    for batch in log.batches(capacity=100):
        for sample in batch:
            print(sample.cycle, sample.actual_position)
```

- `with` に入ると記録を開始し、途中の `return` や例外でも終了時にログを解放します。`log.stop()` は記録だけを停止し、残ったデータを読める状態にします。解放時に未読分は破棄されます。
- `batches()` は空読みまでのバッチを順に返します。記録中は再び呼び出せます。オーバーフローが報告されると `LogOverflowError` を送出します。フラグを自分で確認するには `log.read()` を使います。容量の上限は 100 件です。
- `dev.wait_for_idle(axis, timeout_ms=20)` は Idle のときに `True`、待機タイムアウトのときに `False` を返します。ほかの SDK エラーは `WmxError` です。タイムアウトもログの解放も軸を停止しません。
- 古い記録オブジェクトは新しいログを読み出したり解放したりできません。同じ記録では `Device.log_*` と併用せず、開いたスレッドで操作します。
- 処理中の例外に続いて終了処理も失敗した場合は、最後の例外の `__context__` をたどると先の失敗を確認できます。[異常系テスト](tests/test_recording.py) は処理本体、ログ解放、デバイス解放の 3 段階を検証します。

## 全 API の結合テスト

[all_apis.py](examples/all_apis.py) は軸の移動や出力の書き換えを行うため、専用の Simulation で実行してください。Linux の非特権実行例です。

```sh
../../../wmx3-single-axis/run-unprivileged.sh ./examples/all_apis.py "$WMX3_ROOT"
```

原点復帰、相対移動中のログの連続性、ジョグ、停止、一時停止と再開、出力の復元などを確認し、成功時に `PASS` を表示します。

同じ専用 Simulation で、例外発生後のチャンネル再利用と古いイテレータの無効化も検査できます。

```sh
../../../wmx3-single-axis/run-unprivileged.sh ./tests/simulation.py "$WMX3_ROOT"
```
