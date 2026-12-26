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

## 全 API の結合テスト

[all_apis.py](examples/all_apis.py) は軸の移動や出力の書き換えを行うため、専用の Simulation で実行してください。Linux の非特権実行例です。

```sh
../../../wmx3-single-axis/run-unprivileged.sh ./examples/all_apis.py "$WMX3_ROOT"
```

原点復帰、相対移動中のログの連続性、ジョグ、停止、一時停止と再開、出力の復元などを確認し、成功時に `PASS` を表示します。
