# wmx3c Rust バインディング

Rust 1.85 以降で使える、外部クレート依存のないライブラリです。[共通ライブラリ](../../README.md#ビルド) をビルド後、このディレクトリから実行します。

## Linux x86-64

```bash
export WMX3_ROOT=/opt/wmx3
export WMX3C_LIB_DIR="$(cd ../../build && pwd)"
export LD_LIBRARY_PATH="$WMX3C_LIB_DIR:$WMX3_ROOT/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
cargo test
cargo run --example status -- "$WMX3_ROOT"
```

## Windows x64（MSVC）

```powershell
$env:WMX3_ROOT = 'C:\Program Files\SoftServo\WMX3'
$env:WMX3C_LIB_DIR = (Resolve-Path ..\..\build\Release).Path
$env:Path = "$env:WMX3C_LIB_DIR;$env:WMX3_ROOT\Lib;$env:Path"
cargo test
cargo run --example status -- $env:WMX3_ROOT
```

`WMX3C_LIB_DIR` はリンク時の検索先です。省略すると標準の CMake ビルド先を参照します。実行時には上記の検索パスから共有ライブラリと SDK の依存ライブラリをロードします。

## 自分のプロジェクトから使う

Cargo.toml の依存パスをプロジェクトに合わせて指定します。

```toml
[dependencies]
wmx3c = { path = "../samples/wmx3-c-api/bindings/rust" }
```

```rust
use wmx3c::{AxisStatus, Device};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut device = Device::open(&std::env::var("WMX3_ROOT")?, 5000)?;
    let mut axes = [AxisStatus::default(); 2];
    let status = device.snapshot(&[0, 1], &mut axes)?;
    println!("cycle={} axis0={}", status.cycle, axes[0].actual_position);
    device.close()?;
    Ok(())
}
```

- `Device::open` は Simulation 専用です。`open_with` の `OpenOptions` で実機許可とエンジン常駐を指定できます。通信・サーボ・移動の開始と停止は明示的に行います。
- `Device` は開いたスレッドで使います。`close(self)` は終了エラーを返し、途中で関数を抜けた場合は `Drop` がハンドルを閉じます。
- タイムアウトはミリ秒です。`Err(Error::Native(WAIT_TIMEOUT))` を受けても軸は自動停止しません。状態構造体のフラグは C ABI と同じ 0/1、ビット I/O とサーボ設定の引数は Rust の bool です。
- `log_read` は渡したバッファの有効範囲を借用した `LogBatch` を返します。`overflow` を確認し、`log_stop` 後は空になるまで読み、`log_close` で解放します。短い待機と読み出しを組み合わせる例は [結合テスト](tests/simulation.rs) にあります。

## 結合テスト

通信停止中の専用 Simulation で `cargo test --test simulation -- --ignored --nocapture` を実行します。仮想軸 1 を動かし、出力バイト 0 とログチャンネル 0 を使用します。通常の `cargo test` はエンジンを起動せずに実行できます。

## 全 API のビルドと動作確認

[all_apis.rs](examples/all_apis.rs) は [C 版](../../examples/all_apis.c) と同じ順序で ABI v1 の全 29 関数を Rust の公開 API から使います。上記の環境変数を設定して実行します。

```console
cargo build --release --example all_apis
cargo test
```

ビルドで型とリンクを検査し、通常のテストで公開ヘッダーの関数名とサンプル中の呼び出しを文字列で照合します。エラー文字列の取得は `Error::Native` の表示時に行います。

動作確認には通信停止中の専用 Simulation と既定の原点復帰設定を使います。仮想軸 1 の原点復帰で座標と原点復帰状態が変わります。軸 0 と 1、出力バイト 0、ログチャンネル 0 を使用します。

```bash
cargo run --release --example all_apis -- "$WMX3_ROOT"
```

```powershell
cargo run --release --example all_apis -- $env:WMX3_ROOT
```

Linux の非 root 環境ではビルド後に `../../../wmx3-single-axis/run-unprivileged.sh ./target/release/examples/all_apis "$WMX3_ROOT"` で実行できます。

出力 0x44、原点復帰、相対移動 +200 とログの連続性、負方向ジョグ、減速停止、絶対移動中の一時停止と再開、復帰位置を確認します。ログ件数は実行ごとに変わります。後処理まで成功すると `PASS` を表示して終了コード 0 を返します。
