# Pharo Smalltalk から WMX3 を使う

Pharo 12（Linux x86-64）の Unified FFI で C ABI v1 の全29関数を呼びます。**Simulation 専用**です。[WMX3](src/WMX3) と [WMX3-Tests](src/WMX3-Tests) は Tonel 形式のパッケージです。

## 実行

[C API](../../README.md) をビルドし、Pharo 12 の VM と書き込み可能なイメージを用意します。このディレクトリで次のパスを環境に合わせて指定してください。

```sh
export PHARO=/path/to/pharo
export PHARO_IMAGE=/path/to/Pharo.image
export WMX3_ROOT=/opt/wmx3
export LD_LIBRARY_PATH="$PWD/../../build:$WMX3_ROOT/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
../../../wmx3-single-axis/run-unprivileged.sh ./run.sh "$WMX3_ROOT" status
```

[run.sh](run.sh) は非特権実行用ライブラリの後に libwmx3c.so.1 を読み込み、[load.st](load.st) でパッケージをロードします。各実行はイメージを保存せず終了します。[status](examples/status.st) は軸0の実位置を表示します。

次のコマンドは前のエンジンが終了してから順番に実行します。[SUnit](src/WMX3-Tests/WmxDeviceTest.class.st) も接続を行います。**[all_apis](examples/all_apis.st) は専用の停止中の Simulation でのみ実行してください。** 出力バイト0を一時変更し、軸1のサーボ、原点復帰、相対移動、ログの連続性、ジョグ、絶対移動、一時停止・再開を検査します。

```sh
../../../wmx3-single-axis/run-unprivileged.sh ./run.sh "$WMX3_ROOT" tests
../../../wmx3-single-axis/run-unprivileged.sh ./run.sh "$WMX3_ROOT" all_apis
```

## Playground での状態取得

VM から共有ライブラリと SDK を利用できる環境で、src の親ディレクトリを作業ディレクトリにして load.st の式を評価します。次の式を Inspect すると、接続を閉じた後も軸の状態を調べられます。

```smalltalk
WmxDevice open: '/opt/wmx3' during: [ :device |
    (device axis: 0) status ]
```

- [WmxDevice](src/WMX3/WmxDevice.class.st) は接続ごとに生成します。接続中はイメージを保存せず、同じ Pharo プロセスで操作してください。別プロセスやイメージ再起動後のハンドル利用を拒否します。
- [WmxAxis](src/WMX3/WmxAxis.class.st) は軸番号を保持します。移動は `axis moveRelative: 200 profile: speed`、速度設定は `WmxProfile velocity: 1000 acceleration: 10000 deceleration: 10000` と書けます。
- `axis waitFor: 20 milliSeconds` は時間切れで false を返します。運動は継続します。同期呼び出しの間は VM が待つため、長時間の操作にはヘッドレス実行を推奨します。SDK エラーは WmxError の code で取得できます。
- 接続、通信、サーボ、記録のブロックは ensure: で後始末します。運動の中断時には all_apis のように ifCurtailed: で停止と完了確認を行います。
- [WmxRecording](src/WMX3/WmxRecording.class.st) は100件分のバッファを再利用し、各サンプルをコピーして返します。記録中も drainDo: で読み、stop 後に残りを読み切ってからブロックを抜けます。
