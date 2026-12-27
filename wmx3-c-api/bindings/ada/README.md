# Ada 2022 / SPARK

[WMX](src/wmx.ads) は [C ABI v1](../../include/wmx3c.h) の全29関数を扱う Ada パッケージです。Linux x86-64、GNAT 14.2、WMX3 Simulation で確認しました。Open はフラグ 0 で接続するため Simulation 専用です。

## ビルドと動作確認

[C API](../../README.md) をビルドしてから、このディレクトリで実行します。GNAT の gnatmake が必要です。別のビルド先を使う場合は WMX3C_LIB_DIR に絶対パスを指定します。

```sh
export WMX3_ROOT=/opt/wmx3
export WMX3C_LIB_DIR="$(cd ../../build && pwd)"
export LD_LIBRARY_PATH="$WMX3C_LIB_DIR:$WMX3_ROOT/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
./build.sh
./obj/tests
../../../wmx3-single-axis/run-unprivileged.sh ./obj/show_status "$WMX3_ROOT"
```

[tests](examples/tests.adb) はエンジンを起動せずに ABI、境界値、全4096通りのビット更新、接続エラーを検査します。[show_status](examples/show_status.adb) は軸0の実位置を表示します。

**[all_apis](examples/all_apis.adb) は専用の停止中の Simulation で実行してください。** 前のエンジンが終了してから起動します。出力バイト0の変更・復元、軸1の原点復帰、相対移動、ログ読取、ジョグ、絶対移動、一時停止・再開を行います。

```sh
../../../wmx3-single-axis/run-unprivileged.sh ./obj/all_apis "$WMX3_ROOT"
```

## Ada からの利用

アプリケーションのソース検索先に src を追加し、-lwmx3c でリンクします。接続・通信開始後の呼び出し例を示します。

```ada
Set_Servo (D, Axis => 1, Enabled => True);
Home (D, Axis => 1);
case Wait (D, Axis => 1, Timeout => 5_000) is
   when Idle      => null;  -- Check Home_Done and Home_Error before moving.
   when Timed_Out => Stop (D, Axis => 1);
end case;
```

- Device はコピーできない限定型です。接続したタスクで操作・解放してください。スコープ終了時に Finalize が解放を試みます。終了エラーを受け取るには Close を明示します。運動、サーボ、通信は個別に停止してください。
- 時間はミリ秒単位です。Wait の時間切れは軸を停止しません。その他の SDK エラーは番号と説明を含む WMX_Error になります。
- Log_Read は呼び出し側の配列に書き込みます。先頭から Count 件のみ有効です。Overflow を確認し、Log_Stop 後は Count が 0 になるまで読み、Log_Close で解放します。

## SPARK の証明範囲

GNATprove 14 系で [WMX_Checks](src/wmx_checks.ads) を独立して検証できます。SDK は不要です。

```sh
mkdir -p obj
gnatprove -P checks.gpr --level=2 --report=all --checks-as-errors=on
```

- Classify_Wait は成功、時間切れ、その他のエラーを区別します。
- Ready が真なら通信中、停止状態、サーボ有効、原点復帰済みで、非常停止と異常の入力は偽です。
- Consecutive は符号付き64ビットの上限でオーバーフローせず、連続と判定した周期は増加します。
- Set_Bit は指定ビットだけを要求値にし、他のビットを保持します。

証明は渡された値に対する純粋な判定に限ります。[C 呼び出し](src/wmx_native.ads)、デバイスの寿命、ステータスの鮮度、実際の機械の安全性は証明対象外です。
