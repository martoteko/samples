# LabVIEW から呼び出す軸1の Simulation 用アダプター

[wmx3c.h](../include/wmx3c.h) を使う非公式サンプルです。64 bit Linux で C++ の検証プログラムから確認しました。LabVIEW 本体でのインポート・実行、Windows ビルドは未検証です。VI ファイルは含みません。

## ビルド

wmx3-c-api ディレクトリから実行します。CMake 3.21 以上と WMX3 SDK が必要です。Windows は x64 MSVC で WMX3_ROOT を SDK の場所に変更します。

```sh
cmake -S . -B build -DWMX3_ROOT=/opt/wmx3 -DWMX3C_LABVIEW=ON
cmake --build build --config Release
ctest --test-dir build -C Release -R lv_contract --output-on-failure
```

契約テストでは軸を動かしません。次の実行は通信停止中の専用 Simulation に限ります。軸1のサーボ ON、原点復帰、+200、負方向への移動と途中停止、サーボ OFF を行います。実機・他の利用者と共有中の環境では実行禁止です。Linux の一般ユーザー用ランナーは [収録専用](../../wmx3-single-axis/README.md) です。

```sh
../wmx3-single-axis/run-unprivileged.sh ./build/labview/lv_check /opt/wmx3 --simulation-axis-1 > run.txt
python labview/trace.py run.txt trace
```

変換には rerun-sdk==0.47.0 が必要です。trace は新規の出力先を指定します。出力は +200 区間に限定した poll.csv と poll.rrd です。時刻は移動要求直前からのホスト経過時間で、20 ms の sleep と関数呼び出し等を含みます。WMX3 の周期ログとは異なります。

## LabVIEW での設定案

1. 64 bit 開発環境で [Import Shared Library Wizard](https://www.ni.com/docs/en-US/bundle/labview/page/using-the-import-shared-library-wizard.html) に [wmx3lv.h](wmx3lv.h) と build/labview/libwmx3lv.so（Windows は build/Release/wmx3lv.dll）を指定します。依存する wmx3c と SDK の共有ライブラリも検索可能にします。全ノードで同じライブラリを選びます。
2. 生成された VI の Call Library Function Node を開いて次の表と照合します。自動認識できない場合も同じノードを手動設定できます。呼出規約は C、実行は Run in any thread。戻り値は符号付き I32 で、0 のときだけ出力が有効です。入力の数値は Value、出力の数値は Pointer to Value で初期値 0 の端子を接続します。構造体やマシンアドレスを渡す必要はありません。

|関数|入力（宣言順）|出力（戻り値を除く）|
|---|---|---|
|lv_connect|sdk_dir: String / C String Pointer、UTF-8、絶対パス|session: I32|
|lv_servo|session: I32、on: I32（0 または 1）|なし|
|lv_home|session: I32|なし|
|lv_move|session: I32、distance: DBL、speed: DBL|なし|
|lv_sample|session: I32|state: I32、position: DBL、velocity: DBL|
|lv_stop|session: I32|なし|
|lv_close|session: I32|なし|

3. フロントパネルに SDK パス、接続、サーボ ON/OFF、原点復帰、移動、停止、終了、移動量（初期値 200）、速度（1000）、状態、実位置、実速度、エラー表示を置きます。実位置と実速度は別々の Waveform Chart に配線します。横軸を実時間にする場合は、経過時間と値を配列にして XY Graph を使います。
4. UI 用 While Loop の Event Structure で Value Change を受け、操作とその時点の数値をクラスタにまとめて Queue に入れます。別の While Loop だけが各 VI を呼びます。Dequeue Element はタイムアウト 20 ms、キューが空なら表示更新を行います。操作後も接続中は lv_sample を呼びます。移動の連打を無効にし、停止・終了時には未実行の移動を破棄します。セッション番号と接続中フラグをシフトレジスタで保持します。専用スレッドは接続から切断まで同じ SDK ハンドルを所有します。1プロセスに1接続のみです。

|状態|可能な操作と次の状態|
|---|---|
|0 Off|lv_servo(1) で 1|
|1 On|lv_home で 2、または lv_servo(0) で 0|
|2 Homing|Idle、原点復帰済み、原点エラーなしを確認すると 3|
|3 Ready|lv_move で 4、または lv_servo(0) で 0|
|4 Moving|Idle かつ指令位置が目標の ±0.000001 以内で 3|
|5 Stopping|lv_stop 後に Idle を観測すると 1。次の移動前に再度原点復帰|

移動は 0 < |移動量| ≤ 200、絶対指令目標は ±200 以内、0 < 速度 ≤ 1000、加減速度は各10000固定です。Ready はサンプル内の指令許可状態です。整定や安全停止の証明にはなりません。各動作が10秒を超えた場合は停止と終了へ遷移します。

5. **終了処理**。ノード自身の error out と関数戻り値を両方調べます。非ゼロなら命令名と値をエラークラスタに記録し、新規動作を止めます。-101 は引数、-102 は状態またはセッション、-103 は使用中、-104 は内部エラーです。他は C API の値です。接続済みなら正常時もエラー時も lv_close を一度呼びます。先行エラーでスキップされないよう、元のエラーを別に保持して正常な error in で終了ノードを実行し、終了エラーも表示します。lv_close は必要に応じて停止、待機、サーボ OFF、通信停止、切断、スレッド終了を試みます。接続番号は終了エラー時も破棄します。

**接続中に Abort Execution やライブラリのアンロードをしないでください。** ウィンドウを閉じる操作も終了イベントに接続し、lv_close が返ってから VI を終了してください。強制終了時の後始末や非常停止は保証できません。
