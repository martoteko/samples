# Simulink の位置列を CyclicBuffer で再生する

Simulink で軌道を先に計算し、CSV を介して WMX3 に渡す例です。生成スクリプトを含みます。MATLAB / Simulink 本体と Windows は未検証です。Debian 13 x86-64、GNU Octave 9.4.0 で同じ多項式の参照列を作り、WMX3 3.7.0.0 Simulation で再生しました。オンラインの閉ループ制御やリアルタイム通信は行いません。

## 1. どちらか一方で points.csv を作る

作業ディレクトリは wmx3-motion-catalog です。新しい出力先を使ってください。

### MATLAB + Simulink でモデルを生成

```matlab
addpath('simulink');
build_trajectory('run');
open_system('wmx_position_500ms.slx');
```

[build_trajectory.m](build_trajectory.m) は Digital Clock（0.001秒）→ Gain（1/0.5）→ Fcn → To Workspace を結び、固定ステップ離散ソルバーで0〜0.5秒を計算します。Fcn の式は 200*u^3*(10-15*u+6*u^2) です。開始・終了時の連続曲線の速度と加速度は0です。モデルを .slx として保存し、pos の時刻と位置を [write_points.m](write_points.m) に渡します。Timeseries の間引きは1です。既存モデルや CSV を上書きしないよう、再生成時は別の作業ディレクトリを使ってください。

### 参照列を GNU Octave で生成

```sh
octave-cli -qf --eval "addpath('simulink'); reference_points('run');"
```

[reference_points.m](reference_points.m) は多項式を展開した式で計算し、モデルと共通の CSV 出力関数を使います。Simulink の実行結果ではありません。

## 2. Linux での再生

**通信停止中の専用 Simulation 限定**。実機や共有環境で実行しないでください。[共通ハーネス](../README.md) は軸0〜2をサーボ ON して0へ戻し、アラーム、イベント、出力バイト0なども操作します。位置列を送るのは軸0のみです。SDK と開発環境を準備し、親ディレクトリにある収録用の非 root ランナーを使います。

```sh
sdk=/opt/wmx3
./build.sh "$sdk"
python3 simulink/test_input.py ./build/motion run/points.csv
../wmx3-single-axis/run-unprivileged.sh ./build/motion "$sdk" run simulink
python3 simulink/verify.py run
```

run/points.csv の見出しは ms,position で、整数の0〜500 msを欠落なく並べます。初期位置0、終点200、単調非減少で、1ステップは0.8以下、ステップの変化は0.006以下（前後は停止と仮定）です。教材用の制約であり機械の安全限界ではありません。ファイルは接続前に検査し、エンジン周期が1 msでなければ点列を実行しません。実行前に run/simulink.csv がある場合も拒否します。

始点を除く500区間の差分を RelativePos にして、容量2000のバッファにまとめて登録します。intervalCycles は1です。残数0かつ指令位置200を確認し、観測後の共通終了処理で Abort と CloseCyclicBuffer を呼びます。残数0でも次の指令を待つ場合があります。Linux SDK 3.7.0.0 にはバッファを閉じる際のエンジン異常がまれにあり、終了コード3のときはエンジンの状態を確認してください。

## 3. 周期ごとの照合

[verify.py](verify.py) は最初の非ゼロ指令の直前を0 msとして、全501点の位置と周期の連続性、終点の次の周期の指令速度0を確認します。照合許容差は1e-7です。微小な差には CSV の丸めも含まれます。比較対象は指令位置です。フィードバックとの差は別に計算します。

```sh
# Rerun 変換を行う場合のみ rerun-sdk==0.47.0 が必要
python3 simulink/verify.py run --rrd run/comparison.rrd
```

参照列の1回の収録では周期235〜735、指令位置との差の絶対値は最大4.91e-10、指令位置とフィードバック位置との差は最大約1.25でした。周期番号は実行ごとに変わります。
