# MATLAB 用の位置決め比較例

MATLAB 本体は未検証です。Debian 13 x86-64、GNU Octave 9.4.0 と WMX3 3.7.0.0 Simulation で確認しました。MATLAB は readmatrix のある R2019a 以降を想定します。Octave では CSV 読み込みに dlmread を使います。

## オフライン解析

[公開 CSV](https://github.com/martoteko/blog/tree/main/public/samples/wmx3-motion-profile) から baseline.csv、speed.csv、acceleration.csv を同じフォルダーに保存します。この matlab ディレクトリを作業フォルダーにし、次の data を保存先に置き換えます。SDK や接続は不要です。

```matlab
r = compare_profiles('data');
disp(r.speed.peakError)
test_profiles('data');
```

図が不要なら第2引数を false にします。周期番号が連続した1 msの正方向1移動、指令目標1000の CSV が対象です。指令速度が最初に正になった周期を0 msとし、最初の Idle までの指令速度の最大値と、指令位置からフィードバック位置を引いた値の絶対値の最大を求めます。Band はフィードバックが 1000 ± 1 に最後に入って記録末尾まで外れなかった時刻です。再入後の観測が20 ms未満なら NaN にします。実機の整定や位置決め完了信号は判定しません。

## Linux での再収録（任意）

**専用の通信停止中の Simulation に限ります。** 軸0のサーボを有効にし、距離1000の移動を3回行います。実機や共有中の環境では実行しないでください。[親ディレクトリの手順](../README.md) に従い、Linux のシェルでこのフォルダーからビルドします。

```sh
../build.sh /opt/wmx3
```

次は収録を開始します。SDK の場所を合わせてください。

```matlab
setenv('WMX3_ROOT', '/opt/wmx3');
r = record_profiles('SIMULATION_AXIS_0');
```

system から [record.sh](record.sh) と既存の非 root 用ランナーを通じて C++ 実行ファイルを起動します。MATLAB 内に SDK をロードしません。速度と加減速度は順に 4000/40000、8000/40000、4000/80000 です。capture が既にあると上書き防止のため開始しません。再試行時は失敗時の部分ファイルも含めフォルダーを別名で保管してください。収録失敗時は解析に進みません。
