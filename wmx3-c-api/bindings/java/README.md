# Java で WMX3 Simulation を操作する

JDK 25 の標準 Foreign Function & Memory API で共通 C ABI v1 を呼ぶ非公式サンプルです。
ライブラリ本体は [src/wmx3](src/wmx3) で、JNA や JNI 用の追加ライブラリは不要です。

## ビルドと単体テスト

このディレクトリから実行します。単体テストは SDK を使わずに待機結果、時間と速度設定の境界値、ヘッダーの29関数とバインディングの対応を確認します。

```sh
javac -d out src/wmx3/*.java examples/*.java test/*.java
java -cp out wmx3.Tests
```

## Linux で実行

[共通の手順](../../README.md)で C API をビルドし、WMX3_ROOT を SDK のディレクトリに設定します。
通信停止中の専用 Simulation と既定の原点復帰設定を使用してください。両方の例が軸1を原点復帰して動かし、ログチャンネル0を使います。
開始前にサーボを OFF にしてください。AllApis は軸0の状態も読み、出力バイト0を一時変更して復元します。

```sh
export LD_LIBRARY_PATH="$PWD/../../build:$WMX3_ROOT/lib:${LD_LIBRARY_PATH:-}"
./run.sh "$WMX3_ROOT"
./run.sh "$WMX3_ROOT" ScopeExit
```

一般ユーザー用の [Simulation 環境](../../../wmx3-single-axis/README.md) では上の実行2行を置き換えます。

```sh
../../../wmx3-single-axis/run-unprivileged.sh ./run.sh "$WMX3_ROOT"
../../../wmx3-single-axis/run-unprivileged.sh ./run.sh "$WMX3_ROOT" ScopeExit
```

run.sh は `java --enable-native-access=ALL-UNNAMED -cp out AllApis "$WMX3_ROOT"` 相当です。
ネイティブ呼び出しを許可するので、信頼できるクラスとライブラリのみを検索パスに置きます。

## スコープと待機

```java
try (var device = Device.openSimulation(sdkDirectory);
     var axis = device.servoOn(1)) {
    axis.moveRelative(200, new Device.Profile(1000, 10000, 10000));
    axis.awaitIdle(Duration.ofSeconds(10));
}
```

- [AllApis](examples/AllApis.java) は29関数を呼びます。待機を分割するときは
  `await(Duration)` の Idle と TimedOut を switch で処理します。時間は整数ミリ秒で 1〜4294967294。
  Idle は位置決め整定の保証ではありません。C の失敗は Device.Failure の code() で確認できます。
- 記録中の空読みは一時的です。stop() 後も空になるまで read() し、残りを回収します。
  close() は未読分を破棄します。Sample は値をコピーした record なので、終了後にも Stream で集計できます。
- [ScopeExit](examples/ScopeExit.java) は移動中に例外を投げ、ログを閉じ、停止・待機、サーボ OFF を試みます。
  例外と同時に終了処理が失敗した場合は getSuppressed() も調べます。
- デバイスを開いたスレッドだけで使います。通信の開始と停止はエンジン全体に作用します。
  同時に管理するサーボは1軸、記録は1件です。JVM の強制終了やプロセス障害での停止は保証しません。
