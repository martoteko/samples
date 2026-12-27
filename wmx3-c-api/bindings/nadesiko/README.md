# なでしこ3（Node.js 版）

[プラグイン](node/plugin_wmx3c.mjs) が Koffi 経由で WMX3 C ABI v1 の全29関数を呼びます。Linux x86-64、Node.js 24、cnako3 3.8.13、Koffi 3.5.1 で検証しました。**接続は Simulation 専用**です。

## 準備と実行

Node.js 22 以上と npm を用意し、[C API](../../README.md) をビルドします。このディレクトリで実行してください。

```sh
export WMX3_ROOT=/opt/wmx3
export LD_LIBRARY_PATH="$PWD/../../build:$WMX3_ROOT/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
npm ci --prefix node
npm test --prefix node
./run.sh "$WMX3_ROOT" status
```

テストはエンジンを起動せずにヘッダーとの関数名照合、構造体サイズ、入力検査、時間切れ、切断時のエラーを確認します。[status](examples/status.nako3) は接続して軸0を読みます。Linux の非特権実行では以下のようにします。

```sh
../../../wmx3-single-axis/run-unprivileged.sh ./run.sh "$WMX3_ROOT" status
```

**[all_apis](examples/all_apis.nako3) は専用の停止中の Simulation で実行してください。** 軸1の原点復帰・移動や出力バイト0の変更を行います。前のエンジンが終了してから起動してください。

```sh
../../../wmx3-single-axis/run-unprivileged.sh ./run.sh "$WMX3_ROOT" all_apis
```

## 日本語命令

`軸1をサーボオン。` で軸番号1のサーボを有効にし、`軸1をサーボオフ。` で無効にします。
`軸0` ～ `軸127` は WMX3 の軸番号と同じ値の定数です。先頭は `軸0` です。実際に使用できる軸は構成によります。変数で指定する場合は `対象軸＝1。` として `対象軸をサーボオン。` と書けます。既存の `WMXサーボ設定` も使用できます。

次は接続・通信開始・サーボON後に行う操作の抜粋です。前後の状態確認とエラー処理は全API例を参照してください。

```nadesiko
速度設定＝{"速度":1000,"加速度":10000,"減速度":10000}
軸1を200だけ速度設定で相対移動。
完了＝軸1を5000までWMX完了待機。
もし、完了ならば
    軸情報＝軸1のWMX軸状態取得。
    軸情報["指令位置"]を表示。
ここまで。
```

- プラグインごとに接続は1つです。WMX場所取得は環境変数 WMX3_ROOT、未設定時は /opt/wmx3 を返します。接続から切断まで同じ Node.js スレッドで同期実行します。待機中はイベントループをブロックします。
- WMX完了待機の単位はミリ秒です。完了で1、時間切れで0を返します。時間切れで軸は止まりません。ほかの C API エラーは番号と説明を含む例外です。エラー監視で捕捉し、停止と解放を行ってください。接続・通信・サーボのタイムアウトは5000ミリ秒です。
- `[軸1,軸0]のWMX状態取得` は指定順で「軸」配列を返します。空配列でエンジン状態のみを取得できます。状態取得で返るサーボとビットの値は 0 / 1 です。
- `1を0でWMX記録開始` は軸1、チャンネル0を指定します。`100までWMX記録取得` は「記録」「件数」「超過」を返します。容量は1～65536件です。記録中も読み出し、WMX記録停止後に0件まで読み切ってからWMX記録終了で解放します。

## Go 版について

対象は [cnako3](https://github.com/kujirahand/nadesiko3) です。ブラウザ版と gonako ではこの Node.js プラグインを利用できません。[gonako の Go コード生成用登録処理](https://github.com/kujirahand/nadesiko3go/blob/master/internal/gogen/plugins.go) は internal 配下にあり、別モジュールから直接登録できません。Go 版では [既存の Go バインディング](../go/README.md) と命令登録処理をホスト側で組み合わせ、サンプル先頭のプラグイン取り込みを切り替える方法が候補です。動作は未検証です。
