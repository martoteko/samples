# モーション制御のブロック教材

Blockly を使って作った非公式の学習用サンプルです。Movensys の公式アプリではありません。

日本語のブロックをつなぎ、[Python バインディング](../python/README.md) 用のスクリプトを生成します。ブラウザは WMX3 に接続しません。生成コードは Simulation 専用です。

## 編集

Node.js 22 以上、npm、Python 3.10 以上を用意して、このディレクトリで実行します。

```sh
npm ci
npm test
npm start
```

ブラウザで http://127.0.0.1:8080 を開きます。配布用の静的ファイルは `npm run build` で dist に作成できます。配布版では dist 内で `python3 -m http.server 8080 --bind 127.0.0.1` を実行します。

1. 「状態取得」「軸の移動」「全 API の確認」から選び、「例を読み込む」を押します。
2. 左のカテゴリから操作をドラッグし、数値欄で軸番号や速度を変更します。軸番号は0始まりです。
3. 「通信中」の中に「サーボオン中」を置き、その中で原点復帰と速度設定を行ってから移動します。ジョグは符号付き速度と時間を指定し、加減速度は速度設定を使います。
4. 「JSON 保存」で編集状態を保存し、「開く」で復元します。「Python を保存」で実行用コードを取得できます。

接続は1つです。未接続のブロック、空の枠、移動前の設定不足があると生成を止めます。「軸の移動」の例は軸1を原点復帰後に相対移動させ、絶対位置0へ移動します。「全 API の確認」は軸1の動作、出力バイト0の一時変更と復元、ログ周期の検査を含みます。原点へ戻る途中の一時停止には十分な移動距離が必要です。

## 生成と実行

ブラウザを使わずに同じサンプルや保存済み JSON を変換できます。

```sh
node generate.js status > status.py
node generate.js motion > motion.py
node generate.js all_apis > all_apis.py
node generate.js /path/to/wmx3.json > custom.py
```

[C API](../../README.md) をビルドし、内容を確認した Python ファイルだけを、専用の停止中の Simulation で実行してください。次の例は Linux の非特権実行用です。各実行の間はエンジンが終了するまで待ちます。

```sh
export WMX3_ROOT=/opt/wmx3
export PYTHONPATH="$(cd ../python && pwd)${PYTHONPATH:+:$PYTHONPATH}"
chmod +x run.sh
../../../wmx3-single-axis/run-unprivileged.sh ./run.sh "$WMX3_ROOT" status.py
../../../wmx3-single-axis/run-unprivileged.sh ./run.sh "$WMX3_ROOT" all_apis.py
```

編集とコード生成は Blockly 12.5.1、生成コードは Linux x86-64 の WMX3 Simulation で確認しています。Blockly は Google LLC および貢献者による [Apache License 2.0](Blockly-LICENSE.txt) のソフトウェアです。
