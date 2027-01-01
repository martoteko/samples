# ラダーとC++で分担して装置を動かすPoC

ラダーがI/Oとユーザーメモリを読み書きし、C++の装置アプリがユーザーメモリの要求を受けて軸を動かします。
**WMX3のSimulation専用の試作です。** 実機のプラットフォームが読み込まれていると、どちらのアプリも起動を中止します。

```text
ブラウザ（通電表示、OFFの原因、設定値の変更）
   │ HTTP（同じPCからのみ）
wmx3-ladder（Rust、10 ms周期） ── I/O（ボタン、センサー、クランプ、ランプ）
   │ ユーザーメモリ
machine（C++、2 ms周期） ── 通信、サーボ、軸0
```

題材は、部品をクランプして1000へ運び、加工時間だけ待って0へ戻す装置です。ラダーは [programs/clamp-transfer.json](programs/clamp-transfer.json) にあります。

## 動かす

Rust、CMake、C++17のコンパイラーとWMX3 3.7が必要です。

```bash
./build.sh
```

Windowsでは、Rust（MSVC版）とVisual Studioの「C++によるデスクトップ開発」（Windows SDKを含む）を入れ、PowerShellで実行します。普通のPowerShellで構いません。WMX3は `C:\Program Files\SoftServo` の `WMX3_37u0`、`WMX3` の順に探します。別の場所なら環境変数 `WMX3_ROOT` に設定してください。起動時と `check.py` でも使います。

```powershell
.\build.ps1
```

2つの端末で1つずつ起動します。順番はどちらが先でも構いません。

```bash
./build/machine/machine
```

```bash
./target/release/wmx3-ladder run programs/clamp-transfer.json --sim programs/clamp-transfer.sim.json
```

Windowsの実行ファイルは `build\machine\Release\machine.exe` と `target\release\wmx3-ladder.exe` です。

`http://127.0.0.1:8123/` を開き、「部品あり」をON、「起動ボタン」をONにしてOFFに戻すと動きます。1個終わったら「部品あり」をOFFにします。
「クランプ確認センサー」を「OFF固定」にして運転すると、センサーの故障を試せます。止まっている工程の接点やコイルを選ぶと、原因の接点が赤枠になります。

WMX3がなくても、画面とラダーだけなら `cargo run -- run programs/clamp-transfer.json --sim programs/clamp-transfer.sim.json --mock` で試せます。軸の動きは簡単な模擬です。

通し試験は `python3 check.py` で行います（約30秒。WindowsもPython 3で同じ）。ほかのアプリがエンジンを使っていないときに実行してください。

## 分担

| | ラダー | C++ |
| --- | --- | --- |
| 受け持ち | I/O、インターロック、工程の進行、待ち時間 | 通信、サーボ、軸の移動、目標値の範囲の確認 |
| WMX3のAPI | `IO`、`UserMemory`（仮想入力は `Simu`） | `CoreMotion`、`UserMemory`、`EventControl` |

ラダーが書ける番地は `areas` の範囲だけです。範囲外、入力への書き込み、二重コイル、番地の重なりは起動時に拒否します。`Y` の範囲はバイト単位でまとめて書くため、同じバイトをほかのアプリから書かないでください。

番地はラダーのタグ表だけで決めます。タグを変えたらC++のヘッダーを作り直します。

```bash
./target/release/wmx3-ladder header programs/clamp-transfer.json > machine/tags.hpp
```

## ユーザーメモリでの受け渡し

ラダー用とC++用に16バイトずつ分け、それぞれ片方だけが書きます。先頭4バイトは更新番号で、書き込み中は奇数、完了後は偶数です。読む側は前後で番号が同じ偶数のときだけ値を使うので、新しい要求と古い目標位置は混ざりません。番号が変わり続けることが、相手が動いている印にもなります。

移動は `MOVE_REQ` ON → 移動 → `MOVE_DONE` ON → `MOVE_REQ` OFF → `MOVE_DONE` OFF の順に進みます。完了前に `MOVE_REQ` が切れると、軸は減速停止します。起動時に残っていた古い要求では動きません。

| `ERROR_CODE` | 原因 |
| --- | --- |
| -1、-2 | 目標位置、速度が範囲外 |
| -3 | 移動中にラダーの更新が200 ms途絶えた |
| -4 | サーボOFFまたはアンプの異常 |
| -5 | 目標位置に着かずに止まった |
| 正の値 | WMX3のエラー |

## 片方が落ちたとき

| | 動作 |
| --- | --- |
| ラダーが落ちた | C++が軸を止めて異常にする。**クランプなどの出力は最後の値のまま残る** |
| C++が落ちた | ラダーは約0.2秒で運転を切る。軸は、エンジンに登録したイベントが約1.1秒後に減速停止させる |
| ラダーのAPI呼び出しが失敗した | ラダーは異常で止まり、画面から再始動するまで何も書かない |

C++を強制終了すると、エンジンと通信は動いたまま残ります。次は `machine --take-over` で引き継ぎます。引き継ぎでは通信を一度止めるため、ほかのアプリが使っていないことを確かめてください。Simulationの既定の原点復帰は今の位置を0にするので、途中で止まった位置が新しい0になります。

## 分かっている制限

- ラダーの編集画面、運転中の回路の書き換え、変更の履歴と権限はありません。設定値の変更は再起動すると戻ります。
- 両方とも通常のプロセスで、周期は保証されません。人を守る停止は安全回路で行います。
- 通信が止まっていてもI/Oの読み書きは成功し、入力は0になります。停止ボタンはONで正常とし、`PEER_OK` も運転条件に入れています。

`check.py` の全9項目を、次の環境のSimulationで確認しました。

- Linux：WMX3 3.7.0.0、Ubuntu 24.04（仮想マシン、x86_64）。繰り返し実行。
- Windows：WMX3 3.7（`WMX3_37u0`）、Visual Studio 2022。1回実行。
