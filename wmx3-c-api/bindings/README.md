# WMX3 言語別バインディング

各パッケージは [wmx3c.h](../include/wmx3c.h) を仕様として、同じ ABI v1 の共有ライブラリを使います。[CMake で一度ビルド](../README.md#ビルド) すれば、同じ OS・CPU 上で各言語から利用できます。

| ディレクトリ | 対応状況 | 呼び出し方法 |
| --- | --- | --- |
| [rust/](rust/README.md) | 実装済み | Cargo、extern "C" |
| [lua/](lua/README.md) | 実装済み | Lua 5.4 C モジュール |
| [dotnet/](dotnet/README.md) | 実装済み | C#・F#、.NET 8、P/Invoke |
| [python/](python/README.md) | 実装済み | Python 3.10+、ctypes |
| [julia/](julia/README.md) | 実装済み | Julia 1.10 以上、@ccall、Unitful.jl、Simulation 専用 |
| [java/](java/README.md) | 実装済み | JDK 25、FFM API、Simulation 専用 |
| [v/](v/README.md) | 実装済み | V、V の `!Wait` は失敗を呼び出し元に伝えます。時間切れは列挙値として残り、ログの読み出しを続けられます。 Simulation 専用 |
| [haskell/](haskell/README.md) | 実装済み | Haskell、Haskell は待機結果を純粋関数で判定し、途中で例外が起きたときの切断を `bracket_` に任せます。 Simulation 専用 |
| [typescript/](typescript/README.md) | 実装済み | TypeScript、TypeScript の `kind` で分岐すると、時間切れのときだけ待機幅 `ms` を参照できます。 Simulation 専用 |
| [javascript/](javascript/README.md) | 実装済み | JavaScript、JavaScript の `for await` で読み出した件数を足すと、移動中と停止後のログを同じループで集計できます。 Simulation 専用 |
| [elixir/](elixir/README.md) | 実装済み | Elixir、Elixir では Port の応答を照合し、時間切れならログを読み、エラーならその命令とコードを返します。 Simulation 専用 |
| [carbon/](carbon/README.md) | 実験版 | Carbon、Carbon から C ヘッダーを読み込んで待機結果を分解する、Simulation 専用 |
| [d/](d/README.md) | 実装済み | D、D の Duration で待機時間の切り捨てを防ぐ、Simulation 専用 |
| [odin/](odin/README.md) | 実装済み | Odin、Odin の distinct で軸とチャンネルを区別する、Simulation 専用 |
| [hare/](hare/README.md) | 実装済み | Hare、Hare の match で時間切れと停止を分ける、Simulation 専用 |
| [genesis/](genesis/README.md) | 実装済み | Genesis インタプリタ拡張、Java 版経由、Simulation 専用 |
| [zig/](zig/README.md) | 実装済み | Zig 0.14.1、@cImport |
| [go/](go/README.md) | 実装済み | Go 1.20 以上、cgo |
| [blood/](blood/README.md) | 実装済み | Blood 0.0.23、extern service、Linux x86-64 |
| [lisp/](lisp/README.md) | 実装済み | Common Lisp、SBCL、CFFI |
| [nadesiko/](nadesiko/README.md) | 実装済み | なでしこ3、Node.js、Koffi、Simulation 専用 |
| [ada/](ada/README.md) | 実装済み | Ada 2022、SPARK、Simulation 専用 |
| [pharo/](pharo/README.md) | 実装済み | Pharo 12、Unified FFI、Simulation 専用 |
| [blockly/](blockly/README.md) | 実装済み | Blockly 12、日本語ブロックから Python を生成、Simulation 専用 |

## 言語ごとの設計とレビュー

共通の基準は C ABI、エラー番号、Simulation での動作です。公開 API は各言語の所有権とエラー処理に合わせます。次の表の最終列は今後の改善候補です。

| 言語 | 現在の設計 | 次に検討する点 |
| --- | --- | --- |
| [Rust](rust/src/lib.rs) | `Drop`、所有権を消費する `close`、`!Send` と `!Sync`、ログの RAII ガードと型状態 | 軸の動作と停止を伴う異常系のテストを増やす |
| [Lua](lua/wmx3c_lua.c) | userdata、`<close>`、ログのイテレータ、複数戻り値を保つ `wmx.check` | 埋め込み先での OS スレッド制約の検査を検討する |
| [Python](python/wmx3c.py) | `with`、ログのイテレータ、例外チェーン、所有スレッド検査 | 大量ログの読み出しコストを計測する |
| [Zig](zig/wmx3c.zig) | `@cImport`、世代ごとの ID、`errdefer`、借用スライス | 接続管理用のアロケータを選択可能にする |
| [Go](go/wmx3c.go) | OS スレッドに固定した goroutine、`WaitContext`、`defer` で閉じる記録 | 高頻度のログ取得時の割り当てを計測する |
| [C#](dotnet/Wmx3c/Device.cs) | `using`、`Span<T>`、例外 | Windows x64 での動作確認 |
| [F#](dotnet/Wmx3c.FSharp/Api.fs) | `use`、`Result`、判別共用体、`seq` | Windows x64 での動作確認 |
| [Blood](blood/device.blood) | linear、型付きエラー、範囲制約、読み取り専用サービス | 記録や通信の寿命も型で表現できるか検討する |
| [Common Lisp](lisp/api.lisp) | スコープ管理マクロ、コンディション、多値 | ログ取得時のメモリ割り当てを計測する |
| [なでしこ3](nadesiko/node/plugin_wmx3c.mjs) | 助詞、日本語の辞書、エラー監視 | Go 版での命令登録 |
| [Ada / SPARK](ada/src/wmx.ads) | 限定型、範囲制約、契約、GNATprove | 通信状態遷移の証明 |
| [Pharo Smalltalk](pharo/src/WMX3/WmxDevice.class.st) | キーワードメッセージ、ブロック、`ensure:`、SUnit | イメージ再起動を伴う試験 |

## 言語を追加するとき

- この下に言語ごとのディレクトリを作り、パッケージ定義、実装、使用例、テスト、README をまとめます。各言語から直接 `wmx3c` にリンクし、SDK 操作は共通の C ABI に集約します。
- `WMX3_ROOT` は WMX3 のインストール先、`WMX3C_LIB_DIR` はビルド済みの C ABI ライブラリの場所です。既定のビルド先は Linux で `wmx3-c-api/build`、Windows x64 で `wmx3-c-api/build/Release` です。実行時の DLL や .so の検索方法は各パッケージに記載します。
- 初回接続前に ABI 番号を確認します。固定幅の整数、自然アラインメント、UTF-8、配列の要素数を守り、ネイティブエラーの数値を保持します。構造体の照合には [C のテスト](../tests/contract.c) を使えます。
- 既定は Simulation とし、実機は明示的に許可します。デバイスは開いたスレッドで一度だけ閉じます。GC が別スレッドで動く環境では所有スレッドで呼べる終了処理を用意します。
- 通常のテストは ABI と引数検査を対象にします。専用の Simulation で明示的に行う試験では、軸 0 の状態取得、軸 1 の往復、出力バイト 0 の復元、チャンネル 0 のログの連続性と解放を確認します。動作の基準は [C の結合テスト](../tests/simulation.c) です。
