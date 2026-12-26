# WMX3 の C#・F# バインディング

.NET 8 で ABI v1 の全 29 関数を利用できます。C# は [Wmx3c.csproj](Wmx3c/Wmx3c.csproj)、F# は [Wmx3c.FSharp.fsproj](Wmx3c.FSharp/Wmx3c.FSharp.fsproj) をプロジェクト参照に追加します。P/Invoke 宣言とデバイスの所有権管理は両言語で共有します。

## ビルドと状態取得

Linux x64 で [C API](../../README.md) を先にビルドします。このディレクトリから実行してください。

```sh
export WMX3_ROOT=/opt/wmx3
export WMX3C_LIB_DIR="$(cd ../../build && pwd)"
export LD_LIBRARY_PATH="$WMX3_ROOT/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
dotnet build Bindings.sln -c Release
dotnet run -c Release --no-build --project tests
dotnet run -c Release --no-build --project examples/csharp/status -- "$WMX3_ROOT"
dotnet run -c Release --no-build --project examples/fsharp/status -- "$WMX3_ROOT"
```

引数なしの tests はエンジンを起動せずに ABI を検査します。状態取得の例は [C#](examples/csharp/status/Program.cs) と [F#](examples/fsharp/status/Program.fs) を参照してください。

## 接続とエラー処理

- デバイスの作成から操作、ログ取得、解放まで同じスレッドで同期的に行います。途中で await を挟まないでください。GC による解放は行いません。OpenOptions の AllowHardware と KeepEngine は既定で false、タイムアウトの単位はミリ秒です。
- [C#](Wmx3c/Device.cs) では Device と Recording を using で管理します。SDK のエラー番号は WmxException.Code で確認できます。WaitForIdle は待ち時間切れで false を返します。Recording.Read は呼び出し側の Span に書き込みます。
- [F#](Wmx3c.FSharp/Api.fs) では Wmx.withDevice が接続を管理し、WmxException を Result の Error に変換します。他の例外は伝播します。Wmx.poll の結果は Idle と TimedOut で分岐できます。記録は use で管理し、Wmx.samples の遅延シーケンスはそのスコープ内で列挙してください。バッファを再利用し、空読みまで値を返します。

## 全 API の動作確認

**専用の停止中の Simulation 環境でのみ、各コマンドを順番に実行してください。** [C#](examples/csharp/all_apis/Program.cs) と [F#](examples/fsharp/all_apis/Program.fs) の all_apis は通信を開始し、出力バイト 0 を一時変更し、軸 1 のサーボ ON、原点復帰、移動、ジョグ、一時停止・再開、ログの連続性を確認します。前のエンジンが終了してから次を起動します。

```sh
../../../wmx3-single-axis/run-unprivileged.sh ./tests/bin/Release/net8.0/csharp_tests "$WMX3_ROOT" --simulation
../../../wmx3-single-axis/run-unprivileged.sh ./examples/csharp/all_apis/bin/Release/net8.0/csharp_all_apis "$WMX3_ROOT"
../../../wmx3-single-axis/run-unprivileged.sh ./examples/fsharp/all_apis/bin/Release/net8.0/fsharp_all_apis "$WMX3_ROOT"
```
