# Julia 1.10+ と Unitful.jl

非公式の Simulation 用サンプル。Julia のパッケージ環境をこのディレクトリで開きます。
換算とテストには SDK も共有ライブラリも不要です。

```sh
julia --project -e 'using Pkg; Pkg.instantiate()'
julia --project test/runtests.jl
julia --project examples/units.jl
```

```julia
using WMX3, Unitful
slide = LinearAxis(1; resolution=1000u"mm^-1")
with_device(ENV["WMX3_ROOT"]) do d
    with_servo(d, slide) do
        move_relative!(d, slide, 200u"μm";
                       velocity=1u"mm/s", acceleration=10u"mm/s^2")
        wait_done(d, slide)
        @show actual_position(d, slide)
    end
end
```

軸番号は WMX3 のままです。resolution は 1 mm あたりの **C API の指令単位数**。
既に mm で指令する軸なら 1u"mm^-1" です。回転軸の commands_per_turn も出力軸1回転あたりの指令単位数です。
角度は ° と rad、角速度と角加速度の時間単位は秒です。減速度を省略すると加速度と同じ値になります。
軸定義は設定を書き換えません。換算係数、可動範囲、原点は利用者が確認してください。

## 全29関数

[共通手順](../../README.md)で C API をビルドし、通信停止中の専用 Simulation を用意します。
軸0と1、サーボOFFの軸1の原点復帰と移動、出力バイト0（一時変更後に復元）、ログチャンネル0を使用します。
Linux では SDK のディレクトリを WMX3_ROOT に設定します。

```sh
export LD_LIBRARY_PATH="$PWD/../../build:$WMX3_ROOT/lib:${LD_LIBRARY_PATH:-}"
./examples/run.sh "$WMX3_ROOT"
# 非root環境では上の実行行を次の行に置き換えます
../../../wmx3-single-axis/run-unprivileged.sh ./examples/run.sh "$WMX3_ROOT"
```

[all_apis.jl](examples/all_apis.jl) は位置指令と読み戻しに単位を付け、I/O やログには
[Raw](src/Raw.jl) を使います。Raw はポインタと配列長を検査しない低水準 API です。
デバイスは一つのタスクだけで使い、do ブロックの外に持ち出さないでください。
待機の時間切れだけでは停止しません。移動の完了をブロック内で待ってください。
初回コンパイルと GC により待ち時間が延びるため、リアルタイム周期の保証はありません。
