using WMX3, Unitful, Test

@testset "command units" begin
    a = LinearAxis(1; resolution=1000u"mm^-1")
    b = RotaryAxis(0; commands_per_turn=131072)
    @test command_value(a, 200u"μm") == command_value(a, 0.2u"mm") == 200
    @test physical_position(a, -200) ≈ -200u"μm"
    @test command_value(b, 90u"°") == 32768
    @test command_value(b, (π/2)u"rad") ≈ 32768
    @test physical_position(b, 32768) ≈ 90u"°"
    @test WMX3.profile(b; velocity=π*u"rad/s", acceleration=360u"°/s^2").velocity ≈ 65536
    @test WMX3.profile(a; velocity=1u"mm/s", acceleration=10u"mm/s^2").deceleration == 10000
    @test_throws Unitful.DimensionError command_value(a, 1u"mm/s")
    @test_throws Unitful.DimensionError command_value(a, 90u"°")
    @test_throws ArgumentError command_value(b, 90)
    @test_throws ArgumentError WMX3.profile(b; velocity=1u"Hz", acceleration=360u"°/s^2")
    @test_throws ArgumentError LinearAxis(0; resolution=0u"mm^-1")
    @test_throws ArgumentError command_value(a, Inf*u"mm")
end

@testset "ABI v1 layout and coverage" begin
    @test sizeof(WMX3.Raw.Profile) == 24
    @test sizeof(WMX3.Raw.Status) == 24
    @test sizeof(WMX3.Raw.AxisStatus) == 96
    @test sizeof(WMX3.Raw.LogSample) == 48
    root = dirname(@__DIR__)
    header = read(joinpath(root, "../../include/wmx3c.h"), String)
    raw = read(joinpath(root, "src/Raw.jl"), String)
    calls = read(joinpath(root, "src/WMX3.jl"), String) * read(joinpath(root, "examples/all_apis.jl"), String)
    names = [m.captures[1] for m in eachmatch(r"WMX3C_CALL wmx3c_(\w+)\(", header)]
    @test length(names) == 29
    for name in names
        @test occursin("lib.wmx3c_$name(", raw)
        method = name in ("open", "close") ? name * "_device" : name
        @test occursin("Raw.$method(", calls)
    end
end
