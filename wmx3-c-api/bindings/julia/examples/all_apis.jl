using WMX3, Unitful
using WMX3: Raw, check, handle, state

const slide = LinearAxis(1; resolution=1000u"mm^-1")

function until_ready(predicate)
    for _ in 1:200
        sleep(0.005)
        predicate() && return
    end
    error("status timeout")
end

function io_test(p)
    byte, bit = Ref{UInt8}(), Ref{UInt8}()
    check(Raw.read_input_byte(p, 0, byte))
    check(Raw.read_input_bit(p, 0, 0, bit))
    @assert bit[] == (byte[] & 1)
    check(Raw.read_output_byte(p, 0, byte))
    saved = byte[]
    try
        check(Raw.write_output_byte(p, 0, 0x40))
        check(Raw.write_output_bit(p, 0, 2, 1))
        until_ready() do
            check(Raw.read_output_byte(p, 0, byte))
            check(Raw.read_output_bit(p, 0, 2, bit))
            byte[] == 0x44 && bit[] == 1
        end
    finally
        check(Raw.write_output_byte(p, 0, saved))
    end
end

function record_move(d)
    p = handle(d)
    samples = Vector{Raw.LogSample}(undef, 512)
    count, overflow = Ref{UInt32}(), Ref{UInt32}()
    last = nothing
    total = 0
    stopped = false
    check(Raw.log_start(p, 0, slide.id))
    try
        move_relative!(d, slide, 200u"μm";
                       velocity=1u"mm/s", acceleration=10u"mm/s^2")
        deadline = time_ns() + 10_000_000_000
        while !stopped
            rc = Raw.wait(p, slide.id, 20)
            if rc == 0
                check(Raw.log_stop(p))
                stopped = true
            elseif rc != 65616 # WMX3C_WAIT_TIMEOUT
                check(rc)
            end
            while true
                time_ns() < deadline || error("log timeout")
                check(Raw.log_read(p, samples, length(samples), count, overflow))
                overflow[] == 0 || error("log overflow")
                count[] == 0 && break
                for i in 1:Int(count[])
                    cycle = samples[i].cycle
                    isnothing(last) || cycle == last + 1 || error("cycle gap")
                    last = cycle
                    total += 1
                end
            end
        end
    finally
        try
            stopped || check(Raw.log_stop(p))
        finally
            check(Raw.log_close(p))
        end
    end
    @assert total > 0
    println("Relative +200: $total consecutive samples")
end

function at_position(d, target)
    until_ready() do
        s = state(d, slide)
        s.op_state == 0 && abs(s.command_position - target) < 1e-6
    end
end

function run(d)
    p, id = handle(d), slide.id
    axes = Vector{Raw.AxisStatus}(undef, 2)
    check(Raw.get_status(p, Ref{Raw.Status}(), UInt32[id, 0], 2, axes))
    @assert axes[1].servo_on == axes[1].op_state == 0
    io_test(p)
    check(Raw.clear_axis_alarm(p, id))
    check(Raw.clear_amp_alarm(p, id))
    with_servo(d, slide) do
        until_ready(() -> state(d, slide).servo_on == 1)
        home!(d, slide)
        wait_done(d, slide)
        until_ready() do
            s = state(d, slide)
            s.home_done == 1 && s.op_state == 0
        end
        s = state(d, slide)
        @assert s.home_error == 0
        start = s.command_position
        record_move(d)
        at_position(d, start + 200)
        @show actual_position(d, slide)
        check(Raw.jog(p, id, Ref(Raw.Profile(-200, 10000, 10000))))
        until_ready(() -> state(d, slide).command_velocity < 0)
        check(Raw.stop(p, id))
        wait_done(d, slide)
        move_absolute!(d, slide, physical_position(slide, start);
                       velocity=1u"mm/s", acceleration=10u"mm/s^2")
        sleep(0.005)
        check(Raw.pause(p, id))
        until_ready() do
            s = state(d, slide)
            s.motion_paused == 1 && s.command_velocity == 0
        end
        check(Raw.resume(p, id))
        wait_done(d, slide)
        at_position(d, start)
    end
end

println("ABI ", Raw.abi_version(), " / ", WMX3.message(65616))
with_device(run, only(ARGS))
println("PASS")
