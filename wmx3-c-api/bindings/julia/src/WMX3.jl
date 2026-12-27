module WMX3

using Unitful
include("Raw.jl")

export LinearAxis, RotaryAxis, command_value, physical_position, actual_position,
       with_device, with_servo, home!, move_relative!, move_absolute!, wait_done, WMXError

positive(x) = isfinite(x) && x > 0 ? x : throw(ArgumentError("expected a finite positive value"))

abstract type Axis end
struct LinearAxis <: Axis
    id::UInt32
    scale::Float64
    function LinearAxis(id::Integer; resolution)
        new(id, positive(Float64(ustrip(u"mm^-1", resolution))))
    end
end

struct RotaryAxis <: Axis
    id::UInt32
    scale::Float64
    function RotaryAxis(id::Integer; commands_per_turn::Real)
        new(id, positive(Float64(commands_per_turn) / 360))
    end
end

baseunit(::LinearAxis) = u"mm"
baseunit(::RotaryAxis) = u"°"

function convert_value(axis::LinearAxis, x, order)
    ustrip(u"mm" / u"s"^order, x)
end

function convert_value(axis::RotaryAxis, x, order)
    # Angles are dimensionless in Unitful. Require an explicit angular unit.
    target = u"°" / u"s"^order
    unit(x) in (target, u"rad" / u"s"^order) ||
        throw(ArgumentError("expected degrees or radians with the correct time unit"))
    ustrip(target, x)
end

function scaled(axis, x, order)
    value = Float64(convert_value(axis, x, order)) * axis.scale
    isfinite(value) || throw(ArgumentError("non-finite command"))
    value
end

command_value(axis::Axis, position) = scaled(axis, position, 0)
physical_position(axis::Axis, value::Real) = value / axis.scale * baseunit(axis)

function profile(axis; velocity, acceleration, deceleration=acceleration)
    Raw.Profile(positive(scaled(axis, velocity, 1)),
                positive(scaled(axis, acceleration, 2)),
                positive(scaled(axis, deceleration, 2)))
end

struct WMXError <: Exception
    code::Int32
    message::String
end
Base.showerror(io::IO, e::WMXError) = print(io, "wmx3c (", e.code, ") ", e.message)

function message(code)
    buf = zeros(UInt8, 256)
    Raw.error_message(code, buf, length(buf)) == 0 || return "unknown error"
    String(buf[1:findfirst(iszero, buf)-1])
end
check(code) = code == 0 ? nothing : throw(WMXError(code, message(code)))

mutable struct Device
    ptr::Raw.DevicePtr
end
handle(d::Device) = d.ptr == C_NULL ? error("device closed") : d.ptr

function with_device(f, sdk::AbstractString)
    Raw.abi_version() == 1 || error("expected wmx3c ABI v1")
    out = Ref{Raw.DevicePtr}(C_NULL)
    check(Raw.open_device(sdk, 0, 10000, out))
    d = Device(out[])
    try
        status = Ref{Raw.Status}()
        check(Raw.get_status(handle(d), status, C_NULL, 0, C_NULL))
        status[].engine_state == 2 && error("Simulation already communicating")
        try
            check(Raw.start_communication(handle(d), 10000))
            check(Raw.get_status(handle(d), status, C_NULL, 0, C_NULL))
            s = status[]
            s.engine_state == 2 && s.emergency_stop == 0 || error("Simulation not ready")
            f(d)
        finally
            check(Raw.stop_communication(handle(d), 10000))
        end
    finally
        d.ptr = C_NULL
        check(Raw.close_device(out[]))
    end
end

function state(d, a)
    out = Ref{Raw.AxisStatus}()
    check(Raw.get_axis_status(handle(d), a.id, out))
    out[]
end

actual_position(d, a) = physical_position(a, state(d, a).actual_position)
wait_done(d, a; timeout_ms=10000) = check(Raw.wait(handle(d), a.id, timeout_ms))
home!(d, a) = check(Raw.home(handle(d), a.id))

function with_servo(f, d, a)
    s = state(d, a)
    s.servo_on == 0 && s.op_state == 0 || error("expected idle axis with servo off")
    completed = false
    try
        check(Raw.set_servo(handle(d), a.id, 1, 5000))
        result = f()
        completed = true
        result
    finally
        try
            if !completed || state(d, a).op_state != 0
                check(Raw.stop(handle(d), a.id))
                wait_done(d, a)
            end
        finally
            check(Raw.set_servo(handle(d), a.id, 0, 5000))
        end
    end
end

function move_relative!(d, a, distance; kwargs...)
    check(Raw.move_relative(handle(d), a.id, command_value(a, distance), Ref(profile(a; kwargs...))))
end

function move_absolute!(d, a, target; kwargs...)
    check(Raw.move_absolute(handle(d), a.id, command_value(a, target), Ref(profile(a; kwargs...))))
end

end
