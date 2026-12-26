#!/usr/bin/env lua
-- Use an idle, dedicated Simulation engine with default homing.
local wmx = require("wmx3c_lua")
local path = assert(arg[1], "usage: all_apis.lua SDK_DIR")
local axis, timeout = 1, 5000
local profile = {velocity = 1000, acceleration = 10000, deceleration = 10000}

-- A false bit is a valid result. Only nil signals a native error.
local function check(value, message, code)
    if value == nil then error(("%s (%d)"):format(message, code), 2) end
    return value, message
end

local function wait_for(dev, label, ready)
    for _ = 1, 200 do
        wmx.sleep_ms(5)
        local s = check(dev:get_axis_status(axis))
        if ready(s) then return s end
    end
    error("timed out waiting for " .. label)
end

local function at_position(dev, target)
    wait_for(dev, "idle at target", function(s)
        return s.op_state == wmx.AXIS_IDLE and math.abs(s.command_position - target) < 1e-6
    end)
end

local function digital_io(dev)
    local input = check(dev:read_input_byte(0))
    assert(check(dev:read_input_bit(0, 0)) == ((input & 1) ~= 0))
    check(dev:write_output_byte(0, 0x40))
    check(dev:write_output_bit(0, 2, true))
    for _ = 1, 200 do
        wmx.sleep_ms(5)
        if check(dev:read_output_byte(0)) == 0x44 and check(dev:read_output_bit(0, 2)) then
            print("I/O: output byte 0 = 0x44")
            return
        end
    end
    error("output mismatch")
end

local function record_move(dev, start)
    local total, last = 0, nil
    check(dev:log_start(0, axis))
    check(dev:move_relative(axis, 200, profile))
    for _ = 1, 250 do
        local idle, message, code = dev:wait(axis, 20)
        if idle then
            check(dev:log_stop())
        elseif code ~= wmx.WAIT_TIMEOUT then
            check(idle, message, code)
        end
        -- Drain between short waits and once more after stopping.
        repeat
            local samples, overflow = check(dev:log_read(100))
            assert(not overflow, "log overflow")
            for _, sample in ipairs(samples) do
                assert(not last or sample.cycle == last + 1, "missing cycle")
                last = sample.cycle
                total = total + 1
            end
            assert(total < 100000, "log drain exceeded limit")
        until #samples == 0
        if idle then
            check(dev:log_close())
            assert(total > 0, "empty log")
            at_position(dev, start + 200)
            print(("Relative +200: %d consecutive samples"):format(total))
            return
        end
    end
    error("motion timed out")
end

local function motion(dev)
    check(dev:clear_axis_alarm(axis))
    check(dev:clear_amp_alarm(axis))
    check(dev:set_servo(axis, true, timeout))
    wait_for(dev, "servo on", function(s) return s.servo_on and not s.amp_alarm end)
    check(dev:home(axis))
    check(dev:wait(axis, timeout))
    local home = wait_for(dev, "home", function(s)
        return s.home_done and s.op_state == wmx.AXIS_IDLE
    end)
    assert(home.home_error == 0, "homing failed")
    local start = home.command_position
    print(("Home: %.3f"):format(start))
    record_move(dev, start)

    check(dev:jog(axis, {velocity = -200, acceleration = 10000, deceleration = 10000}))
    wait_for(dev, "negative jog", function(s) return s.command_velocity < 0 end)
    check(dev:stop(axis))
    check(dev:wait(axis, timeout))
    check(dev:move_absolute(axis, start, profile))
    wmx.sleep_ms(5)
    check(dev:pause(axis))
    wait_for(dev, "pause", function(s) return s.motion_paused and s.command_velocity == 0 end)
    check(dev:resume(axis))
    check(dev:wait(axis, timeout))
    at_position(dev, start)
    print("Jog, stop, pause, resume and return: OK")
end

local function exercise(dev)
    check(dev:start_communication(timeout))
    local state = check(dev:get_status({axis, 0}))
    assert(state.engine_state == wmx.ENGINE_COMMUNICATING and not state.emergency_stop)
    assert(not state.axes[1].servo_on and state.axes[1].op_state == wmx.AXIS_IDLE)
    local saved = check(dev:read_output_byte(0))
    local ok, err = pcall(digital_io, dev)
    check(dev:write_output_byte(0, saved))
    assert(ok, err)

    ok, err = pcall(motion, dev)
    if not ok then
        dev:stop(axis)
        dev:wait(axis, timeout)
        dev:log_close()
    end
    local off, message, code = dev:set_servo(axis, false, timeout)
    assert(ok, err)
    check(off, message, code)
end

assert(wmx.abi_version() == wmx.ABI_VERSION)
local message = check(wmx.error_message(wmx.WAIT_TIMEOUT))
print(("ABI %d, wait timeout: %s"):format(wmx.ABI_VERSION, message))
local dev <close> = check(wmx.open(path, timeout))
assert(check(dev:get_status()).engine_state ~= wmx.ENGINE_COMMUNICATING, "Simulation already in use")
local ok, err = pcall(exercise, dev)
local stopped, stop_msg, stop_code = dev:stop_communication(timeout)
local closed, close_msg, close_code = dev:close()
assert(ok, err)
check(stopped, stop_msg, stop_code)
check(closed, close_msg, close_code)
print("PASS")
