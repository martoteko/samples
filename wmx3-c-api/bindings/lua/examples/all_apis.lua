#!/usr/bin/env lua
-- Use an idle, dedicated Simulation engine with default homing.
local wmx = require("wmx3c_lua")
local path = assert(arg[1], "usage: all_apis.lua SDK_DIR")
local axis, timeout = 1, 5000
local profile = {velocity = 1000, acceleration = 10000, deceleration = 10000}

local check = wmx.check

-- On success report cleanup errors. On failure preserve the original exception.
local function on_exit(action)
    return setmetatable({}, {
        __close = function(_, err)
            local ok, cause = pcall(action, err)
            if not ok then
                if err == nil then error(cause, 0) end
                warn(tostring(cause))
            end
        end,
    })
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
    local saved = check(dev:read_output_byte(0))
    local restore <close> = on_exit(function() check(dev:write_output_byte(0, saved)) end)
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
    local log <close> = check(dev:record(0, axis))
    check(dev:move_relative(axis, 200, profile))
    for _ = 1, 250 do
        local idle = check(dev:wait_for_idle(axis, 20))
        if idle then check(log:stop()) end
        -- Drain between short waits and once more after stopping.
        for samples in log:batches(100) do
            for _, sample in ipairs(samples) do
                assert(not last or sample.cycle == last + 1, "missing cycle")
                last = sample.cycle
                total = total + 1
            end
            assert(total < 100000, "log drain exceeded limit")
        end
        if idle then
            check(log:close())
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
    digital_io(dev)

    local servo <close> = on_exit(function() check(dev:set_servo(axis, false, timeout)) end)
    local completed = false
    local abort <close> = on_exit(function()
        if not completed then
            local stopped, message, code = dev:stop(axis)
            local idle, wait_msg, wait_code = dev:wait(axis, timeout)
            check(stopped, message, code)
            check(idle, wait_msg, wait_code)
        end
    end)
    motion(dev)
    completed = true
end

assert(wmx.abi_version() == wmx.ABI_VERSION)
local message = check(wmx.error_message(wmx.WAIT_TIMEOUT))
print(("ABI %d, wait timeout: %s"):format(wmx.ABI_VERSION, message))
local function run()
    local dev <close> = check(wmx.open(path, timeout))
    assert(check(dev:get_status()).engine_state ~= wmx.ENGINE_COMMUNICATING, "Simulation already in use")
    do
        -- A timed-out start may still take effect.
        local communication <close> = on_exit(function() check(dev:stop_communication(timeout)) end)
        exercise(dev)
    end
    check(dev:close())
end

-- A protected call unwinds all <close> variables even in an embedded Lua host.
local ok, err = xpcall(run, debug.traceback)
if not ok then error(err, 0) end
print("PASS")
