#!/usr/bin/env lua
-- Dedicated Simulation only. No servo or motion commands.
local wmx = require("wmx3c_lua")
local check = wmx.check
local path = assert(arg[1], "usage: simulation.lua SDK_DIR")

local function exercise(dev)
    check(dev:start_communication(5000))
    local idle, msg, code = dev:wait_for_idle(0xffffffff, 20)
    assert(idle == nil and type(msg) == "string" and code == -1)

    local marker = {}
    local ok, err = pcall(function()
        local log <close> = check(dev:record(0, 1))
        assert(not pcall(dev.log_close, dev))
        assert(not pcall(log.batches, log, 0))
        local other, _, rc = dev:record(0, 1)
        assert(other == nil and rc == -3)
        collectgarbage()
        error(marker)
    end)
    assert(not ok and err == marker, "lost original exception")

    local function release_early()
        local log <close> = check(dev:record(0, 1))
        local samples, overflow = check(log:read(7))
        assert(#samples <= 7 and not overflow)
        return log, log:batches()
    end
    local old, next_batch = release_early()
    do
        local log <close> = check(dev:record(0, 1))
        check(old:close())
        assert(not pcall(next_batch))
        assert(not pcall(old.stop, old))
        wmx.sleep_ms(20)
        check(log:stop())
        local count = 0
        for batch in log:batches(3) do
            assert(#batch <= 3)
            count = count + #batch
        end
        assert(count > 0)
        check(log:close())
        check(log:close())
    end

    -- The old methods still work after releasing the scoped recording.
    check(dev:log_start(0, 1))
    check(dev:log_stop())
    check(dev:log_close())

    local abandoned = check(dev:record(0, 1))
    abandoned = nil
    collectgarbage("collect")
    local stale = check(dev:record(0, 1))
    check(dev:stop_communication(5000))
    assert(not pcall(stale.read, stale))
    check(stale:close())
end

local dev <close> = check(wmx.open(path, 5000))
assert(check(dev:get_status()).engine_state ~= wmx.ENGINE_COMMUNICATING)
local ok, err = xpcall(exercise, debug.traceback, dev)
if not ok then dev:stop_communication(5000) end
local closed, message, code = dev:close()
assert(ok, err)
check(closed, message, code)
print("Lua recording lifecycle: PASS")
