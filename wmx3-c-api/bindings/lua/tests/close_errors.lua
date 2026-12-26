-- Run only with the CTest interposer. The empty path also fails before engine
-- creation if the dynamic loader does not support interposition.
local wmx = assert(package.loadlib(arg[1], "luaopen_wmx3c_lua"))()
local function open()
    return wmx.check(wmx.open("", 5000))
end

local ok, err = pcall(function()
    local dev <close> = open()
end)
assert(not ok and err:find("(-3)", 1, true), err)

local dev = open()
ok, err = pcall(function()
    local log <close> = wmx.check(dev:record(0, 1))
end)
assert(not ok and err:find("(-4)", 1, true), err)
local value, message, code = dev:close()
assert(value == nil and message and code == -3)
assert(dev:close())

-- Both cleanup errors should warn, leaving the original error object intact.
local original = {}
ok, err = pcall(function()
    local device <close> = open()
    local log <close> = wmx.check(device:record(0, 1))
    error(original)
end)
assert(not ok and err == original)
