-- No engine needed. Load the exact module built by CMake.
assert(_VERSION == "Lua 5.4")
local wmx = assert(package.loadlib(arg[1], "luaopen_wmx3c_lua"))()
assert(wmx.abi_version() == 1)
assert(#wmx.error_message(wmx.WAIT_TIMEOUT) > 0)
local dev, message, code = wmx.open("", 5000)
assert(dev == nil and code == -1 and message == wmx.error_message(code))
assert(not pcall(wmx.open, "bad\0path", 5000))
assert(not pcall(wmx.open, "unused", -1))
assert(not pcall(wmx.open, "unused", 0x100000000))
assert(not pcall(wmx.open, "unused", 5000, false))

assert(wmx.check(false) == false)
local a, b, c = wmx.check(true, false, 17)
assert(a and b == false and c == 17)
local ok, err = pcall(wmx.check, nil, "timeout", wmx.WAIT_TIMEOUT)
assert(not ok and err:find("timeout (65616)", 1, true))

local function read(path)
    local file <close> = assert(io.open(path))
    return file:read("a")
end

local header, example = read(arg[2]), read(arg[3])
assert(loadfile(arg[3], "t"))
local methods = debug.getregistry()["wmx3c.device"].__index
local recording = debug.getregistry()["wmx3c.recording"].__index
local scoped = {
    log_start = "dev:record(",
    log_read = "log:batches(",
    log_stop = "log:stop(",
    log_close = "log:close(",
}
for _, name in ipairs({"read", "batches", "stop", "close"}) do
    assert(type(recording[name]) == "function")
end
assert(type(methods.record) == "function" and type(methods.wait_for_idle) == "function")
local count = 0
for name in header:gmatch("WMX3C_CALL%s+wmx3c_([%w_]+)%s*%(") do
    local standalone = name == "open" or name == "abi_version" or name == "error_message"
    local api = standalone and wmx or methods
    assert(type(api[name]) == "function", "missing binding: " .. name)
    local prefix = standalone and "wmx." or "dev:"
    assert(example:find(scoped[name] or prefix .. name .. "(", 1, true), "missing example call: " .. name)
    count = count + 1
end
assert(count >= 29)
print(("Lua bindings and example cover %d functions"):format(count))
