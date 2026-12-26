#!/usr/bin/env lua
local wmx = require("wmx3c_lua")
local path = assert(arg[1], "usage: status.lua SDK_DIR")
local dev <close> = assert(wmx.open(path, 5000))
local axis = assert(dev:get_axis_status(0))
print("axis 0", axis.command_position, axis.actual_position)
assert(dev:close())
