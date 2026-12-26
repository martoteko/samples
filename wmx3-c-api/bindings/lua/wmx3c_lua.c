#ifndef _WIN32
#define _POSIX_C_SOURCE 200809L
#include <time.h>
#include <errno.h>
#else
#include <windows.h>
#endif
#include "wmx3c.h"
#include <lua.h>
#include <lauxlib.h>
#include <string.h>

#define DEVICE "wmx3c.device"
_Static_assert(sizeof(lua_Integer) >= 8, "Lua needs 64-bit integers for cycle counters");
_Static_assert(sizeof(lua_Number) == sizeof(double), "Lua needs double precision");

static uint32_t number(lua_State *L, int index)
{
    lua_Integer n = luaL_checkinteger(L, index);
    luaL_argcheck(L, n >= 0 && n <= UINT32_MAX, index, "expected uint32");
    return (uint32_t)n;
}

static int boolean(lua_State *L, int index)
{
    luaL_checktype(L, index, LUA_TBOOLEAN);
    return lua_toboolean(L, index);
}

static int failure(lua_State *L, int32_t code)
{
    char message[WMX3C_ERROR_CAPACITY] = "";
    wmx3c_error_message(code, message, sizeof message);
    lua_pushnil(L);
    lua_pushstring(L, message);
    lua_pushinteger(L, code);
    return 3;
}

static int result(lua_State *L, int32_t code)
{
    if (code) return failure(L, code);
    lua_pushboolean(L, 1);
    return 1;
}

static wmx3c_device **slot(lua_State *L)
{
    return luaL_checkudata(L, 1, DEVICE);
}

static wmx3c_device *device(lua_State *L)
{
    wmx3c_device *dev = *slot(L);
    luaL_argcheck(L, dev != NULL, 1, "closed device");
    return dev;
}

static int abi_version(lua_State *L)
{
    lua_pushinteger(L, wmx3c_abi_version());
    return 1;
}

static int error_message(lua_State *L)
{
    lua_Integer code = luaL_checkinteger(L, 1);
    luaL_argcheck(L, code >= INT32_MIN && code <= INT32_MAX, 1, "expected int32");
    char text[WMX3C_ERROR_CAPACITY];
    int rc = wmx3c_error_message((int32_t)code, text, sizeof text);
    if (rc) return failure(L, rc);
    lua_pushstring(L, text);
    return 1;
}

static int open_device(lua_State *L)
{
    size_t length;
    const char *path = luaL_checklstring(L, 1, &length);
    luaL_argcheck(L, strlen(path) == length, 1, "embedded NUL");
    uint32_t timeout = number(L, 2);
    uint32_t flags = lua_isnoneornil(L, 3) ? 0 : number(L, 3);
    wmx3c_device **out = lua_newuserdatauv(L, sizeof *out, 0);
    *out = NULL;
    luaL_setmetatable(L, DEVICE);
    int rc = wmx3c_open(path, flags, timeout, out);
    return rc ? failure(L, rc) : 1;
}

static int close_device(lua_State *L)
{
    wmx3c_device **handle = slot(L);
    wmx3c_device *dev = *handle;
    *handle = NULL;
    return result(L, dev ? wmx3c_close(dev) : WMX3C_OK);
}

static void integer_field(lua_State *L, const char *key, lua_Integer n)
{
    lua_pushinteger(L, n);
    lua_setfield(L, -2, key);
}

#define INTEGER(field) integer_field(L, #field, s->field)
#define REAL(field) do { lua_pushnumber(L, s->field); lua_setfield(L, -2, #field); } while (0)
#define FLAG(field) do { lua_pushboolean(L, s->field != 0); lua_setfield(L, -2, #field); } while (0)

static void push_axis(lua_State *L, const wmx3c_axis_status *s)
{
    lua_createtable(L, 0, 20);
    REAL(command_position);
    REAL(actual_position);
    REAL(command_velocity);
    REAL(actual_velocity);
    INTEGER(op_state);
    INTEGER(detail_op_state);
    INTEGER(amp_alarm_code);
    FLAG(servo_on);
    FLAG(servo_offline);
    FLAG(amp_alarm);
    FLAG(following_error_alarm);
    FLAG(encoder_delta_overflow_alarm);
    INTEGER(home_state);
    INTEGER(home_error);
    FLAG(home_done);
    FLAG(in_position);
    FLAG(command_distribution_end);
    FLAG(position_set);
    FLAG(motion_complete);
    FLAG(motion_paused);
}

static int get_status(lua_State *L)
{
    uint32_t axes[128];
    wmx3c_axis_status states[128];
    wmx3c_status status;
    size_t count = 0;
    if (!lua_isnoneornil(L, 2)) {
        luaL_checktype(L, 2, LUA_TTABLE);
        count = lua_rawlen(L, 2);
        luaL_argcheck(L, count <= 128, 2, "too many axes");
        for (size_t i = 0; i < count; ++i) {
            lua_rawgeti(L, 2, i + 1);
            axes[i] = number(L, -1);
            lua_pop(L, 1);
        }
    }
    int rc = wmx3c_get_status(device(L), &status, axes, (uint32_t)count, states);
    if (rc) return failure(L, rc);
    const wmx3c_status *s = &status;
    lua_createtable(L, 0, 5);
    INTEGER(cycle);
    REAL(cycle_time_ms);
    INTEGER(engine_state);
    FLAG(emergency_stop);
    lua_createtable(L, (int)count, 0);
    for (size_t i = 0; i < count; ++i) {
        push_axis(L, &states[i]);
        lua_rawseti(L, -2, i + 1);
    }
    lua_setfield(L, -2, "axes");
    return 1;
}

static int get_axis_status(lua_State *L)
{
    wmx3c_axis_status state;
    int rc = wmx3c_get_axis_status(device(L), number(L, 2), &state);
    if (rc) return failure(L, rc);
    push_axis(L, &state);
    return 1;
}

static int log_read(lua_State *L)
{
    wmx3c_log_sample samples[100];
    uint32_t count, overflow;
    uint32_t capacity = lua_isnoneornil(L, 2) ? 100 : number(L, 2);
    int rc = wmx3c_log_read(device(L), samples, capacity > 100 ? 100 : capacity, &count, &overflow);
    if (rc) return failure(L, rc);
    lua_createtable(L, (int)count, 0);
    for (uint32_t i = 0; i < count; ++i) {
        const wmx3c_log_sample *s = &samples[i];
        lua_createtable(L, 0, 7);
        INTEGER(cycle);
        REAL(command_position);
        REAL(actual_position);
        REAL(command_velocity);
        REAL(actual_velocity);
        INTEGER(op_state);
        INTEGER(detail_op_state);
        lua_rawseti(L, -2, i + 1);
    }
    lua_pushboolean(L, overflow);
    return 2;
}

static double field(lua_State *L, int index, const char *name)
{
    lua_pushstring(L, name);
    lua_rawget(L, index);
    if (lua_type(L, -1) != LUA_TNUMBER) luaL_error(L, "expected numeric profile.%s", name);
    double value = lua_tonumber(L, -1);
    lua_pop(L, 1);
    return value;
}

static wmx3c_profile profile(lua_State *L, int index)
{
    luaL_checktype(L, index, LUA_TTABLE);
    wmx3c_profile p;
    p.velocity = field(L, index, "velocity");
    p.acceleration = field(L, index, "acceleration");
    p.deceleration = field(L, index, "deceleration");
    return p;
}

static int l_start_communication(lua_State *L)
{
    return result(L, wmx3c_start_communication(device(L), number(L, 2)));
}

static int l_stop_communication(lua_State *L)
{
    return result(L, wmx3c_stop_communication(device(L), number(L, 2)));
}

static int l_set_servo(lua_State *L)
{
    return result(L, wmx3c_set_servo(device(L), number(L, 2), boolean(L, 3), number(L, 4)));
}

static int l_clear_axis_alarm(lua_State *L)
{
    return result(L, wmx3c_clear_axis_alarm(device(L), number(L, 2)));
}

static int l_clear_amp_alarm(lua_State *L)
{
    return result(L, wmx3c_clear_amp_alarm(device(L), number(L, 2)));
}

static int l_home(lua_State *L)
{
    return result(L, wmx3c_home(device(L), number(L, 2)));
}

static int l_move_absolute(lua_State *L)
{
    wmx3c_profile p = profile(L, 4);
    return result(L, wmx3c_move_absolute(device(L), number(L, 2), luaL_checknumber(L, 3), &p));
}

static int l_move_relative(lua_State *L)
{
    wmx3c_profile p = profile(L, 4);
    return result(L, wmx3c_move_relative(device(L), number(L, 2), luaL_checknumber(L, 3), &p));
}

static int l_jog(lua_State *L)
{
    wmx3c_profile p = profile(L, 3);
    return result(L, wmx3c_jog(device(L), number(L, 2), &p));
}

static int l_pause(lua_State *L)
{
    return result(L, wmx3c_pause(device(L), number(L, 2)));
}

static int l_resume(lua_State *L)
{
    return result(L, wmx3c_resume(device(L), number(L, 2)));
}

static int l_stop(lua_State *L)
{
    return result(L, wmx3c_stop(device(L), number(L, 2)));
}

static int l_wait(lua_State *L)
{
    return result(L, wmx3c_wait(device(L), number(L, 2), number(L, 3)));
}

static int l_read_input_bit(lua_State *L)
{
    uint8_t value;
    int rc = wmx3c_read_input_bit(device(L), number(L, 2), number(L, 3), &value);
    if (rc) return failure(L, rc);
    lua_pushboolean(L, value);
    return 1;
}

static int l_read_output_bit(lua_State *L)
{
    uint8_t value;
    int rc = wmx3c_read_output_bit(device(L), number(L, 2), number(L, 3), &value);
    if (rc) return failure(L, rc);
    lua_pushboolean(L, value);
    return 1;
}

static int l_write_output_bit(lua_State *L)
{
    return result(L, wmx3c_write_output_bit(device(L), number(L, 2), number(L, 3), boolean(L, 4)));
}

static int l_read_input_byte(lua_State *L)
{
    uint8_t value;
    int rc = wmx3c_read_input_byte(device(L), number(L, 2), &value);
    if (rc) return failure(L, rc);
    lua_pushinteger(L, value);
    return 1;
}

static int l_read_output_byte(lua_State *L)
{
    uint8_t value;
    int rc = wmx3c_read_output_byte(device(L), number(L, 2), &value);
    if (rc) return failure(L, rc);
    lua_pushinteger(L, value);
    return 1;
}

static int l_write_output_byte(lua_State *L)
{
    uint32_t value = number(L, 3);
    luaL_argcheck(L, value <= UINT8_MAX, 3, "expected byte");
    return result(L, wmx3c_write_output_byte(device(L), number(L, 2), (uint8_t)value));
}

static int l_log_start(lua_State *L)
{
    return result(L, wmx3c_log_start(device(L), number(L, 2), number(L, 3)));
}

static int l_log_stop(lua_State *L)
{
    return result(L, wmx3c_log_stop(device(L)));
}

static int l_log_close(lua_State *L)
{
    return result(L, wmx3c_log_close(device(L)));
}

static int sleep_ms(lua_State *L)
{
    uint32_t ms = number(L, 1);
    luaL_argcheck(L, ms <= 60000, 1, "expected 0..60000 milliseconds");
#ifdef _WIN32
    Sleep(ms);
#else
    struct timespec delay = {ms / 1000, (long)(ms % 1000) * 1000000};
    while (nanosleep(&delay, &delay) && errno == EINTR) {}
#endif
    return 0;
}

static const luaL_Reg methods[] = {
    {"close", close_device},
    {"start_communication", l_start_communication},
    {"stop_communication", l_stop_communication},
    {"get_status", get_status},
    {"get_axis_status", get_axis_status},
    {"set_servo", l_set_servo},
    {"clear_axis_alarm", l_clear_axis_alarm},
    {"clear_amp_alarm", l_clear_amp_alarm},
    {"home", l_home},
    {"move_absolute", l_move_absolute},
    {"move_relative", l_move_relative},
    {"jog", l_jog},
    {"pause", l_pause},
    {"resume", l_resume},
    {"stop", l_stop},
    {"wait", l_wait},
    {"read_input_bit", l_read_input_bit},
    {"read_output_bit", l_read_output_bit},
    {"write_output_bit", l_write_output_bit},
    {"read_input_byte", l_read_input_byte},
    {"read_output_byte", l_read_output_byte},
    {"write_output_byte", l_write_output_byte},
    {"log_start", l_log_start},
    {"log_read", log_read},
    {"log_stop", l_log_stop},
    {"log_close", l_log_close},
    {NULL, NULL}
};

static const luaL_Reg module[] = {
    {"abi_version", abi_version},
    {"error_message", error_message},
    {"open", open_device},
    {"sleep_ms", sleep_ms},
    {NULL, NULL}
};

#ifdef _WIN32
__declspec(dllexport)
#endif
int luaopen_wmx3c_lua(lua_State *L)
{
    luaL_checkversion(L);
    if (wmx3c_abi_version() != WMX3C_ABI_VERSION)
        return luaL_error(L, "incompatible wmx3c ABI");
    luaL_newmetatable(L, DEVICE);
    luaL_newlib(L, methods);
    lua_setfield(L, -2, "__index");
    lua_pushcfunction(L, close_device);
    lua_setfield(L, -2, "__close");
    lua_pushcfunction(L, close_device);
    lua_setfield(L, -2, "__gc");
    lua_pushliteral(L, DEVICE);
    lua_setfield(L, -2, "__metatable");
    lua_pop(L, 1);

    luaL_newlib(L, module);
    integer_field(L, "ABI_VERSION", WMX3C_ABI_VERSION);
    integer_field(L, "WAIT_TIMEOUT", WMX3C_WAIT_TIMEOUT);
    integer_field(L, "ENGINE_COMMUNICATING", WMX3C_ENGINE_COMMUNICATING);
    integer_field(L, "AXIS_IDLE", WMX3C_AXIS_IDLE);
    integer_field(L, "OPEN_ALLOW_HARDWARE", WMX3C_OPEN_ALLOW_HARDWARE);
    integer_field(L, "OPEN_KEEP_ENGINE", WMX3C_OPEN_KEEP_ENGINE);
    return 1;
}
