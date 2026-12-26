find_package(Lua 5.4 EXACT REQUIRED)
add_library(wmx3c_lua MODULE wmx3c_lua.c)
target_compile_features(wmx3c_lua PRIVATE c_std_11)
target_include_directories(wmx3c_lua PRIVATE "${LUA_INCLUDE_DIR}")
target_link_libraries(wmx3c_lua PRIVATE wmx3c)
set_target_properties(wmx3c_lua PROPERTIES PREFIX ""
    LIBRARY_OUTPUT_DIRECTORY "${PROJECT_BINARY_DIR}")
# Linux resolves the Lua API in the interpreter. Windows needs its import library.
if(WIN32)
    target_link_libraries(wmx3c_lua PRIVATE ${LUA_LIBRARIES})
endif()
if(BUILD_TESTING)
    find_program(LUA_EXECUTABLE NAMES lua5.4 lua54 lua REQUIRED)
    add_test(NAME lua_contract COMMAND "${LUA_EXECUTABLE}"
        "${CMAKE_CURRENT_SOURCE_DIR}/tests/contract.lua"
        "$<TARGET_FILE:wmx3c_lua>" "${PROJECT_SOURCE_DIR}/include/wmx3c.h"
        "${CMAKE_CURRENT_SOURCE_DIR}/examples/all_apis.lua")
endif()
