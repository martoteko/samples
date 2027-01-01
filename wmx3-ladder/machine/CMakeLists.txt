cmake_minimum_required(VERSION 3.21)
project(wmx3_ladder_machine LANGUAGES CXX)

if(DEFINED ENV{WMX3_ROOT})
    set(default_sdk "$ENV{WMX3_ROOT}")
elseif(WIN32)
    set(default_sdk "$ENV{ProgramFiles}/SoftServo/WMX3_37u0")
else()
    set(default_sdk "/opt/wmx3")
endif()
file(TO_CMAKE_PATH "${default_sdk}" default_sdk)
set(WMX3_ROOT "${default_sdk}" CACHE PATH "WMX3 SDK directory containing include and lib")
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release)
endif()

add_executable(machine main.cpp)
target_compile_features(machine PRIVATE cxx_std_17)
target_include_directories(machine SYSTEM PRIVATE "${WMX3_ROOT}/include")
set(lib "${WMX3_ROOT}/lib")
if(WIN32)
    target_link_libraries(machine PRIVATE "${lib}/CoreMotionApi.lib" "${lib}/EventApi.lib" "${lib}/UserMemoryApi.lib"
        "${lib}/WMX3Api.lib" "${lib}/IMDll.lib" legacy_stdio_definitions legacy_stdio_wide_specifiers)
    target_link_options(machine PRIVATE /STACK:8388608)  # As in the other samples.
    add_custom_command(TARGET machine POST_BUILD COMMAND "${CMAKE_COMMAND}" -E copy_if_different
        "${lib}/IMDll.dll" "$<TARGET_FILE_DIR:machine>" VERBATIM)
else()
    find_package(Threads REQUIRED)
    target_compile_options(machine PRIVATE -Wall -Wextra)
    target_link_libraries(machine PRIVATE "-L${lib}" coremotionapi eventapi usermemoryapi wmx3api imdll
        Threads::Threads ${CMAKE_DL_LIBS} rt "-Wl,-rpath,${lib}")
endif()
