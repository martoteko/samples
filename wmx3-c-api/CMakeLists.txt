cmake_minimum_required(VERSION 3.21)
project(wmx3c VERSION 1.0.0 LANGUAGES C CXX)

include(GNUInstallDirs)
include(CTest)

if(DEFINED ENV{WMX3_ROOT})
    set(default_sdk "$ENV{WMX3_ROOT}")
elseif(WIN32)
    set(default_sdk "$ENV{ProgramFiles}/SoftServo/WMX3")
else()
    set(default_sdk "/opt/wmx3")
endif()
set(WMX3_ROOT "${default_sdk}" CACHE PATH "WMX3 SDK directory containing include and lib")
if(NOT EXISTS "${WMX3_ROOT}/include/WMX3Api.h")
    message(FATAL_ERROR "WMX3Api.h not found under ${WMX3_ROOT}/include. Set -DWMX3_ROOT=<SDK path>.")
endif()

if(WIN32)
    if(NOT MSVC OR NOT CMAKE_SIZEOF_VOID_P EQUAL 8)
        message(FATAL_ERROR "Use an x64 Visual Studio toolchain for the WMX3 SDK.")
    endif()
    # Keep test executables next to wmx3c.dll and IMDll.dll.
    set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}")
endif()

add_library(wmx3c SHARED src/wmx3c.cpp)
target_compile_features(wmx3c PRIVATE cxx_std_17)
target_compile_definitions(wmx3c PRIVATE WMX3C_BUILD)
target_include_directories(wmx3c PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
    "$<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>")
target_include_directories(wmx3c SYSTEM PRIVATE "${WMX3_ROOT}/include")
set_target_properties(wmx3c PROPERTIES
    VERSION "${PROJECT_VERSION}"
    SOVERSION "${PROJECT_VERSION_MAJOR}"
    CXX_VISIBILITY_PRESET hidden
    VISIBILITY_INLINES_HIDDEN YES)

set(sdk_lib "${WMX3_ROOT}/lib")
if(WIN32)
    target_link_libraries(wmx3c PRIVATE
        "${sdk_lib}/CoreMotionApi.lib" "${sdk_lib}/IOApi.lib" "${sdk_lib}/LogApi.lib"
        "${sdk_lib}/WMX3Api.lib" "${sdk_lib}/IMDll.lib"
        legacy_stdio_definitions legacy_stdio_wide_specifiers)
    add_custom_command(TARGET wmx3c POST_BUILD
        COMMAND "${CMAKE_COMMAND}" -E copy_if_different
            "${sdk_lib}/IMDll.dll" "$<TARGET_FILE_DIR:wmx3c>"
        VERBATIM)
elseif(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    find_package(Threads REQUIRED)
    # libimdll.so has no SONAME. Avoid embedding an absolute DT_NEEDED path.
    add_library(wmx3c_imdll SHARED IMPORTED)
    set_target_properties(wmx3c_imdll PROPERTIES
        IMPORTED_LOCATION "${sdk_lib}/libimdll.so" IMPORTED_NO_SONAME YES)
    target_link_libraries(wmx3c PRIVATE
        "${sdk_lib}/libcoremotionapi.a" "${sdk_lib}/libioapi.a" "${sdk_lib}/liblogapi.a"
        "${sdk_lib}/libwmx3api.a" wmx3c_imdll Threads::Threads ${CMAKE_DL_LIBS} rt)

    # The SDK archives contain default-visibility C++ symbols.
    set(exports "${CMAKE_CURRENT_BINARY_DIR}/wmx3c.map")
    file(GENERATE OUTPUT "${exports}" CONTENT "{ global: wmx3c_*; local: *; };\n")
    target_link_options(wmx3c PRIVATE "LINKER:--version-script=${exports}" "LINKER:--no-undefined")
    set_property(TARGET wmx3c APPEND PROPERTY LINK_DEPENDS "${exports}")
else()
    message(FATAL_ERROR "WMX3 requires Linux or Windows.")
endif()

install(TARGETS wmx3c)
install(FILES include/wmx3c.h DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}")

if(BUILD_TESTING)
    add_subdirectory(tests)
endif()

add_executable(wmx3c_all_apis examples/all_apis.c)
target_compile_features(wmx3c_all_apis PRIVATE c_std_11)
target_link_libraries(wmx3c_all_apis PRIVATE wmx3c)

# Recheck call sites when either the public API or the example changes.
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
    include/wmx3c.h examples/all_apis.c)
file(READ include/wmx3c.h header)
file(READ examples/all_apis.c example)
string(REGEX MATCHALL "WMX3C_CALL[ \t\r\n]+wmx3c_[a-z0-9_]+" declarations "${header}")
if(NOT declarations)
    message(FATAL_ERROR "No wmx3c API declarations found")
endif()
foreach(declaration IN LISTS declarations)
    string(REGEX MATCH "wmx3c_[a-z0-9_]+" function_name "${declaration}")
    if(NOT example MATCHES "${function_name}[ \t\r\n]*[(]")
        message(FATAL_ERROR "Missing call to ${function_name} in examples/all_apis.c")
    endif()
endforeach()
list(LENGTH declarations api_count)
message(STATUS "all_apis.c covers ${api_count} public declarations")

option(WMX3C_BUILD_LUA "Build the Lua 5.4 module" OFF)
if(WMX3C_BUILD_LUA)
    add_subdirectory(bindings/lua)
endif()

option(WMX3C_LABVIEW "Build the LabVIEW Simulation adapter" OFF)
if(WMX3C_LABVIEW)
    add_subdirectory(labview)
endif()
