cmake_minimum_required(VERSION 3.20)
project(truckpilot_plugin LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_SIZEOF_VOID_P EQUAL 8)
    message(FATAL_ERROR "truckpilot.dll must be built for 64-bit Windows (use -A x64)")
endif()

# Static MSVC runtime so users don't need the VC++ redistributable.
set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")

set(SCS_SDK_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../third_party/scs_sdk_1_17/include")

add_library(truckpilot SHARED
    src/truckpilot_plugin.cpp
    src/truckpilot_shared.h
    src/truckpilot.def
)
target_include_directories(truckpilot PRIVATE "${SCS_SDK_DIR}" src)
target_compile_definitions(truckpilot PRIVATE NOMINMAX _CRT_SECURE_NO_WARNINGS)
target_compile_options(truckpilot PRIVATE /W4 /permissive-)
set_target_properties(truckpilot PROPERTIES OUTPUT_NAME "truckpilot" PREFIX "")

# Fake game harness: loads the DLL like ETS2 and checks the shared-memory contract.
add_executable(fake_game tests/fake_game.cpp)
target_include_directories(fake_game PRIVATE "${SCS_SDK_DIR}" src)
target_compile_definitions(fake_game PRIVATE NOMINMAX _CRT_SECURE_NO_WARNINGS)
target_compile_options(fake_game PRIVATE /W4 /permissive-)
add_dependencies(fake_game truckpilot)
