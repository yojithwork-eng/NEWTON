cmake_minimum_required(VERSION 3.20)
project(NEWTON VERSION 1.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

option(NEWTON_BUILD_APP "Build the raylib sandbox (needs network for first configure)" ON)

# ---------------------------------------------------------------------------
# Physics library: pure C++, no graphics dependency. Tests and benchmarks link
# only against this, so they run headless.
# ---------------------------------------------------------------------------
add_library(newton_physics
    src/physics/World.cpp
    src/physics/Scenarios.cpp
)
target_include_directories(newton_physics PUBLIC include)
if(MSVC)
    target_compile_options(newton_physics PRIVATE /W4)
else()
    target_compile_options(newton_physics PRIVATE -Wall -Wextra -Wpedantic)
endif()

# ---------------------------------------------------------------------------
# Interactive sandbox (raylib is used for rendering + input only).
# ---------------------------------------------------------------------------
if(NEWTON_BUILD_APP)
    include(FetchContent)
    set(BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
    set(BUILD_GAMES OFF CACHE BOOL "" FORCE)
    FetchContent_Declare(raylib
        GIT_REPOSITORY https://github.com/raysan5/raylib.git
        GIT_TAG 5.5
        GIT_SHALLOW TRUE)
    FetchContent_MakeAvailable(raylib)

    add_executable(newton_sandbox src/app/main.cpp)
    target_link_libraries(newton_sandbox PRIVATE newton_physics raylib)
    if(MINGW)
        # Static runtime so the .exe runs without MinGW DLLs on PATH.
        target_link_options(newton_sandbox PRIVATE -static)
    endif()
endif()

# ---------------------------------------------------------------------------
# Tests, benchmark and numerical experiment (headless).
# ---------------------------------------------------------------------------
enable_testing()
add_executable(newton_tests tests/test_main.cpp)
target_link_libraries(newton_tests PRIVATE newton_physics)
add_test(NAME newton_tests COMMAND newton_tests)

add_executable(newton_bench benchmarks/bench.cpp)
target_link_libraries(newton_bench PRIVATE newton_physics)

add_executable(newton_oscillator benchmarks/oscillator.cpp)
target_link_libraries(newton_oscillator PRIVATE newton_physics)

if(MINGW)
    foreach(t newton_tests newton_bench newton_oscillator)
        target_link_options(${t} PRIVATE -static)
    endforeach()
endif()
