cmake_minimum_required(VERSION 3.10)

project(robospace)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_C_STANDARD 11)

message(STATUS "CMake version: ${CMAKE_VERSION}")
message(STATUS "CMake Platform: ${CMAKE_SYSTEM_NAME}")
message(STATUS "CMake Generator: ${CMAKE_GENERATOR}")
message(STATUS "CMake Build Type: ${CMAKE_BUILD_TYPE}")
message(STATUS "C++ Standard: ${CMAKE_CXX_STANDARD}")
message(STATUS "C Standard: ${CMAKE_C_STANDARD}")
message(STATUS "CMake C++ Compiler: ${CMAKE_CXX_COMPILER}")
message(STATUS "CMake C Compiler: ${CMAKE_C_COMPILER}")
message(STATUS "Project name: ${PROJECT_NAME}")

option(CMAKE_EXPERIMENTAL_COMPILE_CACHE "Enable compile cache" ON)

# Unit test and coverage switches
option(ROBOSPACE_BUILD_TESTS "Build robospace unit tests (GoogleTest)" ON)
option(ROBOSPACE_ENABLE_COVERAGE "Build tests with gcov coverage instrumentation" OFF)
option(ROBOSPACE_BUILD_DEMO "Build the standalone demo programs in demo/" ON)

find_package(Python3 COMPONENTS Interpreter QUIET)

# Standalone demonstration programs. Each ROBOT gets its own self-contained file with a main(), so
# they are listed explicitly instead of being globbed (globbing would collect several main()
# functions into a single target). Every model is a real, published robot:
#   demo_ur5        Universal Robots UR5                (6R,  pose task)
#   demo_iiwa7      KUKA LBR iiwa 7 R800                (7R,  pose task) + its first 3 joints
#   demo_puma560    Unimation PUMA 560                  (6R,  standard DH -> MDH)
#   demo_scara      AdeptOne SCARA                      (RRPR, position task)
#   demo_cartesian  three-axis cartesian robot          (3 prismatic, position task)
# The models themselves live in demo/demo_models.h (single source of truth, shared with mj_export),
# and the shared presentation / motion running code lives in demo/demo_runner.h.
# demo/robot/ holds one MuJoCo MJCF description per robot type and demo/mujoco/ the Python
# renderer that consumes it, plus demo/run_demo.py (the cross-platform entry point) and
# demo/pyproject.toml (the uv managed Python environment); none of them are compiled here.
set(DEMO_PROGRAMS
    demo_ur5
    demo_iiwa7
    demo_puma560
    demo_scara
    demo_cartesian
)

add_subdirectory(robospace)

if(ROBOSPACE_BUILD_DEMO)
    # One teaching executable per robot type (demo/<name>.cpp). They depend on the
    # header-only robospace library only; that target already exports the include
    # directories of robospace/ and of the bundled Eigen under 3rd/.
    foreach(demo ${DEMO_PROGRAMS})
        add_executable(${demo} ${CMAKE_SOURCE_DIR}/demo/${demo}.cpp)
        target_link_libraries(${demo} PRIVATE robospace)
    endforeach()

    # Exports the modified DH models and the inverse-kinematics trajectories that
    # demo/mujoco/ consumes, so the visualisation always shows the library's own
    # kinematics rather than a second hand-written model.
    if(EXISTS ${CMAKE_SOURCE_DIR}/demo/mj_export.cpp)
        add_executable(mj_export ${CMAKE_SOURCE_DIR}/demo/mj_export.cpp)
        target_link_libraries(mj_export PRIVATE robospace)
    endif()
endif()

if(ROBOSPACE_BUILD_TESTS)
    enable_testing()
    add_subdirectory(test)
endif()
