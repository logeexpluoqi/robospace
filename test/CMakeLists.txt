# robospace unit tests: GoogleTest + GoogleMock
#
# Usage:
#   cmake -S . -B build -DROBOSPACE_BUILD_TESTS=ON
#   cmake --build build
#   ctest --test-dir build --output-on-failure
#
# Coverage:
#   cmake -S . -B build -DROBOSPACE_ENABLE_COVERAGE=ON
#   cmake --build build && ctest --test-dir build
#   cmake --build build --target cov-report
#
# Offline: point CMake at a pre-fetched googletest source tree
#   -DFETCHCONTENT_SOURCE_DIR_GOOGLETEST=/path/to/googletest
# or disable the tests entirely: -DROBOSPACE_BUILD_TESTS=OFF

include(FetchContent)

option(ROBOSPACE_GTEST_FETCH "系统未安装 GoogleTest 时通过 FetchContent 下载" ON)
set(ROBOSPACE_GTEST_URL
    "https://github.com/google/googletest/archive/refs/tags/v1.15.2.tar.gz"
    CACHE STRING "GoogleTest 源码包地址")
set(ROBOSPACE_GTEST_URL_HASH
    "SHA256=7b42b4d6ed48810c5362c265a17faebe90dc2373c885e5216439d37927f02926"
    CACHE STRING "GoogleTest 源码包校验值")

find_package(GTest QUIET)

if(GTest_FOUND)
    message(STATUS "robospace tests: 使用系统安装的 GoogleTest")
else()
    if(NOT ROBOSPACE_GTEST_FETCH)
        message(FATAL_ERROR "未找到 GoogleTest，且 ROBOSPACE_GTEST_FETCH=OFF")
    endif()
    message(STATUS "robospace tests: 通过 FetchContent 获取 GoogleTest")
    set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
    set(BUILD_GMOCK ON CACHE BOOL "" FORCE)
    set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
    FetchContent_Declare(googletest
        URL ${ROBOSPACE_GTEST_URL}
        URL_HASH ${ROBOSPACE_GTEST_URL_HASH}
        DOWNLOAD_EXTRACT_TIMESTAMP TRUE)
    FetchContent_MakeAvailable(googletest)
endif()

set(ROBOSPACE_TEST_SOURCES
    robomath_test.cpp
    robolink_test.cpp
    robolink_stdh_test.cpp
    robokinematic_test.cpp
    kinematics_test.cpp
    ik_test.cpp
    robotensor_test.cpp
    robot_arm6_test.cpp
    robot_arm3_test.cpp
    robot_prismatic_test.cpp
    robot_arm7_test.cpp
    real_robot_test.cpp
    sweep_test.cpp
    contract_test.cpp
    precision_test.cpp
    algorithm_swap_test.cpp
)

add_executable(robospace_tests ${ROBOSPACE_TEST_SOURCES})

target_link_libraries(robospace_tests PRIVATE
    robospace
    GTest::gtest
    GTest::gmock
    GTest::gtest_main
)

target_compile_options(robospace_tests PRIVATE -Wall -Wextra)

# real_robot_test.cpp includes demo/demo_models.h so that the tests verify the SAME parameter tables
# and the same point-to-point motion the demo programs and the MuJoCo exporter use (single source of
# truth: a typo in a real robot's DH table cannot pass the tests while the demos still use it).
target_include_directories(robospace_tests PRIVATE ${CMAKE_SOURCE_DIR}/demo)

if(ROBOSPACE_ENABLE_COVERAGE)
    target_compile_options(robospace_tests PRIVATE --coverage -O0 -g)
    target_link_options(robospace_tests PRIVATE --coverage)
    message(STATUS "robospace tests: 已开启覆盖率插桩（--coverage）")

    # Coverage report: use gcovr when available, otherwise fall back to the bundled
    # script based on gcov JSON output.
    # Note: rebuilding changes the checksum of the executable, so stale *.gcda files
    #       must be removed before running the tests again, otherwise libgcov reports
    #       "overwriting an existing profile data". The simplest approach is a fresh build
    #       directory, or: find <build> -name '*.gcda' -delete
    find_program(GCOVR_EXECUTABLE gcovr)
    if(GCOVR_EXECUTABLE)
        add_custom_target(cov-report
            COMMAND ${GCOVR_EXECUTABLE} --root ${CMAKE_SOURCE_DIR}/robospace
                    --filter ${CMAKE_SOURCE_DIR}/robospace
                    --print-summary --fail-under-line 80
                    --txt --txt-filename ${CMAKE_BINARY_DIR}/coverage.txt
                    --html-details ${CMAKE_BINARY_DIR}/coverage.html
            COMMENT "生成覆盖率报告（gcovr）")
    else()
        add_custom_target(cov-report
            COMMAND ${CMAKE_COMMAND} -E env
                    GCOV=${CMAKE_CXX_COMPILER} ${Python3_EXECUTABLE}
                    ${CMAKE_CURRENT_SOURCE_DIR}/gcov_report.py
                    --build-dir ${CMAKE_BINARY_DIR}
                    --source-dir ${CMAKE_SOURCE_DIR}
                    --out ${CMAKE_BINARY_DIR}/coverage.txt
                    --uncovered --fail-under 80
            COMMENT "生成覆盖率报告（gcov JSON 回退模式）")
    endif()
endif()

include(GoogleTest)
gtest_discover_tests(robospace_tests
    DISCOVERY_TIMEOUT 60
    PROPERTIES LABELS "unit")
