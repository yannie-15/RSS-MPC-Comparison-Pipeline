cmake_minimum_required(VERSION 3.20)

project(rss_ocp_qcqp LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(RSS_BUILD_TESTS "Build the standalone tests" ON)

set(RSS_VENDOR_PREFIX "${CMAKE_CURRENT_SOURCE_DIR}/vendor/install" CACHE PATH
    "Prefix containing the MSVC-built HPIPM and BLASFEO libraries")

find_path(HPIPM_INCLUDE_DIR hpipm_d_ocp_qcqp.h
    PATHS "${RSS_VENDOR_PREFIX}/include" NO_DEFAULT_PATH REQUIRED)
find_library(HPIPM_LIBRARY NAMES hpipm
    PATHS "${RSS_VENDOR_PREFIX}/lib" NO_DEFAULT_PATH REQUIRED)
find_library(BLASFEO_LIBRARY NAMES blasfeo
    PATHS "${RSS_VENDOR_PREFIX}/lib" NO_DEFAULT_PATH REQUIRED)

add_library(rss_ocp_qcqp STATIC
    src/ocp_builder.cpp
    src/hpipm_solver.cpp
    src/planner.cpp)

target_include_directories(rss_ocp_qcqp
    PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include"
    PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src" "${HPIPM_INCLUDE_DIR}")

target_link_libraries(rss_ocp_qcqp PRIVATE "${HPIPM_LIBRARY}" "${BLASFEO_LIBRARY}")

if(MSVC)
    target_compile_options(rss_ocp_qcqp PRIVATE /W4 /permissive- /EHsc)
    target_compile_definitions(rss_ocp_qcqp PRIVATE _CRT_SECURE_NO_WARNINGS)
else()
    target_compile_options(rss_ocp_qcqp PRIVATE -Wall -Wextra -Wpedantic)
endif()

add_executable(rss_ocp_qcqp_demo examples/paper_demo.cpp)
target_link_libraries(rss_ocp_qcqp_demo PRIVATE rss_ocp_qcqp)

if(RSS_BUILD_TESTS)
    enable_testing()
    add_executable(rss_ocp_qcqp_tests tests/planner_tests.cpp)
    target_link_libraries(rss_ocp_qcqp_tests PRIVATE rss_ocp_qcqp)
    add_test(NAME rss_ocp_qcqp_tests COMMAND rss_ocp_qcqp_tests)
    add_test(NAME rss_ocp_qcqp_100_step_demo COMMAND rss_ocp_qcqp_demo)
endif()
