cmake_minimum_required(VERSION 3.16)
project(lifelong LANGUAGES CXX CUDA)

if(POLICY CMP0167)
    cmake_policy(SET CMP0167 OLD)
endif()
if(POLICY CMP0148)
    cmake_policy(SET CMP0148 OLD)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_CUDA_STANDARD 17)
set(CMAKE_CUDA_STANDARD_REQUIRED ON)
set(CMAKE_CUDA_EXTENSIONS OFF)

set(ENABLE_CUDA_ACCEL ON CACHE BOOL "Enable CUDA-accelerated search kernels" FORCE)
if(NOT ENABLE_CUDA_ACCEL)
    message(FATAL_ERROR
        "This repository requires CUDA acceleration. "
        "ENABLE_CUDA_ACCEL must remain ON.")
endif()

set(LORR_CUDA_ARCHITECTURES "86" CACHE STRING
    "CUDA SM architectures for search kernels. Default matches the competition A10G GPU.")
if(LORR_CUDA_ARCHITECTURES)
    set(CMAKE_CUDA_ARCHITECTURES "${LORR_CUDA_ARCHITECTURES}")
endif()

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "RELEASE")
endif()

include_directories("inc")
include_directories("default_planner")
include_directories("python/common")

file(GLOB SOURCES "src/*.cpp" "default_planner/*.cpp")
file(GLOB DEFAULT_PLANNER_SOURCES "default_planner/*.cpp")
file(GLOB PY_BRIDGE_SOURCES "python/common/*.cpp")
list(FILTER SOURCES EXCLUDE REGEX
    ".*/combined_track_planner_(local_cluster|windowed_subset|epibt_macro_repair|huge_instance_route|huge_instance_pipeline)\\.cpp$")

set_source_files_properties(
    default_planner/pibt.cpp
    PROPERTIES COMPILE_OPTIONS "-Wno-return-type")
set_source_files_properties(
    python/common/pyExecutor.cpp
    python/common/pyMAPFPlanner.cpp
    python/common/pyTaskScheduler.cpp
    src/driver.cpp
    tests/python_interface_test.cpp
    PROPERTIES COMPILE_OPTIONS "-Wno-attributes")

# Find Boost
add_definitions(-DBOOST_LOG_DYN_LINK)
# Prefer distro-installed Boost over ad-hoc /usr/local CMake packages by
# default. Local benchmark hosts can override this when the system Boost.Log
# build is not usable, without changing protected logger code.
set(LORR_BOOST_ROOT "" CACHE PATH "Optional Boost root override")
set(Boost_NO_BOOST_CMAKE ON)
if(LORR_BOOST_ROOT)
    set(BOOST_ROOT "${LORR_BOOST_ROOT}")
    set(BOOST_INCLUDEDIR "${LORR_BOOST_ROOT}/include")
    set(BOOST_LIBRARYDIR "${LORR_BOOST_ROOT}/lib")
    set(Boost_NO_SYSTEM_PATHS ON)
elseif(EXISTS "/usr/lib/x86_64-linux-gnu/libboost_log.so")
    set(BOOST_INCLUDEDIR "/usr/include")
    set(BOOST_LIBRARYDIR "/usr/lib/x86_64-linux-gnu")
endif()
find_package(Boost 1.49.0 REQUIRED COMPONENTS program_options system filesystem log log_setup)
if(LORR_BOOST_ROOT)
    list(FILTER Boost_LIBRARIES EXCLUDE REGEX "libboost_regex")
elseif(Boost_INCLUDE_DIRS STREQUAL "/usr/include")
    # GCC searches /usr/local/include before /usr/include by default. Use a
    # Boost-only shim so distro Boost headers match distro Boost libraries
    # without moving all of /usr/include ahead of libstdc++ include_next paths.
    set(LORR_SYSTEM_BOOST_INCLUDE_SHIM "${CMAKE_BINARY_DIR}/system_boost_include")
    file(MAKE_DIRECTORY "${LORR_SYSTEM_BOOST_INCLUDE_SHIM}")
    file(REMOVE "${LORR_SYSTEM_BOOST_INCLUDE_SHIM}/boost")
    execute_process(
        COMMAND "${CMAKE_COMMAND}" -E create_symlink
                "/usr/include/boost"
                "${LORR_SYSTEM_BOOST_INCLUDE_SHIM}/boost")
    include_directories(SYSTEM BEFORE "${LORR_SYSTEM_BOOST_INCLUDE_SHIM}")
endif()
include_directories(SYSTEM BEFORE ${Boost_INCLUDE_DIRS})

find_package(CUDAToolkit REQUIRED)

file(GLOB CUDA_SOURCES CONFIGURE_DEPENDS "cuda/*.cu" "cuda/*.cpp")

if(CUDA_SOURCES)
    add_library(lorr_cuda_accel STATIC ${CUDA_SOURCES})
    set_target_properties(lorr_cuda_accel PROPERTIES
        CUDA_STANDARD 17
        CUDA_STANDARD_REQUIRED ON
        CUDA_SEPARABLE_COMPILATION ON
        POSITION_INDEPENDENT_CODE ON
    )
    target_include_directories(lorr_cuda_accel PUBLIC
        "${CMAKE_CURRENT_SOURCE_DIR}/inc"
        "${CMAKE_CURRENT_SOURCE_DIR}/cuda"
    )
    target_link_libraries(lorr_cuda_accel PUBLIC CUDA::cudart)
    target_compile_definitions(lorr_cuda_accel PUBLIC LORR_USE_CUDA=1)
else()
    add_library(lorr_cuda_accel INTERFACE)
    target_include_directories(lorr_cuda_accel INTERFACE
        "${CMAKE_CURRENT_SOURCE_DIR}/inc"
        "${CMAKE_CURRENT_SOURCE_DIR}/cuda"
    )
    target_link_libraries(lorr_cuda_accel INTERFACE CUDA::cudart)
    target_compile_definitions(lorr_cuda_accel INTERFACE LORR_USE_CUDA=1)
endif()

message(STATUS
    "CUDA acceleration is required and enabled. "
    "CMAKE_CUDA_ARCHITECTURES=${CMAKE_CUDA_ARCHITECTURES}")

# pybind11 is a required dependency for Start-Kit v3.1.0 Python component support.
find_package(pybind11 REQUIRED)

# Build the MAPF Python module (loadable .so for standalone Python scripts).
pybind11_add_module(MAPF "./src/Grid.cpp" "./src/States.cpp" "./python/common/MAPFbinding.cpp")
target_compile_definitions(MAPF PRIVATE MAPF_SHARED_MODULE)

add_executable(lifelong ${PY_BRIDGE_SOURCES} ${SOURCES})
target_link_libraries(lifelong PRIVATE pybind11::embed ${Boost_LIBRARIES} lorr_cuda_accel)

if(COPY_PY_PATH_CONFIG)
    file(COPY "config.json" DESTINATION ${CMAKE_BINARY_DIR})
endif()

add_custom_target(clean_all
    COMMAND ${CMAKE_BUILD_TOOL} clean
    COMMAND ${CMAKE_COMMAND} -E remove ${CMAKE_BINARY_DIR}/CMakeCache.txt
    COMMAND ${CMAKE_COMMAND} -E remove ${CMAKE_BINARY_DIR}/lifelong
    COMMAND ${CMAKE_COMMAND} -E remove_directory ${CMAKE_BINARY_DIR}/build
    COMMAND ${CMAKE_COMMAND} -E remove ${CMAKE_BINARY_DIR}/*.so
)

set_directory_properties(PROPERTIES ADDITIONAL_MAKE_CLEAN_FILES
    "${CMAKE_BINARY_DIR}/lifelong;
     ${CMAKE_BINARY_DIR}/build;
     ${CMAKE_BINARY_DIR}/*.so"
)

option(BUILD_TESTS "Build planner tests" ON)
if(BUILD_TESTS)
    enable_testing()

    add_executable(multi_step_plan_test
        tests/multi_step_plan_test.cpp
        src/Profile.cpp
        ${DEFAULT_PLANNER_SOURCES}
    )
    target_link_libraries(multi_step_plan_test PRIVATE ${Boost_LIBRARIES} lorr_cuda_accel)
    add_test(NAME multi_step_plan_test COMMAND multi_step_plan_test)

    add_executable(delay_generator_test
        tests/delay_generator_test.cpp
        src/DelayGenerator.cpp
        src/Profile.cpp
        src/common.cpp
    )
    target_link_libraries(delay_generator_test PRIVATE ${Boost_LIBRARIES} lorr_cuda_accel)
    add_test(NAME delay_generator_test COMMAND delay_generator_test)

    # Python interface test needs all sources + bridge sources + pybind11::embed.
    set(TEST_SOURCES ${SOURCES})
    list(FILTER TEST_SOURCES EXCLUDE REGEX ".*driver\\.cpp")
    add_executable(python_interface_test
        tests/python_interface_test.cpp
        ${PY_BRIDGE_SOURCES}
        ${TEST_SOURCES}
    )
    target_link_libraries(python_interface_test PRIVATE pybind11::embed ${Boost_LIBRARIES} lorr_cuda_accel)
    add_test(NAME python_interface_test COMMAND python_interface_test
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
    set_tests_properties(python_interface_test PROPERTIES
        ENVIRONMENT "LD_LIBRARY_PATH=/lib/x86_64-linux-gnu:/usr/lib/x86_64-linux-gnu:/usr/local/cuda-12.6/lib64")

    add_executable(combined_scheduler_regression_test
        tests/combined_scheduler_regression_test.cpp
    )
    add_test(NAME combined_scheduler_regression_test COMMAND combined_scheduler_regression_test)

    add_executable(combined_profile_gate_test
        tests/combined_profile_gate_test.cpp
        src/combined_track_profile.cpp
    )
    add_test(NAME combined_profile_gate_test COMMAND combined_profile_gate_test)

    add_executable(astar_unreachable_regression_test
        tests/astar_unreachable_regression_test.cpp
        src/combined_track_guidance.cpp
        src/Profile.cpp
    )
    target_link_libraries(astar_unreachable_regression_test PRIVATE ${Boost_LIBRARIES} lorr_cuda_accel)
    add_test(NAME astar_unreachable_regression_test COMMAND astar_unreachable_regression_test)

    add_executable(combined_executor_idle_regression_test
        tests/combined_executor_idle_regression_test.cpp
        src/Executor.cpp
        src/combined_track_executor.cpp
        src/combined_track_profile.cpp
        src/combined_track_guidance.cpp
        src/Profile.cpp
        default_planner/default_executor.cpp
    )
    target_link_libraries(combined_executor_idle_regression_test PRIVATE ${Boost_LIBRARIES} lorr_cuda_accel)
    add_test(NAME combined_executor_idle_regression_test COMMAND combined_executor_idle_regression_test)

    add_executable(combined_cuda_static_path_test
        tests/combined_cuda_static_path_test.cpp
        src/combined_track_guidance.cpp
        src/Profile.cpp
    )
    target_link_libraries(combined_cuda_static_path_test PRIVATE ${Boost_LIBRARIES} lorr_cuda_accel)
    add_test(NAME combined_cuda_static_path_test COMMAND combined_cuda_static_path_test)

    add_executable(combined_cuda_guided_scheduler_test
        tests/combined_cuda_guided_scheduler_test.cpp
        src/combined_track_guidance.cpp
        src/Profile.cpp
    )
    target_link_libraries(combined_cuda_guided_scheduler_test PRIVATE ${Boost_LIBRARIES} lorr_cuda_accel)
    add_test(NAME combined_cuda_guided_scheduler_test COMMAND combined_cuda_guided_scheduler_test)

    add_executable(combined_cuda_guided_planner_test
        tests/combined_cuda_guided_planner_test.cpp
        src/combined_track_guidance.cpp
        src/Profile.cpp
    )
    target_link_libraries(combined_cuda_guided_planner_test PRIVATE ${Boost_LIBRARIES} lorr_cuda_accel)
    add_test(NAME combined_cuda_guided_planner_test COMMAND combined_cuda_guided_planner_test)

add_executable(combined_external_planner_facade_test
    tests/combined_external_planner_facade_test.cpp
    src/MAPFPlanner.cpp
    src/combined_track_planner.cpp
    src/combined_track_planner_arbitration.cpp
    src/combined_track_planner_default_pipeline_entry.cpp
    src/combined_track_planner_external_facade.cpp
    src/combined_track_planner_external_facade_proposal_build.cpp
    src/combined_track_planner_external_facade_repair_orchestration.cpp
    src/combined_track_planner_external_facade_terminal_bypass.cpp
    src/combined_track_planner_external_policy.cpp
    src/combined_track_planner_facade_commit_helpers.cpp
    src/combined_track_planner_facade_support.cpp
    src/combined_track_planner_facade_fallback_controller.cpp
    src/combined_track_planner_primary_pipeline_diagnostics.cpp
    src/combined_track_planner_primary_pipeline_entry.cpp
    src/combined_track_planner_runtime_support.cpp
    src/combined_track_profile.cpp
    src/combined_track_guidance.cpp
    src/combined_track_iron_architecture.cpp
    src/Profile.cpp
    ${DEFAULT_PLANNER_SOURCES}
    )
    target_link_libraries(combined_external_planner_facade_test PRIVATE ${Boost_LIBRARIES} lorr_cuda_accel)
    add_test(NAME combined_external_planner_facade_test COMMAND combined_external_planner_facade_test)

    add_executable(combined_guidance_graph_test
        tests/combined_guidance_graph_test.cpp
        src/combined_track_guidance.cpp
        src/Profile.cpp
    )
    target_link_libraries(combined_guidance_graph_test PRIVATE ${Boost_LIBRARIES} lorr_cuda_accel)
    add_test(NAME combined_guidance_graph_test COMMAND combined_guidance_graph_test)
endif()
