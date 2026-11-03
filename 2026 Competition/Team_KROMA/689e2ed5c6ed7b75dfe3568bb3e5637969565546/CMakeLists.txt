project(lifelong)

cmake_minimum_required(VERSION 3.16)
set(CMAKE_CXX_STANDARD 17)

IF(NOT CMAKE_BUILD_TYPE)
    SET(CMAKE_BUILD_TYPE "RELEASE")
ENDIF()

include_directories("inc")

# user-owned submission overrides (take precedence over default_planner for overlapping headers)
include_directories("solution")

# default planner
include_directories("default_planner")

file(GLOB SRC_CPP "src/*.cpp")
file(GLOB SOLUTION_CPP "solution/*.cpp")
file(GLOB DEFAULT_PLANNER_ALL "default_planner/*.cpp")
# Exclude default_planner cpp files that are overridden by solution/ (avoids ODR violation)
list(FILTER DEFAULT_PLANNER_ALL EXCLUDE REGEX ".*/(flow|pibt|planner|default_executor|scheduler|heuristics|search|utils)\.cpp$")
set(SOURCES ${SRC_CPP} ${SOLUTION_CPP} ${DEFAULT_PLANNER_ALL})
set(DEFAULT_PLANNER_SOURCES ${SOLUTION_CPP} ${DEFAULT_PLANNER_ALL})


# Find Boost
ADD_DEFINITIONS(-DBOOST_LOG_DYN_LINK)
find_package( Boost 1.49.0 REQUIRED COMPONENTS program_options system filesystem log log_setup)
include_directories( ${Boost_INCLUDE_DIRS} )

# pybind11 is a required dependency (needed for Python component support at runtime)
find_package(pybind11 REQUIRED)

# Python bridge headers
include_directories("python/common")

# Build the MAPF Python module (loadable .so for standalone Python scripts)
pybind11_add_module(MAPF "./src/Grid.cpp" "./src/States.cpp" "./python/common/MAPFbinding.cpp")
target_compile_definitions(MAPF PRIVATE MAPF_SHARED_MODULE)

# Collect bridge source files (include MAPFbinding.cpp for embedded module registration)
file(GLOB PY_BRIDGE_SOURCES "python/common/*.cpp")

add_executable(lifelong ${PY_BRIDGE_SOURCES} ${SOURCES})
target_link_libraries(lifelong PRIVATE pybind11::embed ${Boost_LIBRARIES})

if (COPY_PY_PATH_CONFIG)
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
        ${DEFAULT_PLANNER_SOURCES}
    )
    target_link_libraries(multi_step_plan_test ${Boost_LIBRARIES})
    add_test(NAME multi_step_plan_test COMMAND multi_step_plan_test)

    add_executable(eta_scheduler_test
        tests/eta_scheduler_test.cpp
        ${DEFAULT_PLANNER_SOURCES}
    )
    target_link_libraries(eta_scheduler_test ${Boost_LIBRARIES})
    add_test(NAME eta_scheduler_test COMMAND eta_scheduler_test)

    add_executable(delay_generator_test
        tests/delay_generator_test.cpp
        src/DelayGenerator.cpp
        src/common.cpp
    )
    target_link_libraries(delay_generator_test ${Boost_LIBRARIES})
    add_test(NAME delay_generator_test COMMAND delay_generator_test)

    add_executable(mapf_planner_window_test
        tests/mapf_planner_window_test.cpp
    )
    target_link_libraries(mapf_planner_window_test ${Boost_LIBRARIES})
    add_test(NAME mapf_planner_window_test COMMAND mapf_planner_window_test)

    add_executable(dh_table_load_test
        tests/dh_table_load_test.cpp
        solution/dh_table.cpp
    )
    target_link_libraries(dh_table_load_test ${Boost_LIBRARIES})
    add_test(NAME dh_table_load_test COMMAND dh_table_load_test
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})

    add_executable(guardrail_load_test
        tests/guardrail_load_test.cpp
        solution/guardrail.cpp
    )
    target_link_libraries(guardrail_load_test ${Boost_LIBRARIES})
    add_test(NAME guardrail_load_test COMMAND guardrail_load_test
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})

    add_executable(guardrail_neighbor_test
        tests/guardrail_neighbor_test.cpp
        solution/guardrail.cpp
        solution/heuristics.cpp
        solution/utils.cpp
        solution/dh_table.cpp
        solution/fw_config.cpp
    )
    target_link_libraries(guardrail_neighbor_test ${Boost_LIBRARIES})
    add_test(NAME guardrail_neighbor_test COMMAND guardrail_neighbor_test
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})

    add_executable(dist2path_budget_test
        tests/dist2path_budget_test.cpp
        solution/heuristics.cpp
        solution/pibt.cpp
        solution/utils.cpp
        solution/dh_table.cpp
        solution/guardrail.cpp
        solution/fw_config.cpp
    )
    target_link_libraries(dist2path_budget_test ${Boost_LIBRARIES})
    add_test(NAME dist2path_budget_test COMMAND dist2path_budget_test
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})

    add_executable(artifact_lookup_cwd_test
        tests/artifact_lookup_cwd_test.cpp
        solution/dh_table.cpp
        solution/fw_config.cpp
    )
    target_link_libraries(artifact_lookup_cwd_test ${Boost_LIBRARIES})
    add_test(NAME artifact_lookup_cwd_test
        COMMAND artifact_lookup_cwd_test ${CMAKE_SOURCE_DIR}
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})

    # Python interface test — needs all sources + bridge sources + pybind11::embed
    # Exclude driver.cpp (has its own main)
    set(TEST_SOURCES ${SOURCES})
    list(FILTER TEST_SOURCES EXCLUDE REGEX ".*driver\\.cpp")
    add_executable(python_interface_test
        tests/python_interface_test.cpp
        ${PY_BRIDGE_SOURCES}
        ${TEST_SOURCES}
    )
    target_link_libraries(python_interface_test PRIVATE pybind11::embed ${Boost_LIBRARIES})
    add_test(NAME python_interface_test COMMAND python_interface_test
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
endif()
