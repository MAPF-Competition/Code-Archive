project(lifelong)

cmake_minimum_required(VERSION 3.16)
set(CMAKE_CXX_STANDARD 17)

IF(NOT CMAKE_BUILD_TYPE)
    SET(CMAKE_BUILD_TYPE "RELEASE")
ENDIF()

include_directories("inc")

# default planner
include_directories("default_planner")

file(GLOB SOURCES "src/*.cpp" "default_planner/*.cpp")
file(GLOB DEFAULT_PLANNER_SOURCES "default_planner/*.cpp")

# Find Boost
ADD_DEFINITIONS(-DBOOST_LOG_DYN_LINK)
find_package( Boost 1.49.0 REQUIRED COMPONENTS program_options filesystem log log_setup)
include_directories( ${Boost_INCLUDE_DIRS} )

# lorr_lib — shared module for Scheduler + Executor tracks
file(GLOB LORR_LIB_SOURCES "src/lorr_lib/*.cpp")
file(GLOB LORR_LIB_HEADERS "inc/lorr_lib/*.h")
add_library(lorr_lib STATIC ${LORR_LIB_SOURCES})
target_include_directories(lorr_lib PUBLIC inc)
target_link_libraries(lorr_lib PUBLIC ${Boost_LIBRARIES})
# OpenMP for parallel BFS
find_package(OpenMP)
if(OpenMP_CXX_FOUND)
    target_link_libraries(lorr_lib PUBLIC OpenMP::OpenMP_CXX)
endif()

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
target_link_libraries(lifelong PRIVATE pybind11::embed ${Boost_LIBRARIES} lorr_lib)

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

    add_executable(delay_generator_test
        tests/delay_generator_test.cpp
        src/DelayGenerator.cpp
        src/common.cpp
    )
    target_link_libraries(delay_generator_test ${Boost_LIBRARIES})
    add_test(NAME delay_generator_test COMMAND delay_generator_test)

    # Python interface test — needs all sources + bridge sources + pybind11::embed
    # Exclude driver.cpp (has its own main)
    set(TEST_SOURCES ${SOURCES})
    list(FILTER TEST_SOURCES EXCLUDE REGEX ".*driver\\.cpp")
    add_executable(python_interface_test
        tests/python_interface_test.cpp
        ${PY_BRIDGE_SOURCES}
        ${TEST_SOURCES}
    )
    target_link_libraries(python_interface_test PRIVATE pybind11::embed ${Boost_LIBRARIES} lorr_lib)
    add_test(NAME python_interface_test COMMAND python_interface_test
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})

    add_executable(precomputed_data_test tests/lorr_lib/precomputed_data_test.cpp)
    target_link_libraries(precomputed_data_test lorr_lib)
    add_test(NAME precomputed_data_test COMMAND precomputed_data_test)

    add_executable(source_sampling_test tests/lorr_lib/source_sampling_test.cpp)
    target_link_libraries(source_sampling_test lorr_lib)
    add_test(NAME source_sampling_test COMMAND source_sampling_test)

    add_executable(bfs_test tests/lorr_lib/bfs_test.cpp)
    target_link_libraries(bfs_test lorr_lib)
    add_test(NAME bfs_test COMMAND bfs_test)

    add_executable(traffic_test tests/lorr_lib/traffic_test.cpp)
    target_link_libraries(traffic_test lorr_lib)
    add_test(NAME traffic_test COMMAND traffic_test)

    add_executable(bottleneck_test tests/lorr_lib/bottleneck_test.cpp)
    target_link_libraries(bottleneck_test lorr_lib)
    add_test(NAME bottleneck_test COMMAND bottleneck_test)

    add_executable(regions_test tests/lorr_lib/regions_test.cpp)
    target_link_libraries(regions_test lorr_lib)
    add_test(NAME regions_test COMMAND regions_test)

    add_executable(preprocess_run_test tests/lorr_lib/preprocess_run_test.cpp)
    target_link_libraries(preprocess_run_test lorr_lib)
    add_test(NAME preprocess_run_test COMMAND preprocess_run_test)

    add_executable(spatial_index_test tests/lorr_lib/spatial_index_test.cpp)
    target_link_libraries(spatial_index_test lorr_lib)
    add_test(NAME spatial_index_test COMMAND spatial_index_test)

    add_executable(candidate_pruner_test tests/lorr_lib/candidate_pruner_test.cpp)
    target_link_libraries(candidate_pruner_test lorr_lib)
    add_test(NAME candidate_pruner_test COMMAND candidate_pruner_test)

    add_executable(online_delay_estimator_test tests/lorr_lib/online_delay_estimator_test.cpp)
    target_link_libraries(online_delay_estimator_test lorr_lib)
    add_test(NAME online_delay_estimator_test COMMAND online_delay_estimator_test)

    add_executable(lorr_integration_test tests/lorr_lib/integration_test.cpp)
    target_link_libraries(lorr_integration_test lorr_lib)
    add_test(NAME lorr_integration_test COMMAND lorr_integration_test)

    add_executable(task_ref_test tests/lorr_lib/task_ref_test.cpp)
    target_link_libraries(task_ref_test lorr_lib)
    add_test(NAME task_ref_test COMMAND task_ref_test)

    add_executable(cost_matrix_test tests/lorr_lib/cost_matrix_test.cpp)
    target_link_libraries(cost_matrix_test lorr_lib)
    add_test(NAME cost_matrix_test COMMAND cost_matrix_test)

    add_executable(assignment_greedy_test tests/lorr_lib/assignment_greedy_test.cpp)
    target_link_libraries(assignment_greedy_test lorr_lib)
    add_test(NAME assignment_greedy_test COMMAND assignment_greedy_test)

    add_executable(assignment_hungarian_test tests/lorr_lib/assignment_hungarian_test.cpp)
    target_link_libraries(assignment_hungarian_test lorr_lib)
    add_test(NAME assignment_hungarian_test COMMAND assignment_hungarian_test)

    add_executable(assignment_min_cost_flow_test tests/lorr_lib/assignment_min_cost_flow_test.cpp)
    target_link_libraries(assignment_min_cost_flow_test lorr_lib)
    add_test(NAME assignment_min_cost_flow_test COMMAND assignment_min_cost_flow_test)

    add_executable(lns_repair_test tests/lorr_lib/lns_repair_test.cpp)
    target_link_libraries(lns_repair_test lorr_lib)
    add_test(NAME lns_repair_test COMMAND lns_repair_test)

    add_executable(scheduler_config_test tests/lorr_lib/scheduler_config_test.cpp)
    target_link_libraries(scheduler_config_test lorr_lib)
    add_test(NAME scheduler_config_test COMMAND scheduler_config_test)

    add_executable(agent_exec_state_test tests/lorr_lib/agent_exec_state_test.cpp)
    target_link_libraries(agent_exec_state_test lorr_lib)
    add_test(NAME agent_exec_state_test COMMAND agent_exec_state_test)

    add_executable(drift_detector_test tests/lorr_lib/drift_detector_test.cpp)
    target_link_libraries(drift_detector_test lorr_lib)
    add_test(NAME drift_detector_test COMMAND drift_detector_test)

    add_executable(safety_scorer_test tests/lorr_lib/safety_scorer_test.cpp)
    target_link_libraries(safety_scorer_test lorr_lib)
    add_test(NAME safety_scorer_test COMMAND safety_scorer_test)

    add_executable(go_stop_policy_test tests/lorr_lib/go_stop_policy_test.cpp)
    target_link_libraries(go_stop_policy_test lorr_lib)
    add_test(NAME go_stop_policy_test COMMAND go_stop_policy_test)

    add_executable(executor_config_test tests/lorr_lib/executor_config_test.cpp)
    target_link_libraries(executor_config_test lorr_lib)
    add_test(NAME executor_config_test COMMAND executor_config_test)
endif()

