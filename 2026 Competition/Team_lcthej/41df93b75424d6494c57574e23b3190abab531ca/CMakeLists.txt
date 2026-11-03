cmake_minimum_required(VERSION 3.16)
project(lifelong)
set(CMAKE_CXX_STANDARD 17)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE "Release")
endif()
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -DNDEBUG")
include_directories("inc")
include_directories("default_planner")
include_directories("sillm")
file(GLOB SILLM_SOURCES CONFIGURE_DEPENDS "sillm/*.cpp")

add_definitions(-DBOOST_LOG_DYN_LINK)
find_package(Threads REQUIRED)
find_package(Boost 1.49.0 REQUIRED COMPONENTS
  atomic
  chrono
  date_time
  filesystem
  log
  log_setup
  program_options
  regex
  system
  thread
)
include_directories(${Boost_INCLUDE_DIRS})

option(ENABLE_SILLM_TORCH "Enable optional TorchScript SILLM policy backend when libtorch is available" ON)
set(SILLM_TORCH_AVAILABLE OFF)
if(ENABLE_SILLM_TORCH)
  find_package(Torch QUIET)
  if(Torch_FOUND)
    set(SILLM_TORCH_AVAILABLE ON)
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${TORCH_CXX_FLAGS}")
    message(STATUS "SILLM TorchScript backend enabled")
  else()
    message(STATUS "SILLM TorchScript backend unavailable; optional SILLM model mode will fall back unless LORR_SILLM_REQUIRE_MODEL=1")
  endif()
endif()

add_library(sillm_core STATIC ${SILLM_SOURCES})
target_include_directories(sillm_core PUBLIC inc default_planner sillm)
if(SILLM_TORCH_AVAILABLE)
  target_compile_definitions(sillm_core PUBLIC SILLM_HAS_TORCH)
  target_link_libraries(sillm_core PUBLIC ${TORCH_LIBRARIES})
endif()

file(GLOB SOLVER_SOURCES CONFIGURE_DEPENDS "src/*.cpp" "default_planner/*.cpp")
list(FILTER SOLVER_SOURCES EXCLUDE REGEX ".*/src/driver\\.cpp$")
add_executable(lifelong ${SOLVER_SOURCES})
target_link_libraries(lifelong PRIVATE sillm_core ${Boost_LIBRARIES} Threads::Threads)
option(BUILD_TESTS "Build planner tests" OFF)

if(BUILD_TESTS)
  enable_testing()
  add_executable(candidate_config_test
    tests/candidate_config_test.cpp
    src/CandidateConfig.cpp
    src/CandidateScheduler.cpp
  )
  target_include_directories(candidate_config_test PRIVATE inc)
  add_test(NAME candidate_config_test COMMAND candidate_config_test)

  add_executable(sillm_core_test tests/sillm_core_test.cpp)
  target_link_libraries(sillm_core_test PRIVATE sillm_core)
  add_test(NAME sillm_core_test COMMAND sillm_core_test)

  add_executable(sillm_online_integration_test tests/sillm_online_integration_test.cpp)
  target_link_libraries(sillm_online_integration_test PRIVATE sillm_core)
  add_test(NAME sillm_online_integration_test COMMAND sillm_online_integration_test)

  add_executable(sota_context_test
    tests/sota_context_test.cpp
    src/SotaContext.cpp
  )
  target_include_directories(sota_context_test PRIVATE inc default_planner)
  add_test(NAME sota_context_test COMMAND sota_context_test)

  add_executable(sota_scheduler_test
    tests/sota_scheduler_test.cpp
    src/SotaContext.cpp
    src/SotaScheduler.cpp
  )
  target_include_directories(sota_scheduler_test PRIVATE inc default_planner)
  add_test(NAME sota_scheduler_test COMMAND sota_scheduler_test)

  add_executable(sota_executor_test
    tests/sota_executor_test.cpp
    src/SotaContext.cpp
    src/SotaExecutor.cpp
  )
  target_include_directories(sota_executor_test PRIVATE inc default_planner)
  add_test(NAME sota_executor_test COMMAND sota_executor_test)


  add_executable(sota_planner_test
    tests/sota_planner_test.cpp
    src/SotaContext.cpp
    src/SotaPlanner.cpp
  )
  target_include_directories(sota_planner_test PRIVATE inc default_planner)
  add_test(NAME sota_planner_test COMMAND sota_planner_test)

endif()
