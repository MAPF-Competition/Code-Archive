project(lifelong)

cmake_minimum_required(VERSION 3.16)
set(CMAKE_CXX_STANDARD 20)

# Включить встраивание Python (pybind11) в таргет lifelong
option(PYTHON "Enable Python" OFF)

if(PYTHON)
    set(PYTHON_FLAG 1)
else()
    set(PYTHON_FLAG 0)
endif()


message(STATUS "PYTHON: ${PYTHON}")

# -----------------------------------------------------------------------------
# Какой планировщик и планировщик задач использует бинарник lifelong
#
# Задаётся переменными кэша CMake (ccmake / cmake-gui) или -D при конфигурации, например:
#   cmake -B build -DLORR_PLANNER_TYPE=EPIBT -DLORR_SCHEDULER_TYPE=DEFAULT
#
# LORR_PLANNER_TYPE — тип MAPF-планировщика (как в исходном треке LoRR; имена совпадают с solution/):
#   DEFAULT      — штатный планировщик LoRR из default_planner/
#   PIBT         — классический PIBT (код в solution/src/planner/pibt/, отдельный вход не в мосте)
#   CAUSAL_PIBT  — causal PIBT + LNS (solution/src/planner/causal_pibt/)
#   PIBT_TF      — PIBT + traffic flow (PlannerType в info.hpp; ветки в causal_pibt и конфиге solution/)
#   EPIBT        — EPIBT из solution/src/planner/epibt/ + мост (LORR_STRAPLE_PLANNER_MODE=0)
#   EPIBT_LNS    — EPIBT с LNS (те же исходники epibt/, расширенный солвер; не выбран в MAPFPlanner.cpp)
#   PEPIBT_LNS   — параллельный PEPIBT+LNS (там же; не выбран в MAPFPlanner.cpp)
#
# В репозитории лежит полный набор алгоритмов под solution/; мост lorr_straple_bridge выбирает планировщик по LORR_STRAPLE_PLANNER_MODE.
#
# LORR_SCHEDULER_TYPE — назначение задач агентам:
#   DEFAULT — штатный scheduler LoRR
#   CONST   — оставить текущее расписание (логика в мосте)
#   GREEDY  — жадная перестановка свободных агентов по эвристике makespan (в мосте)
# -----------------------------------------------------------------------------
set(LORR_PLANNER_TYPE "DEFAULT" CACHE STRING "Тип MAPF-планировщика: DEFAULT (LoRR) или планировщик Straple из info.hpp")
set_property(CACHE LORR_PLANNER_TYPE PROPERTY STRINGS DEFAULT PIBT CAUSAL_PIBT PIBT_TF EPIBT EPIBT_LNS PEPIBT_LNS)
set(LORR_SCHEDULER_TYPE "DEFAULT" CACHE STRING "Планировщик задач: DEFAULT (LoRR), CONST или GREEDY (straple)")
set_property(CACHE LORR_SCHEDULER_TYPE PROPERTY STRINGS DEFAULT CONST GREEDY)

# Веса рёбер графа Straple (graph guidance): DISABLE — равные веса; ENABLE — шаблон set_grid() для сетки (для random.domain).
set(LORR_GRAPH_GUIDANCE_TYPE "DISABLE" CACHE STRING "Graph guidance для Straple: DISABLE или ENABLE")
set_property(CACHE LORR_GRAPH_GUIDANCE_TYPE PROPERTY STRINGS DISABLE ENABLE)

set(LORR_STRAPLE_DEFS "")

if(LORR_PLANNER_TYPE STREQUAL "DEFAULT")
    # штатный LoRR default_planner
elseif(LORR_PLANNER_TYPE STREQUAL "EPIBT")
    list(APPEND LORR_STRAPLE_DEFS LORR_STRAPLE_USE_STRAPLE_PLANNER=1)
    list(APPEND LORR_STRAPLE_DEFS LORR_STRAPLE_PLANNER_MODE=0)
elseif(LORR_PLANNER_TYPE STREQUAL "PIBT")
    list(APPEND LORR_STRAPLE_DEFS LORR_STRAPLE_USE_STRAPLE_PLANNER=1)
    list(APPEND LORR_STRAPLE_DEFS LORR_STRAPLE_PLANNER_MODE=1)
elseif(LORR_PLANNER_TYPE STREQUAL "CAUSAL_PIBT")
    list(APPEND LORR_STRAPLE_DEFS LORR_STRAPLE_USE_STRAPLE_PLANNER=1)
    list(APPEND LORR_STRAPLE_DEFS LORR_STRAPLE_PLANNER_MODE=2)
elseif(LORR_PLANNER_TYPE STREQUAL "PIBT_TF")
    list(APPEND LORR_STRAPLE_DEFS LORR_STRAPLE_USE_STRAPLE_PLANNER=1)
    list(APPEND LORR_STRAPLE_DEFS LORR_STRAPLE_PLANNER_MODE=3)
elseif(LORR_PLANNER_TYPE STREQUAL "EPIBT_LNS")
    list(APPEND LORR_STRAPLE_DEFS LORR_STRAPLE_USE_STRAPLE_PLANNER=1)
    list(APPEND LORR_STRAPLE_DEFS LORR_STRAPLE_PLANNER_MODE=4)
elseif(LORR_PLANNER_TYPE STREQUAL "PEPIBT_LNS")
    list(APPEND LORR_STRAPLE_DEFS LORR_STRAPLE_USE_STRAPLE_PLANNER=1)
    list(APPEND LORR_STRAPLE_DEFS LORR_STRAPLE_PLANNER_MODE=5)
else()
    message(FATAL_ERROR "Неизвестный LORR_PLANNER_TYPE='${LORR_PLANNER_TYPE}'")
endif()

if(LORR_SCHEDULER_TYPE STREQUAL "CONST")
    list(APPEND LORR_STRAPLE_DEFS LORR_STRAPLE_SCHEDULER_CONST=1)
elseif(LORR_SCHEDULER_TYPE STREQUAL "GREEDY")
    list(APPEND LORR_STRAPLE_DEFS LORR_STRAPLE_SCHEDULER_GREEDY=1)
elseif(NOT LORR_SCHEDULER_TYPE STREQUAL "DEFAULT")
    message(FATAL_ERROR "Неизвестный LORR_SCHEDULER_TYPE='${LORR_SCHEDULER_TYPE}'")
endif()

if(LORR_GRAPH_GUIDANCE_TYPE STREQUAL "ENABLE")
    list(APPEND LORR_STRAPLE_DEFS LORR_STRAPLE_GRAPH_GUIDANCE_ENABLE=1)
elseif(NOT LORR_GRAPH_GUIDANCE_TYPE STREQUAL "DISABLE")
    message(FATAL_ERROR "Неизвестный LORR_GRAPH_GUIDANCE_TYPE='${LORR_GRAPH_GUIDANCE_TYPE}' (ожидалось DISABLE или ENABLE)")
endif()

message(STATUS "LORR_PLANNER_TYPE: ${LORR_PLANNER_TYPE}")
message(STATUS "LORR_SCHEDULER_TYPE: ${LORR_SCHEDULER_TYPE}")
message(STATUS "LORR_GRAPH_GUIDANCE_TYPE: ${LORR_GRAPH_GUIDANCE_TYPE}")

IF(NOT CMAKE_BUILD_TYPE)
    # SET(CMAKE_BUILD_TYPE "DEBUG")
    SET(CMAKE_BUILD_TYPE "RELEASE")
    #SET(CMAKE_BUILD_TYPE "RELWITHDEBINFO")
    #SET(CMAKE_BUILD_TYPE "MINSIZEREL")
ENDIF()

include_directories("inc")

# default planner
include_directories("default_planner")

file(GLOB SOURCES "src/*.cpp" "default_planner/*.cpp")
file(GLOB DEFAULT_PLANNER_SOURCES "default_planner/*.cpp")

# Исходники Straple для линковки в lifelong: utils + environment + planner/epibt (без standalone main и без других планировщиков).
# CONFIGURE_DEPENDS: при появлении новых .cpp перезапустите cmake, чтобы список обновился.
file(GLOB SOLUTION_EPIBT_UTILS CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/solution/src/utils/*.cpp")
list(REMOVE_ITEM SOLUTION_EPIBT_UTILS "${CMAKE_CURRENT_SOURCE_DIR}/solution/src/utils/config.cpp")

file(GLOB SOLUTION_EPIBT_ENV CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/solution/src/environment/*.cpp")
foreach(_straple_env_exclude IN ITEMS environment.cpp answer.cpp)
    list(REMOVE_ITEM SOLUTION_EPIBT_ENV "${CMAKE_CURRENT_SOURCE_DIR}/solution/src/environment/${_straple_env_exclude}")
endforeach()

file(GLOB SOLUTION_EPIBT_PLANNER CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/solution/src/planner/epibt/*.cpp")
file(GLOB SOLUTION_PIBT_CLASSIC CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/solution/src/planner/pibt/pibt.cpp")
file(GLOB SOLUTION_CAUSAL_PIBT CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/solution/src/planner/causal_pibt/*.cpp")

set(SOLUTION_EPIBT_SOURCES
    ${SOLUTION_EPIBT_UTILS}
    ${SOLUTION_EPIBT_ENV}
    ${SOLUTION_EPIBT_PLANNER}
    ${SOLUTION_PIBT_CLASSIC}
    ${SOLUTION_CAUSAL_PIBT}
)
list(APPEND SOURCES ${SOLUTION_EPIBT_SOURCES})

# Find Boost
ADD_DEFINITIONS(-DBOOST_LOG_DYN_LINK)
#SET(Boost_USE_STATIC_LIBS ON)
# Boost.System is header-only since 1.69; some installs ship no libboost_system — omit the CMake component.
find_package(Boost 1.49.0 REQUIRED COMPONENTS program_options filesystem log log_setup)
find_package(OpenMP REQUIRED)

include_directories( ${Boost_INCLUDE_DIRS} )


IF(PYTHON)
    message(STATUS "Python support is enabled")

    find_package(pybind11 REQUIRED)
    set(CMAKE_CXX_STANDARD 17 CACHE STRING "C++ version selection")

     # check if python/tmp exists, raise an error if it does not
    if(NOT EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/python/tmp")
        message(FATAL_ERROR "Track is not configured for python bindings. Please run python/set_track.bash <combined|planner|scheduler> to configure the track before compiling.")
    endif()

    include_directories("python/tmp")

    pybind11_add_module(MAPF "./src/Grid.cpp"   "./src/States.cpp" "./python/tmp/MAPFbinding.cpp")
    target_link_libraries(MAPF PRIVATE ) 

    file(GLOB PY_SOURCES "python/tmp/*.cpp")
    list(FILTER PY_SOURCES EXCLUDE REGEX ".*python/MAPFbinding\.cpp")

    add_executable(lifelong  ${PY_SOURCES} ${SOURCES})
    target_link_libraries(lifelong PRIVATE pybind11::embed ${Boost_LIBRARIES})
    target_compile_definitions(lifelong PRIVATE PYTHON=${PYTHON_FLAG} ${LORR_STRAPLE_DEFS})

    if (COPY_PY_PATH_CONFIG)
        file(COPY "config.json" DESTINATION ${CMAKE_BINARY_DIR})
    endif()


ELSE()
    message(STATUS "Python support is disabled")
    

    add_executable(lifelong ${SOURCES} )
    target_include_directories(lifelong PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/solution/src)
    target_compile_definitions(lifelong PRIVATE
        PYTHON=${PYTHON_FLAG}
        ENABLE_EPIBT_IO=1
        ENABLE_ASSERT=1
        THREADS_NUM=4
        EPIBT_DEPTH=3
        EPIBT_REVISIT=10
        ${LORR_STRAPLE_DEFS}
    )
    target_link_libraries(lifelong ${Boost_LIBRARIES} OpenMP::OpenMP_CXX)
ENDIF()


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
endif()

