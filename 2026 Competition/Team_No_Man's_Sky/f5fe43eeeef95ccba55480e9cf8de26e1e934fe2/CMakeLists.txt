project(lifelong)

cmake_minimum_required(VERSION 3.16)
set(CMAKE_CXX_STANDARD 20)

# ccache — прозрачный launcher для C/C++ компилятора. Важен на сервере
# при прогоне scripts/benchmark.py: матрица из N ячеек кладётся в отдельные
# bench_build/cell_<tag>/, и без ccache каждая ячейка пересобирает весь
# проект с нуля. LORR_STRAPLE_PLANNER_MODE и прочие -D реально использует
# только solution/src/bridge/shared_env_bridge.cpp, остальные .cpp
# идентичны между ячейками — ccache отдаёт их из кэша. Если ccache не
# установлен — блок no-op, сборка не ломается.
find_program(LORR_CCACHE_PROGRAM ccache)
if(LORR_CCACHE_PROGRAM)
    set(CMAKE_C_COMPILER_LAUNCHER "${LORR_CCACHE_PROGRAM}")
    set(CMAKE_CXX_COMPILER_LAUNCHER "${LORR_CCACHE_PROGRAM}")
    message(STATUS "ccache: ${LORR_CCACHE_PROGRAM}")
else()
    message(STATUS "ccache: not found (opt. speedup; install via apt.txt)")
endif()

# Поддержка Python / pybind11.
# `src/driver.cpp` и `python/common/*.cpp` — входят в unmodifiable-список
# тестирующей системы (см. Evaluation_Environment.md) и тянут
# `<pybind11/embed.h>` / `<Python.h>`. Сервер перезаписывает эти файлы на
# оригинальные, поэтому убрать pybind11 из сборки нельзя — иначе
# `src/driver.cpp` не скомпилируется.
#
# Компонуем pybind11 по образцу upstream-CMakeLists из MAPF-Competition/Start-Kit:
#   find_package(pybind11 REQUIRED)
#   include_directories("python/common")
#   file(GLOB PY_BRIDGE_SOURCES "python/common/*.cpp")
#   target_link_libraries(lifelong PRIVATE pybind11::embed ...)

# -----------------------------------------------------------------------------
# Рантайм-выбор планировщика / scheduler / graph guidance
#
# Раньше каждая комбинация требовала отдельной сборки через -DLORR_PLANNER_TYPE,
# -DLORR_SCHEDULER_TYPE, -DLORR_GRAPH_GUIDANCE_TYPE. Теперь все планировщики
# линкуются в один бинарник lifelong, а выбор происходит в рантайме по env var:
#
#   LORR_PLANNER  = DEFAULT | PIBT | CAUSAL_PIBT | PIBT_TF | EPIBT |
#                   EPIBT_LNS | PEPIBT_LNS | EPIBTX | EPIBTX_LNS
#   LORR_SCHEDULER = DEFAULT | GREEDY
#   LORR_GUIDANCE  = DISABLE | ENABLE
#
# Дефолты живут в solution/src/utils/config.hpp как поля единой
# структуры SUBMISSION_CONFIG: .planner / .scheduler / .guidance / .executor +
# .epibt.{depth,revisit,epibt2_micro_cap}, .greedy.source_weight,
# .hm.{threshold_gib,manhattan_fallback_cells}. Они вступают в силу, когда
# соответствующий LORR_* env не задан. Именно эти дефолты выбирает
# evaluation-сервер (он не выставляет env). Бенч-харнес в scripts/benchmark.py
# переопределяет env per-run и собирает проект ровно один раз на матрицу.
#
# Точки диспатча:
#   src/MAPFPlanner.cpp, src/TaskScheduler.cpp — runtime if через straple::use_straple_*
#   solution/src/bridge/shared_env_bridge.cpp — switch по PlannerType в ensure_backend /
#       plan_paths_impl / plan_paths_epibt_family.
# -----------------------------------------------------------------------------

# Executor policy теперь выбирается в рантайме через env LORR_EXECUTOR
# (DEFAULT | ROLLING | CHAIN_PUSH | SMART). Дефолт — SUBMISSION_CONFIG.executor
# в solution/src/utils/config.hpp. Реализация — единый диспатч в
# solution/src/executor/executor_dispatch.cpp: он сам решает, делегировать
# ли в DefaultPlanner::execute_* (DEFAULT) или в rolling_executor::* с
# rolling_defaults/chain_push_defaults конфигом.

# Численные параметры Straple (epibt depth/revisit/micro-cap, greedy source
# weight, HM threshold/manhattan-fallback) — все в SUBMISSION_CONFIG в
# solution/src/utils/config.hpp. Каждое поле может быть переопределено
# одноимённым env LORR_* (см. там же). Меняйте дефолты там, не в CMakeLists.
#
# Размер пула потоков (`get_config().threads`) теперь runtime: дефолт в
# kDefaults (solution/src/utils/config.hpp), env override через LORR_THREADS=<N>.
# Под целевую машину/CI задаётся либо изменением kDefaults перед сабмитом,
# либо `LORR_THREADS=N ./build/lifelong ...` локально.
# Переключатели компиляции, которые раньше хардкодились в CMakeLists.txt через
# add_compile_definitions(). Вынесены в отдельные option(), чтобы compile.sh
# и scripts/ могли включать их тем же стилем, что и остальные -DLORR_*.
#   LORR_ENABLE_ASSERT — ASSERT/FAILED_ASSERT в solution/src/utils/assert.hpp.
option(LORR_ENABLE_ASSERT "Enable Straple ASSERT/FAILED_ASSERT runtime checks" ON)

message(STATUS "LORR_ENABLE_ASSERT: ${LORR_ENABLE_ASSERT}")

#   LORR_STATS — сбор статистики «как отработал алгоритм» (per-tick серии +
#   агрегаты планнера/scheduler/executor для out.json → CSV/кривые;
#   solution/src/utils/stats.hpp::LORR_STAT). По умолчанию ON (дефолтная сборка и
#   benchmark.py собирают статистику для анализа). compile.sh передаёт OFF —
#   submission на eval НЕ компилирует и не вычисляет статистику (zero overhead).
option(LORR_STATS "Collect algorithm stats (per-tick series + aggregates) into out.json" ON)
message(STATUS "LORR_STATS: ${LORR_STATS}")

# Backtrace on fatal signals / std::terminate: -g + no frame-pointer omission + (Linux) -rdynamic,
# plus solution/src/bridge/signal_backtrace.cpp (sigaction + backtrace_symbols_fd). Disable for smallest/fastest builds.
option(LORR_CRASH_STACKTRACE "Install crash handlers and compile with symbols for stack traces" ON)

function(lorr_apply_crash_stacktrace target_name)
    if(NOT LORR_CRASH_STACKTRACE)
        return()
    endif()
    target_compile_options(${target_name} PRIVATE
        $<$<CXX_COMPILER_ID:AppleClang,Clang,GNU>:-g>
        $<$<CXX_COMPILER_ID:AppleClang,Clang,GNU>:-fno-omit-frame-pointer>
    )
    if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
        target_link_options(${target_name} PRIVATE -rdynamic)
    endif()
endfunction()

# AddressSanitizer: heap OOB, use-after-free, etc. — prints stack on many errors; much slower than Release.
option(LORR_SANITIZE_ADDRESS "Build lifelong with -fsanitize=address (GCC/Clang only)" OFF)

function(lorr_apply_sanitize_address target_name)
    if(NOT LORR_SANITIZE_ADDRESS)
        return()
    endif()
    if(NOT (CMAKE_CXX_COMPILER_ID STREQUAL "GNU" OR CMAKE_CXX_COMPILER_ID STREQUAL "Clang" OR CMAKE_CXX_COMPILER_ID STREQUAL "AppleClang"))
        message(FATAL_ERROR "LORR_SANITIZE_ADDRESS requires GCC or Clang (CMAKE_CXX_COMPILER_ID=${CMAKE_CXX_COMPILER_ID})")
    endif()
    target_compile_options(${target_name} PRIVATE -fsanitize=address -fno-omit-frame-pointer -g)
    target_link_options(${target_name} PRIVATE -fsanitize=address)
endfunction()

message(STATUS "LORR_SANITIZE_ADDRESS: ${LORR_SANITIZE_ADDRESS}")

# ThreadSanitizer: data races (ASAN их НЕ ловит). Ещё медленнее/прожорливее ASAN,
# взаимоисключим с ним. Для локализации latent-гонок AgentBall (SEGV на iron).
option(LORR_SANITIZE_THREAD "Build lifelong with -fsanitize=thread (GCC/Clang only)" OFF)

function(lorr_apply_sanitize_thread target_name)
    if(NOT LORR_SANITIZE_THREAD)
        return()
    endif()
    if(NOT (CMAKE_CXX_COMPILER_ID STREQUAL "GNU" OR CMAKE_CXX_COMPILER_ID STREQUAL "Clang" OR CMAKE_CXX_COMPILER_ID STREQUAL "AppleClang"))
        message(FATAL_ERROR "LORR_SANITIZE_THREAD requires GCC or Clang (CMAKE_CXX_COMPILER_ID=${CMAKE_CXX_COMPILER_ID})")
    endif()
    target_compile_options(${target_name} PRIVATE -fsanitize=thread -fno-omit-frame-pointer -g)
    target_link_options(${target_name} PRIVATE -fsanitize=thread)
endfunction()

message(STATUS "LORR_SANITIZE_THREAD: ${LORR_SANITIZE_THREAD}")

# Логирование solution/src/utils/log.hpp: LOG(CAT, LVL, ...) + DEBUG_LOG (stderr,
# planner/scheduler dispatch). Порог — числовой -DLORR_LOG_LEVEL (0=OFF, 1=ERROR,
# 2=WARN, 3=INFO, 4=DEBUG, 5=TRACE); дефолт (не задан) = INFO (см. log.hpp).
# compile.sh передаёт -DLORR_LOG_LEVEL=0 (тихий submission, записи → no-op, zero
# overhead). benchmark.py может поднять до DEBUG (-DLORR_LOG_LEVEL=4) для подробных
# run-логов. Гранулярно:
#   -DLORR_LOG_LEVEL=<n>                                  — общий порог всех категорий;
#   -DLORR_LOG_{SCHED,PLAN,EXEC,BRIDGE,ENV,GENERAL}=<n>   — порог одной категории.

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

# Executor runtime dispatch: один executor_dispatch.cpp реализует методы
# класса Executor и делегирует в нужный backend по straple::get_executor_type().
# Стартовые src/Executor.cpp, src/ExecutorRollingPolicy.cpp, src/RollingExecutor.cpp
# переопределяли Executor::*, нелинкуемы с нашим dispatch — исключаем их из
# SOURCES (REMOVE_ITEM ниже) и линкуем только executor_dispatch.cpp + общий
# executor_rolling_policy_common.cpp (плюс smart/lookahead/micro/priority_tpg policy).
#
# **S-Track guard**: на сервере Scheduling Track inc/Executor.h и
# src/Executor.cpp значатся unmodifiable (Evaluation_Environment.md) и
# перезаписываются оригинальной версией. Наши executor_*.cpp полагаются на
# расширения нашего inc/Executor.h (member `process_plan_type`, enum
# APPEND_WINDOW/APPEND_ONE, member `tpg` как vector<list<int>>, расширенная
# сигнатура mcp), которых в серверной версии нет → линковка падает.
#
# Detect: ищем в inc/Executor.h строку `process_plan_type` (наш marker).
# Если найдена — наша версия → подключаем executor_dispatch + per-policy.
# Если нет — серверная версия → оставляем оригинальный src/Executor.cpp,
# наши executor_*.cpp НЕ компилируем (они нужны только для ROLLING/CHAIN_PUSH
# /SMART executor_type, которые в S-track недоступны).
file(STRINGS "${CMAKE_CURRENT_SOURCE_DIR}/inc/Executor.h" _executor_h_marker
     REGEX "process_plan_type")
if (_executor_h_marker)
    message(STATUS "STRAPLE: extended inc/Executor.h detected → linking custom executor_*.cpp")
    list(REMOVE_ITEM SOURCES
        "${CMAKE_CURRENT_SOURCE_DIR}/src/Executor.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/src/ExecutorRollingPolicy.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/src/RollingExecutor.cpp"
    )
    list(APPEND SOURCES
        "${CMAKE_CURRENT_SOURCE_DIR}/solution/src/executor/executor_rolling_policy_common.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/solution/src/executor/executor_smart_policy.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/solution/src/executor/executor_lookahead_policy.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/solution/src/executor/executor_micro_policy.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/solution/src/executor/executor_priority_tpg_policy.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/solution/src/executor/executor_trace.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/solution/src/executor/predict_quality_sink.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/solution/src/executor/async_step_planner.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/solution/src/executor/executor_dispatch.cpp")
else()
    message(STATUS "STRAPLE: stock inc/Executor.h detected (S-track build) → using stock src/Executor.cpp; "
                   "skipping custom executor_*.cpp (custom executor backends unavailable)")
endif()

# Исходники Straple для линковки в lifelong: utils + environment + planner/epibt (без standalone main и без других планировщиков).
# CONFIGURE_DEPENDS: при появлении новых .cpp перезапустите cmake, чтобы список обновился.
file(GLOB SOLUTION_EPIBT_UTILS CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/solution/src/utils/*.cpp")

file(GLOB SOLUTION_EPIBT_ENV CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/solution/src/environment/*.cpp")
foreach(_straple_env_exclude IN ITEMS environment.cpp answer.cpp)
    list(REMOVE_ITEM SOLUTION_EPIBT_ENV "${CMAKE_CURRENT_SOURCE_DIR}/solution/src/environment/${_straple_env_exclude}")
endforeach()

file(GLOB SOLUTION_EPIBT_PLANNER CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/solution/src/planner/epibt/*.cpp")
file(GLOB SOLUTION_EPIBTX_PLANNER CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/solution/src/planner/epibtx/*.cpp")
file(GLOB SOLUTION_EPIBTX_LNS_PLANNER CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/solution/src/planner/epibtx_lns/*.cpp")
file(GLOB SOLUTION_EPIBTX_MICRO_PLANNER CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/solution/src/planner/epibtx_micro/*.cpp")
file(GLOB SOLUTION_EPIBTX_SNAPSHOT_PLANNER CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/solution/src/planner/epibtx_snapshot/*.cpp")
file(GLOB SOLUTION_PEPIBTX_PLANNER CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/solution/src/planner/pepibtx/*.cpp")
file(GLOB SOLUTION_MSEPIBTX_PLANNER CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/solution/src/planner/msepibtx/*.cpp")
file(GLOB SOLUTION_PIBT_CLASSIC CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/solution/src/planner/pibt/pibt.cpp")
file(GLOB SOLUTION_CAUSAL_PIBT CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/solution/src/planner/causal_pibt/*.cpp")
file(GLOB SOLUTION_TFOG_PIBT CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/solution/src/planner/tfog_pibt/*.cpp")
file(GLOB SOLUTION_TICK_DIJKSTRA CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/solution/src/planner/tick_dijkstra/*.cpp")
file(GLOB SOLUTION_TRAFFIC_FLOW CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/solution/src/planner/traffic_flow/*.cpp")

set(SOLUTION_EPIBT_SOURCES
    ${SOLUTION_EPIBT_UTILS}
    ${SOLUTION_EPIBT_ENV}
    ${SOLUTION_EPIBT_PLANNER}
    ${SOLUTION_EPIBTX_PLANNER}
    ${SOLUTION_EPIBTX_LNS_PLANNER}
    ${SOLUTION_EPIBTX_MICRO_PLANNER}
    ${SOLUTION_EPIBTX_SNAPSHOT_PLANNER}
    ${SOLUTION_PEPIBTX_PLANNER}
    ${SOLUTION_MSEPIBTX_PLANNER}
    ${SOLUTION_PIBT_CLASSIC}
    ${SOLUTION_CAUSAL_PIBT}
    ${SOLUTION_TFOG_PIBT}
    ${SOLUTION_TICK_DIJKSTRA}
    ${SOLUTION_TRAFFIC_FLOW}
    "${CMAKE_CURRENT_SOURCE_DIR}/solution/src/scheduler/dp_scheduler.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/solution/src/scheduler/greedy/greedy_scheduler.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/solution/src/scheduler/greedy/multi_task_greedy_scheduler.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/solution/src/scheduler/hungarian/hungarian_greedy_scheduler.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/solution/src/scheduler/hungarian/topk_hungarian_greedy_scheduler.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/solution/src/scheduler/hungarian/component_topk_scheduler.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/solution/src/scheduler/ssp/ssp_greedy_scheduler.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/solution/src/scheduler/lns/lns_scheduler.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/solution/src/scheduler/lns/lns2_scheduler.cpp"
)
list(APPEND SOURCES ${SOLUTION_EPIBT_SOURCES})
list(APPEND SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/solution/src/bridge/shared_env_bridge.cpp")
list(APPEND SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/solution/src/bridge/bridge_state_convert.cpp")
list(APPEND SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/solution/src/bridge/bridge_action_convert.cpp")
list(APPEND SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/solution/src/bridge/bridge_logging.cpp")
list(APPEND SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/solution/src/bridge/world.cpp")
list(APPEND SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/solution/src/scheduler/scheduler_dispatch.cpp")
list(APPEND SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/solution/src/planner/planner_dispatch.cpp")

# Find Boost
ADD_DEFINITIONS(-DBOOST_LOG_DYN_LINK)
#SET(Boost_USE_STATIC_LIBS ON)
# Boost.System is header-only since 1.69; some installs ship no libboost_system — omit the CMake component.
find_package(Boost 1.49.0 REQUIRED COMPONENTS program_options filesystem log log_setup)
find_package(Threads REQUIRED)

# pybind11 нужен потому, что src/driver.cpp (unmodifiable) тянет
# <pybind11/embed.h>, и python/common/*.cpp регистрируют встроенный
# Python-мост для модуля MAPF (pyEntry/pyMAPFPlanner/pyTaskScheduler).
find_package(pybind11 REQUIRED)

include_directories( ${Boost_INCLUDE_DIRS} )
include_directories("python/common")

# Python-мост: заголовки unmodifiable, исходники unmodifiable. В проде
# при build'е lifelong'а эти файлы также вкомпилируются и слинкуются с
# pybind11::embed.
file(GLOB PY_BRIDGE_SOURCES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/python/common/*.cpp")

# Отдельный Python-модуль MAPF.so (нужен для standalone Python-скриптов
# из python/__init__.py). Конкретный набор файлов — как в upstream
# Start-Kit CMakeLists.
pybind11_add_module(MAPF
    "${CMAKE_CURRENT_SOURCE_DIR}/src/Grid.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/States.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/python/common/MAPFbinding.cpp"
)
target_compile_definitions(MAPF PRIVATE MAPF_SHARED_MODULE)

add_executable(lifelong ${SOURCES} ${PY_BRIDGE_SOURCES})
target_include_directories(lifelong PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/solution/src)
if(LORR_ENABLE_ASSERT)
    target_compile_definitions(lifelong PRIVATE LORR_ENABLE_ASSERT=1)
endif()
if(LORR_STATS)
    target_compile_definitions(lifelong PRIVATE LORR_STATS=1)
endif()

# Detect наш ли inc/SharedEnv.h (с полем step_planner_events_sink) или
# upstream (без поля, перезаписан на eval-сервере). Если наше — включаем
# step_planner per-boundary события: executor пишет в env->...sink,
# Simulator сериализует в out.json как поле "stepPlanner". На eval
# нет SharedEnv-полей наших → диагностика skip, код компилируется.
# См. solution/readme/planners/planner_modes.md.
file(READ ${CMAKE_CURRENT_SOURCE_DIR}/inc/SharedEnv.h _SHARED_ENV_CONTENT)
if(_SHARED_ENV_CONTENT MATCHES "step_planner_events_sink")
    message(STATUS "LORR_HAS_STEP_PLANNER_EVENTS_SINK: ON (custom inc/SharedEnv.h)")
    target_compile_definitions(lifelong PRIVATE LORR_HAS_STEP_PLANNER_EVENTS_SINK=1)
else()
    message(STATUS "LORR_HAS_STEP_PLANNER_EVENTS_SINK: OFF (upstream inc/SharedEnv.h)")
endif()
unset(_SHARED_ENV_CONTENT)

target_link_libraries(lifelong PRIVATE pybind11::embed ${Boost_LIBRARIES} Threads::Threads)
lorr_apply_crash_stacktrace(lifelong)
if(LORR_CRASH_STACKTRACE)
    target_sources(lifelong PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/solution/src/bridge/signal_backtrace.cpp")
endif()
lorr_apply_sanitize_address(lifelong)
lorr_apply_sanitize_thread(lifelong)
# Пороги логирования (solution/src/utils/log.hpp): прокидываем в lifelong те, что
# заданы на этапе configure. Не заданные — log.hpp применяет дефолт INFO.
foreach(_lorr_log_var LORR_LOG_LEVEL LORR_LOG_SCHED LORR_LOG_PLAN LORR_LOG_EXEC LORR_LOG_BRIDGE LORR_LOG_ENV LORR_LOG_GENERAL)
    if(DEFINED ${_lorr_log_var})
        target_compile_definitions(lifelong PRIVATE ${_lorr_log_var}=${${_lorr_log_var}})
        message(STATUS "${_lorr_log_var}: ${${_lorr_log_var}}")
    endif()
endforeach()

# epibtx_replay: оффлайн-стенд семейства EPIBTX. Грузит JSON-снимок планировочного
# состояния (lifelong пишет его при LORR_EPIBTX_SNAPSHOT_DUMP=1) и прогоняет
# EPIBTX / EPIBTX_LNS / PEPIBTX / PEPIBTX_LNS, сверяя score с эталоном. Линкуем фокусный
# набор — ровно то, что читает EPIBTX::solve() (utils + environment + epibt +
# epibtx + traffic_flow); без bridge / scheduler / pybind.
add_executable(epibtx_replay
    tools/epibtx_replay.cpp
    ${SOLUTION_EPIBT_UTILS}
    ${SOLUTION_EPIBT_ENV}
    ${SOLUTION_EPIBT_PLANNER}
    ${SOLUTION_EPIBTX_PLANNER}
    ${SOLUTION_EPIBTX_LNS_PLANNER}
    ${SOLUTION_EPIBTX_MICRO_PLANNER}
    ${SOLUTION_EPIBTX_SNAPSHOT_PLANNER}
    ${SOLUTION_PEPIBTX_PLANNER}
    ${SOLUTION_TRAFFIC_FLOW}
)
target_include_directories(epibtx_replay PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/solution/src)
if(LORR_ENABLE_ASSERT)
    target_compile_definitions(epibtx_replay PRIVATE LORR_ENABLE_ASSERT=1)
endif()
if(LORR_STATS)
    target_compile_definitions(epibtx_replay PRIVATE LORR_STATS=1)
endif()
target_link_libraries(epibtx_replay ${Boost_LIBRARIES} Threads::Threads)
lorr_apply_crash_stacktrace(epibtx_replay)
if(LORR_CRASH_STACKTRACE)
    target_sources(epibtx_replay PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/solution/src/bridge/signal_backtrace.cpp")
endif()
lorr_apply_sanitize_address(epibtx_replay)

# Переназначение задач (reassign) — теперь RUNTIME-конфиг
# `scheduler.enable_reassign` (config.hpp kDefaults / env `LORR_SCHEDULER_REASSIGN`),
# а НЕ compile-time макрос. Бывший option(LORR_SCHEDULER_ENABLE_REASSIGN) удалён.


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
    lorr_apply_crash_stacktrace(multi_step_plan_test)
    if(LORR_CRASH_STACKTRACE)
        target_sources(multi_step_plan_test PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/solution/src/bridge/signal_backtrace.cpp")
        target_include_directories(multi_step_plan_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/solution/src)
    endif()
    lorr_apply_sanitize_address(multi_step_plan_test)
    add_test(NAME multi_step_plan_test COMMAND multi_step_plan_test)

    add_executable(delay_generator_test
        tests/delay_generator_test.cpp
        src/DelayGenerator.cpp
        src/common.cpp
    )
    target_link_libraries(delay_generator_test ${Boost_LIBRARIES})
    lorr_apply_crash_stacktrace(delay_generator_test)
    if(LORR_CRASH_STACKTRACE)
        target_sources(delay_generator_test PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/solution/src/bridge/signal_backtrace.cpp")
        target_include_directories(delay_generator_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/solution/src)
    endif()
    lorr_apply_sanitize_address(delay_generator_test)
    add_test(NAME delay_generator_test COMMAND delay_generator_test)

    # HeuristicMatrix unit test: сверяет HeuristicMatrixPrecomputed и
    # HeuristicMatrixLazy (обе ветки build_row — BFS и Dial) с эталонной
    # heap-Дейкстрой на маленьких рукотворных картах.
    add_executable(heuristic_matrix_test
        tests/heuristic_matrix_test.cpp
        ${SOLUTION_EPIBT_UTILS}
        ${SOLUTION_EPIBT_ENV}
    )
    target_include_directories(heuristic_matrix_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/solution/src)
    if(LORR_ENABLE_ASSERT)
        target_compile_definitions(heuristic_matrix_test PRIVATE LORR_ENABLE_ASSERT=1)
    endif()
    target_link_libraries(heuristic_matrix_test ${Boost_LIBRARIES} Threads::Threads)
    lorr_apply_crash_stacktrace(heuristic_matrix_test)
    if(LORR_CRASH_STACKTRACE)
        target_sources(heuristic_matrix_test PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/solution/src/bridge/signal_backtrace.cpp")
    endif()
    lorr_apply_sanitize_address(heuristic_matrix_test)
    add_test(NAME heuristic_matrix_test COMMAND heuristic_matrix_test)

    # HeuristicMatrix micro-benchmark: замеряет build_row (Dial/BFS) vs
    # обычной heap-Дейкстры на всех .map-файлах репозитория. В CTest не
    # регистрируется — прогоняется вручную: `./build/heuristic_matrix_benchmark`
    # из корня репо (он ищет карты через относительные пути).
    add_executable(heuristic_matrix_benchmark
        tests/heuristic_matrix_benchmark.cpp
        ${SOLUTION_EPIBT_UTILS}
        ${SOLUTION_EPIBT_ENV}
    )
    target_include_directories(heuristic_matrix_benchmark PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/solution/src)
    if(LORR_ENABLE_ASSERT)
        target_compile_definitions(heuristic_matrix_benchmark PRIVATE LORR_ENABLE_ASSERT=1)
    endif()
    target_link_libraries(heuristic_matrix_benchmark ${Boost_LIBRARIES} Threads::Threads)
    lorr_apply_crash_stacktrace(heuristic_matrix_benchmark)
    if(LORR_CRASH_STACKTRACE)
        target_sources(heuristic_matrix_benchmark PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/solution/src/bridge/signal_backtrace.cpp")
    endif()
    # На iron_harvest (F ≈ 2.2M) AddressSanitizer ломает бенчмарк по
    # таймауту; sanitize-сборку для этого бинарника не включаем.

    # python_interface_test удалён вместе с поддержкой Python/pybind11.
endif()
