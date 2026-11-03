project(lifelong)

cmake_minimum_required(VERSION 3.16)
set(CMAKE_CXX_STANDARD 17)

IF(NOT CMAKE_BUILD_TYPE)
    SET(CMAKE_BUILD_TYPE "RELEASE")
ENDIF()

include_directories("inc")

# Optional tick dump for LiveViz (off by default, enable with -DENABLE_TICK_DUMP=ON)
option(ENABLE_TICK_DUMP "Enable per-tick state dump to stderr for LiveViz" OFF)
if(ENABLE_TICK_DUMP)
    add_definitions(-DENABLE_TICK_DUMP=1)
endif()

# Sanitizer builds for bug hunting (referenced by the Makefile asan-build
# target, which previously passed flags nothing read).
option(ENABLE_ASAN "Build with AddressSanitizer" OFF)
option(ENABLE_UBSAN "Build with UndefinedBehaviorSanitizer" OFF)
if(ENABLE_ASAN)
    add_compile_options(-fsanitize=address -fno-omit-frame-pointer)
    add_link_options(-fsanitize=address)
endif()
if(ENABLE_UBSAN)
    add_compile_options(-fsanitize=undefined -fno-sanitize-recover=undefined)
    add_link_options(-fsanitize=undefined)
endif()

# default planner
include_directories("default_planner")

file(GLOB SOURCES "src/*.cpp" "src/dp_fork/*.cpp" "default_planner/*.cpp")
file(GLOB DEFAULT_PLANNER_SOURCES "default_planner/*.cpp")

if(DEFINED ENV{LORR_BUILD_STAMP} AND NOT "$ENV{LORR_BUILD_STAMP}" STREQUAL "")
    set(LORR_BUILD_STAMP "$ENV{LORR_BUILD_STAMP}")
elseif(EXISTS "${CMAKE_SOURCE_DIR}/.bench_provenance")
    file(STRINGS "${CMAKE_SOURCE_DIR}/.bench_provenance" LORR_PROV_HASH_LINE
         REGEX "^PROV_GIT_HASH=")
    string(REGEX REPLACE "^PROV_GIT_HASH=" "" LORR_PROV_HASH
           "${LORR_PROV_HASH_LINE}")
    string(TIMESTAMP LORR_BUILD_UTC "%Y%m%dT%H%M%SZ" UTC)
    set(LORR_BUILD_STAMP "${LORR_PROV_HASH}-${LORR_BUILD_UTC}")
else()
    execute_process(
        COMMAND git rev-parse --short HEAD
        WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}"
        OUTPUT_VARIABLE LORR_GIT_HASH_SHORT
        OUTPUT_STRIP_TRAILING_WHITESPACE
        ERROR_QUIET)
    if(NOT LORR_GIT_HASH_SHORT)
        set(LORR_GIT_HASH_SHORT "unknown")
    endif()
    string(TIMESTAMP LORR_BUILD_UTC "%Y%m%dT%H%M%SZ" UTC)
    set(LORR_BUILD_STAMP "${LORR_GIT_HASH_SHORT}-${LORR_BUILD_UTC}")
endif()
message(STATUS "LORR_BUILD_STAMP: ${LORR_BUILD_STAMP}")

# ---------------------------------------------------------------------------
# Optional GPU multi-source BFS distance backbone (src/dp_fork/gpu_dist.cu).
#
# WHY: iron has ~2.2M walkable cells (~50x any other archive map, ~7x the
# dist_oracle exact-table limit). SYSU-LCIS's source-batched, level-sync
# GPU BFS is the only archive precedent that scales distance preprocessing
# to that size. The .cu is OPT-IN at runtime (LORR_GPU_DIST, default OFF)
# and CPU-fallback-mandatory.
#
# SAFETY: when CUDA is ABSENT at build time (the local + remote no-GPU
# machines, and the default eval image), this whole block is skipped: the
# .cu is never compiled, no -DLORR_CUDA, no cudart linked. The lifelong
# binary is then BYTE-IDENTICAL to today's CPU-only build. gpu_dist.h's
# CPU twin (always compiled, plain C++) is the reference + the fallback.
include(CheckLanguage)
check_language(CUDA)
set(LORR_GPU_DIST_SRC "")
set(LORR_HAVE_CUDA OFF)
if(CMAKE_CUDA_COMPILER)
    find_package(CUDAToolkit QUIET)
    if(CUDAToolkit_FOUND)
        enable_language(CUDA)
        set(LORR_HAVE_CUDA ON)
        set(LORR_GPU_DIST_SRC "src/dp_fork/gpu_dist.cu")
        # A10G (eval GPU) is sm_86. -O3 device code; cudart linked statically
        # below so the binary does not need a cudart .so at runtime.
        # LORR_CUDA_ARCHS overrides at configure time (the bench box builds
        # sm_86 only -> roughly halves the nvcc device-compile window).
        if(DEFINED ENV{LORR_CUDA_ARCHS})
            set(CMAKE_CUDA_ARCHITECTURES $ENV{LORR_CUDA_ARCHS})
        else()
            set(CMAKE_CUDA_ARCHITECTURES 75 86)  # 75=RTX2060S(remote test), 86=A10G(eval)
        endif()
        set(CMAKE_CUDA_FLAGS "${CMAKE_CUDA_FLAGS} -O3")
        message(STATUS "LORR_CUDA: CUDA toolkit found -> compiling gpu_dist.cu (sm_75+86, opt-in via LORR_GPU_DIST, default OFF)")
    else()
        message(STATUS "LORR_CUDA: CUDA compiler found but CUDAToolkit package missing -> CPU-only build (unchanged)")
    endif()
else()
    message(STATUS "LORR_CUDA: no CUDA toolkit -> CPU-only build (binary identical to today; gpu_dist.cu not compiled)")
endif()


# Find Boost
ADD_DEFINITIONS(-DBOOST_LOG_DYN_LINK)
# NB: no "system" component — boost_system is header-only since 1.69 and
# Boost 1.90 (homebrew) no longer ships a CMake target for it; the eval
# image's 1.74 links fine without it.
find_package( Boost 1.49.0 REQUIRED COMPONENTS program_options filesystem log log_setup)
include_directories( ${Boost_INCLUDE_DIRS} )
find_package(Threads REQUIRED)

# ATLAS_ONLY_BUILD: build ONLY the atlas-only `lifelong-atlas` submission binary
# (the pristine framework with the three participant entry TUs replaced by Atlas
# adapters, both legacy solver trees absent). OFF by default -- when OFF the
# normal `lifelong` build and every target below are configured UNCHANGED. The
# recovery deletion gate (atlas/tools/deletion_build_gate.sh) configures a clean
# archive with -DATLAS_ONLY_BUILD=ON after removing src/dp_fork and rovnou.
option(ATLAS_ONLY_BUILD "Build the atlas-only lifelong-atlas binary" OFF)

# rovnou from-scratch lane: compile the single adapter TU into the main binary,
# but keep its standalone tests under `make -C rovnou test`. The from-scratch
# tree is removed in the atlas-only submission, so its subdirectory is configured
# for the normal build only.
if(NOT ATLAS_ONLY_BUILD)
    set(ROVNOU_BUILD_TESTS OFF CACHE BOOL "Build rovnou standalone tests" FORCE)
    add_subdirectory(rovnou EXCLUDE_FROM_ALL)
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

# Atlas controller (owner wiring, A0 vertical slice I1b+I2), as a STATIC library so
# EVERY target that compiles the gated src/ entries (which #include the bridge
# header and call atlas::integration::controller_*) links the same objects and gets
# the atlas include root. The framework bridge TU is the only atlas source that
# includes protected framework headers; the rest are the framework-free
# controller-runtime dependencies it drives (schedule + plan + certify). It
# references NO legacy tree, so it is built identically for the normal `lifelong`
# and the atlas-only `lifelong-atlas` profiles. The PUBLIC include dir propagates
# "-I atlas" to every linker of this library, so a consumer need only link it.
add_library(atlas_controller STATIC
    atlas/integration/framework_bridge_entry.cpp
    atlas/integration/controller_runtime.cpp
    atlas/integration/snapshot_adapter.cpp
    atlas/joint/pibt.cpp
    atlas/joint/lllg/config_key.cpp
    atlas/joint/lllg/soft_reservations.cpp
    atlas/joint/lllg/guidance_search.cpp
    atlas/joint/lllg/local_guidance.cpp
    atlas/joint/lllg/constraint_tree.cpp
    atlas/joint/lllg/warm_start.cpp
    atlas/joint/lllg/successor_generator.cpp
    atlas/joint/lllg/lacam_search.cpp
    atlas/joint/lllg/planner.cpp
    atlas/joint/priority_seed.cpp
    atlas/joint/liveness_repair.cpp
    atlas/map/oriented_topology.cpp
    atlas/route/oriented_astar.cpp
    atlas/route/route_cache.cpp
    atlas/exec/execution_runtime.cpp
    atlas/schedule/greedy_scheduler.cpp
    atlas/schedule/ownership_ledger.cpp
    atlas/schedule/schedule_patch.cpp)
target_include_directories(atlas_controller PUBLIC "${CMAKE_SOURCE_DIR}/atlas")

if(ATLAS_ONLY_BUILD)
    # ---- atlas-only submission binary (recovery R0 deletion build) -----------
    # The pristine framework src/ set MINUS the three participant entries the
    # evaluator overwrites (MAPFPlanner/TaskScheduler/Executor), PLUS the Atlas
    # adapter TUs that DEFINE those framework methods by delegating to the Atlas
    # bridge. driver.cpp stays (it owns main()). No legacy tree is globbed or
    # linked, and the two fork directories are absent in this profile: the
    # controller is the sole arm and the participant methods reference no fork.
    file(GLOB ATLAS_FRAMEWORK_SOURCES "src/*.cpp")
    list(FILTER ATLAS_FRAMEWORK_SOURCES EXCLUDE REGEX
        ".*/(MAPFPlanner|TaskScheduler|Executor)\\.cpp$")
    add_executable(lifelong-atlas
        ${PY_BRIDGE_SOURCES}
        ${ATLAS_FRAMEWORK_SOURCES}
        atlas/integration/framework_planner_entry.cpp
        atlas/integration/framework_scheduler_entry.cpp
        atlas/integration/framework_executor_entry.cpp)
    # pybind11::embed: the pristine driver.cpp starts an embedded interpreter and
    # the python bridge subclasses link against it (the smoke never selects them).
    target_link_libraries(lifelong-atlas PRIVATE
        pybind11::embed ${Boost_LIBRARIES} Threads::Threads atlas_controller)
    target_compile_definitions(lifelong-atlas PRIVATE
        LORR_BUILD_STAMP="${LORR_BUILD_STAMP}")
else()
    # ---- normal build (unchanged from before ATLAS_ONLY_BUILD landed) --------
    add_executable(lifelong ${PY_BRIDGE_SOURCES} ${SOURCES} ${LORR_GPU_DIST_SRC})
    target_sources(lifelong PRIVATE rovnou/adapters/rovnou_entry.cpp)
    # Threads::Threads: the parallel restart racing (LORR_RESTARTS_PAR,
    # src/dp_fork/restart_racing.h) spawns std::thread workers. glibc 2.35 folds
    # pthread into libc so a missing link silently works on the eval box, but link
    # it explicitly so the parallel path is correct on every toolchain.
    target_link_libraries(lifelong PRIVATE pybind11::embed ${Boost_LIBRARIES} Threads::Threads rovnou_core)
    target_compile_definitions(lifelong PRIVATE LORR_BUILD_STAMP="${LORR_BUILD_STAMP}")
    target_link_libraries(lifelong PRIVATE atlas_controller)
    # GPU path: compile the whole target with -DLORR_CUDA (so gpu_dist.h's
    # #ifdef LORR_CUDA branches are active) and link cudart statically. When CUDA
    # was not found this is a no-op and the binary is unchanged.
    if(LORR_HAVE_CUDA)
        target_compile_definitions(lifelong PRIVATE LORR_CUDA)
        target_link_libraries(lifelong PRIVATE CUDA::cudart_static)
    endif()

    add_executable(gg_solver tools/gg_solver.cpp)
    target_include_directories(gg_solver PRIVATE
        "${CMAKE_SOURCE_DIR}/inc"
        "${CMAKE_SOURCE_DIR}/src/dp_fork"
        "${CMAKE_SOURCE_DIR}/tools"
        "${CMAKE_SOURCE_DIR}/default_planner"
    )
    target_link_libraries(gg_solver PRIVATE Threads::Threads)
endif()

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
# The dev/test targets compile legacy-tree sources (src/dp_fork/*.cpp) and link
# rovnou_core directly, both absent in the atlas-only profile, so they are
# configured for the normal build only.
if(BUILD_TESTS AND NOT ATLAS_ONLY_BUILD)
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

    # GPU distance backbone CPU-twin + gating test (header-only; never touches
    # the .cu or CUDA — runs on any g++/ctest host, including the no-GPU box).
    add_executable(gpu_dist_test tests/gpu_dist_test.cpp)
    add_test(NAME gpu_dist_test COMMAND gpu_dist_test)

    add_executable(btpg_switch_test tests/btpg_switch_test.cpp)
    add_test(NAME btpg_switch_test COMMAND btpg_switch_test)

    add_executable(parallel_lns_test tests/parallel_lns_test.cpp)
    target_include_directories(parallel_lns_test PRIVATE
        "${CMAKE_SOURCE_DIR}/src/dp_fork"
    )
    target_link_libraries(parallel_lns_test PRIVATE Threads::Threads)
    add_test(NAME parallel_lns_test COMMAND parallel_lns_test)

    add_executable(parallel_guide_safety_test tests/parallel_guide_safety_test.cpp)
    target_include_directories(parallel_guide_safety_test PRIVATE
        "${CMAKE_SOURCE_DIR}/inc"
        "${CMAKE_SOURCE_DIR}/default_planner"
        "${CMAKE_SOURCE_DIR}/src/dp_fork"
    )
    add_test(NAME parallel_guide_safety_test COMMAND parallel_guide_safety_test)

    add_executable(parallel_guide_gate_test
        tests/parallel_guide_gate_test.cpp
        default_planner/utils.cpp)
    target_include_directories(parallel_guide_gate_test PRIVATE
        "${CMAKE_SOURCE_DIR}/inc"
        "${CMAKE_SOURCE_DIR}/default_planner"
        "${CMAKE_SOURCE_DIR}/src/dp_fork"
    )
    target_link_libraries(parallel_guide_gate_test PRIVATE Threads::Threads)
    add_test(NAME parallel_guide_gate_unset_default_off
             COMMAND parallel_guide_gate_test unset_default_off)
    add_test(NAME parallel_guide_gate_unset_default_on
             COMMAND parallel_guide_gate_test unset_default_on)
    add_test(NAME parallel_guide_gate_env_off_overrides
             COMMAND parallel_guide_gate_test env_off_overrides)
    add_test(NAME parallel_guide_gate_env_on_overrides
             COMMAND parallel_guide_gate_test env_on_overrides)
    add_test(NAME parallel_guide_gate_batch_map_default
             COMMAND parallel_guide_gate_test batch_map_default)
    add_test(NAME parallel_guide_gate_batch_fallback
             COMMAND parallel_guide_gate_test batch_fallback)
    add_test(NAME parallel_guide_gate_batch_env_overrides
             COMMAND parallel_guide_gate_test batch_env_overrides)
    add_test(NAME parallel_guide_gate_small_map_env_on_requires_eligibility
             COMMAND parallel_guide_gate_test small_map_env_on_requires_eligibility)
    add_test(NAME parallel_guide_gate_eligible_unset_still_off
             COMMAND parallel_guide_gate_test eligible_unset_still_off)
    add_test(NAME parallel_guide_gate_large_map_env_on_allowed
             COMMAND parallel_guide_gate_test large_map_env_on_allowed)

    add_executable(fw_replan_cap_test
        tests/fw_replan_cap_test.cpp
        src/dp_fork/flow.cpp
        src/dp_fork/search.cpp
        default_planner/heuristics.cpp
        default_planner/utils.cpp)
    target_include_directories(fw_replan_cap_test PRIVATE
        "${CMAKE_SOURCE_DIR}/inc"
        "${CMAKE_SOURCE_DIR}/default_planner"
        "${CMAKE_SOURCE_DIR}/src/dp_fork"
    )
    add_test(NAME fw_replan_cap_unset_default_zero
             COMMAND fw_replan_cap_test unset_default_zero)
    add_test(NAME fw_replan_cap_map_default
             COMMAND fw_replan_cap_test map_default)
    add_test(NAME fw_replan_cap_env_overrides
             COMMAND fw_replan_cap_test env_overrides)
    add_test(NAME fw_replan_cap_env_zero_unbounded
             COMMAND fw_replan_cap_test env_zero_unbounded)
    add_test(NAME fw_replan_cap_negative_falls_back
             COMMAND fw_replan_cap_test negative_falls_back)

    # Stall-triggered LaCAM deadlock rescue valve pure core (header-only; the
    # LaCAM(loc,ori) core is framework-independent). NOVEL_ARCHITECTURE 5.1.
    add_executable(rescue_valve_test tests/rescue_valve_test.cpp)
    target_include_directories(rescue_valve_test PRIVATE
        "${CMAKE_SOURCE_DIR}/src/dp_fork"
    )
    add_test(NAME rescue_valve_core COMMAND rescue_valve_test)

    # Coordinate-free structural features for cross-map guidance transfer
    # (header-only; framework-independent). NOVEL_ARCHITECTURE 5.5.
    add_executable(guide_transfer_test tests/guide_transfer_test.cpp)
    target_include_directories(guide_transfer_test PRIVATE
        "${CMAKE_SOURCE_DIR}/src/dp_fork"
    )
    add_test(NAME guide_transfer_core COMMAND guide_transfer_test)

    # Articulation-point hierarchical decomposition (header-only; iterative
    # Tarjan, framework-independent). NOVEL_ARCHITECTURE 5.3.
    add_executable(hier_decomp_test tests/hier_decomp_test.cpp)
    target_include_directories(hier_decomp_test PRIVATE
        "${CMAKE_SOURCE_DIR}/src/dp_fork"
    )
    add_test(NAME hier_decomp_core COMMAND hier_decomp_test)

    # Space-time junction reservation scheduler (header-only, framework-
    # independent). NOVEL_ARCHITECTURE 5.2.
    add_executable(junction_reservation_test tests/junction_reservation_test.cpp)
    target_include_directories(junction_reservation_test PRIVATE
        "${CMAKE_SOURCE_DIR}/src/dp_fork"
    )
    add_test(NAME junction_reservation_core COMMAND junction_reservation_test)

    add_executable(parallel_guide_prewarm_test
        tests/parallel_guide_prewarm_test.cpp
        src/dp_fork/flow.cpp
        src/dp_fork/search.cpp
        default_planner/heuristics.cpp
        default_planner/utils.cpp
    )
    target_include_directories(parallel_guide_prewarm_test PRIVATE
        "${CMAKE_SOURCE_DIR}/inc"
        "${CMAKE_SOURCE_DIR}/default_planner"
        "${CMAKE_SOURCE_DIR}/src/dp_fork"
    )
    target_link_libraries(parallel_guide_prewarm_test PRIVATE Threads::Threads)
    add_test(NAME parallel_guide_prewarm_test
             COMMAND parallel_guide_prewarm_test)

    # LORR_TURN_W (Stage-1 guide-A* turn penalty) gate: unset inherits the
    # per-map default, env value parses, and env 0 is a kill switch.
    add_executable(turn_penalty_gate_test tests/turn_penalty_gate_test.cpp)
    target_include_directories(turn_penalty_gate_test PRIVATE
        "${CMAKE_SOURCE_DIR}/src/dp_fork")
    add_test(NAME turn_penalty_gate_unset COMMAND turn_penalty_gate_test 0)
    add_test(NAME turn_penalty_gate_map_default COMMAND turn_penalty_gate_test 2 2)
    add_test(NAME turn_penalty_gate_value COMMAND turn_penalty_gate_test 2)
    add_test(NAME turn_penalty_gate_env_off COMMAND turn_penalty_gate_test 0 2)
    set_tests_properties(turn_penalty_gate_value PROPERTIES ENVIRONMENT "LORR_TURN_W=2")
    set_tests_properties(turn_penalty_gate_env_off PROPERTIES ENVIRONMENT "LORR_TURN_W=0")

    # LORR_PHI (SM2(b) local guidance) unit tests: SoftCT reversibility, chi
    # detour, shift-by-realized, m monotonicity, injection order, OFF identity,
    # [PHI] fields. Header-only + framework-free (local_phi.h).
    add_executable(local_phi_test tests/local_phi_test.cpp)
    target_include_directories(local_phi_test PRIVATE
        "${CMAKE_SOURCE_DIR}/src/dp_fork")
    add_test(NAME local_phi_test COMMAND local_phi_test)

    # OP1 objective study (docs/OP_TRACK_PLAN.md OP1): the counterfactual
    # correlation + multi-window cumulative margin harness. Emits [OPGEN_MW]
    # lines consumed by opgen_corr.py. Framework-free (-I src).
    add_executable(objective_correlation_test tests/objective_correlation_test.cpp)
    target_include_directories(objective_correlation_test PRIVATE
        "${CMAKE_SOURCE_DIR}/src")
    add_test(NAME objective_correlation_test COMMAND objective_correlation_test)

    # OP1 real-run producer form computations (docs/OP_TRACK_PLAN.md OP1):
    # LORR_OPGEN_DUMP per-candidate objective forms + 2-window realized proxy.
    add_executable(op_gen_dump_test tests/op_gen_dump_test.cpp)
    target_include_directories(op_gen_dump_test PRIVATE
        "${CMAKE_SOURCE_DIR}/src/dp_fork")
    add_test(NAME op_gen_dump_test COMMAND op_gen_dump_test)

    add_executable(race_accept_log_test tests/race_accept_log_test.cpp)
    target_include_directories(race_accept_log_test PRIVATE
        "${CMAKE_SOURCE_DIR}/inc"
        "${CMAKE_SOURCE_DIR}/default_planner")
    add_test(NAME race_accept_log_test COMMAND race_accept_log_test)

    add_executable(epibt_race_test tests/epibt_race_test.cpp)
    target_include_directories(epibt_race_test PRIVATE
        "${CMAKE_SOURCE_DIR}/inc"
        "${CMAKE_SOURCE_DIR}/default_planner")
    add_test(NAME epibt_race_test COMMAND epibt_race_test)

    # OP1 definitive discriminator (docs/OP_TRACK_PLAN.md OP1): LORR_OPGEN_VAR
    # distance-tied rotation-headroom among EPIBT op candidates.
    add_executable(op_gen_var_test tests/op_gen_var_test.cpp)
    target_include_directories(op_gen_var_test PRIVATE
        "${CMAKE_SOURCE_DIR}/src/dp_fork")
    add_test(NAME op_gen_var_test COMMAND op_gen_var_test)

    # OP2 tie-level rotation-aware objective (docs/OP_TRACK_PLAN.md OP2):
    # LORR_EPIBT_TIEROT breaks EPIBT distance ties by rotation (sub-unit only).
    add_executable(epibt_tierot_test tests/epibt_tierot_test.cpp)
    target_include_directories(epibt_tierot_test PRIVATE
        "${CMAKE_SOURCE_DIR}/src/dp_fork")
    add_test(NAME epibt_tierot_test COMMAND epibt_tierot_test)

    # OP3 compounding op-SA acceptance (docs/OP_TRACK_PLAN.md OP3):
    # round_throughput_score replaces distance-only weighted_progress as the
    # LORR_EPIBT_OPSA_TPUT Metropolis acceptance objective.
    add_executable(op3_accept_test tests/op3_accept_test.cpp)
    target_include_directories(op3_accept_test PRIVATE
        "${CMAKE_SOURCE_DIR}/src/dp_fork")
    add_test(NAME op3_accept_test COMMAND op3_accept_test)

    # OP1 correlation gate computer (docs/OP_TRACK_PLAN.md OP1/C1): parses the
    # [OPGEN] dump and computes the multi-window/compounding Spearman gate.
    # Dependency-free python; registered as a ctest command.
    add_test(NAME opgen_corr_test
             COMMAND python3 "${CMAKE_SOURCE_DIR}/tests/opgen_corr_test.py")

    # GGO-G1 (docs/GGO_G1_IMPL.md §5): .w byte format golden, expand_field
    # identity/clamp, optimize split/checkpoint. Dependency-free python.
    add_test(NAME ggo_test
             COMMAND python3 "${CMAKE_SOURCE_DIR}/tests/ggo/test_ggo.py")

    # field_synth -> .w bridge (docs/OFFLINE_ANNEAL_SMALLMAP_PLAN.md §1.5 OF-0b):
    # counterflow -> minority-direction Int4 penalty, get_d-consistent, round-trip.
    add_test(NAME ggo_synth_to_w_test
             COMMAND python3 "${CMAKE_SOURCE_DIR}/tests/ggo/test_synth_to_w.py")

    # Multi-density instance generator (docs/OFFLINE_ANNEAL_SMALLMAP_PLAN.md
    # OF-0c): prefix-nested start ladders + generated 2-errand task pools.
    add_test(NAME ggo_gen_density_test
             COMMAND python3 "${CMAKE_SOURCE_DIR}/tests/ggo/test_gen_density.py")

    # Multi-density fitness (docs/OFFLINE_ANNEAL_SMALLMAP_PLAN.md OF-0d):
    # (density x seed) CRN grid, paired-baseline normalization, per-density
    # floors, EngageError penalize-continue. Dependency-free (run_one mocked).
    add_test(NAME ggo_multi_density_test
             COMMAND python3 "${CMAKE_SOURCE_DIR}/tests/ggo/test_multi_density_fitness.py")

    # LORR_ROT_W (PIBT rot_rank multiplier) gate: unset => 1 (identity), env value parses.
    add_executable(rot_weight_gate_test tests/rot_weight_gate_test.cpp)
    target_include_directories(rot_weight_gate_test PRIVATE
        "${CMAKE_SOURCE_DIR}/src/dp_fork")
    add_test(NAME rot_weight_gate_unset COMMAND rot_weight_gate_test 1)
    add_test(NAME rot_weight_gate_value COMMAND rot_weight_gate_test 3)
    set_tests_properties(rot_weight_gate_value PROPERTIES ENVIRONMENT "LORR_ROT_W=3")

    # Regression lock for the maze LANES ship: penalty=10 engages (conn=ok),
    # penalty=100 disconnects the 31 one-wide cells -> conn=FAIL -> inert.
    add_executable(maze_lanes_trap_test tests/maze_lanes_trap_test.cpp)
    target_include_directories(maze_lanes_trap_test PRIVATE
        "${CMAKE_SOURCE_DIR}/src/dp_fork")
    add_test(NAME maze_lanes_trap_test COMMAND maze_lanes_trap_test
             "${CMAKE_SOURCE_DIR}/example_problems/maze.domain/maps/maze-32-32-2.map")

    add_executable(parallel_guide_flow_snapshot_test
        tests/parallel_guide_flow_snapshot_test.cpp
        src/dp_fork/flow.cpp
        src/dp_fork/search.cpp
        default_planner/heuristics.cpp
        default_planner/utils.cpp
    )
    target_include_directories(parallel_guide_flow_snapshot_test PRIVATE
        "${CMAKE_SOURCE_DIR}/inc"
        "${CMAKE_SOURCE_DIR}/default_planner"
        "${CMAKE_SOURCE_DIR}/src/dp_fork"
    )
    target_link_libraries(parallel_guide_flow_snapshot_test PRIVATE Threads::Threads)
    add_test(NAME parallel_guide_flow_snapshot_test
             COMMAND parallel_guide_flow_snapshot_test)

    add_executable(fw_jacobi_test
        tests/fw_jacobi_test.cpp
        src/dp_fork/flow.cpp
        src/dp_fork/search.cpp
        default_planner/heuristics.cpp
        default_planner/utils.cpp
    )
    target_include_directories(fw_jacobi_test PRIVATE
        "${CMAKE_SOURCE_DIR}/inc"
        "${CMAKE_SOURCE_DIR}/default_planner"
        "${CMAKE_SOURCE_DIR}/src/dp_fork"
    )
    target_link_libraries(fw_jacobi_test PRIVATE Threads::Threads)
    add_test(NAME fw_jacobi_test COMMAND fw_jacobi_test)

    # Read-only rollout-heuristic seam (readonly_h.h): the parallel restart
    # racing workers' no-insert cache discipline that replaced dist_seal's
    # full-map drains (the measured orz 0-task / 16 GB collapse).
    add_executable(readonly_gph_test
        tests/readonly_gph_test.cpp
        default_planner/heuristics.cpp
        default_planner/utils.cpp
    )
    target_include_directories(readonly_gph_test PRIVATE
        "${CMAKE_SOURCE_DIR}/inc"
        "${CMAKE_SOURCE_DIR}/default_planner"
        "${CMAKE_SOURCE_DIR}/src/dp_fork"
    )
    target_link_libraries(readonly_gph_test PRIVATE Threads::Threads)
    add_test(NAME readonly_gph_test COMMAND readonly_gph_test)

    add_executable(fw_multistart_test
        tests/fw_multistart_test.cpp
        src/dp_fork/flow.cpp
        src/dp_fork/search.cpp
        default_planner/heuristics.cpp
        default_planner/utils.cpp)
    target_include_directories(fw_multistart_test PRIVATE
        "${CMAKE_SOURCE_DIR}/inc"
        "${CMAKE_SOURCE_DIR}/default_planner"
        "${CMAKE_SOURCE_DIR}/src/dp_fork"
    )
    target_link_libraries(fw_multistart_test PRIVATE Threads::Threads)
    add_test(NAME fw_multistart_gate_default
             COMMAND fw_multistart_test gate_default)
    add_test(NAME fw_multistart_gate_on
             COMMAND fw_multistart_test gate_on)
    set_tests_properties(fw_multistart_gate_on PROPERTIES
        ENVIRONMENT "LORR_FW_MULTISTART=on;LORR_FW_MULTISTART_N=3")
    add_test(NAME fw_multistart_run COMMAND fw_multistart_test)

    add_executable(static_guidance_test
        tests/static_guidance_test.cpp
        src/dp_fork/flow.cpp
        src/dp_fork/search.cpp
        default_planner/heuristics.cpp
        default_planner/utils.cpp
    )
    target_include_directories(static_guidance_test PRIVATE
        "${CMAKE_SOURCE_DIR}/inc"
        "${CMAKE_SOURCE_DIR}/default_planner"
        "${CMAKE_SOURCE_DIR}/src/dp_fork"
    )
    target_compile_options(static_guidance_test PRIVATE -UNDEBUG)
    add_test(NAME static_guidance_test COMMAND static_guidance_test)

    # Production PIBT regret tie-break (docs/LACAM_REVIVAL_PLAN.md Phase R):
    # pure per-agent x 5-slot regret EWMA core. Header-only, no framework deps.
    add_executable(pibt_regret_test tests/pibt_regret_test.cpp)
    target_include_directories(pibt_regret_test PRIVATE
        "${CMAKE_SOURCE_DIR}/src/dp_fork")
    target_compile_options(pibt_regret_test PRIVATE -UNDEBUG)
    add_test(NAME pibt_regret_test COMMAND pibt_regret_test)

    # causalPIBT recursion-depth cap (DEEP_ARCH_INVESTMENT candidate C, C-1 crash
    # fix): the priority-inheritance recursion overflows the worker-thread stack
    # on large fleets. Header-only pure helper.
    add_executable(pibt_depth_test tests/pibt_depth_test.cpp)
    target_include_directories(pibt_depth_test PRIVATE
        "${CMAKE_SOURCE_DIR}/src/dp_fork")
    target_compile_options(pibt_depth_test PRIVATE -UNDEBUG)
    add_test(NAME pibt_depth_test COMMAND pibt_depth_test)

    # Exact all-pairs distance oracle (orz P0, allpairs_oracle.h).
    add_executable(allpairs_oracle_test tests/allpairs_oracle_test.cpp)
    target_include_directories(allpairs_oracle_test PRIVATE
        "${CMAKE_SOURCE_DIR}/src/dp_fork")
    target_compile_options(allpairs_oracle_test PRIVATE -UNDEBUG)
    target_link_libraries(allpairs_oracle_test Threads::Threads)
    add_test(NAME allpairs_oracle_test COMMAND allpairs_oracle_test)

    # causalPIBT push work-counter bound (orz P2, pibt_work.h).
    add_executable(pibt_work_test tests/pibt_work_test.cpp)
    target_include_directories(pibt_work_test PRIVATE
        "${CMAKE_SOURCE_DIR}/src/dp_fork")
    target_compile_options(pibt_work_test PRIVATE -UNDEBUG)
    add_test(NAME pibt_work_test COMMAND pibt_work_test)

    add_executable(race_writeback_test
        tests/race_writeback_test.cpp
        src/dp_fork/flow.cpp
        src/dp_fork/search.cpp
        default_planner/heuristics.cpp
        default_planner/utils.cpp
    )
    target_include_directories(race_writeback_test PRIVATE
        "${CMAKE_SOURCE_DIR}/inc"
        "${CMAKE_SOURCE_DIR}/default_planner"
        "${CMAKE_SOURCE_DIR}/src/dp_fork"
    )
    add_test(NAME race_writeback_test COMMAND race_writeback_test)

    add_executable(trajlns_metrics_test tests/trajlns_metrics_test.cpp)
    target_include_directories(trajlns_metrics_test PRIVATE
        "${CMAKE_SOURCE_DIR}/inc"
        "${CMAKE_SOURCE_DIR}/default_planner"
    )
    add_test(NAME trajlns_metrics_test COMMAND trajlns_metrics_test)

    add_executable(routing_supply_test tests/routing_supply_test.cpp)
    target_include_directories(routing_supply_test PRIVATE
        "${CMAKE_SOURCE_DIR}/src/dp_fork"
    )
    target_compile_options(routing_supply_test PRIVATE -UNDEBUG)
    add_test(NAME routing_supply_test COMMAND routing_supply_test)

    add_executable(alt_subset_test tests/alt_subset_test.cpp)
    target_include_directories(alt_subset_test PRIVATE
        "${CMAKE_SOURCE_DIR}/src/dp_fork"
    )
    target_compile_options(alt_subset_test PRIVATE -UNDEBUG)
    add_test(NAME alt_subset_test COMMAND alt_subset_test)

    add_executable(guide_admission_test tests/guide_admission_test.cpp)
    target_include_directories(guide_admission_test PRIVATE
        "${CMAKE_SOURCE_DIR}/src/dp_fork"
    )
    target_compile_options(guide_admission_test PRIVATE -UNDEBUG)
    add_test(NAME guide_admission_logic COMMAND guide_admission_test logic)
    add_test(NAME guide_admission_off COMMAND guide_admission_test off)
    add_test(NAME guide_admission_gate COMMAND guide_admission_test gate)
    set_tests_properties(guide_admission_gate PROPERTIES
        ENVIRONMENT "LORR_GUIDE_ADMIT=stuck")

    add_executable(goal_bfs_test tests/goal_bfs_test.cpp)
    target_include_directories(goal_bfs_test PRIVATE
        "${CMAKE_SOURCE_DIR}/inc"
        "${CMAKE_SOURCE_DIR}/default_planner"
        "${CMAKE_SOURCE_DIR}/src/dp_fork"
    )
    target_compile_options(goal_bfs_test PRIVATE -UNDEBUG)
    add_test(NAME goal_bfs_test COMMAND goal_bfs_test)

    # O1C v3 background BFS prefetch (docs/O1C_V3_BG_PREFETCH_PLAN.md).
    add_executable(goal_bfs_prefetch_test tests/goal_bfs_prefetch_test.cpp)
    target_include_directories(goal_bfs_prefetch_test PRIVATE
        "${CMAKE_SOURCE_DIR}/inc"
        "${CMAKE_SOURCE_DIR}/default_planner"
        "${CMAKE_SOURCE_DIR}/src/dp_fork"
    )
    target_compile_options(goal_bfs_prefetch_test PRIVATE -UNDEBUG)
    target_link_libraries(goal_bfs_prefetch_test PRIVATE Threads::Threads)
    add_test(NAME goal_bfs_prefetch_test COMMAND goal_bfs_prefetch_test)

    add_executable(h0_probe_test tests/h0_probe_test.cpp)
    target_include_directories(h0_probe_test PRIVATE
        "${CMAKE_SOURCE_DIR}/inc"
        "${CMAKE_SOURCE_DIR}/src/dp_fork"
    )
    target_compile_options(h0_probe_test PRIVATE -UNDEBUG)
    add_test(NAME h0_probe_default COMMAND h0_probe_test off)
    add_test(NAME h0_probe_alt COMMAND h0_probe_test alt)
    add_test(NAME h0_probe_h0 COMMAND h0_probe_test h0)
    add_test(NAME h0_probe_m1 COMMAND h0_probe_test m1)
    add_test(NAME h0_probe_alt_sel_mix COMMAND h0_probe_test alt_sel_mix)
    set_tests_properties(h0_probe_alt PROPERTIES ENVIRONMENT "LORR_ALT=on")
    set_tests_properties(h0_probe_h0 PROPERTIES ENVIRONMENT "LORR_H0=on")
    set_tests_properties(h0_probe_m1 PROPERTIES
        ENVIRONMENT "LORR_ALT_K=64;LORR_GUIDE_ADMIT=stuck;LORR_ANTI_OSC=on")
    set_tests_properties(h0_probe_alt_sel_mix PROPERTIES
        ENVIRONMENT "LORR_ALT_SEL=mix")

    add_executable(qdepth_metrics_test tests/qdepth_metrics_test.cpp)
    target_include_directories(qdepth_metrics_test PRIVATE
        "${CMAKE_SOURCE_DIR}/inc"
        "${CMAKE_SOURCE_DIR}/src/dp_fork"
    )
    add_test(NAME qdepth_metrics_test COMMAND qdepth_metrics_test)

    # Agent-microscope [TRACE] rails (docs/MICROSCOPE_PLAN.md §2). -UNDEBUG keeps
    # the pure-seam asserts live in release configs.
    add_executable(trace_test tests/trace_test.cpp)
    target_include_directories(trace_test PRIVATE
        "${CMAKE_SOURCE_DIR}/inc"
        "${CMAKE_SOURCE_DIR}/src/dp_fork"
    )
    target_compile_options(trace_test PRIVATE -UNDEBUG)
    add_test(NAME trace_test COMMAND trace_test)

    add_executable(route_eff_test tests/route_eff_test.cpp)
    target_include_directories(route_eff_test PRIVATE
        "${CMAKE_SOURCE_DIR}/src/dp_fork"
    )
    add_test(NAME route_eff_test COMMAND route_eff_test)

    add_executable(flow_sum_test tests/flow_sum_test.cpp)
    target_include_directories(flow_sum_test PRIVATE
        "${CMAKE_SOURCE_DIR}/src/dp_fork"
    )
    add_test(NAME flow_sum_test COMMAND flow_sum_test)

    add_test(NAME route_decomp_test
             COMMAND python3 "${CMAKE_SOURCE_DIR}/tests/route_decomp_test.py")
    add_test(NAME field_synth_test
             COMMAND python3 "${CMAKE_SOURCE_DIR}/tests/field_synth_test.py")

    # T3 counterfactual replayer capability-A atom (docs/MICROSCOPE_PLAN.md §5).
    add_executable(replayer_test tests/replayer_test.cpp)
    target_compile_options(replayer_test PRIVATE -UNDEBUG)
    add_test(NAME replayer_test COMMAND replayer_test)

    # AE-0 realized-domain-annealing calibration adapter (docs/ANNEAL_EXEC_PLAN.md
    # §2 AE-0): thin wrapper over the frozen planner_arena engine, no framework
    # deps (stdlib only, matches arena_types.h house rules).
    add_executable(ae_calibrate_test tests/planner_arena/ae_calibrate_test.cpp)
    target_compile_options(ae_calibrate_test PRIVATE -UNDEBUG)
    add_test(NAME ae_calibrate_test COMMAND ae_calibrate_test
             "${CMAKE_SOURCE_DIR}/example_problems/maze.domain/maps/maze-32-32-2.map")

    # AE-1 realized-domain annealing pure seams (docs/ANNEAL_EXEC_PLAN.md §2
    # AE-1): gate / destroy selector / targeted proposal / replay glue. Two
    # ctest entries pin the LORR_ANNEAL_EXEC gate in both states.
    add_executable(anneal_exec_test tests/anneal_exec_test.cpp)
    target_compile_options(anneal_exec_test PRIVATE -UNDEBUG)
    add_test(NAME anneal_exec_default COMMAND anneal_exec_test off)
    add_test(NAME anneal_exec_on COMMAND anneal_exec_test on)
    set_tests_properties(anneal_exec_on PROPERTIES
        ENVIRONMENT "LORR_ANNEAL_EXEC=on")
    add_test(NAME anneal_eval_horizon_p90
             COMMAND anneal_exec_test off p90)
    set_tests_properties(anneal_eval_horizon_p90 PROPERTIES
        ENVIRONMENT "LORR_ANNEAL_EVAL_HORIZON=p90")
    add_test(NAME anneal_eval_horizon_commit_mult
             COMMAND anneal_exec_test off commit_mult)
    set_tests_properties(anneal_eval_horizon_commit_mult PROPERTIES
        ENVIRONMENT "LORR_ANNEAL_EVAL_HORIZON=commit_mult")
    add_test(NAME anneal_admission_p90
             COMMAND anneal_exec_test off full p90)
    set_tests_properties(anneal_admission_p90 PROPERTIES
        ENVIRONMENT "LORR_ANNEAL_ADMISSION=p90")
    add_test(NAME anneal_admission_near_commit
             COMMAND anneal_exec_test off full near_commit)
    set_tests_properties(anneal_admission_near_commit PROPERTIES
        ENVIRONMENT "LORR_ANNEAL_ADMISSION=near_commit")
    add_test(NAME anneal_admission_chain_eta
             COMMAND anneal_exec_test off full chain_eta)
    set_tests_properties(anneal_admission_chain_eta PROPERTIES
        ENVIRONMENT "LORR_ANNEAL_ADMISSION=chain_eta")

    # P1 dynamic priority cap pure seams (NMS-2024 port): budget math,
    # closest-to-completing selection, mask store. Gate pinned both states.
    add_executable(dyn_fleet_test tests/dyn_fleet_test.cpp)
    target_compile_options(dyn_fleet_test PRIVATE -UNDEBUG)
    add_test(NAME dyn_fleet_default COMMAND dyn_fleet_test off)
    add_test(NAME dyn_fleet_on COMMAND dyn_fleet_test on)
    set_tests_properties(dyn_fleet_on PROPERTIES
        ENVIRONMENT "LORR_DYN_FLEET=on")

    # DOOR-DETOUR selectivity logic (docs/TIME_EVOLUTION_FINDINGS.md §5-P1).
    add_executable(door_detour_test tests/door_detour_test.cpp)
    target_include_directories(door_detour_test PRIVATE
        "${CMAKE_SOURCE_DIR}/src/dp_fork"
    )
    target_compile_options(door_detour_test PRIVATE -UNDEBUG)
    add_test(NAME door_detour_test COMMAND door_detour_test)

    # ERRAND LOOK-THROUGH steer decision logic + [TURNAROUND] instrument
    # (docs/ERRAND_LOOKTHROUGH_PLAN.md §5).
    add_executable(errand_lookthrough_test tests/errand_lookthrough_test.cpp)
    target_include_directories(errand_lookthrough_test PRIVATE
        "${CMAKE_SOURCE_DIR}/src/dp_fork"
    )
    target_compile_options(errand_lookthrough_test PRIVATE -UNDEBUG)
    add_test(NAME errand_lookthrough_test COMMAND errand_lookthrough_test)

    # DEFAULT-path scheduler cold-BFS probe: root dedupe / cold counting /
    # [SCHED_COLD] line stability (src/dp_fork/sched_cold_probe.h).
    add_executable(sched_cold_probe_test tests/sched_cold_probe_test.cpp)
    target_include_directories(sched_cold_probe_test PRIVATE
        "${CMAKE_SOURCE_DIR}/src/dp_fork"
    )
    target_compile_options(sched_cold_probe_test PRIVATE -UNDEBUG)
    add_test(NAME sched_cold_probe_test COMMAND sched_cold_probe_test)

    # DEFAULT-scheduler scan replica: literal schedule_plan semantics with an
    # injected distance fn (src/dp_fork/default_scan_replica.h).
    add_executable(default_scan_replica_test tests/default_scan_replica_test.cpp)
    target_include_directories(default_scan_replica_test PRIVATE
        "${CMAKE_SOURCE_DIR}/src/dp_fork"
    )
    target_compile_options(default_scan_replica_test PRIVATE -UNDEBUG)
    add_test(NAME default_scan_replica_test COMMAND default_scan_replica_test)

    add_executable(macro_ops_test tests/macro_ops_test.cpp)
    target_include_directories(macro_ops_test PRIVATE
        "${CMAKE_SOURCE_DIR}/inc"
        "${CMAKE_SOURCE_DIR}/src/dp_fork"
    )
    add_test(NAME macro_ops_test COMMAND macro_ops_test)

    # F0 the LORR_OP5 three-state env gate + telemetry engaged() predicate
    # (docs/FIVE_STEP_GENERATION_PLAN.md §7 F0). Framework-free: only src/dp_fork
    # on the include path (no inc/, no boost) -- op5_gate.h is pure cstdlib/cstring.
    add_executable(op5_gate_test tests/op5_gate_test.cpp)
    target_include_directories(op5_gate_test PRIVATE
        "${CMAKE_SOURCE_DIR}/src/dp_fork"
    )
    target_compile_options(op5_gate_test PRIVATE -UNDEBUG)
    add_test(NAME op5_gate_test COMMAND op5_gate_test)

    # PlanViz-review correction campaign (plans/PLANVIZ_REVIEW_CORRECTION_PLAN.md).
    # R0: gate-header contract lock for the maze/room pre-open rematch tri-state
    # (LORR_MAZE_PREOPEN_REMATCH). Framework-free: only src/dp_fork on the
    # include path -- preopen_rematch_gate.h is pure cstdlib/cstring.
    add_executable(preopen_rematch_default_test tests/preopen_rematch_default_test.cpp)
    target_include_directories(preopen_rematch_default_test PRIVATE
        "${CMAKE_SOURCE_DIR}/src/dp_fork"
    )
    target_compile_options(preopen_rematch_default_test PRIVATE -UNDEBUG)
    add_test(NAME preopen_rematch_default_test COMMAND preopen_rematch_default_test)
    add_test(NAME preopen_rematch_default_on COMMAND preopen_rematch_default_test on)
    set_tests_properties(preopen_rematch_default_on PROPERTIES
        ENVIRONMENT "LORR_MAZE_PREOPEN_REMATCH=on")
    add_test(NAME preopen_rematch_default_off COMMAND preopen_rematch_default_test off)
    set_tests_properties(preopen_rematch_default_off PROPERTIES
        ENVIRONMENT "LORR_MAZE_PREOPEN_REMATCH=off")

    # R1: cap-exclusion seam in the LEGACY pre-open rematch. excluded_agents is
    # caller-populated; default-empty == byte-identical legacy behavior. Needs
    # inc/ + default_planner/ (preopen_rematch.h reaches SharedEnv via the
    # distance oracle); Boost comes from the global include_directories.
    add_executable(preopen_rematch_cap_test tests/preopen_rematch_cap_test.cpp)
    target_include_directories(preopen_rematch_cap_test PRIVATE
        "${CMAKE_SOURCE_DIR}/inc"
        "${CMAKE_SOURCE_DIR}/default_planner"
        "${CMAKE_SOURCE_DIR}/src/dp_fork"
    )
    target_compile_options(preopen_rematch_cap_test PRIVATE -UNDEBUG)
    add_test(NAME preopen_rematch_cap_test COMMAND preopen_rematch_cap_test)

    # A0: dimensionally-correct reassignment v2 core (LORR_REASSIGN_V2, default
    # OFF everywhere; no scheduler wiring in this pass). Framework-free.
    add_executable(reassignment_v2_test tests/reassignment_v2_test.cpp)
    target_include_directories(reassignment_v2_test PRIVATE
        "${CMAKE_SOURCE_DIR}/src/dp_fork"
    )
    target_compile_options(reassignment_v2_test PRIVATE -UNDEBUG)
    add_test(NAME reassignment_v2_test COMMAND reassignment_v2_test)
    add_test(NAME reassignment_v2_on COMMAND reassignment_v2_test on)
    set_tests_properties(reassignment_v2_on PROPERTIES
        ENVIRONMENT "LORR_REASSIGN_V2=on")
    add_test(NAME reassignment_v2_off COMMAND reassignment_v2_test off)
    set_tests_properties(reassignment_v2_off PROPERTIES
        ENVIRONMENT "LORR_REASSIGN_V2=off")

    # M0: event-aligned PlanViz path diagnostic (observation tool, no planner
    # mechanism). Dependency-free python; registered as a ctest command.
    add_test(NAME planviz_event_diag_test
             COMMAND python3 "${CMAKE_SOURCE_DIR}/tests/planviz_event_diag_test.py")

    # F1 canonical op5 vocabulary + OperationTable + candidate order
    # (docs/FIVE_STEP_GENERATION_PLAN.md §4.1). Framework-free: only src/dp_fork
    # on the include path (no inc/, no boost) -- the injected GridView/Heuristic
    # keep the fixtures tiny (the F3 corridor probe reuses these interfaces).
    add_executable(op5_pool_test tests/op5_pool_test.cpp)
    target_include_directories(op5_pool_test PRIVATE
        "${CMAKE_SOURCE_DIR}/src/dp_fork"
    )
    target_compile_options(op5_pool_test PRIVATE -UNDEBUG)
    add_test(NAME op5_pool_test COMMAND op5_pool_test)

    # F2 the ONE reservation authority: (time,cell) vertex + undirected-edge
    # reservation over the 5 depth layers, epoch-stamped for O(1) reset
    # (docs/FIVE_STEP_GENERATION_PLAN.md F2). Framework-free: only src/dp_fork on
    # the include path (no inc/, no boost) -- injected GridView + canonical pool.
    add_executable(op5_reservation_test tests/op5_reservation_test.cpp)
    target_include_directories(op5_reservation_test PRIVATE
        "${CMAKE_SOURCE_DIR}/src/dp_fork"
    )
    target_compile_options(op5_reservation_test PRIVATE -UNDEBUG)
    add_test(NAME op5_reservation_test COMMAND op5_reservation_test)

    # F3 the full JOINT ASSIGNMENT engine core: greedy build in robot_power order
    # + single-blocker reconstruction (priority inheritance) + multi-blocker skip,
    # over the F2 reservation authority. Includes THE CORRIDOR PROBE -- the L4
    # differential gate against the killed reconstruction-free greedy
    # (docs/FIVE_STEP_GENERATION_PLAN.md F3). Framework-free: only src/dp_fork on
    # the include path (no inc/, no boost) -- injected GridView + BFS heuristic.
    # Unlike the header-only op5 tests, this links the op5_assign.cpp engine core.
    add_executable(op5_assign_test
        tests/op5_assign_test.cpp
        src/dp_fork/op5_assign.cpp
    )
    target_include_directories(op5_assign_test PRIVATE
        "${CMAKE_SOURCE_DIR}/src/dp_fork"
    )
    target_compile_options(op5_assign_test PRIVATE -UNDEBUG)
    add_test(NAME op5_assign_test COMMAND op5_assign_test)

    # F5 --- the end-to-end commit. Drives the FRAMEWORK-FREE engine core
    # run(GridView, Heuristic, robots, cfg) on a tiny fixture: complete window,
    # the >=5 mandate counter, commit_slots-vs-lookahead_slots (the two separate
    # named variables), expired-deadline complete-or-refuse, and OFF identity
    # (docs/FIVE_STEP_GENERATION_PLAN.md F5). Links op5_engine.cpp + op5_assign.cpp;
    # the framework facade op5_engine_facade.cpp is NOT linked (it needs boost) --
    # it is compiled into the main planner target via the src/dp_fork/*.cpp glob.
    add_executable(op5_engine_test
        tests/op5_engine_test.cpp
        src/dp_fork/op5_engine.cpp
        src/dp_fork/op5_assign.cpp
    )
    target_include_directories(op5_engine_test PRIVATE
        "${CMAKE_SOURCE_DIR}/src/dp_fork"
    )
    target_compile_options(op5_engine_test PRIVATE -UNDEBUG)
    add_test(NAME op5_engine_test COMMAND op5_engine_test)

    add_executable(macro_op_cache_test tests/macro_op_cache_test.cpp)
    target_include_directories(macro_op_cache_test PRIVATE
        "${CMAKE_SOURCE_DIR}/src/dp_fork"
    )
    add_test(NAME macro_op_cache_test COMMAND macro_op_cache_test)

    add_executable(opgen_shadow_test tests/opgen_shadow_test.cpp)
    target_include_directories(opgen_shadow_test PRIVATE
        "${CMAKE_SOURCE_DIR}/src/dp_fork"
    )
    add_test(NAME opgen_shadow_test COMMAND opgen_shadow_test)

    add_executable(path_table_test tests/path_table_test.cpp)
    target_include_directories(path_table_test PRIVATE
        "${CMAKE_SOURCE_DIR}/src/dp_fork"
    )
    add_test(NAME path_table_test COMMAND path_table_test)

    add_executable(map_weights_test tests/map_weights_test.cpp)
    target_include_directories(map_weights_test PRIVATE
        "${CMAKE_SOURCE_DIR}/src/dp_fork"
    )
    add_test(NAME map_weights_test COMMAND map_weights_test)

    add_executable(edge_usage_test tests/edge_usage_test.cpp)
    target_include_directories(edge_usage_test PRIVATE
        "${CMAKE_SOURCE_DIR}/src/dp_fork"
    )
    add_test(NAME edge_usage_test COMMAND edge_usage_test)

    add_executable(gg_solver_core_test tests/gg_solver_core_test.cpp)
    target_include_directories(gg_solver_core_test PRIVATE
        "${CMAKE_SOURCE_DIR}/tools"
    )
    add_test(NAME gg_solver_core_test COMMAND gg_solver_core_test)

    add_executable(alns_repair_test tests/alns_repair_test.cpp)
    target_include_directories(alns_repair_test PRIVATE
        "${CMAKE_SOURCE_DIR}/src/dp_fork"
    )
    add_test(NAME alns_repair_test COMMAND alns_repair_test)

    # Python interface test — needs all sources + bridge sources + pybind11::embed
    # Exclude driver.cpp (has its own main)
    set(TEST_SOURCES ${SOURCES})
    list(FILTER TEST_SOURCES EXCLUDE REGEX ".*driver\\.cpp")
    add_executable(python_interface_test
        tests/python_interface_test.cpp
        ${PY_BRIDGE_SOURCES}
        ${TEST_SOURCES}
        rovnou/adapters/rovnou_entry.cpp
    )
    # TEST_SOURCES = the full src/ set (minus driver). Those TUs reference both the
    # atlas controller (via the gated Executor/MAPFPlanner/TaskScheduler entries) and
    # rovnou (via MAPFPlanner's run_rovnou_branch), so this target must COMPILE
    # rovnou/adapters/rovnou_entry.cpp (rovnou_core is an INTERFACE lib with no objects,
    # so RovnouRuntime lives in that TU -- lifelong compiles it the same way) and link
    # atlas_controller -- otherwise a clean build
    # fails (atlas: header not found; rovnou: undefined RovnouRuntime symbols). A stale
    # object cache previously masked the missing links.
    target_link_libraries(python_interface_test PRIVATE pybind11::embed ${Boost_LIBRARIES} Threads::Threads atlas_controller rovnou_core)
    add_test(NAME python_interface_test COMMAND python_interface_test
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
endif()
