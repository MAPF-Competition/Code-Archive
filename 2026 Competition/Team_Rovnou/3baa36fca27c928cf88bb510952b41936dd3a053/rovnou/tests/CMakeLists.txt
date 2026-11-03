function(rovnou_add_test target name)
    add_executable(${target} ${ARGN})
    target_link_libraries(${target} PRIVATE rovnou_core rovnou_adapters)
    add_test(NAME ${name} COMMAND ${target})
    set_tests_properties(${name} PROPERTIES
        WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}"
    )
endfunction()

rovnou_add_test(rovnou_core_test rovnou.unit.core core_test.cpp)
rovnou_add_test(rovnou_goal_heuristic_test rovnou.unit.goal_heuristic goal_heuristic_test.cpp)
rovnou_add_test(rovnou_goal_heuristic_cache_test rovnou.fast.goal_cache goal_heuristic_cache_test.cpp)
rovnou_add_test(rovnou_lane_field_test rovnou.static.lane_field lane_field_test.cpp)
rovnou_add_test(rovnou_portal_graph_test rovnou.static.portal_graph portal_graph_test.cpp)
rovnou_add_test(rovnou_capacity_audit_test rovnou.telemetry.capacity_audit capacity_audit_test.cpp)
rovnou_add_test(rovnou_ship_pin_test rovnou.static.ship_pin ship_pin_test.cpp)
rovnou_add_test(rovnou_live_pibt_test rovnou.fast.live_pibt live_pibt_test.cpp)
rovnou_add_test(rovnou_price_injection_test rovnou.fast.price_injection price_injection_test.cpp)
rovnou_add_test(rovnou_kstar_controller_test rovnou.mid.kstar_controller kstar_controller_test.cpp)
rovnou_add_test(rovnou_push_bound_test rovnou.fast.push_bound push_bound_test.cpp)
rovnou_add_test(rovnou_microsim_test rovnou.integration.microsim microsim_test.cpp)
rovnou_add_test(rovnou_flow_mpc_test rovnou.unit.flow_mpc flow_mpc_test.cpp)
rovnou_add_test(rovnou_flow_conservation_test rovnou.mid.flow_conservation flow_conservation_test.cpp)
rovnou_add_test(rovnou_flow_pricing_test rovnou.mid.flow_pricing flow_pricing_test.cpp)
rovnou_add_test(rovnou_region_price_test rovnou.slow.region_price region_price_test.cpp)
rovnou_add_test(rovnou_region_price_graph_test rovnou.slow.region_graph region_price_graph_test.cpp)
rovnou_add_test(rovnou_telemetry_test rovnou.unit.telemetry telemetry_test.cpp)
rovnou_add_test(rovnou_pipeline_test rovnou.unit.pipeline pipeline_test.cpp)
rovnou_add_test(rovnou_guide_supply_test rovnou.par2.guide_supply guide_supply_test.cpp)
rovnou_add_test(rovnou_guide_supply_bounded_test rovnou.par2.guide_supply_bounded guide_supply_bounded_test.cpp)
rovnou_add_test(rovnou_guide_cursor_test rovnou.mid.guide_cursor guide_cursor_test.cpp)
rovnou_add_test(rovnou_adapters_test rovnou.unit.adapters adapters_test.cpp)
rovnou_add_test(rovnou_golden_replay_test rovnou.golden.replay golden_replay_test.cpp)
set_tests_properties(rovnou.golden.replay PROPERTIES
    WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}"
)
rovnou_add_test(rovnou_timed_arena_test rovnou.e2.timed_arena timed_arena_test.cpp)
rovnou_add_test(rovnou_fork_join_test rovnou.det.threads fork_join_test.cpp)
rovnou_add_test(rovnou_determinism_guard_test rovnou.det.guards determinism_guard_test.cpp)
rovnou_add_test(rovnou_op5_parallel_race_test
                rovnou.unit.op5_parallel_race
                op5_parallel_race_test.cpp
                "${CMAKE_SOURCE_DIR}/../src/dp_fork/op5_assign.cpp"
                "${CMAKE_SOURCE_DIR}/../src/dp_fork/op5_engine.cpp"
                "${CMAKE_SOURCE_DIR}/../src/dp_fork/op5_race.cpp")
target_include_directories(rovnou_op5_parallel_race_test PRIVATE
    "${CMAKE_SOURCE_DIR}/../src/dp_fork"
)
rovnou_add_test(rovnou_executor_causal_selection_test rovnou.unit.executor_causal_selection executor_causal_selection_test.cpp)
rovnou_add_test(rovnou_a0_oracle_probe_test rovnou.unit.a0_oracle_probe a0_oracle_probe_test.cpp)
rovnou_add_test(rovnou_a0_fixed_boundary_race_test rovnou.unit.a0_fixed_boundary_race a0_fixed_boundary_race_test.cpp)
rovnou_add_test(rovnou_a0_probe_wiring_test rovnou.unit.a0_probe_wiring a0_probe_wiring_test.cpp)
rovnou_add_test(rovnou_a0_stage_receipt_test rovnou.unit.a0_stage_receipt a0_stage_receipt_test.cpp)
rovnou_add_test(rovnou_guide_taxonomy_test rovnou.unit.guide_taxonomy guide_taxonomy_test.cpp)
rovnou_add_test(rovnou_fw_cost_test rovnou.unit.fw_cost fw_cost_test.cpp)
rovnou_add_test(rovnou_anneal_prefix_objective_test rovnou.unit.anneal_prefix_objective anneal_prefix_objective_test.cpp)
rovnou_add_test(rovnou_executor_stage_runtime_test rovnou.unit.executor_stage_runtime executor_stage_runtime_test.cpp)
add_test(NAME rovnou.unit.executor_stage_runtime_on
         COMMAND rovnou_executor_stage_runtime_test on)
set_tests_properties(rovnou.unit.executor_stage_runtime_on PROPERTIES
    ENVIRONMENT "LORR_EXEC=stage"
)
add_test(NAME rovnou.unit.executor_stage_runtime_off
         COMMAND rovnou_executor_stage_runtime_test off)
set_tests_properties(rovnou.unit.executor_stage_runtime_off PROPERTIES
    ENVIRONMENT "LORR_EXEC=fork"
)
set_tests_properties(rovnou.unit.executor_stage_runtime PROPERTIES
    ENVIRONMENT "LORR_EXEC=;LORR_ANNEAL_EXEC=on"
)
rovnou_add_test(rovnou_portal_route_family_test rovnou.unit.portal_route_family portal_route_family_test.cpp)
rovnou_add_test(rovnou_guide_turn_probe_test rovnou.unit.guide_turn_probe guide_turn_probe_test.cpp)
rovnou_add_test(rovnou_oriented_guide_search_test rovnou.unit.oriented_guide_search oriented_guide_search_test.cpp)
rovnou_add_test(rovnou_oriented_route_frontier_test rovnou.unit.oriented_route_frontier oriented_route_frontier_test.cpp)
rovnou_add_test(rovnou_executed_turn_probe_test rovnou.unit.executed_turn_probe executed_turn_probe_test.cpp)
rovnou_add_test(rovnou_executed_turn_reducer_test rovnou.integration.executed_turn_reducer executed_turn_reducer_test.cpp)
rovnou_add_test(rovnou_errand_chain_cost_test rovnou.unit.errand_chain_cost errand_chain_cost_test.cpp)
rovnou_add_test(rovnou_closed_loop_select_test rovnou.unit.closed_loop_select closed_loop_select_test.cpp)
rovnou_add_test(rovnou_door_jam_deep_horizon_test
                rovnou.unit.door_jam_deep_horizon
                door_jam_deep_horizon_test.cpp)
rovnou_add_test(rovnou_door_service_lease_test
                rovnou.unit.door_service_lease
                door_service_lease_test.cpp)
rovnou_add_test(rovnou_gg_static_consumer_test rovnou.unit.gg_static_consumer gg_static_consumer_test.cpp)
find_package(Boost QUIET)
target_include_directories(rovnou_gg_static_consumer_test PRIVATE
    "${CMAKE_SOURCE_DIR}/../inc"
    "${CMAKE_SOURCE_DIR}/../src/dp_fork"
    "${CMAKE_SOURCE_DIR}/../tools"
    "${CMAKE_SOURCE_DIR}/../default_planner"
    ${Boost_INCLUDE_DIRS}
)

rovnou_add_test(rovnou_fulfill_allpairs_scheduler_test
                rovnou.unit.fulfill_allpairs_scheduler
                fulfill_allpairs_scheduler_test.cpp)
target_include_directories(rovnou_fulfill_allpairs_scheduler_test PRIVATE
    "${CMAKE_SOURCE_DIR}/../inc"
    "${CMAKE_SOURCE_DIR}/../src/dp_fork"
    "${CMAKE_SOURCE_DIR}/../default_planner"
    ${Boost_INCLUDE_DIRS}
)

add_test(NAME rovnou.off_identity
         COMMAND bash "${CMAKE_CURRENT_SOURCE_DIR}/off_identity_test.sh")

add_test(NAME rovnou.tool.ctr_view
         COMMAND python3 "${CMAKE_SOURCE_DIR}/bench/ctr_view.py" --self-test)
add_test(NAME rovnou.tool.ledger_view
         COMMAND python3 "${CMAKE_SOURCE_DIR}/bench/ledger_view.py" --self-test)
add_test(NAME rovnou.tool.bench
         COMMAND python3 "${CMAKE_SOURCE_DIR}/bench/bench.py" --self-test)
add_test(NAME rovnou.tool.a0_future_runner
         COMMAND python3 "${CMAKE_SOURCE_DIR}/../tests/a0_future_runner_test.py")
add_test(NAME rovnou.tool.preprocess
         COMMAND rovnou_preprocess --self-test)

# The per-map profile C++ table must stay in sync with maps.yaml.
add_test(NAME rovnou.tool.map_profiles_sync
         COMMAND python3 "${CMAKE_SOURCE_DIR}/../scripts/gen_map_profiles.py" --check)
add_test(NAME rovnou.tool.map_profiles_selftest
         COMMAND python3 "${CMAKE_SOURCE_DIR}/../scripts/gen_map_profiles.py" --self-test)
