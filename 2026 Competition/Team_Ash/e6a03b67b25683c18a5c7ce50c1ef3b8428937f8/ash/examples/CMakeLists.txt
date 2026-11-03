set(EXAMPLES astar_example
        distance_transform_example
        chokepoints_example
        connected_components_example
        congestion_monitor_example
        astar_traffic_example
        #        z3_example
        bandits_example
        partition_example
        cluster_planning_example
        learning_heuristic_example
        traffic_planner_example
        assignment_example)

foreach (TARGET ${EXAMPLES})
    add_executable(${TARGET} ${TARGET}.cpp)
    target_link_libraries(${TARGET} ash_path_planning)
    if (WIN32)
        vs_organize_sources(TARGET ${TARGET} VS_GROUP ash/examples)
    endif ()
    if (ENABLE_CAIRO_DRAWING)
        target_link_libraries(${TARGET} ash_viz)
        target_compile_definitions(${TARGET} PRIVATE ENABLE_CAIRO_DRAWING)
    endif ()
endforeach ()

#find_package(z3 REQUIRED)
#target_link_libraries(z3_example z3::libz3)
