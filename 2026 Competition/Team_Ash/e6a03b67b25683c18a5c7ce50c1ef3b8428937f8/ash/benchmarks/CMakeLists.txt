set(BENCHMARKS
        precomputed_heuristic_benchmark
        astar_benchmark
        #        z3_benchmark
)

foreach (TARGET ${BENCHMARKS})
    add_executable(${TARGET} ${TARGET}.cpp)
    target_link_libraries(${TARGET} ash_path_planning)
    if (WIN32)
        vs_organize_sources(TARGET ${TARGET} VS_GROUP ash/benchmarks)
    endif ()
    if (ENABLE_CAIRO_DRAWING)
        target_link_libraries(${TARGET} ash_viz)
        target_compile_definitions(${TARGET} PRIVATE ENABLE_CAIRO_DRAWING)
    endif ()
endforeach ()

#find_package(z3 REQUIRED)
#target_link_libraries(z3_benchmark z3::libz3)