add_subdirectory(src)

if (BUILD_EXAMPLES)
    add_subdirectory(examples)
endif ()

if (BUILD_TOOLS)
    add_subdirectory(tools)
endif ()

if (BUILD_BENCHMARKS)
    add_subdirectory(benchmarks)
endif ()