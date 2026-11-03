set(SOURCES
        ash/viz/Canvas.cpp
        ash/viz/Canvas.hpp
)

add_library(ash_viz STATIC ${SOURCES})
target_include_directories(ash_viz PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})

if (WIN32)
    target_compile_definitions(ash_viz PRIVATE _USE_MATH_DEFINES)
    vs_organize_sources(TARGET ash_viz VS_GROUP ash/src)
endif()

target_link_libraries(ash_viz PRIVATE ash_path_planning PkgConfig::cairomm)