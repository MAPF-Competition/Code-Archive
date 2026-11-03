file(GLOB_RECURSE SOURCES CONFIGURE_DEPENDS
        ash/*.hpp
        ash/*.cpp
        ash/*.ipp
)

add_library(ash_path_planning STATIC ${SOURCES})
target_include_directories(ash_path_planning PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(ash_path_planning PUBLIC Boost::headers)
if (ENABLE_INSTRUMENTALIZATION)
    target_compile_definitions(ash_path_planning PUBLIC ENABLE_INSTRUMENTALIZATION=1)
endif ()
if (WIN32)
    target_compile_definitions(ash_path_planning PUBLIC _USE_MATH_DEFINES)
    vs_organize_sources(TARGET ash_path_planning VS_GROUP ash/src)
endif ()
