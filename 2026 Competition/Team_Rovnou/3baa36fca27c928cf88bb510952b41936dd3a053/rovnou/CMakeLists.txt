cmake_minimum_required(VERSION 3.16)
project(rovnou LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(ROVNOU_BUILD_TESTS "Build rovnou standalone tests" ON)

add_library(rovnou_core INTERFACE)
target_include_directories(rovnou_core INTERFACE
    "${CMAKE_CURRENT_SOURCE_DIR}"
)
target_compile_options(rovnou_core INTERFACE
    -Wall
    -Wextra
    -UNDEBUG
)

add_library(rovnou_adapters STATIC
    adapters/rovnou_entry.cpp
)
target_link_libraries(rovnou_adapters PUBLIC rovnou_core)

add_executable(rovnou_preprocess
    static/preprocess_main.cpp
)
target_link_libraries(rovnou_preprocess PRIVATE rovnou_core)

if(ROVNOU_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()
