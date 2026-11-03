project(lifelong)

cmake_minimum_required(VERSION 3.16)
set(CMAKE_CXX_STANDARD 17)

IF(NOT CMAKE_BUILD_TYPE)
    SET(CMAKE_BUILD_TYPE "RELEASE")
ENDIF()

include_directories("inc")

# default planner
include_directories("default_planner")

# OPOCH lorr-adapter cdylib (audit A2.3-receipt-scheduler — receipt-driven
# pipeline lookup the C++ TaskScheduler links against). Header at
# crates/lorr-adapter/include/opoch_planner.h.
#
# Resolution order (first match wins):
#   1. vendor/lorr-adapter-linux-x86_64/liblorr_adapter.so (when building
#      on Linux x86_64). This is the binary the LoRR evaluator uses —
#      the eval container has no outbound internet so we cannot install
#      rust at compile time, and apt's cargo (1.75) is too old for our
#      deps (which require cargo ≥ 1.85 / edition2024). Pre-built and
#      checked in. Refresh with: `make -f Makefile.lorr vendor-cdylib`.
#   2. target/release/liblorr_adapter.{so,dylib} (local dev path —
#      produced by `cargo build --release --workspace`).
include_directories("crates/lorr-adapter/include")

set(VENDOR_LIB_DIR "${CMAKE_SOURCE_DIR}/vendor/lorr-adapter-linux-x86_64")
set(VENDOR_LIB_PATH "${VENDOR_LIB_DIR}/liblorr_adapter.so")
if (CMAKE_SYSTEM_NAME STREQUAL "Linux"
    AND CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|amd64|AMD64"
    AND EXISTS "${VENDOR_LIB_PATH}")
    set(OPOCH_ADAPTER_LIB_DIR "${VENDOR_LIB_DIR}")
    set(OPOCH_ADAPTER_LIB "${VENDOR_LIB_PATH}")
    message(STATUS "Using vendored OPOCH cdylib: ${OPOCH_ADAPTER_LIB}")
else()
    set(OPOCH_ADAPTER_LIB_DIR "${CMAKE_SOURCE_DIR}/target/release")
    find_library(OPOCH_ADAPTER_LIB
        NAMES lorr_adapter
        PATHS "${OPOCH_ADAPTER_LIB_DIR}"
        NO_DEFAULT_PATH
    )
endif()

file(GLOB SOURCES "src/*.cpp" "default_planner/*.cpp")
file(GLOB DEFAULT_PLANNER_SOURCES "default_planner/*.cpp")


# Find Boost
ADD_DEFINITIONS(-DBOOST_LOG_DYN_LINK)
find_package( Boost 1.49.0 REQUIRED COMPONENTS program_options system filesystem log log_setup)
include_directories( ${Boost_INCLUDE_DIRS} )

# pybind11 is a required dependency (needed for Python component support at runtime)
find_package(pybind11 REQUIRED)

# Python bridge headers
include_directories("python/common")

# Build the MAPF Python module (loadable .so for standalone Python scripts)
pybind11_add_module(MAPF "./src/Grid.cpp" "./src/States.cpp" "./python/common/MAPFbinding.cpp")
target_compile_definitions(MAPF PRIVATE MAPF_SHARED_MODULE)

# Collect bridge source files (include MAPFbinding.cpp for embedded module registration)
file(GLOB PY_BRIDGE_SOURCES "python/common/*.cpp")

add_executable(lifelong ${PY_BRIDGE_SOURCES} ${SOURCES})
target_link_libraries(lifelong PRIVATE pybind11::embed ${Boost_LIBRARIES})

# Link the OPOCH cdylib if present (cargo build runs in compile.sh).
if (OPOCH_ADAPTER_LIB)
    message(STATUS "Linking OPOCH adapter cdylib: ${OPOCH_ADAPTER_LIB}")
    target_link_libraries(lifelong PRIVATE "${OPOCH_ADAPTER_LIB}")
    # macOS rpath so the executable can locate liblorr_adapter.dylib at runtime.
    set_target_properties(lifelong PROPERTIES
        BUILD_RPATH "${OPOCH_ADAPTER_LIB_DIR}"
        INSTALL_RPATH "${OPOCH_ADAPTER_LIB_DIR}"
    )
else()
    message(FATAL_ERROR "OPOCH adapter cdylib NOT found at ${OPOCH_ADAPTER_LIB_DIR}. "
                        "src/TaskScheduler.cpp links against opoch_planner_* symbols "
                        "from this cdylib; without it the C++ link will fail with "
                        "undefined references. Run `cargo build --release --workspace` "
                        "first — compile.sh does this automatically (and installs "
                        "the rust toolchain if needed).")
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

    # Python interface test — needs all sources + bridge sources + pybind11::embed
    # Exclude driver.cpp (has its own main)
    set(TEST_SOURCES ${SOURCES})
    list(FILTER TEST_SOURCES EXCLUDE REGEX ".*driver\\.cpp")
    add_executable(python_interface_test
        tests/python_interface_test.cpp
        ${PY_BRIDGE_SOURCES}
        ${TEST_SOURCES}
    )
    target_link_libraries(python_interface_test PRIVATE pybind11::embed ${Boost_LIBRARIES})
    if (OPOCH_ADAPTER_LIB)
        target_link_libraries(python_interface_test PRIVATE "${OPOCH_ADAPTER_LIB}")
        set_target_properties(python_interface_test PROPERTIES
            BUILD_RPATH "${OPOCH_ADAPTER_LIB_DIR}"
            INSTALL_RPATH "${OPOCH_ADAPTER_LIB_DIR}"
        )
    endif()
    add_test(NAME python_interface_test COMMAND python_interface_test
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
endif()

