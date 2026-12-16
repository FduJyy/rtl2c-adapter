cmake_minimum_required(VERSION 3.16)
project(rtl2c_adapter VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# -----------------------------------------------------------------------------
# Vendored Accellera SystemC (static build, C++17, minimal targets)
# -----------------------------------------------------------------------------
set(BUILD_SHARED_LIBS OFF CACHE BOOL "Build static libraries" FORCE)
set(ENABLE_EXAMPLES OFF CACHE BOOL "Disable SystemC examples" FORCE)
set(ENABLE_REGRESSION OFF CACHE BOOL "Disable SystemC regression tests" FORCE)
set(BUILD_SOURCE_DOCUMENTATION OFF CACHE BOOL "Disable SystemC doxygen docs" FORCE)
set(DISABLE_COPYRIGHT_MESSAGE ON CACHE BOOL "Suppress SystemC startup banner" FORCE)

add_subdirectory(third_party/systemc EXCLUDE_FROM_ALL)

# -----------------------------------------------------------------------------
# Vendored Xilinx/AMD libsystemctlm-soc (header-only protocol bridges & checkers)
# -----------------------------------------------------------------------------
add_library(libsystemctlm_soc INTERFACE)
target_include_directories(libsystemctlm_soc SYSTEM INTERFACE
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/libsystemctlm-soc
)
target_compile_definitions(libsystemctlm_soc INTERFACE
    SC_INCLUDE_DYNAMIC_PROCESSES
    SC_ALLOW_DEPRECATED_IEEE_API
)
target_link_libraries(libsystemctlm_soc INTERFACE SystemC::systemc)

# -----------------------------------------------------------------------------
# rtl2c_adapter header-only library
# -----------------------------------------------------------------------------
add_library(rtl2c_adapter INTERFACE)
add_library(rtl2c::adapter ALIAS rtl2c_adapter)
target_include_directories(rtl2c_adapter INTERFACE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_link_libraries(rtl2c_adapter INTERFACE
    SystemC::systemc
    libsystemctlm_soc
)

# -----------------------------------------------------------------------------
# Tests & Examples
# -----------------------------------------------------------------------------
option(RTL2C_BUILD_TESTS "Build rtl2c-adapter unit and integration tests" ON)
if(RTL2C_BUILD_TESTS AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/tests/CMakeLists.txt")
    enable_testing()
    add_subdirectory(tests)
endif()

option(RTL2C_BUILD_EXAMPLES "Build rtl2c-adapter runnable examples" ON)
if(RTL2C_BUILD_EXAMPLES AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/examples/vec_accel/CMakeLists.txt")
    add_subdirectory(examples/vec_accel)
endif()
