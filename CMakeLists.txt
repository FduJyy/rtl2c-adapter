cmake_minimum_required(VERSION 3.16)
project(rtl2c_adapter VERSION 0.1.0 LANGUAGES CXX C)

set(CMAKE_CXX_STANDARD 14 CACHE STRING "C++ standard" FORCE)
set(CMAKE_CXX_STANDARD_REQUIRED ON CACHE BOOL "Require C++14" FORCE)
set(CMAKE_CXX_EXTENSIONS OFF)

# -----------------------------------------------------------------------------
# Vendored Accellera SystemC 2.3.2 (static build, C++14)
# -----------------------------------------------------------------------------
# Allow CMake 4.x to configure SystemC 2.3.2's older cmake_minimum_required(3.1)
set(CMAKE_POLICY_VERSION_MINIMUM 3.5)
set(BUILD_SHARED_LIBS OFF CACHE BOOL "Build static libraries" FORCE)
set(BUILD_SOURCE_DOCUMENTATION OFF CACHE BOOL "Disable SystemC doxygen docs" FORCE)
set(DISABLE_COPYRIGHT_MESSAGE ON CACHE BOOL "Suppress SystemC startup banner" FORCE)

add_subdirectory(third_party/systemc EXCLUDE_FROM_ALL)
set_target_properties(systemc PROPERTIES
    INTERFACE_SYSTEM_INCLUDE_DIRECTORIES "$<TARGET_PROPERTY:systemc,INTERFACE_INCLUDE_DIRECTORIES>"
)

# -----------------------------------------------------------------------------
# Vendored Xilinx/AMD libsystemctlm-soc (header-only protocol bridges & checkers)
# -----------------------------------------------------------------------------
add_library(libsystemctlm_soc INTERFACE)
target_include_directories(libsystemctlm_soc SYSTEM INTERFACE
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/libsystemctlm-soc
)
target_compile_definitions(libsystemctlm_soc INTERFACE
    SC_INCLUDE_DYNAMIC_PROCESSES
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
