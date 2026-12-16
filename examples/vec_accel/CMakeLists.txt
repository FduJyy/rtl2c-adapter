add_executable(vec_accel_demo main.cpp)
target_link_libraries(vec_accel_demo PRIVATE rtl2c::adapter)
target_compile_options(vec_accel_demo PRIVATE -Wall -Wextra -Wno-unused-parameter)

if(RTL2C_BUILD_TESTS)
    add_test(NAME vec_accel_demo COMMAND vec_accel_demo)
endif()
