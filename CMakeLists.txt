cmake_minimum_required(VERSION 3.16)
project(isotp_uds_c C)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)

add_library(isotp_uds STATIC src/isotp.c src/uds_server.c)
target_include_directories(isotp_uds PUBLIC include)
target_compile_options(isotp_uds PRIVATE -Wall -Wextra -Wpedantic -Wconversion -Wshadow -Werror)

enable_testing()
add_executable(test_isotp_uds test/test_isotp_uds.c)
target_link_libraries(test_isotp_uds PRIVATE isotp_uds)
target_compile_options(test_isotp_uds PRIVATE -Wall -Wextra)
add_test(NAME isotp_uds_unit_tests COMMAND test_isotp_uds)
