cmake_minimum_required(VERSION 3.16)
project(ads1299_tests C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

option(ADS1299_ENABLE_SANITIZERS "Build host tests with ASan and UBSan" ON)

find_package(Threads REQUIRED)

add_library(ads1299_under_test STATIC
    ${CMAKE_CURRENT_SOURCE_DIR}/../ads1299.c
    ${CMAKE_CURRENT_SOURCE_DIR}/mocks/mock_esp_idf.c
)

target_include_directories(ads1299_under_test
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/mocks/include
        ${CMAKE_CURRENT_SOURCE_DIR}/mocks
        ${CMAKE_CURRENT_SOURCE_DIR}/../include
        ${CMAKE_CURRENT_SOURCE_DIR}
)

target_compile_options(ads1299_under_test
    PRIVATE
        -Wall
        -Wextra
        -Werror
        -Wno-format-zero-length
)

set_source_files_properties(
    ${CMAKE_CURRENT_SOURCE_DIR}/mocks/mock_esp_idf.c
    PROPERTIES
        COMPILE_DEFINITIONS "_POSIX_C_SOURCE=200809L"
)

target_link_libraries(ads1299_under_test
    PUBLIC
        Threads::Threads
        m
)

if(ADS1299_ENABLE_SANITIZERS)
    target_compile_options(ads1299_under_test PUBLIC -fsanitize=address,undefined -fno-omit-frame-pointer -g)
    target_link_options(ads1299_under_test PUBLIC -fsanitize=address,undefined)
endif()

enable_testing()

function(ads1299_add_test_exe target_name source_file)
    add_executable(${target_name} ${source_file})
    target_link_libraries(${target_name} PRIVATE ads1299_under_test)
    target_compile_options(${target_name} PRIVATE -Wall -Wextra -Werror)
    target_compile_definitions(${target_name} PRIVATE _POSIX_C_SOURCE=200809L)
    add_test(NAME ${target_name} COMMAND ${target_name})
endfunction()

ads1299_add_test_exe(test_math_and_parsing test_math_and_parsing.c)
ads1299_add_test_exe(test_lifecycle_and_registers test_lifecycle_and_registers.c)
ads1299_add_test_exe(test_continuous_acquisition test_continuous_acquisition.c)
