cmake_minimum_required(VERSION 3.5)
project(sx127x_test C)

set(CMAKE_C_STANDARD 99)
SET(CMAKE_C_FLAGS  "${CMAKE_C_FLAGS} -Wmissing-prototypes")
# -Wreserved-identifier is clang-only; gcc rejects it
if(CMAKE_C_COMPILER_ID MATCHES "Clang")
    SET(CMAKE_C_FLAGS  "${CMAKE_C_FLAGS} -Wreserved-identifier")
endif()
find_package(PkgConfig REQUIRED)

# AddressSanitizer and UndefinedBehaviorSanitizer. Disable with -DENABLE_SANITIZERS=OFF
option(ENABLE_SANITIZERS "Build tests with ASan and UBSan" ON)
if(ENABLE_SANITIZERS)
    # -fno-sanitize-recover makes undefined behavior fail the test instead of only printing it
    add_compile_options(-fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer -g)
    link_libraries(-fsanitize=address,undefined)
endif()

add_library(sx127xlib
        ${CMAKE_CURRENT_SOURCE_DIR}/../src/sx127x.c
)

enable_testing()

include_directories(${CMAKE_CURRENT_SOURCE_DIR}/unity-2.5.2/src/)
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/../include)

add_executable(test_sx127x
    ${CMAKE_CURRENT_SOURCE_DIR}/test_sx127x.c
    ${CMAKE_CURRENT_SOURCE_DIR}/sx127x_mock_spi.c
    ${CMAKE_CURRENT_SOURCE_DIR}/unity-2.5.2/src/unity.c
    ${CMAKE_CURRENT_SOURCE_DIR}/test_registers.c
)
target_link_libraries(test_sx127x sx127xlib)
add_test(NAME test_sx127x COMMAND test_sx127x)

add_executable(test_sx127x_at
        ${CMAKE_CURRENT_SOURCE_DIR}/../src/sx127x_at.c
        ${CMAKE_CURRENT_SOURCE_DIR}/test_sx127x_at.c
        ${CMAKE_CURRENT_SOURCE_DIR}/sx127x_mock_spi.c
        ${CMAKE_CURRENT_SOURCE_DIR}/unity-2.5.2/src/unity.c
        ${CMAKE_CURRENT_SOURCE_DIR}/test_registers.c
)
target_link_libraries(test_sx127x_at sx127xlib)
add_test(NAME test_sx127x_at COMMAND test_sx127x_at)