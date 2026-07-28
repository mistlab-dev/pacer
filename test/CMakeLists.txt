cmake_minimum_required(VERSION 3.16)
project(pacer-test C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

add_compile_definitions(CFG_UART_PLAIN_DEBUG=1)

include_directories(
    ${CMAKE_CURRENT_SOURCE_DIR}/../include
    ${CMAKE_CURRENT_SOURCE_DIR}/../tools/espnow-remote
)

# PID
add_executable(test_pid test_pid.c ${CMAKE_CURRENT_SOURCE_DIR}/../src/ctrl/pid.c)
target_link_libraries(test_pid m)

# Mixer
add_executable(test_mixer test_mixer.c ${CMAKE_CURRENT_SOURCE_DIR}/../src/ctrl/quad_mixer.c)
target_link_libraries(test_mixer m)

# ESP-NOW protocol (header-only, no source)
add_executable(test_protocol test_protocol.c)

# Filter (Madgwick + Complementary)
add_executable(test_filter test_filter.c ${CMAKE_CURRENT_SOURCE_DIR}/../src/filter/filter.c)
target_link_libraries(test_filter m)

# Attitude
add_executable(test_attitude test_attitude.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../src/ctrl/attitude.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../src/ctrl/pid.c)
target_link_libraries(test_attitude m)

# Integration (filter + attitude + mixer)
add_executable(test_integration test_integration.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../src/filter/filter.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../src/ctrl/pid.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../src/ctrl/attitude.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../src/ctrl/quad_mixer.c)
target_link_libraries(test_integration m)

# Flight Data (全链路真实数据模拟)
add_executable(test_flight_data test_flight_data.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../src/filter/filter.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../src/ctrl/pid.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../src/ctrl/attitude.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../src/ctrl/quad_mixer.c)
target_link_libraries(test_flight_data m)
