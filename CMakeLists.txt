cmake_minimum_required(VERSION 3.16)
project(AircraftADSTracker CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Decoder code shared by the program and the tests
add_library(adsb STATIC
    src/decode.cpp
    src/hex.cpp
    src/position_decode_pair.cpp
)
target_include_directories(adsb PUBLIC src)

add_executable(adsb_tracker src/main.cpp)
target_link_libraries(adsb_tracker adsb)

add_executable(adsb_tests tests/test_main.cpp)
target_link_libraries(adsb_tests adsb)

enable_testing()
add_test(NAME adsb_tests COMMAND adsb_tests)
