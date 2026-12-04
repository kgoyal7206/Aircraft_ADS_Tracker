// test_framework.hpp - tiny shared test helpers used by every test file
#pragma once
#include "../src/decode.hpp"
#include "../src/hex.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>

// 'inline' variables (C++17) are shared across all test files, not copied
inline int g_pass = 0;
inline int g_fail = 0;

#define CHECK(cond) do { \
    if (cond) ++g_pass; \
    else { ++g_fail; std::cerr << __FILE__ << ":" << __LINE__ << "  FAIL: " #cond "\n"; } \
} while (0)

#define CHECK_NEAR(a, b, tol) CHECK(std::fabs(double(a) - double(b)) <= (tol))

// Turn a hex test vector into a message; abort if the vector itself is broken
inline Msg msg(const char* hex) {
    auto r = parse_hex(hex);
    if (!r) { std::cerr << "Bad test vector: " << hex << "\n"; std::abort(); }
    return *r;
}

// Known messages from "The 1090 MHz Riddle" (mode-s.org)
inline const char* IDENT = "8D4840D6202CC371C32CE0576098";   // KLM1023
inline const char* VEL   = "8D485020994409940838175B284F";   // ground speed, sub-type 1
inline const char* VEL_AS = "8DA05F219B06B6AF189400CBC33F";  // airspeed, sub-type 3
inline const char* POS_E = "8D40621D58C382D690C8AC2863A7";   // airborne position, even
inline const char* POS_O = "8D40621D58C386435CC412692AD6";   // airborne position, odd

// One function per test file; test_main.cpp calls them all
void run_hex_tests();
void run_decode_tests();
void run_position_tests();
