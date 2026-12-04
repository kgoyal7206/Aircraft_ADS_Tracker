// test_main.cpp - runs every test file and prints the totals
#include "test_framework.hpp"

int main() {
    run_hex_tests();
    run_decode_tests();
    run_position_tests();

    std::cout << g_pass << " passed, " << g_fail << " failed\n";
    return g_fail ? 1 : 0;
}
