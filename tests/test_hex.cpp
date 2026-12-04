// test_hex.cpp - parsing hex strings into messages
#include "test_framework.hpp"

static void test_parse_hex() {
    CHECK(parse_hex(IDENT).has_value());
    CHECK(parse_hex("8d4840d6202cc371c32ce0576098") == parse_hex(IDENT)); // lowercase
    CHECK(!parse_hex("8D4840D6202CC371C32CE057609").has_value());          // 27 chars
    CHECK(!parse_hex("8D4840D6202CC371C32CE05760988").has_value());        // 29 chars
    CHECK(!parse_hex("8D4840D6202CC371C32CE05760G8").has_value());         // invalid char
    CHECK(!parse_hex("").has_value());
}

void run_hex_tests() {
    test_parse_hex();
}
