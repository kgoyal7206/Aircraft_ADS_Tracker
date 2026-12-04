// test_position.cpp - CPR position decoding
#include "test_framework.hpp"

// Rough distance in km between two positions (fine for nearby points)
static double approx_km(Position a, Position b) {
    const double km_per_deg = 111.2;
    double dlat = (a.lat_deg - b.lat_deg) * km_per_deg;
    double dlon = (a.lon_deg - b.lon_deg) * km_per_deg
                * std::cos(a.lat_deg * 3.14159265358979 / 180.0);
    return std::hypot(dlat, dlon);
}

static void test_nl() {
    CHECK(cpr_nl(0.0) == 59);
    CHECK(cpr_nl(52.2572) == 36);     // value from the 1090 MHz Riddle
    CHECK(cpr_nl(-52.2572) == 36);    // symmetric about the equator
    CHECK(cpr_nl(10.4) == 59);        // NL drops from 59 to 58 at ~10.4705 deg
    CHECK(cpr_nl(10.5) == 58);
    CHECK(cpr_nl(86.9) == 2);
    CHECK(cpr_nl(87.0) == 2);
    CHECK(cpr_nl(88.0) == 1);
}

static void test_position_even_newer() {
    // Reference answer from the 1090 MHz Riddle (even frame received last)
    auto p = get_position(msg(POS_E), msg(POS_O), /*odd_is_newer=*/false);
    CHECK(p.has_value());
    if (!p) return;
    CHECK_NEAR(p->lat_deg, 52.25720, 1e-5);
    CHECK_NEAR(p->lon_deg, 3.91937, 1e-5);
}

static void test_position_odd_newer() {
    auto p_even = get_position(msg(POS_E), msg(POS_O), false);
    auto p_odd  = get_position(msg(POS_E), msg(POS_O), true);
    CHECK(p_odd.has_value());
    if (!p_even || !p_odd) return;
    CHECK_NEAR(p_odd->lat_deg, 52.26578, 1e-5);   // odd-frame latitude from the Riddle
    // The two frames are a few seconds apart, so the positions must be close
    CHECK(approx_km(*p_even, *p_odd) < 3.0);
}

static void test_position_rejects_bad_input() {
    // Even/odd swapped: format bits don't match the parameter names
    CHECK(!get_position(msg(POS_O), msg(POS_E), false).has_value());

    // Same frame twice: can't be both even and odd
    CHECK(!get_position(msg(POS_E), msg(POS_E), false).has_value());

    // Not a position message
    CHECK(!get_position(msg(IDENT), msg(POS_O), false).has_value());
    CHECK(!get_position(msg(POS_E), msg(VEL), false).has_value());

    // Different aircraft: change the ICAO address of the odd frame
    Msg other = msg(POS_O);
    other[3] ^= 0x01;
    CHECK(!get_position(msg(POS_E), other, false).has_value());

    // Not ADS-B (DF changed from 17 to 11)
    Msg not_adsb = msg(POS_E);
    not_adsb[0] = 0x5D;
    CHECK(!get_position(not_adsb, msg(POS_O), false).has_value());
}

void run_position_tests() {
    test_nl();
    test_position_even_newer();
    test_position_odd_newer();
    test_position_rejects_bad_input();
}
