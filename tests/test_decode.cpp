// test_decode.cpp - CRC, header fields, callsign, altitude, velocity
#include "test_framework.hpp"

static void test_crc() {
    CHECK(crc_ok(msg(IDENT)));
    CHECK(crc_ok(msg(VEL)));
    CHECK(crc_ok(msg(POS_E)));
    CHECK(crc_ok(msg(POS_O)));

    // Flipping any single bit must break the CRC
    Msg m = msg(IDENT);
    for (int bit = 0; bit < 112; ++bit) {
        Msg f = m;
        f[bit / 8] ^= uint8_t(1u << (7 - bit % 8));
        if (crc_ok(f)) { CHECK(false); std::cerr << "  bit " << bit << " flip passed CRC\n"; }
    }
    CHECK(true);
}

static void test_header_fields() {
    Msg m = msg(IDENT);
    CHECK(get_df(m) == 17);
    CHECK(get_ca(m) == 5);
    CHECK(get_icao(m) == 0x4840D6);
    CHECK(get_tc(m) == 4);
    CHECK(get_tc(msg(VEL)) == 19);
    CHECK(get_tc(msg(POS_E)) == 11);
}

static void test_callsign() {
    auto cs = get_callsign(msg(IDENT));
    CHECK(cs.has_value() && *cs == "KLM1023");
    CHECK(!get_callsign(msg(VEL)).has_value());    // wrong type code
    CHECK(!get_callsign(msg(POS_E)).has_value());
}

static void test_altitude() {
    auto a = get_altitude(msg(POS_E));
    CHECK(a.has_value() && *a == 38000);
    auto b = get_altitude(msg(POS_O));
    CHECK(b.has_value() && *b == 38000);
    CHECK(!get_altitude(msg(IDENT)).has_value());  // wrong type code
}

static void test_velocity_ground_speed() {
    auto v = get_velocity(msg(VEL));
    CHECK(v.has_value());
    if (!v) return;
    CHECK_NEAR(v->speed_kt, 159.20, 0.01);
    CHECK_NEAR(v->angle_deg, 182.88, 0.01);
    CHECK(v->angle_valid);
    CHECK(!v->is_airspeed);
    CHECK(v->vrate_fpm.has_value() && *v->vrate_fpm == -832);
    CHECK(!get_velocity(msg(IDENT)).has_value());
}

static void test_velocity_airspeed() {
    auto v = get_velocity(msg(VEL_AS));
    CHECK(v.has_value());
    if (!v) return;
    CHECK_NEAR(v->speed_kt, 375, 0.01);
    CHECK_NEAR(v->angle_deg, 243.98, 0.01);   // magnetic heading
    CHECK(v->angle_valid);
    CHECK(v->is_airspeed);
    CHECK(v->is_tas);
    CHECK(v->vrate_fpm.has_value() && *v->vrate_fpm == -2304);
}

static void test_wrong_df_rejected() {
    // Same bytes but DF changed to 11 (0x8D -> 0x5D): decoders must refuse
    Msg m = msg(IDENT);
    m[0] = 0x5D;
    CHECK(get_df(m) == 11);
    CHECK(!get_callsign(m).has_value());
}

void run_decode_tests() {
    test_crc();
    test_header_fields();
    test_callsign();
    test_altitude();
    test_velocity_ground_speed();
    test_velocity_airspeed();
    test_wrong_df_rejected();
}
