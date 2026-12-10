// test_kalman1d.cpp - 1D (north) Kalman filter tests
//
// Part 1: the encoder makes messages the decoder reads back correctly
//         (the scenario below depends on this).
// Part 2: a 20-message scenario run through NorthTracker, table below.
// Part 3: the reset rule, testing Kalman1D directly.
//
// All messages are assumed CRC-checked already (the encoder makes valid ones).
#include "decode.hpp"
#include "encode.hpp"
#include "kalman1d.hpp"
#include "north_tracker.hpp"

#include <cmath>
#include <cstdio>

static int g_pass = 0;
static int g_fail = 0;

static void check(bool ok, const char* what) {
    if (ok) { ++g_pass; return; }
    ++g_fail;
    std::printf("FAIL  %s\n", what);
}

static constexpr double M_PER_DEG = NorthTracker::M_PER_DEG_LAT;
static constexpr double PI = 3.14159265358979323846;

// ===========================================================================
// Part 1: encoder round trip
// ===========================================================================
static void test_encoder_round_trip() {
    // Positions all over the globe: encode an even+odd pair, decode, compare
    double worst_m = 0;
    for (double lat = -80; lat <= 80; lat += 13.7) {
        for (double lon = -179; lon <= 179; lon += 37.3) {
            Msg e = encode_position(0x123456, lat, lon, 35000, CprFormat::Even);
            Msg o = encode_position(0x123456, lat, lon, 35000, CprFormat::Odd);
            auto p = get_position(e, o, /*odd_is_newer=*/true);
            if (!p) { check(false, "encoded pair decodes"); continue; }

            double dlat_m = (p->lat_deg - lat) * M_PER_DEG;
            double dlon_m = (p->lon_deg - lon) * M_PER_DEG * std::cos(lat * PI / 180);
            worst_m = std::fmax(worst_m, std::hypot(dlat_m, dlon_m));
            check(crc_ok(e) && crc_ok(o), "encoded messages have valid CRC");
            check(get_altitude(e) == 35000, "encoded altitude decodes");
        }
    }
    check(worst_m < 10.0, "encoded positions decode to within 10 m");
    std::printf("Encoder round trip: worst position error %.1f m\n", worst_m);

    // Velocity: 300 kt west, 200 kt north, descending 832 ft/min
    auto v = get_velocity(encode_velocity(0x123456, -300, 200, -832));
    check(v && std::fabs(v->speed_kt - std::hypot(300, 200)) < 0.01, "encoded speed decodes");
    check(v && std::fabs(v->angle_deg - (360 - std::atan2(300, 200) * 180 / PI)) < 0.01,
          "encoded track decodes");
    check(v && v->vrate_fpm == -832, "encoded vertical rate decodes");
}

// ===========================================================================
// Part 2: the 20-message scenario
//
// Tracked aircraft ABC123 starts at 40.0 N, 75.0 W and flies due north at
// 447 kt (230 m/s), 35000 ft. Its position messages carry a small error
// (like GPS noise), except message 11, which is 2 km off: an outlier.
// Aircraft 111111 and 222222 are other traffic that must be ignored.
// There is a gap with no messages from ABC123 between t = 6 s and t = 14 s.
// ===========================================================================
using Event = NorthTracker::Event;

static constexpr uint32_t TRK  = 0xABC123;   // the aircraft we track
static constexpr uint32_t OTH1 = 0x111111;   // other traffic
static constexpr uint32_t OTH2 = 0x222222;

static constexpr double START_LAT = 40.0;
static constexpr double LON       = -75.0;
static constexpr double SPEED_KT  = 447.0;   // a whole number: no rounding in the message
static const     double SPEED_MPS = SPEED_KT * NorthTracker::MPS_PER_KT;

static double true_lat(double t) { return START_LAT + SPEED_MPS * t / M_PER_DEG; }

enum Kind { EVEN, ODD, VEL };

struct Step {
    double t;          // receive time, seconds
    uint32_t icao;
    Kind kind;         // even position frame, odd position frame, or velocity
    double error_m;    // north error added to a tracked position (0 = exact)
    Event expected;    // what the tracker should report
    const char* why;
};

static const Step SCENARIO[20] = {
//    t     aircraft kind  error   expected              why
    { 0.0,  TRK,  EVEN,     5,  Event::Waiting,       "first frame: needs its odd partner"},
    { 0.3,  OTH1, EVEN,     0,  Event::Waiting,       "other aircraft, but not locked on yet"},
    { 0.5,  TRK,  VEL,      0,  Event::Waiting,       "velocity before any position: stored"},
    { 1.0,  TRK,  ODD,     -6,  Event::Initialised,   "pair complete: lock onto ABC123, start filter"},
    { 1.2,  OTH1, ODD,      0,  Event::OtherAircraft, "not ABC123: discarded"},
    { 1.5,  TRK,  VEL,      0,  Event::Accepted,      "velocity update"},
    { 2.0,  TRK,  EVEN,     8,  Event::Accepted,      "position update"},
    { 2.4,  OTH2, VEL,      0,  Event::OtherAircraft, "not ABC123: discarded"},
    { 3.0,  TRK,  ODD,     -4,  Event::Accepted,      "position update"},
    { 3.5,  TRK,  VEL,      0,  Event::Accepted,      "velocity update"},
    { 4.0,  TRK,  EVEN,  2000,  Event::Rejected,      "OUTLIER 2 km north: fails the 3-sigma gate"},
    { 4.3,  OTH2, EVEN,     0,  Event::OtherAircraft, "not ABC123: discarded"},
    { 5.0,  TRK,  ODD,      3,  Event::Accepted,      "good again: rejection count back to 0"},
    { 5.5,  TRK,  VEL,      0,  Event::Accepted,      "velocity update"},
    { 6.0,  TRK,  EVEN,    -7,  Event::Accepted,      "position update, then an 8 s gap"},
    { 6.5,  OTH1, VEL,      0,  Event::OtherAircraft, "not ABC123: discarded"},
    {14.0,  TRK,  ODD,      6,  Event::Accepted,      "after the gap: wider gate, still accepted"},
    {14.5,  TRK,  VEL,      0,  Event::Accepted,      "velocity update"},
    {15.0,  TRK,  EVEN,    -5,  Event::Accepted,      "position update"},
    {15.5,  OTH1, ODD,      0,  Event::OtherAircraft, "not ABC123: discarded"},
};

static Msg make_message(const Step& s) {
    if (s.icao == TRK) {
        if (s.kind == VEL) return encode_velocity(TRK, 0, SPEED_KT, 0);
        double lat = true_lat(s.t) + s.error_m / M_PER_DEG;
        return encode_position(TRK, lat, LON, 35000, s.kind == EVEN ? CprFormat::Even : CprFormat::Odd);
    }
    // Other aircraft: somewhere else, flying east
    double lat = (s.icao == OTH1) ? 41.0 : 39.5;
    double lon = (s.icao == OTH1) ? -74.0 : -76.0;
    if (s.kind == VEL) return encode_velocity(s.icao, 300, 0, 0);
    return encode_position(s.icao, lat, lon, 30000, s.kind == EVEN ? CprFormat::Even : CprFormat::Odd);
}

static const char* name(Event e) {
    switch (e) {
        case Event::Ignored:       return "Ignored";
        case Event::OtherAircraft: return "OtherAircraft";
        case Event::Waiting:       return "Waiting";
        case Event::Initialised:   return "Initialised";
        case Event::Accepted:      return "Accepted";
        case Event::Rejected:      return "Rejected";
        case Event::Reset:         return "Reset";
    }
    return "?";
}

static const char* kind_name(Kind k) { return k == EVEN ? "even" : k == ODD ? "odd" : "vel"; }

static void test_scenario() {
    NorthTracker tracker;
    double std_after_start = 0, std_before_gap = 0, std_at_end_of_gap = 0;
    double vel_at_start = 0;

    std::printf("\n #    t    aircraft kind  error  expected       got            "
                "north est   truth    +-1sd   vel est\n");
    for (int i = 0; i < 20; ++i) {
        const Step& s = SCENARIO[i];
        if (i == 16) std_at_end_of_gap = tracker.filter().predicted_pos_std(s.t);

        Event got = tracker.add(make_message(s), s.t);
        check(got == s.expected, s.why);

        const Kalman1D& f = tracker.filter();
        std::printf("%2d %5.1f  %06X   %-4s %6.0f  %-13s  %-13s%s",
                    i + 1, s.t, s.icao, kind_name(s.kind), s.error_m,
                    name(s.expected), name(got), got == s.expected ? " " : "!");
        if (f.initialised()) {
            // truth in the tracker's frame: metres north of its origin, at the filter's time
            double truth = (true_lat(f.time()) - tracker.origin_lat()) * M_PER_DEG;
            std::printf(" %8.1f  %8.1f  %6.1f  %7.2f", f.position(), truth, f.pos_std(), f.velocity());
        }
        std::printf("   %s\n", s.why);

        if (i == 3)  { std_after_start = f.pos_std(); vel_at_start = f.velocity(); }
        if (i == 14) std_before_gap  = f.pos_std();
    }

    const Kalman1D& f = tracker.filter();
    check(tracker.icao() == TRK, "locked onto ABC123");

    // The velocity sent before the first position (message 3) started the filter
    check(std::fabs(vel_at_start - SPEED_MPS) < 0.5, "filter starts with the early velocity");

    double truth = (true_lat(f.time()) - tracker.origin_lat()) * M_PER_DEG;
    double pos_err = f.position() - truth;
    double vel_err = f.velocity() - SPEED_MPS;
    std::printf("\nFinal: position error %.1f m (+-%.1f), velocity error %.2f m/s (+-%.2f)\n",
                pos_err, f.pos_std(), vel_err, f.vel_std());
    std::printf("Position std: %.1f m at start, %.1f m before gap, %.1f m predicted at end of gap\n",
                std_after_start, std_before_gap, std_at_end_of_gap);

    check(std::fabs(pos_err) < 30.0, "final position within 30 m of truth");
    check(std::fabs(vel_err) < 2.0,  "final velocity within 2 m/s of truth");
    check(std_before_gap < std_after_start, "uncertainty shrinks as measurements arrive");
    check(std_at_end_of_gap > std_before_gap, "uncertainty grows during the gap (gate widens)");
}

// ===========================================================================
// Part 3: reset rule, on the filter directly
// Truth: position = 100 * t metres, velocity 100 m/s
// ===========================================================================
static void test_reset_after_three_rejections() {
    using R = Kalman1D::Result;
    Kalman1D f;
    check(f.update_velocity(100, 0) == R::Waiting,     "reset: velocity before start waits");
    check(f.update_position(0, 0)   == R::Initialised, "reset: first position starts filter");
    for (int t = 1; t <= 4; ++t)
        check(f.update_position(100.0 * t, t) == R::Accepted, "reset: on-track positions accepted");

    // The aircraft really is 1 km further on than we thought (e.g. our start was wrong)
    check(f.update_position(1500, 5) == R::Rejected, "reset: 1st jump rejected");
    check(f.update_position(1600, 6) == R::Rejected, "reset: 2nd jump rejected");
    check(f.update_position(1700, 7) == R::Reset,    "reset: 3rd jump in a row resets");
    check(f.position() == 1700, "reset: restarts at the newest measurement");
    check(f.update_position(1800, 8) == R::Accepted, "reset: follows the new track afterwards");
}

static void test_isolated_outliers_do_not_reset() {
    using R = Kalman1D::Result;
    Kalman1D f;
    f.update_velocity(100, 0);
    f.update_position(0, 0);
    for (int t = 1; t <= 4; ++t) f.update_position(100.0 * t, t);

    // reject, accept, reject, reject: never 3 in a row, so no reset
    check(f.update_position(5000, 5) == R::Rejected, "outliers: rejected");
    check(f.update_position(600,  6) == R::Accepted, "outliers: good one clears the count");
    check(f.update_position(5000, 7) == R::Rejected, "outliers: rejected");
    check(f.update_position(5000, 8) == R::Rejected, "outliers: still only 2 in a row");
    check(std::fabs(f.position() - 800) < 30, "outliers: estimate not dragged off track");
}

int main() {
    test_encoder_round_trip();
    test_scenario();
    test_reset_after_three_rejections();
    test_isolated_outliers_do_not_reset();

    std::printf("\n%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
