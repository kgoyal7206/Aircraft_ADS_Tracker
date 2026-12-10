// demo3_turn_kalman.cpp
//
// DEMO 3: aircraft turning gently: true path vs raw vs current Kalman filter
//
// What we're showing: the aircraft flies north for 5 s, then turns right at
// 1.5 deg/s (a gentle airliner turn). Same 10 m noise as demos 1 and 2.
//
// Our current filter assumes straight flight (constant velocity). In the turn
// its predictions keep missing on the outside of the curve, so its gate treats
// good positions as outliers: it rejects them, coasts in a straight line,
// and after 3 rejections in a row resets (jumps) to the latest measurement.
//
// Expect: on straight flight it beats raw (as in demo 2); in the turn it does
// worse than raw, with a sawtooth error. This is why we need a turn model / IMM.
//
// Run from the project folder:  ./build/demo3_turn_kalman.exe
// Then plot:                    python demos/plot_demos.py
#include "sim.hpp"

int main() {
    std::printf("DEMO 3: gentle turn (1.5 deg/s), with Kalman filter\n\n");
    sim::Flight turn;
    turn.turn_rate_dps = 1.5;
    turn.turn_start_s  = 5.0;
    sim::Filters use = sim::Filters{true, false};
    sim::print_summary(sim::run("demo3", turn, use), use);
    std::printf("CSV written to build/demos/. Plot: python demos/plot_demos.py\n");
    return 0;
}
