// demo2_straight_kalman.cpp
//
// DEMO 2: aircraft flying straight, WITH the Kalman filter
//
// What we're showing: the same flight and the same noise as demo 1, but the
// decoded positions and velocities go through the Kalman filter (one 1D
// constant-velocity filter for east, one for north).
//
// Expect: the filter's path is much closer to the true path than the raw
// positions, because it averages each new noisy fix with its prediction.
// It also gives a position between messages (every 0.1 s) by predicting
// forward, instead of jumping once per second.
//
// Run from the project folder:  ./build/demo2_straight_kalman.exe
// Then plot:                    python demos/plot_demos.py
#include "sim.hpp"

int main() {
    std::printf("DEMO 2: straight flight, with Kalman filter\n\n");
    sim::Flight straight;   // no turn
    sim::Filters use = sim::Filters{true, false};
    sim::print_summary(sim::run("demo2", straight, use), use);
    std::printf("CSV written to build/demos/. Plot: python demos/plot_demos.py\n");
    return 0;
}
