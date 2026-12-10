// demo1_straight_raw.cpp
//
// DEMO 1: aircraft flying straight, NO Kalman filter
//
// What we're showing: the positions we get straight from the decoder.
// The aircraft flies due north at 230 m/s for 20 s. Each position message
// carries about 10 m of GPS noise, so the decoded path zigzags around the
// true path. This is the baseline the other demos are compared against.
//
// Run from the project folder:  ./build/demo1_straight_raw.exe
// Then plot:                    python demos/plot_demos.py
#include "sim.hpp"

int main() {
    std::printf("DEMO 1: straight flight, no Kalman filter\n\n");
    sim::Flight straight;   // no turn
    sim::Filters use = sim::Filters{};
    sim::print_summary(sim::run("demo1", straight, use), use);
    std::printf("CSV written to build/demos/. Plot: python demos/plot_demos.py\n");
    return 0;
}
