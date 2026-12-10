// kalman_demo.cpp - what does the path look like with and without the Kalman filter?
//
// Two simulated flights of one aircraft at 230 m/s:
//   straight - flying due north
//   turn     - north for 5 s, then turning right at 3 deg/s
//
// Each second the aircraft sends a position message (with 10 m of GPS-like
// noise) and, half a second later, a ground-speed message. They are real
// encoded messages with valid CRCs, decoded by our own decoder.
//
// For each position we record:
//   true  - where the aircraft really was
//   raw   - the decoded position, no filter
//   kalman- the filter's estimate (two Kalman1D: east and north)
//
// Writes build/kalman_demo/<case>.csv for scripts/plot_kalman_demo.py
#include "decode.hpp"
#include "encode.hpp"
#include "kalman1d.hpp"
#include "position_decode_pair.hpp"

#include <cmath>
#include <cstdio>
#include <random>
#include <string>
#include <vector>

static constexpr double PI         = 3.14159265358979323846;
static constexpr double M_PER_DEG  = 111195.0;
static constexpr double MPS_PER_KT = 0.514444;
static constexpr double LAT0 = 40.0, LON0 = -75.0;   // start point = (0 m east, 0 m north)
static constexpr uint32_t ICAO = 0xABC123;
static constexpr double SPEED = 230.0;               // m/s
static constexpr double NOISE = 10.0;                // m, std dev of position noise
static constexpr int N_POSITIONS = 20;

// Metres east/north of the start point <-> lat/lon
static double to_lat(double n) { return LAT0 + n / M_PER_DEG; }
static double to_lon(double e) { return LON0 + e / (M_PER_DEG * std::cos(LAT0 * PI / 180)); }
static double to_n(double lat) { return (lat - LAT0) * M_PER_DEG; }
static double to_e(double lon) { return (lon - LON0) * M_PER_DEG * std::cos(LAT0 * PI / 180); }

// The true flight: position and velocity at any time
struct Flight {
    double turn_rate_dps;   // 0 = straight
    double turn_start = 5.0;

    struct State { double e, n, ve, vn; };
    State at(double t) const {
        // Integrate in small steps (simple and accurate enough)
        const double dt = 0.001;
        double e = 0, n = 0, hdg = 0;
        for (double s = 0; s < t - 1e-9; s += dt) {
            if (s >= turn_start) hdg += turn_rate_dps * PI / 180 * dt;
            e += SPEED * std::sin(hdg) * dt;
            n += SPEED * std::cos(hdg) * dt;
        }
        if (t >= turn_start) hdg = (t - turn_start) * turn_rate_dps * PI / 180;
        return {e, n, SPEED * std::sin(hdg), SPEED * std::cos(hdg)};
    }
};

struct Result { double raw_rms, kf_rms; int rejected; };

static Result run(const char* name, const Flight& flight, std::mt19937& rng) {
    std::normal_distribution<double> noise(0.0, NOISE);
    std::normal_distribution<double> vel_noise(0.0, 0.5);

    Kalman1D::Config cfg;
    cfg.pos_noise_m = NOISE;
    Kalman1D kf_e(cfg), kf_n(cfg);
    PositionPairDecoder pairs;

    std::string path = std::string("build/kalman_demo/") + name + ".csv";
    FILE* f = std::fopen(path.c_str(), "w");
    if (!f) { std::printf("cannot write %s (does build/kalman_demo exist?)\n", path.c_str()); std::exit(1); }
    std::fprintf(f, "t,true_e,true_n,raw_e,raw_n,kf_e,kf_n,rejected\n");

    double raw_sq = 0, kf_sq = 0;
    int count = 0, rejected = 0;

    for (int k = 0; k < N_POSITIONS; ++k) {
        // --- position message at t, with noise ---
        double t = 1.0 + k;
        Flight::State s = flight.at(t);
        CprFormat fmt = (k % 2 == 0) ? CprFormat::Even : CprFormat::Odd;
        Msg pos_msg = encode_position(ICAO, to_lat(s.n + noise(rng)), to_lon(s.e + noise(rng)), 35000, fmt);

        if (auto p = pairs.add(pos_msg, t)) {   // needs an even/odd pair first
            double raw_e = to_e(p->lon_deg), raw_n = to_n(p->lat_deg);
            auto re = kf_e.update_position(raw_e, t);
            auto rn = kf_n.update_position(raw_n, t);
            bool rej = re == Kalman1D::Result::Rejected || rn == Kalman1D::Result::Rejected;
            double kf_e_now = kf_e.position(), kf_n_now = kf_n.position();

            std::fprintf(f, "%.1f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%d\n",
                         t, s.e, s.n, raw_e, raw_n, kf_e_now, kf_n_now, rej);
            raw_sq += std::pow(std::hypot(raw_e - s.e, raw_n - s.n), 2);
            kf_sq  += std::pow(std::hypot(kf_e_now - s.e, kf_n_now - s.n), 2);
            ++count;
            rejected += rej;
        }

        // --- velocity message half a second later ---
        double tv = t + 0.5;
        Flight::State v = flight.at(tv);
        Msg vel_msg = encode_velocity(ICAO, (v.ve + vel_noise(rng)) / MPS_PER_KT,
                                            (v.vn + vel_noise(rng)) / MPS_PER_KT, 0);
        if (auto vel = get_velocity(vel_msg)) {
            double a = vel->angle_deg * PI / 180, spd = vel->speed_kt * MPS_PER_KT;
            kf_e.update_velocity(spd * std::sin(a), tv);
            kf_n.update_velocity(spd * std::cos(a), tv);
        }
    }
    std::fclose(f);
    return {std::sqrt(raw_sq / count), std::sqrt(kf_sq / count), rejected};
}

int main() {
    std::mt19937 rng(42);   // fixed seed: same noise every run

    std::printf("Average error from the true path (RMS, metres)\n\n");
    std::printf("%-10s %10s %10s %12s\n", "case", "raw", "kalman", "rejected");
    for (auto [name, rate] : {std::pair<const char*, double>{"straight", 0.0}, {"turn", 3.0}}) {
        Result r = run(name, Flight{rate}, rng);
        std::printf("%-10s %10.1f %10.1f %9d/19\n", name, r.raw_rms, r.kf_rms, r.rejected);
    }
    std::printf("\nCSV written to build/kalman_demo/. Plot: python scripts/plot_kalman_demo.py\n");
    return 0;
}
