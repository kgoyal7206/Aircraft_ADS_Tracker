// kalman1d.hpp - Kalman filter for one direction (position + velocity)
//
// State x = [position, velocity]   (metres, metres/second)
// Uncertainty P = 2x2 covariance matrix of x
//
// The aircraft is assumed to fly at roughly constant velocity; small
// unexpected accelerations are allowed for by the process noise.
// For 3D tracking, use one of these per direction (east, north, up).
//
// Outlier gating: a measurement further than gate_sigma standard deviations
// from the prediction is rejected. After max_rejects rejections in a row the
// filter assumes it is the one that's wrong and restarts from the measurement.
#pragma once
#include <optional>

class Kalman1D {
public:
    struct Config {
        double pos_noise_m      = 20.0;   // std dev of a position measurement
        double vel_noise_mps    = 1.0;    // std dev of a velocity measurement
        double accel_noise_mps2 = 1.0;    // how much unexpected acceleration we allow
        double unknown_vel_mps  = 300.0;  // std dev of velocity before any is measured
        double gate_sigma       = 3.0;    // reject measurements beyond this many std devs
        int    max_rejects      = 3;      // rejections in a row that trigger a reset
    };

    enum class Result {
        Waiting,       // velocity stored, filter not started (no position yet)
        Initialised,   // first position: filter started
        Accepted,      // measurement used to correct the estimate
        Rejected,      // measurement failed the gate, ignored
        Reset,         // too many rejections in a row: restarted from this measurement
    };

    Kalman1D() : Kalman1D(Config{}) {}
    explicit Kalman1D(Config cfg) : cfg_(cfg) {}

    // Feed a measurement taken at time t (seconds)
    Result update_position(double pos_m, double t);
    Result update_velocity(double vel_mps, double t);

    bool initialised() const { return initialised_; }
    double position() const { return x_[0]; }   // estimate at time()
    double velocity() const { return x_[1]; }
    double pos_std() const;                     // 1-sigma uncertainty at time()
    double vel_std() const;
    double time() const { return t_; }          // time of the last update

    // Where the aircraft should be at time t, and how unsure that is
    // (prediction only: doesn't change the filter)
    double predicted_position(double t) const { return x_[0] + (t - t_) * x_[1]; }
    double predicted_pos_std(double t) const;

private:
    void start(double pos_m, double t);
    void predict(double t);
    Result update(int i, double z, double noise_var, double t);

    Config cfg_;
    bool initialised_ = false;
    double x_[2] = {0, 0};
    double P_[2][2] = {{0, 0}, {0, 0}};
    double t_ = 0;

    std::optional<double> last_vel_;   // latest velocity measurement (used on start/reset)
    int rejects_in_a_row_[2] = {0, 0}; // [0] position, [1] velocity
};
