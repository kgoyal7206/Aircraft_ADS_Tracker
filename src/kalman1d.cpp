// kalman1d.cpp
#include "kalman1d.hpp"

#include <cmath>

static double sq(double v) { return v * v; }

double Kalman1D::pos_std() const { return std::sqrt(P_[0][0]); }
double Kalman1D::vel_std() const { return std::sqrt(P_[1][1]); }

// Start (or restart) the filter at a measured position
void Kalman1D::start(double pos_m, double t) {
    x_[0] = pos_m;
    x_[1] = last_vel_.value_or(0.0);
    P_[0][0] = sq(cfg_.pos_noise_m);
    P_[1][1] = last_vel_ ? sq(cfg_.vel_noise_mps) : sq(cfg_.unknown_vel_mps);
    P_[0][1] = P_[1][0] = 0.0;
    t_ = t;
    initialised_ = true;
    rejects_in_a_row_[0] = rejects_in_a_row_[1] = 0;
}

// Move the estimate forward to time t:
//   x = F x            with F = [1 dt; 0 1]
//   P = F P F' + Q     with Q from random acceleration of size accel_noise
void Kalman1D::predict(double t) {
    double dt = t - t_;
    if (dt <= 0) return;   // same time (or out of order): nothing to predict

    x_[0] += dt * x_[1];

    double q = sq(cfg_.accel_noise_mps2);
    double p00 = P_[0][0] + 2 * dt * P_[0][1] + dt * dt * P_[1][1] + q * std::pow(dt, 4) / 4;
    double p01 = P_[0][1] + dt * P_[1][1]                         + q * std::pow(dt, 3) / 2;
    double p11 = P_[1][1]                                         + q * dt * dt;
    P_[0][0] = p00;
    P_[0][1] = P_[1][0] = p01;
    P_[1][1] = p11;
    t_ = t;
}

double Kalman1D::predicted_pos_std(double t) const {
    Kalman1D copy = *this;
    copy.predict(t);
    return copy.pos_std();
}

// Correct state element i (0 = position, 1 = velocity) with measurement z.
// H picks out element i, so H P H' is just P[i][i].
Kalman1D::Result Kalman1D::update(int i, double z, double noise_var, double t) {
    predict(t);

    double y = z - x_[i];             // innovation: measured minus predicted
    double S = P_[i][i] + noise_var;  // expected spread (variance) of y

    // Gate: is y more than gate_sigma standard deviations from 0?
    if (y * y / S > sq(cfg_.gate_sigma)) {
        if (++rejects_in_a_row_[i] < cfg_.max_rejects) return Result::Rejected;

        // Too many rejections in a row: trust the measurement, not the filter
        if (i == 0) {
            start(z, t);
        } else {
            x_[1] = z;
            P_[1][1] = noise_var;
            P_[0][1] = P_[1][0] = 0.0;
            rejects_in_a_row_[1] = 0;
        }
        return Result::Reset;
    }
    rejects_in_a_row_[i] = 0;

    // Kalman gain K = P H' / S, then x += K y, P = (I - K H) P
    double K0 = P_[0][i] / S;
    double K1 = P_[1][i] / S;
    x_[0] += K0 * y;
    x_[1] += K1 * y;

    double p0i = P_[0][i], p1i = P_[1][i];   // row i of P (P is symmetric)
    P_[0][0] -= K0 * p0i;
    P_[0][1] -= K0 * p1i;
    P_[1][1] -= K1 * p1i;
    P_[1][0] = P_[0][1];
    return Result::Accepted;
}

Kalman1D::Result Kalman1D::update_position(double pos_m, double t) {
    if (!initialised_) {
        start(pos_m, t);
        return Result::Initialised;
    }
    return update(0, pos_m, sq(cfg_.pos_noise_m), t);
}

Kalman1D::Result Kalman1D::update_velocity(double vel_mps, double t) {
    last_vel_ = vel_mps;
    if (!initialised_) return Result::Waiting;
    return update(1, vel_mps, sq(cfg_.vel_noise_mps), t);
}
