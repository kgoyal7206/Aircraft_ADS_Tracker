// north_tracker.cpp
#include "north_tracker.hpp"

#include <cmath>

static constexpr double PI = 3.14159265358979323846;

NorthTracker::Event NorthTracker::from_filter(Kalman1D::Result r) {
    switch (r) {
        case Kalman1D::Result::Waiting:     return Event::Waiting;
        case Kalman1D::Result::Initialised: return Event::Initialised;
        case Kalman1D::Result::Accepted:    return Event::Accepted;
        case Kalman1D::Result::Rejected:    return Event::Rejected;
        case Kalman1D::Result::Reset:       return Event::Reset;
    }
    return Event::Ignored;
}

NorthTracker::Event NorthTracker::add(const Msg& msg, double t) {
    uint32_t icao = get_icao(msg);
    if (icao_ && icao != *icao_) return Event::OtherAircraft;

    // Ground-speed message: north component = speed * cos(track)
    if (auto v = get_velocity(msg)) {
        if (v->is_airspeed) return Event::Ignored;   // airspeed + heading isn't ground motion
        double north_mps = v->speed_kt * MPS_PER_KT * std::cos(v->angle_deg * PI / 180.0);

        if (!icao_) {                                 // not locked yet: remember it
            pending_vel_[icao] = north_mps;
            return Event::Waiting;
        }
        return from_filter(filter_.update_velocity(north_mps, t));
    }

    // Position frame: needs an even/odd pair before it gives a position
    if (!get_cpr_format(msg)) return Event::Ignored;
    std::optional<Position> pos = pairs_.add(msg, t);
    if (!pos) return Event::Waiting;

    if (!icao_) {
        // First decoded position: lock onto this aircraft. North = 0 m here.
        icao_ = icao;
        lat0_ = pos->lat_deg;

        // If this aircraft already sent a velocity, the filter starts with it
        auto it = pending_vel_.find(icao);
        if (it != pending_vel_.end()) filter_.update_velocity(it->second, t);
        pending_vel_.clear();   // other aircraft's velocities are no longer needed
    }

    double north_m = (pos->lat_deg - lat0_) * M_PER_DEG_LAT;
    return from_filter(filter_.update_position(north_m, t));
}
