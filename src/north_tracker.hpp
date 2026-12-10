// north_tracker.hpp - follows ONE aircraft's north position with a Kalman1D
//
// Feed it every (CRC-checked) message in arrival order. It:
//   1. locks onto the first aircraft whose position gets decoded,
//   2. discards messages from every other aircraft after that,
//   3. turns positions into metres north of the first position, and
//      ground-speed messages into north speed in m/s,
//   4. passes them to the Kalman filter.
//
// One direction only for now (north). East and altitude would be two more
// Kalman1D filters fed the same way.
#pragma once
#include "decode.hpp"
#include "kalman1d.hpp"
#include "position_decode_pair.hpp"

#include <cstdint>
#include <optional>
#include <unordered_map>

class NorthTracker {
public:
    static constexpr double M_PER_DEG_LAT = 111195.0;   // Earth radius 6371 km * pi/180
    static constexpr double MPS_PER_KT    = 0.514444;

    enum class Event {
        Ignored,         // not a position or ground-speed message
        OtherAircraft,   // from an aircraft we aren't tracking: discarded
        Waiting,         // no position decoded yet (need an even/odd pair)
        Initialised,     // first position: locked onto this aircraft, filter started
        Accepted,        // measurement used by the filter
        Rejected,        // measurement failed the outlier gate
        Reset,           // filter restarted after too many rejections
    };

    explicit NorthTracker(Kalman1D::Config cfg = {}) : filter_(cfg) {}

    Event add(const Msg& msg, double t);

    std::optional<uint32_t> icao() const { return icao_; }
    const Kalman1D& filter() const { return filter_; }
    double origin_lat() const { return lat0_; }   // north = 0 m here

private:
    Event from_filter(Kalman1D::Result r);

    std::optional<uint32_t> icao_;   // the aircraft we follow (once locked)
    double lat0_ = 0;
    PositionPairDecoder pairs_;
    Kalman1D filter_;

    // Latest north velocity (m/s) seen before locking on, per aircraft,
    // so the filter can start with it
    std::unordered_map<uint32_t, double> pending_vel_;
};
