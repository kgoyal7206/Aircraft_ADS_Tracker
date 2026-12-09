// position_decode_pair.hpp
//
// Matches even and odd CPR position frames for each aircraft.
//
// A position needs one even + one odd frame from the same aircraft, received
// close together in time. Messages from many aircraft arrive mixed together,
// so this class remembers the most recent even and odd frame for each ICAO
// address. Every time a new position frame completes a fresh pair, it decodes
// and returns the position.
#pragma once
#include "decode.hpp"

#include <cstdint>
#include <optional>
#include <unordered_map>

class PositionPairDecoder {
public:
    // Frames further apart than this are not combined: the aircraft may have
    // crossed into another CPR zone between them, giving a wrong position.
    static constexpr double MAX_PAIR_AGE_S = 10.0;

    // Feed in one message and the time it was received (seconds).
    // Returns a position when this message completes a fresh even/odd pair.
    // Returns nullopt for non-position messages, for the first frame of an
    // aircraft, when the pair is too far apart in time, or when the frame is
    // older than the one already stored (arrived out of order).
    std::optional<Position> add(const Msg& msg, double time_s);

    // Forget aircraft whose newest frame is older than max_age_s.
    // Call this now and then so the table doesn't grow forever.
    void forget_old(double now_s, double max_age_s);

    // Number of aircraft currently remembered
    std::size_t size() const { return frames_.size(); }

private:
    struct TimedFrame {
        Msg msg;
        double time_s;
    };

    // The latest even and odd frame for one aircraft (either may be missing)
    struct LatestFrames {
        std::optional<TimedFrame> even;
        std::optional<TimedFrame> odd;
    };

    std::unordered_map<uint32_t, LatestFrames> frames_;   // key = ICAO address
};
