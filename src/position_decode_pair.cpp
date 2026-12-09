// position_decode_pair.cpp
#include "position_decode_pair.hpp"

#include <algorithm>
#include <cmath>

std::optional<Position> PositionPairDecoder::add(const Msg& msg, double time_s) {
    // 1. Only airborne position frames are interesting here
    std::optional<CprFormat> format = get_cpr_format(msg);
    if (!format) return std::nullopt;

    // 2. Store the frame in this aircraft's even or odd slot
    //    (operator[] creates an empty entry the first time we see an aircraft)
    LatestFrames& latest = frames_[get_icao(msg)];
    std::optional<TimedFrame>& slot = (*format == CprFormat::Even) ? latest.even : latest.odd;

    // A frame older than the one we already have arrived out of order: ignore it
    if (slot && time_s < slot->time_s) return std::nullopt;
    slot = TimedFrame{msg, time_s};

    // 3. Need both an even and an odd frame
    if (!latest.even || !latest.odd) return std::nullopt;

    // 4. ...received close enough together
    if (std::fabs(latest.even->time_s - latest.odd->time_s) > MAX_PAIR_AGE_S) return std::nullopt;

    // 5. Decode. The position is reported for whichever frame is newer.
    bool odd_is_newer = latest.odd->time_s > latest.even->time_s;
    return get_position(latest.even->msg, latest.odd->msg, odd_is_newer);
}

void PositionPairDecoder::forget_old(double now_s, double max_age_s) {
    for (auto it = frames_.begin(); it != frames_.end(); ) {
        const LatestFrames& f = it->second;
        double newest = std::max(f.even ? f.even->time_s : -INFINITY,
                                 f.odd  ? f.odd->time_s  : -INFINITY);

        if (now_s - newest > max_age_s) it = frames_.erase(it);   // erase returns the next item
        else ++it;
    }
}
