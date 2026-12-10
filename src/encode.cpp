// encode.cpp
#include "encode.hpp"

#include <algorithm>
#include <cmath>

static constexpr double CPR_SCALE = 131072.0;  // 2^17

// Write 'len' bits of 'value' starting at message bit 'start' (1-based, like the decoder)
static void set_bits(Msg& m, int start, int len, uint32_t value) {
    for (int k = 0; k < len; ++k) {
        int i = start - 1 + k;                       // 0-based bit index
        uint32_t bit = (value >> (len - 1 - k)) & 1;
        uint8_t mask = uint8_t(1u << (7 - i % 8));
        if (bit) m[i / 8] |= mask;
        else     m[i / 8] &= uint8_t(~mask);
    }
}

// Same, but positions inside the 56-bit ME field (ME bit 1 = message bit 33)
static void set_me(Msg& m, int start, int len, uint32_t value) {
    set_bits(m, 32 + start, len, value);
}

// DF17, CA5, ICAO address. ME and CRC filled in later.
static Msg header(uint32_t icao) {
    Msg m{};
    m[0] = (17 << 3) | 5;
    m[1] = uint8_t(icao >> 16);
    m[2] = uint8_t(icao >> 8);
    m[3] = uint8_t(icao);
    return m;
}

static void finish(Msg& m) {
    uint32_t crc = compute_crc(m);
    m[11] = uint8_t(crc >> 16);
    m[12] = uint8_t(crc >> 8);
    m[13] = uint8_t(crc);
}

// Mathematical modulo: result always in [0, n)
static double cpr_mod(double x, double n) {
    return x - n * std::floor(x / n);
}

Msg encode_position(uint32_t icao, double lat, double lon, int altitude_ft, CprFormat format) {
    Msg m = header(icao);
    int i = (format == CprFormat::Odd) ? 1 : 0;

    // Latitude: which fraction of its zone is the aircraft in?
    double dlat = 360.0 / (60 - i);
    uint32_t yz = uint32_t(std::floor(CPR_SCALE * cpr_mod(lat, dlat) / dlat + 0.5));

    // Longitude zones depend on latitude: use the latitude the receiver will decode
    double rlat = dlat * (yz / CPR_SCALE + std::floor(lat / dlat));
    int zones = std::max(cpr_nl(rlat) - i, 1);
    double dlon = 360.0 / zones;
    uint32_t xz = uint32_t(std::floor(CPR_SCALE * cpr_mod(lon, dlon) / dlon + 0.5));

    // Altitude, 25 ft steps with the Q bit set: 7 high bits, Q, 4 low bits
    uint32_t n = uint32_t(std::lround((altitude_ft + 1000) / 25.0));
    uint32_t alt = ((n >> 4) << 5) | 0x10 | (n & 0x0F);

    set_me(m, 1, 5, 11);              // type code 11
    set_me(m, 9, 12, alt);
    set_me(m, 22, 1, i);              // CPR format: 0 = even, 1 = odd
    set_me(m, 23, 17, yz & 0x1FFFF);  // a value of exactly 2^17 wraps to 0
    set_me(m, 40, 17, xz & 0x1FFFF);
    finish(m);
    return m;
}

Msg encode_velocity(uint32_t icao, double east_kt, double north_kt, int vrate_fpm) {
    Msg m = header(icao);

    // Each speed is sent as |speed| + 1 (0 means "not available"), max 1023
    auto speed_field = [](double kt) {
        return uint32_t(std::min(std::lround(std::fabs(kt)) + 1, 1023L));
    };
    uint32_t vr = uint32_t(std::min(std::lround(std::abs(vrate_fpm) / 64.0) + 1, 511L));

    set_me(m, 1, 5, 19);                    // type code 19
    set_me(m, 6, 3, 1);                     // sub-type 1: ground speed, subsonic
    set_me(m, 14, 1, east_kt < 0 ? 1 : 0);  // 1 = flying west
    set_me(m, 15, 10, speed_field(east_kt));
    set_me(m, 25, 1, north_kt < 0 ? 1 : 0); // 1 = flying south
    set_me(m, 26, 10, speed_field(north_kt));
    set_me(m, 37, 1, vrate_fpm < 0 ? 1 : 0);
    set_me(m, 38, 9, vr);
    finish(m);
    return m;
}
