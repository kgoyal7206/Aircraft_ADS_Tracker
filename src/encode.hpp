// encode.hpp - build ADS-B messages from known values (the decoder in reverse)
//
// Used to make test data and simulated flights: we choose where an aircraft
// is, encode it into real 112-bit messages, and check the decoder/filter
// get the right answer back. All messages are DF17 with a valid CRC.
#pragma once
#include "decode.hpp"

#include <cstdint>

// Airborne position (TC 11) with barometric altitude.
// Latitude/longitude are rounded to the 17-bit CPR grid (about 5 m).
Msg encode_position(uint32_t icao, double lat_deg, double lon_deg, int altitude_ft,
                    CprFormat format);

// Airborne velocity, ground speed (TC 19, sub-type 1).
// east_kt/north_kt are signed (negative = west/south), rounded to 1 kt.
// vrate_fpm is rounded to 64 ft/min.
Msg encode_velocity(uint32_t icao, double east_kt, double north_kt, int vrate_fpm);
