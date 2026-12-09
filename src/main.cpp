// main.cpp - ADS-B tracker: reads hex messages, keeps a table of aircraft
//
// Usage:
//   adsb_tracker <file>      read messages from a file
//   adsb_tracker             read messages from stdin
//
// Input: one message per line, optionally preceded by a receive time in seconds:
//   8D4840D6202CC371C32CE0576098
//   12.5 8D40621D58C382D690C8AC2863A7
//   *8D4840D6202CC371C32CE0576098;     (dump1090 raw style also accepted)
// Lines without a time get time = previous time + 1 s.
// Blank lines and anything after '#' are ignored.
#include "hex.hpp"
#include "decode.hpp"
#include "position_decode_pair.hpp"

#include <cstdio>
#include <fstream>
#include <iostream>
#include <map>
#include <sstream>
#include <string>

// Everything we know about one aircraft
struct Aircraft {
    std::optional<std::string> callsign;
    std::optional<int> altitude_ft;
    std::optional<Velocity> velocity;
    std::optional<Position> position;
    int messages = 0;
    double last_seen_s = 0.0;
};

struct Stats {
    int lines = 0;          // non-empty input lines
    int bad_hex = 0;        // not 28 valid hex characters
    int not_adsb = 0;       // DF other than 17/18
    int bad_crc = 0;        // corrupted
    int accepted = 0;       // valid ADS-B messages
};

// Remove '#' comments and surrounding whitespace
static std::string clean_line(const std::string& line) {
    std::string s = line.substr(0, line.find('#'));
    size_t a = s.find_first_not_of(" \t\r\n");
    if (a == std::string::npos) return "";
    size_t b = s.find_last_not_of(" \t\r\n");
    return s.substr(a, b - a + 1);
}

// Strip dump1090-style "*...;" wrapping from a hex token
static std::string strip_raw_markers(std::string hex) {
    if (!hex.empty() && hex.front() == '*') hex.erase(0, 1);
    if (!hex.empty() && hex.back() == ';') hex.pop_back();
    return hex;
}

static std::string icao_str(uint32_t icao) {
    char buf[8];
    std::snprintf(buf, sizeof buf, "%06X", icao);
    return buf;
}

// Decode one valid ADS-B message into the aircraft table, printing what changed
static void process(const Msg& m, double t, std::map<uint32_t, Aircraft>& table,
                    PositionPairDecoder& positions) {
    uint32_t icao = get_icao(m);
    Aircraft& ac = table[icao];
    ac.messages++;
    ac.last_seen_s = t;

    std::printf("t=%7.1f  %s  TC%-2d  ", t, icao_str(icao).c_str(), get_tc(m));

    if (auto cs = get_callsign(m)) {
        ac.callsign = cs;
        std::printf("callsign %s\n", cs->c_str());
        return;
    }

    if (auto v = get_velocity(m)) {
        ac.velocity = v;
        std::printf("%s %.0f kt, %s %.1f deg",
                    v->is_airspeed ? (v->is_tas ? "TAS" : "IAS") : "ground speed",
                    v->speed_kt,
                    v->is_airspeed ? "heading" : "track",
                    v->angle_deg);
        if (v->vrate_fpm) std::printf(", vrate %+d fpm", *v->vrate_fpm);
        std::printf("\n");
        return;
    }

    if (auto fmt = get_cpr_format(m)) {
        std::printf("position frame (%s)", *fmt == CprFormat::Even ? "even" : "odd");
        if (auto alt = get_altitude(m)) {
            ac.altitude_ft = alt;
            std::printf(", alt %d ft", *alt);
        }
        if (auto p = positions.add(m, t)) {
            ac.position = p;
            std::printf(", position %.5f, %.5f", p->lat_deg, p->lon_deg);
        } else {
            std::printf(", waiting for even/odd pair");
        }
        std::printf("\n");
        return;
    }

    std::printf("(type code not decoded yet)\n");
}

static void print_table(const std::map<uint32_t, Aircraft>& table) {
    std::printf("\n%-6s  %-8s  %8s  %6s  %6s  %7s  %10s  %10s  %4s\n",
                "ICAO", "Callsign", "Alt(ft)", "Spd", "Angle", "VR(fpm)",
                "Lat", "Lon", "Msgs");
    std::printf("------------------------------------------------------------------------------\n");
    for (const auto& [icao, ac] : table) {
        std::printf("%-6s  %-8s  ", icao_str(icao).c_str(),
                    ac.callsign ? ac.callsign->c_str() : "-");

        if (ac.altitude_ft) std::printf("%8d  ", *ac.altitude_ft);
        else                std::printf("%8s  ", "-");

        if (ac.velocity) {
            std::printf("%6.0f  %6.1f  ", ac.velocity->speed_kt, ac.velocity->angle_deg);
            if (ac.velocity->vrate_fpm) std::printf("%7d  ", *ac.velocity->vrate_fpm);
            else                        std::printf("%7s  ", "-");
        } else {
            std::printf("%6s  %6s  %7s  ", "-", "-", "-");
        }

        if (ac.position) std::printf("%10.5f  %10.5f  ", ac.position->lat_deg, ac.position->lon_deg);
        else             std::printf("%10s  %10s  ", "-", "-");

        std::printf("%4d\n", ac.messages);
    }
}

int main(int argc, char** argv) {
    std::ifstream file;
    if (argc > 1) {
        file.open(argv[1]);
        if (!file) { std::cerr << "Cannot open " << argv[1] << "\n"; return 1; }
    }
    std::istream& in = (argc > 1) ? static_cast<std::istream&>(file) : std::cin;

    std::map<uint32_t, Aircraft> table;   // sorted by ICAO for printing
    PositionPairDecoder positions;
    Stats stats;
    double t = -1.0;
    int line_no = 0;

    std::string line;
    while (std::getline(in, line)) {
        ++line_no;
        std::string s = clean_line(line);
        if (s.empty()) continue;
        stats.lines++;

        // Either "hex" or "time hex"
        std::istringstream iss(s);
        std::string first, second;
        iss >> first >> second;
        std::string hex;
        if (second.empty()) {
            hex = first;
            t += 1.0;
        } else {
            try { t = std::stod(first); }
            catch (...) {
                std::printf("line %d: bad time '%s', skipped\n", line_no, first.c_str());
                stats.bad_hex++;
                continue;
            }
            hex = second;
        }

        auto m = parse_hex(strip_raw_markers(hex));
        if (!m) {
            std::printf("line %d: not a 112-bit hex message, skipped\n", line_no);
            stats.bad_hex++;
            continue;
        }

        int df = get_df(*m);
        if (df != 17 && df != 18) {
            std::printf("line %d: DF%d is not ADS-B, skipped\n", line_no, df);
            stats.not_adsb++;
            continue;
        }

        if (!crc_ok(*m)) {
            std::printf("line %d: CRC check failed, skipped\n", line_no);
            stats.bad_crc++;
            continue;
        }

        stats.accepted++;
        process(*m, t, table, positions);
    }

    print_table(table);
    std::printf("\n%d lines: %d decoded, %d bad hex, %d not ADS-B, %d bad CRC\n",
                stats.lines, stats.accepted, stats.bad_hex, stats.not_adsb, stats.bad_crc);
    return 0;
}
