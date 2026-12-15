#pragma once
#include <TDeckGpsData.h>

// Read-only NAV polls (u-blox M10 SPG, UBX-NAV-PVT and UBX-NAV-SAT).
// Keep the binary frames out of TinyGPS++, which owns the normal NMEA stream.
class TDeckUbx
{
    uint8_t payload[8 + 12 * TDeckGpsData::capacity]{};
    unsigned index = 0, length = 0;
    uint8_t a = 0, b = 0, id = 0;
    uint32_t lastByte = 0;
    bool valid = false;
    bool seenSat = false, seenPvt = false;
    uint32_t satTow = 0, pvtTow = 0, lastPvt = 0;

    static uint16_t u16(const uint8_t *p) { return p[0] | (p[1] << 8); }
    static uint32_t u32(const uint8_t *p) { return u16(p) | (uint32_t(u16(p + 2)) << 16); }

    void decode(uint32_t now)
    {
        const auto *p = payload;
        const uint32_t tow = u32(p);
        if (id == 0x35 && length >= 8 && p[4] == 1 && length == 8u + 12u * p[5]) {
            if (seenSat && tow == satTow)
                return;
            seenSat = true;
            satTow = tow;
            data.haveSky = true;
            data.skyMs = now;
            data.count = 0;
            for (unsigned i = 0; i < p[5]; ++i) {
                const auto *s = p + 8 + 12 * i;
                if (data.count == TDeckGpsData::capacity)
                    break;
                int8_t el = int8_t(s[3]);
                int16_t az = int16_t(u16(s + 4));
                if (el < -90 || el > 90)
                    el = -91;
                if (az < 0 || az >= 360)
                    az = -1;
                data.sats[data.count++] = {s[0], s[1], s[2], el, az, bool(s[8] & 8)};
            }
        } else if (id == 0x07 && length == 92) {
            if (seenPvt && tow == pvtTow)
                return;
            seenPvt = true;
            pvtTow = tow;
            lastPvt = now;
            data.solutionMs = now;
            data.haveUsed = true;
            data.used = p[23];
            data.utc = (p[11] & 2) && p[8] < 24 && p[9] < 60 && p[10] < 60
                           ? uint32_t(p[8] * 3600 + p[9] * 60 + p[10]) : UINT32_MAX;
            const int32_t lon = int32_t(u32(p + 24)), lat = int32_t(u32(p + 28));
            const bool ok = (p[21] & 1) && !(p[78] & 1) && (p[20] == 2 || p[20] == 3) &&
                            lon >= -1800000000 && lon <= 1800000000 && lat >= -900000000 && lat <= 900000000;
            data.fix = ok ? p[20] : 0;
            if (ok) {
                data.haveFix = true;
                data.fixMs = now;
                data.lat = lat;
                data.lon = lon;
                data.altitude = int32_t(u32(p + 36)) / 1000;
                data.accuracyMm = u32(p + 40);
                int32_t speed = int32_t(u32(p + 60));
                data.speedMmS = speed > 0 ? speed : 0;
            }
        } else {
            return;
        }
        data.dataMs = now;
        data.haveData = true;
    }

  public:
    TDeckGpsData data;
    bool recentSolution(uint32_t now) const { return seenPvt && now - lastPvt <= 4000; }
    // UBX checksums cover class, id and BOTH bytes of the zero payload length.
    static constexpr uint8_t polls[] = {
        0xb5, 0x62, 0x01, 0x07, 0, 0, 0x08, 0x19, // NAV-PVT
        0xb5, 0x62, 0x01, 0x35, 0, 0, 0x36, 0xa3, // NAV-SAT
    };

    // True if consumed. A partial reply times out so NMEA parsing always resumes.
    bool feed(uint8_t c, uint32_t now)
    {
        if (index && now - lastByte > 750)
            index = 0;
        if (index == 0 && c != 0xb5)
            return false;
        lastByte = now;
        if (index == 0) {
            index = 1;
            return true;
        }
        if (index == 1) {
            index = c == 0x62 ? 2 : c == 0xb5 ? 1 : 0;
            a = b = 0;
            return index != 0;
        }
        if (index == 2)
            valid = c == 1;
        else if (index == 3)
            id = c;
        else if (index == 4)
            length = c;
        else if (index == 5) {
            length |= unsigned(c) << 8;
            if (length > sizeof(payload)) {
                index = 0;
                return true;
            }
        } else if (index < 6 + length) {
            payload[index - 6] = c;
        } else if (index == 6 + length) {
            valid = valid && c == a;
            ++index;
            return true;
        } else {
            if (valid && c == b)
                decode(now);
            index = 0;
            return true;
        }
        a += c;
        b += a;
        ++index;
        return true;
    }
};
