#pragma once
// Small helpers shared by the module and the display.  Standard library only.
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <string>

namespace BSUtil {

inline std::string baseName(const std::string& path) {
    const size_t p = path.find_last_of("/\\");
    return p == std::string::npos ? path : path.substr(p + 1);
}

inline std::string extensionLower(const std::string& path) {
    const size_t p = path.find_last_of('.');
    if (p == std::string::npos)
        return "";
    std::string e = path.substr(p + 1);
    std::transform(e.begin(), e.end(), e.begin(), [](unsigned char c) { return char(std::tolower(c)); });
    return e;
}

inline double centsToRatio(double cents) {
    return std::pow(2.0, cents / 1200.0);
}

inline double wrapCents(double cents, double period) {
    double r = std::fmod(cents, period);
    if (r < 0.0)
        r += period;
    return r;
}

inline int wrapIndex(int value, int count) {
    if (count <= 0)
        return 0;
    const int r = value % count;
    return r < 0 ? r + count : r;
}

inline float clampAudio(float x) {
    return std::max(-1.f, std::min(1.f, x));
}

// A safety net for the output, in volts.  Up to +/-10 V (full scale in Rack) the signal passes untouched; beyond that it
// is bent smoothly towards +/-14 V instead of running away.  Several loud voices played at once can add up to far more
// than a sample's own peak (sixteen of them to over 100 V) and that would overload whatever follows; a single voice -
// which peaks at 8.9 V after the -1 dBFS import normalisation - never reaches it, so for one sound this does nothing.
// The curve is continuous in value and slope at 10 V (10 + 4 tanh((x - 10) / 4) has slope 1 there).
inline float softLimitVolts(float x) {
    const float a = std::fabs(x);
    if (!(a > 10.f))
        return x;                       // (also lets NaN through, rather than hiding it)
    const float y = 10.f + 4.f * std::tanh((a - 10.f) * 0.25f);
    return x < 0.f ? -y : y;
}

inline bool isTuningFile(const std::string& path) {
    const std::string e = extensionLower(path);
    return e == "scl" || e == "tun";
}

}  // namespace BSUtil
