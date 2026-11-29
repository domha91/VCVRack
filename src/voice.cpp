#include "voice.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

namespace DominicStudio {

namespace {

const double kPi = 3.14159265358979323846;

// Hann window and raised-cosine ramps from a table, so the audio thread never calls cos().
struct Tables {
    enum { N = 2048 };
    float hann[N + 2];
    Tables() {
        for (int i = 0; i < N + 2; ++i)
            hann[i] = float(0.5 - 0.5 * std::cos(2.0 * kPi * double(i) / double(N)));
    }
};
const Tables kTables;   // built when the plugin loads, long before any audio runs

inline double hannAt(double x) {            // x in [0, 1]
    const double p = x * double(Tables::N);
    const int i = int(p);
    const double f = p - double(i);
    return double(kTables.hann[i]) * (1.0 - f) + double(kTables.hann[i + 1]) * f;
}

// Smooth 0 -> 1 ramp (half of a Hann window): x in [0, 1].
inline double rampUp(double x) {
    if (x <= 0.0) return 0.0;
    if (x >= 1.0) return 1.0;
    return hannAt(0.5 * x);
}

inline float cubic(float y0, float y1, float y2, float y3, float f) {
    const float c1 = 0.5f * (y2 - y0);
    const float c2 = y0 - 2.5f * y1 + 2.f * y2 - 0.5f * y3;
    const float c3 = 0.5f * (y3 - y0) + 1.5f * (y1 - y2);
    return ((c3 * f + c2) * f + c1) * f + y1;
}

}  // namespace

void Voice::start(const VoiceSetup& s) {
    active_ = false;
    releasing_ = false;
    t_ = 0.0;
    if (!s.left || s.bufferSize == 0 || s.end > s.bufferSize || s.end < s.start + 3 || s.sampleRate < 8000.0)
        return;
    if (!(s.pitchRatio > 0.0) || !(s.stretch > 0.0))
        return;

    left_ = s.left;
    right_ = s.right ? s.right : s.left;
    start_ = s.start;
    end_ = s.end;
    sr_ = s.sampleRate;
    dir_ = s.direction >= 0 ? 1 : -1;
    count_ = double(end_ - start_);
    ratio_ = std::max(1.0 / 64.0, std::min(64.0, s.pitchRatio));
    stretch_ = std::max(1.0 / 16.0, std::min(16.0, s.stretch));
    period_ = s.periodSamples > 1.0 ? s.periodSamples : 0.0;
    outLength_ = count_ * stretch_;
    fadeIn_ = std::max(0.0, s.fadeInSamples);
    fadeOut_ = std::max(1.0, s.fadeOutSamples);

    // The attack is read directly (see the header) unless the slice is played backwards or is tiny.
    head_ = 0.0;
    cross_ = 0.0;
    if (s.preserveAttack && dir_ > 0 && count_ > 0.05 * sr_) {
        head_ = std::min(0.012 * sr_, outLength_ * 0.25);
        if (head_ * ratio_ > 0.5 * count_)
            head_ = 0.5 * count_ / ratio_;
        if (head_ < 16.0)
            head_ = 0.0;
        cross_ = std::min(0.004 * sr_, 0.5 * head_);
    }
    const double tailOut = outLength_ - head_;
    tailSlope_ = tailOut > 1.0 ? (count_ - head_ * ratio_) / tailOut : ratio_;
    if (!(tailSlope_ > 0.0))
        tailSlope_ = ratio_;

    // Grain hop (a grain lasts two hops).  With a known period the hop is a whole number of OUTPUT periods
    // of about 15 ms, so the grains sit on the output's own period lattice.
    if (period_ > 1.0) {
        const double outPeriod = period_ / ratio_;
        const double k = std::max(1.0, std::floor(0.015 * sr_ / outPeriod + 0.5));
        hop_ = k * outPeriod;
    }
    else {
        hop_ = 0.0125 * sr_;
    }
    hop_ = std::max(0.003 * sr_, std::min(0.12 * sr_, hop_));

    active_ = true;
}

void Voice::release(double samples) {
    if (!active_)
        return;
    samples = std::max(1.0, samples);
    if (!releasing_ || samples < releaseLeft_) {
        releasing_ = true;
        releaseTotal_ = samples;
        releaseLeft_ = samples;
    }
}

double Voice::anchorAt(double t) const {
    if (t <= head_)
        return ratio_ * t;
    return ratio_ * head_ + tailSlope_ * (t - head_);
}

double Voice::sourceFraction() const {
    if (count_ <= 0.0)
        return 0.0;
    return std::max(0.0, std::min(1.0, anchorAt(t_) / count_));
}

void Voice::readVirtual(double v, float* l, float* r) const {
    const long n = long(count_);
    const long i = long(std::floor(v));
    const float f = float(v - double(i));
    long k[4] = {i - 1, i, i + 1, i + 2};
    for (int j = 0; j < 4; ++j)
        k[j] = std::max(0L, std::min(n - 1, k[j]));
    const size_t base = dir_ > 0 ? start_ : end_ - 1;
    size_t idx[4];
    for (int j = 0; j < 4; ++j)
        idx[j] = dir_ > 0 ? base + size_t(k[j]) : base - size_t(k[j]);
    *l = cubic(left_[idx[0]], left_[idx[1]], left_[idx[2]], left_[idx[3]], f);
    *r = (right_ == left_) ? *l : cubic(right_[idx[0]], right_[idx[1]], right_[idx[2]], right_[idx[3]], f);
}

bool Voice::grains(double t, float* l, float* r) const {
    const double hop = hop_;
    const long g1 = long(std::floor(t / hop));
    double sumL = 0.0, sumR = 0.0, wsum = 0.0;
    const double last = count_ - 1.0;
    for (long g = g1 - 1; g <= g1; ++g) {
        if (g < 0)
            continue;
        const double local = t - double(g) * hop;            // 0 .. 2 hops
        if (local < 0.0 || local >= 2.0 * hop)
            continue;
        const double w = hannAt(local / (2.0 * hop));
        const double centre = double(g) * hop + hop;         // the grain's middle, in output time
        double v;
        if (period_ > 1.0) {
            // Read along the line v = ratio * t, displaced by a WHOLE number of periods so that the grain
            // is centred on the part of the slice that time asks for.  A periodic sound is the same sound
            // after any number of whole periods, so neighbouring grains stay in phase.
            const double drift = anchorAt(centre) - ratio_ * centre;
            const double m = std::floor(drift / period_ + 0.5);
            v = ratio_ * t + period_ * m;
            // Near the ends of the slice stay inside it by whole periods too (the last / first cycles repeat).
            if (v > last)
                v -= period_ * std::ceil((v - last) / period_);
            if (v < 0.0)
                v += period_ * std::ceil(-v / period_);
        }
        else {
            v = anchorAt(centre) + (local - hop) * ratio_;
        }
        if (v < 0.0 || v > last)
            continue;
        float gl, gr;
        readVirtual(v, &gl, &gr);
        sumL += w * double(gl);
        sumR += w * double(gr);
        wsum += w;
    }
    if (wsum < 1e-6)
        return false;
    *l = float(sumL / wsum);
    *r = float(sumR / wsum);
    return true;
}

bool Voice::process(float* outL, float* outR) {
    if (!active_) {
        *outL = *outR = 0.f;
        return false;
    }
    if (t_ >= outLength_) {
        active_ = false;
        *outL = *outR = 0.f;
        return false;
    }

    // Attack weight: 1 while the attack is read directly, falling to 0 over `cross_` samples at its end.
    double headWeight = 0.0;
    if (head_ > 0.0 && t_ < head_) {
        headWeight = 1.0;
        if (cross_ > 0.0 && t_ > head_ - cross_)
            headWeight = 1.0 - rampUp((t_ - (head_ - cross_)) / cross_);
    }

    float l = 0.f, r = 0.f;
    if (headWeight > 0.0) {
        float hl, hr;
        readVirtual(ratio_ * t_, &hl, &hr);
        l += float(headWeight) * hl;
        r += float(headWeight) * hr;
    }
    if (headWeight < 1.0) {
        float gl, gr;
        if (grains(t_, &gl, &gr)) {
            l += float(1.0 - headWeight) * gl;
            r += float(1.0 - headWeight) * gr;
        }
    }

    // Declick ramps at both ends of the sound, and the release ramp when the voice is being ended early.
    double gain = 1.0;
    if (fadeIn_ > 0.0)
        gain *= rampUp(t_ / fadeIn_);
    gain *= rampUp((outLength_ - t_) / fadeOut_);
    if (releasing_) {
        gain *= rampUp(releaseLeft_ / releaseTotal_);
        releaseLeft_ -= 1.0;
        if (releaseLeft_ <= 0.0)
            active_ = false;
    }
    *outL = l * float(gain);
    *outR = r * float(gain);
    t_ += 1.0;
    return true;
}

void renderSlice(const VoiceSetup& setup, std::vector<float>* left, std::vector<float>* right) {
    Voice v;
    v.start(setup);
    left->clear();
    right->clear();
    if (!v.active())
        return;
    const size_t cap = size_t(v.outputLength()) + 8;
    float l, r;
    while (left->size() < cap && v.process(&l, &r)) {
        left->push_back(l);
        right->push_back(r);
    }
}

}  // namespace DominicStudio
