#include "beatSlicer.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cctype>
#include <fstream>
#include <functional>
#include <limits>
#include <sstream>

#include <osdialog.h>

namespace {

static uint16_t readU16(const unsigned char* p) {
    return uint16_t(p[0]) | (uint16_t(p[1]) << 8);
}

static uint32_t readU32(const unsigned char* p) {
    return uint32_t(p[0]) | (uint32_t(p[1]) << 8) | (uint32_t(p[2]) << 16) | (uint32_t(p[3]) << 24);
}

static float clampAudio(float x) {
    return std::max(-1.f, std::min(1.f, x));
}

static std::string baseName(const std::string& path) {
    size_t p = path.find_last_of("/\\");
    return p == std::string::npos ? path : path.substr(p + 1);
}

static std::string extensionLower(const std::string& path) {
    size_t p = path.find_last_of('.');
    if (p == std::string::npos)
        return "";
    std::string e = path.substr(p + 1);
    std::transform(e.begin(), e.end(), e.begin(), [](unsigned char c) { return char(std::tolower(c)); });
    return e;
}

static double centsToRatio(double cents) {
    return std::pow(2.0, cents / 1200.0);
}

static double wrapCents(double cents, double period) {
    double r = std::fmod(cents, period);
    if (r < 0.0)
        r += period;
    return r;
}

static int wrapIndex(int value, int count) {
    if (count <= 0)
        return 0;
    int r = value % count;
    return r < 0 ? r + count : r;
}

static NVGcolor degreeColour(int degree) {
    // Stable pseudo-random palette. The same scale degree always receives the same colour.
    uint32_t x = uint32_t(degree * 2654435761u + 2246822519u);
    x ^= x >> 13;
    x *= 1274126177u;
    float r = 0.30f + 0.55f * float((x >> 0) & 0xff) / 255.f;
    float g = 0.30f + 0.55f * float((x >> 8) & 0xff) / 255.f;
    float b = 0.30f + 0.55f * float((x >> 16) & 0xff) / 255.f;
    return nvgRGBAf(r, g, b, 1.f);
}

static float lerpSample(const std::vector<float>& b, double p) {
    if (b.empty() || p < 0.0 || p >= double(b.size() - 1))
        return 0.f;
    size_t i = size_t(p);
    float f = float(p - double(i));
    return b[i] + (b[i + 1] - b[i]) * f;
}

// How long after a trigger/gate edge the slice CV is read (see BeatSlicer::process).
// Rack delivers cable values one sample after they are produced, so a clock that
// feeds both a sequencer and this module reaches us one sample BEFORE the
// sequencer's new CV does.  Waiting a fraction of a millisecond lets every
// upstream module settle.  Raise this if you patch the CV through slew limiters
// or sample-and-holds; lower it for the tightest possible response.
static const double kSliceCvSettleSeconds = 0.0003;

// The most a slice can be retuned away from its recorded pitch, as a frequency
// ratio (1/32 = five octaves down, 32 = five octaves up).  The pitch display shows
// about seven octaves, so a bar dragged anywhere on screen keeps changing the sound.
static const float kMinPitchRatio = 1.f / 32.f;
static const float kMaxPitchRatio = 32.f;

// Returns the sample index where the first real transient (the first hit/note)
// begins.  Everything before it is lead-in silence or noise and must not become
// a slice.  Returns 0 when the buffer is silent or already starts on a transient.
//
// This function only uses the standard library on purpose: it can be compiled and
// unit-tested outside Rack.
static size_t findFirstTransient(const std::vector<float>& b, double sampleRate) {
    const size_t n = b.size();
    if (n < 64 || sampleRate <= 0.0)
        return 0;

    // 1. Short-time RMS energy (2 ms frames, 50 % overlap).
    const size_t frame = std::max<size_t>(16, size_t(sampleRate * 0.002));
    const size_t hop = std::max<size_t>(8, frame / 2);
    std::vector<float> rms;
    float peak = 0.f;
    for (size_t p = 0; p + frame <= n; p += hop) {
        double sum = 0.0;
        for (size_t i = p; i < p + frame; ++i)
            sum += double(b[i]) * double(b[i]);
        float e = float(std::sqrt(sum / double(frame)));
        rms.push_back(e);
        peak = std::max(peak, e);
    }
    if (rms.empty() || peak < 1e-4f)
        return 0; // digital silence: nothing to find

    // 2. The first frame that rises above ~ -24 dB relative to the loudest frame
    //    (and above a small absolute floor so a noisy lead-in is ignored).
    const float threshold = std::max(peak * 0.06f, 0.003f);
    size_t k = 0;
    while (k < rms.size() && rms[k] < threshold)
        ++k;
    if (k >= rms.size())
        return 0;
    if (k == 0)
        return 0; // the loop starts on its first transient already

    // 3. Refine to sample accuracy: the first sample inside (or just before) that
    //    frame that reaches 10 % of the local peak.
    const size_t p = k * hop;
    const size_t scanStart = p > hop ? p - hop : 0;
    const size_t scanEnd = std::min(n, p + frame);
    float localPeak = 0.f;
    for (size_t i = p; i < std::min(n, p + frame * 4); ++i)
        localPeak = std::max(localPeak, std::fabs(b[i]));
    const float sampleThreshold = std::max(0.0015f, localPeak * 0.10f);
    size_t onset = p;
    for (size_t i = scanStart; i < scanEnd; ++i) {
        if (std::fabs(b[i]) >= sampleThreshold) {
            onset = i;
            break;
        }
    }

    // 4. Start a hair early (1 ms) so the very front of the attack is not clipped.
    const size_t preRoll = size_t(sampleRate * 0.001);
    return onset > preRoll ? onset - preRoll : 0;
}

// Brings an existing slice map (for example one stored in an older patch, where
// slice 0 started at sample 0 and held the lead-in silence) in line with the rule
// "the first slice starts at the first transient".  Slices that lie entirely in
// the lead-in are dropped (together with their entry in `degrees`) and the first
// remaining slice is moved to `firstTransient`.
static void trimLeadIn(std::vector<size_t>& points, std::vector<int>* degrees,
                       size_t firstTransient, size_t toleranceSamples) {
    if (points.empty())
        return;
    size_t drop = 0;
    while (drop + 1 < points.size() && points[drop + 1] <= firstTransient + toleranceSamples)
        ++drop;
    if (drop > 0) {
        points.erase(points.begin(), points.begin() + long(drop));
        if (degrees && degrees->size() >= drop)
            degrees->erase(degrees->begin(), degrees->begin() + long(drop));
    }
    if (points[0] < firstTransient + toleranceSamples)
        points[0] = firstTransient;
}

// ---- Slice detection -----------------------------------------------------------
// One onset (a hit or a note starting) found by the energy detector.
struct OnsetCandidate {
    size_t sample;     // where a slice for this onset would start
    float strength;    // how far the energy peak stands above the average of its surroundings (RMS units)
    float rise;        // how far it stands above what came just BEFORE it (RMS units)
    float level;       // the energy at the peak (RMS units)
};

// The energy-based onset detector behind both slicing algorithms.  It returns every
// onset it can see, in time order, loud or quiet, however close together: the
// algorithms decide which of them become slices.
//
// Like findFirstTransient it only uses the standard library, so it can be compiled
// and unit-tested outside Rack.
static std::vector<OnsetCandidate> findOnsetCandidates(const std::vector<float>& b, double sampleRate) {
    std::vector<OnsetCandidate> candidates;
    const size_t n = b.size();
    const size_t frame = std::max<size_t>(64, size_t(sampleRate * 0.008));
    const size_t hop = std::max<size_t>(32, frame / 2);

    std::vector<float> energy;
    for (size_t p = 0; p + frame <= n; p += hop) {
        double sum = 0.0;
        for (size_t i = p; i < p + frame; ++i)
            sum += double(b[i]) * double(b[i]);
        energy.push_back(float(std::sqrt(sum / double(frame))));
    }

    if (energy.size() >= 5) {
        for (size_t k = 2; k + 2 < energy.size(); ++k) {
            size_t lo = k > 8 ? k - 8 : 0;
            size_t hi = std::min(energy.size() - 1, k + 8);
            double mean = 0.0;
            int count = 0;
            for (size_t j = lo; j <= hi; ++j) {
                if (j == k)
                    continue;
                mean += energy[j];
                ++count;
            }
            mean /= double(std::max(1, count));
            float novelty = std::max(0.f, energy[k] - float(mean));
            bool localMaximum = energy[k] >= energy[k - 1] && energy[k] >= energy[k + 1];
            if (localMaximum && novelty > std::max(.009f, float(mean) * .50f)) {
                // Search a few frames backwards for the actual energy rise so the
                // slice is placed closer to the transient rather than at the centre
                // of the analysis frame.
                size_t onsetFrame = k;
                size_t searchStart = k > 4 ? k - 4 : 1;
                for (size_t j = k; j > searchStart; --j) {
                    if (energy[j] > energy[j - 1] * 1.03f)
                        onsetFrame = j - 1;
                    else
                        break;
                }
                OnsetCandidate c;
                c.sample = std::min(n - 1, onsetFrame * hop);
                c.strength = novelty;
                c.level = energy[k];
                // "strength" compares the peak with the frames on BOTH sides of it, so the
                // last loud frames before a sound stops look just like a hit.  The rise
                // compares it only with the ~32 ms before the onset: a real hit is much
                // louder than that, the end of a sound is not.
                double before = 0.0;
                size_t counted = 0;
                for (size_t j = onsetFrame > 8 ? onsetFrame - 8 : 0; j < onsetFrame; ++j) {
                    before += energy[j];
                    ++counted;
                }
                before = counted ? before / double(counted) : 0.0;
                c.rise = std::max(0.f, energy[k] - float(before));
                candidates.push_back(c);
            }
        }
    }
    return candidates;
}

// Algorithm "All transients": a slice at every onset the energy detector finds, as
// long as it is at least 20 ms after the previous slice.  The threshold is
// deliberately low (it favours recall) because slices can be removed by hand, and
// the many short slices it makes are what the ping-pong mode plays to good effect.
// This is the original detector, unchanged.
static std::vector<size_t> findTransientSlices(const std::vector<float>& b, double sampleRate, size_t loopStart) {
    const size_t minDistance = std::max<size_t>(1, size_t(sampleRate * 0.020));
    std::vector<size_t> points(1, loopStart);
    size_t last = loopStart;
    const std::vector<OnsetCandidate> candidates = findOnsetCandidates(b, sampleRate);
    for (size_t i = 0; i < candidates.size(); ++i) {
        if (candidates[i].sample >= last + minDistance) {
            points.push_back(candidates[i].sample);
            last = candidates[i].sample;
        }
    }
    return points;
}

// If a very sparse signal produces no useful boundaries, divide it into a small
// number of musically useful regions rather than leaving the module unusable.
static void subdivideSparseLoop(std::vector<size_t>& points, size_t loopStart, size_t total, double sampleRate) {
    const size_t remaining = total - loopStart;
    if (points.size() == 1 && remaining > size_t(sampleRate * .15)) {
        size_t pieces = std::min<size_t>(16, std::max<size_t>(2, remaining / std::max<size_t>(1, size_t(sampleRate * .25))));
        for (size_t i = 1; i < pieces; ++i)
            points.push_back(loopStart + remaining * i / pieces);
    }
}


// ---- Pitch estimation core ---------------------------------------------------
// A normalised-autocorrelation pitch estimate.  It serves both the per-slice detector
// (BeatSlicer::detectPitch, full sample rate, a long window) and the frame-by-frame
// tracker the "pitch changes" slicer uses (decimated audio, short windows), so both
// are judged by the same rules.
//
// `x` holds `n` samples with the DC offset already removed.  score(lag) compares the
// signal with itself shifted by `lag` samples, normalised so that a signal that
// repeats exactly scores 1 at its period - and at every multiple of its period.  Two
// rules keep the answer off the wrong peak:
//
//  * Only true local maxima count.  Smooth low-frequency sounds (a kick, a rumble)
//    correlate strongly at the very shortest lags without having a period there, so
//    "the best-scoring lag" is the edge of the search range, not a pitch.  The old
//    detector reported such slices as exactly 1200 Hz.
//
//  * The FIRST peak that is nearly as good as the best one wins, not the best one.  A
//    steady tone scores as well at 2, 3, 4... periods as at one, and which of those
//    comes out "best" is decided by rounding noise.  The old detector reported a clean
//    440 Hz tone as 40 Hz (eleven periods) for this reason.
struct PitchScratch {
    std::vector<double> energy;   // running sum of squares, so a window's energy costs O(1)
    std::vector<float> score;     // score[lag]
};

static const float kFirstPeakFraction = 0.9f;

// Returns the pitch in Hz, or 0 when no peak scores at least `threshold`.  The score of
// the best peak is written to `bestScoreOut` (0 when there is none).
//
// `halfFraction` (0 = off) adds one more test for the frame-by-frame tracker: the
// pairs of samples that make up the score are split into an early and a late half,
// and each half must score at least `halfFraction` of the whole.  A window that
// straddles a change of note matches well on one side of the change and badly on the
// other, so it is rejected instead of reporting a pitch somewhere between the two
// notes (for a pure tone the best lag slides smoothly from one pitch to the other,
// which would make an abrupt change look like a glide).
static float estimatePitchNccf(const float* x, size_t n, double sampleRate, double minHz, double maxHz,
                               float threshold, PitchScratch& scratch, float* bestScoreOut = nullptr,
                               float halfFraction = 0.f) {
    if (bestScoreOut)
        *bestScoreOut = 0.f;
    if (n < 16 || sampleRate <= 0.0 || minHz <= 0.0 || maxHz <= minHz)
        return 0.f;

    // Search lags from the period of maxHz up to that of minHz (or half the window,
    // whichever is shorter - a period needs a second one to be compared with).
    const size_t minLag = std::max<size_t>(2, size_t(sampleRate / maxHz));
    const size_t maxLag = std::min<size_t>(n / 2, size_t(sampleRate / minHz));
    if (maxLag < minLag + 2)
        return 0.f;

    std::vector<double>& energy = scratch.energy;
    energy.resize(n + 1);
    energy[0] = 0.0;
    for (size_t i = 0; i < n; ++i)
        energy[i + 1] = energy[i] + double(x[i]) * double(x[i]);

    // One lag either side of the range is scored as well, so the first and last lags
    // can be tested for being a peak and refined like any other.
    std::vector<float>& score = scratch.score;
    score.assign(maxLag + 2, -1.f);
    for (size_t lag = minLag - 1; lag <= maxLag + 1; ++lag) {
        const size_t m = n - lag;
        double dot = 0.0;
        for (size_t i = 0; i < m; ++i)
            dot += double(x[i]) * double(x[i + lag]);
        const double a = energy[m];               // energy of x[0 .. m)
        const double b = energy[n] - energy[lag]; // energy of x[lag .. n)
        if (a > 1e-12 && b > 1e-12)
            score[lag] = float(dot / std::sqrt(a * b));
    }

    auto isPeak = [&](size_t lag) { return score[lag] > score[lag - 1] && score[lag] >= score[lag + 1]; };

    float best = -1.f;
    for (size_t lag = minLag; lag <= maxLag; ++lag)
        if (isPeak(lag) && score[lag] > best)
            best = score[lag];
    if (bestScoreOut)
        *bestScoreOut = std::max(best, 0.f);
    if (best < threshold)
        return 0.f;

    size_t chosen = 0;
    for (size_t lag = minLag; lag <= maxLag; ++lag) {
        if (isPeak(lag) && score[lag] >= kFirstPeakFraction * best) {
            chosen = lag;
            break;
        }
    }
    if (chosen == 0)
        return 0.f;

    if (halfFraction > 0.f) {
        const size_t m = n - chosen;
        const size_t mid = m / 2;
        double dotEarly = 0.0, dotLate = 0.0;
        for (size_t i = 0; i < mid; ++i)
            dotEarly += double(x[i]) * double(x[i + chosen]);
        for (size_t i = mid; i < m; ++i)
            dotLate += double(x[i]) * double(x[i + chosen]);
        const double aEarly = energy[mid], bEarly = energy[chosen + mid] - energy[chosen];
        const double aLate = energy[m] - energy[mid], bLate = energy[n] - energy[chosen + mid];
        const double early = (aEarly > 1e-12 && bEarly > 1e-12) ? dotEarly / std::sqrt(aEarly * bEarly) : -1.0;
        const double late = (aLate > 1e-12 && bLate > 1e-12) ? dotLate / std::sqrt(aLate * bLate) : -1.0;
        if (std::min(early, late) < double(halfFraction) * double(score[chosen]))
            return 0.f;
    }

    // Parabolic refinement: fit a parabola through the peak and its two neighbours.
    double refined = double(chosen);
    const double ym = score[chosen - 1];
    const double y0 = score[chosen];
    const double yp = score[chosen + 1];
    const double denom = ym - 2.0 * y0 + yp;
    if (std::fabs(denom) > 1e-9)
        refined += std::max(-1.0, std::min(1.0, 0.5 * (ym - yp) / denom));
    if (refined <= 0.0)
        return 0.f;
    return float(sampleRate / refined);
}

// ---- Algorithm "Pitch changes + strong hits" ------------------------------------
//
// The "All transients" algorithm cuts at every little hit - hats, ghost notes, the
// grit at the start of a note - and ignores a legato note change, which has no hit.
// This one cuts where the MUSIC changes:
//
//   * at every strong hit: the onsets that are loud compared with the loudest ones
//     in this loop (kicks, snares, plucked notes), not the quiet ones (hats, ghosts);
//   * wherever the pitch jumps to a new, steady pitch - with or without a hit;
//   * never closer together than kMinSliceSeconds.
//
// None of the numbers below were tuned on real recordings: they are starting points
// that have only been tried on synthetic loops.  They live here, together, so they
// are easy to change after listening to real material.
static const double kMinSliceSeconds = 0.10;       // no slice is shorter than this
static const float kStrongHitFraction = 0.35f;     // a hit must reach this fraction of the loop's strong hits
static const float kHitMinRiseRatio = 0.4f;        // ...and be at least this much (of its own level) above what came before
static const double kPitchChangeCents = 80.0;      // the smallest pitch jump that starts a new slice
static const double kPitchTrackRate = 12000.0;     // pitch is tracked on audio decimated to about this rate
static const double kPitchFrameSeconds = 0.050;    // each pitch estimate looks at this much audio...
static const double kPitchHopSeconds = 0.010;      // ...and they are made this often
static const double kPitchTrackMinHz = 50.0;
static const double kPitchTrackMaxHz = 1000.0;
static const float kPitchVoicedScore = 0.65f;      // autocorrelation peak needed to call a frame "pitched"
static const float kPitchGate = 0.03f;             // frames quieter than this fraction of the loudest are not tracked
static const float kPitchWindowConsistency = 0.8f; // each half of a window must score this fraction of the whole
static const double kPitchSteadyRange = 50.0;     // estimates within this many cents of each other are "the same pitch"
static const size_t kPitchSteadyFrames = 4;        // a new pitch must hold for this many estimates (40 ms apart-ish)
static const size_t kPitchHomeFrames = 8;          // the current note's pitch is the median of its last few estimates
static const size_t kPitchMaxDepartFrames = 15;    // give up waiting for a new pitch to settle after this many
static const double kPitchMaxGapSeconds = 0.25;    // a change across more unpitched time than this is two separate sounds, not a change

// An onset that is a real hit: after the start of the loop, and a genuine rise in level
// over what came just before it (not merely the last loud frames before a sound ends).
static bool isRealHit(const OnsetCandidate& c, size_t loopStart) {
    return c.sample > loopStart && c.rise >= kHitMinRiseRatio * c.level;
}

static double median3(double a, double b, double c) {
    return std::max(std::min(a, b), std::min(std::max(a, b), c));
}

// Low-pass filters `b` (from sample `from` on) and keeps every `factor`-th sample.
// The filter is a Hamming-windowed sinc with its cutoff at 0.4 of the NEW Nyquist
// frequency, so hi-hat hiss and other high-frequency content cannot fold down into
// the range where pitch is tracked and show up as a false pitch.  (A plain average of
// `factor` samples is not steep enough: a hat decimated that way looked like a
// 1000 Hz tone with a score above 0.9.)  `firstInput` receives the input sample
// that output sample 0 is centred on.
static std::vector<float> lowPassDecimate(const std::vector<float>& b, size_t from, size_t factor, size_t* firstInput) {
    std::vector<float> out;
    *firstInput = from;
    if (from >= b.size())
        return out;
    if (factor <= 1) {
        out.assign(b.begin() + long(from), b.end());
        return out;
    }

    const long half = long(4 * factor);
    const double cutoff = 0.2 / double(factor);             // cycles per input sample
    const double pi = 3.14159265358979323846;
    std::vector<double> h(size_t(2 * half + 1));
    double gain = 0.0;
    for (long k = -half; k <= half; ++k) {
        const double sinc = k == 0 ? 2.0 * cutoff : std::sin(2.0 * pi * cutoff * double(k)) / (pi * double(k));
        const double window = 0.54 + 0.46 * std::cos(pi * double(k) / double(half + 1));
        h[size_t(k + half)] = sinc * window;
        gain += h[size_t(k + half)];
    }
    for (size_t i = 0; i < h.size(); ++i)
        h[i] /= gain;                                       // unity gain at 0 Hz

    const size_t total = b.size() - from;
    *firstInput = from + size_t(half);
    for (size_t i = size_t(half); i + size_t(half) < total; i += factor) {
        const long centre = long(from + i);
        double sum = 0.0;
        for (long k = -half; k <= half; ++k)
            sum += h[size_t(k + half)] * double(b[size_t(centre + k)]);
        out.push_back(float(sum));
    }
    return out;
}

// One pitch estimate: where it was made and what it found.
struct PitchFrame {
    size_t centre;    // sample position of the middle of the analysed window
    float hz;         // 0 = too quiet to track, or not clearly pitched
    float score;      // how clearly periodic the window was (the autocorrelation peak)
};

// Tracks the pitch of `b`, from `loopStart` on: the audio is low-pass filtered and
// decimated (lowPassDecimate) and an estimate is made every kPitchHopSeconds from a
// kPitchFrameSeconds window, with the same autocorrelation core the per-slice detector
// uses.  Frames that are quiet (kPitchGate below the loudest) are not tracked at all.
static std::vector<PitchFrame> trackPitch(const std::vector<float>& b, double sampleRate, size_t loopStart) {
    std::vector<PitchFrame> track;
    const size_t n = b.size();
    if (sampleRate <= 0.0 || loopStart >= n)
        return track;

    const size_t factor = std::max<size_t>(1, size_t(std::floor(sampleRate / kPitchTrackRate + 0.5)));
    const double rate = sampleRate / double(factor);
    const size_t frameLen = std::max<size_t>(32, size_t(rate * kPitchFrameSeconds));
    const size_t hop = std::max<size_t>(8, size_t(rate * kPitchHopSeconds));

    size_t firstInput = 0;                  // input sample that decimated sample 0 is centred on
    const std::vector<float> x = lowPassDecimate(b, loopStart, factor, &firstInput);
    if (x.size() < frameLen + hop)
        return track;

    const size_t frames = (x.size() - frameLen) / hop + 1;
    std::vector<float> frameRms(frames, 0.f);
    float loudest = 0.f;
    for (size_t k = 0; k < frames; ++k) {
        double sum = 0.0;
        for (size_t i = 0; i < frameLen; ++i)
            sum += double(x[k * hop + i]) * double(x[k * hop + i]);
        frameRms[k] = float(std::sqrt(sum / double(frameLen)));
        loudest = std::max(loudest, frameRms[k]);
    }
    const float gate = std::max(0.002f, kPitchGate * loudest);

    PitchScratch scratch;
    std::vector<float> frame(frameLen);
    track.resize(frames);
    for (size_t k = 0; k < frames; ++k) {
        track[k].centre = firstInput + (k * hop + frameLen / 2) * factor;
        track[k].hz = 0.f;
        track[k].score = 0.f;
        if (frameRms[k] < gate)
            continue;
        double mean = 0.0;
        for (size_t i = 0; i < frameLen; ++i)
            mean += x[k * hop + i];
        mean /= double(frameLen);
        for (size_t i = 0; i < frameLen; ++i)
            frame[i] = float(x[k * hop + i] - mean);
        track[k].hz = estimatePitchNccf(frame.data(), frameLen, rate, kPitchTrackMinHz, kPitchTrackMaxHz,
                                        kPitchVoicedScore, scratch, &track[k].score, kPitchWindowConsistency);
    }
    return track;
}

// Finds the places (sample positions) where a pitch track moves to a new, steady pitch.
//
// It follows the track note by note.  The current note's pitch ("home") is the median
// of its last few estimates.  An estimate more than kPitchSteadyRange from home means
// the pitch is leaving; from there:
//
//   * if it comes back within range, it was only an excursion (vibrato, a wobble, a
//     stray estimate) and nothing happens;
//   * if instead kPitchSteadyFrames estimates in a row settle within kPitchSteadyRange
//     of each other and at least kPitchChangeCents from home, a new note has started.
//     The cut goes halfway between the last estimate near the old pitch and the first
//     of the new steady run (unless more than kPitchMaxGapSeconds lie between them),
//     which is the middle of the transition however it looks:
//     a gap of unpitched frames (complex tones lose their pitch while the analysis
//     window straddles the change) or a short ramp (a pure tone's estimate slides from
//     one pitch to the other).
//
// A slow drift never leaves the running median's range, and a vibrato narrower than
// the change threshold never settles, so neither is cut.  A long glide gives at most
// one cut, in the middle of it.
static std::vector<size_t> findPitchChanges(const std::vector<PitchFrame>& track, size_t maxGapSamples) {
    std::vector<size_t> changes;

    std::vector<double> cents;      // pitched frames only
    std::vector<size_t> centres;
    for (size_t k = 0; k < track.size(); ++k) {
        if (track[k].hz > 0.f) {
            cents.push_back(1200.0 * std::log2(double(track[k].hz) / 55.0));
            centres.push_back(track[k].centre);
        }
    }
    const size_t count = cents.size();
    if (count < kPitchSteadyFrames + 1)
        return changes;

    // A single stray estimate (typically an octave slip) is removed by a 3-point median.
    std::vector<double> smooth(cents);
    for (size_t j = 1; j + 1 < count; ++j)
        smooth[j] = median3(cents[j - 1], cents[j], cents[j + 1]);

    auto medianOf = [&](size_t from, size_t to) {           // median of smooth[from .. to)
        std::vector<double> v(smooth.begin() + long(from), smooth.begin() + long(to));
        std::sort(v.begin(), v.end());
        return v.size() % 2 ? v[v.size() / 2] : 0.5 * (v[v.size() / 2 - 1] + v[v.size() / 2]);
    };

    size_t noteStart = 0;           // first pitched frame of the current note
    bool leaving = false;           // the pitch has moved away from home and has not settled yet
    size_t leaveAt = 0;             // the first frame that moved away
    double home = 0.0;
    for (size_t j = 1; j < count; ++j) {
        if (!leaving) {
            const size_t from = std::max(noteStart, j > kPitchHomeFrames ? j - kPitchHomeFrames : 0);
            home = medianOf(from, j);
            if (std::fabs(smooth[j] - home) <= kPitchSteadyRange)
                continue;
            leaving = true;
            leaveAt = j;
        }
        else if (std::fabs(smooth[j] - home) <= kPitchSteadyRange) {
            leaving = false;                                // it came back: only an excursion
            continue;
        }

        if (j + kPitchSteadyFrames <= count) {
            double lo = smooth[j], hi = smooth[j];
            for (size_t i = j + 1; i < j + kPitchSteadyFrames; ++i) {
                lo = std::min(lo, smooth[i]);
                hi = std::max(hi, smooth[i]);
            }
            const double settled = medianOf(j, j + kPitchSteadyFrames);
            if (hi - lo <= kPitchSteadyRange && std::fabs(settled - home) >= kPitchChangeCents) {
                // A new note either way, but only an observed change if the old note was
                // still sounding shortly before it: after a long stretch with no pitch at
                // all (a rest, a hi-hat pattern) the new sound arrives with its own hit.
                if (centres[j] - centres[leaveAt - 1] <= maxGapSamples)
                    changes.push_back((centres[leaveAt - 1] + centres[j]) / 2);
                noteStart = j;
                leaving = false;
                continue;
            }
        }
        if (j - leaveAt >= kPitchMaxDepartFrames)
            leaving = false;                                // never settled (a drift or a big step below the threshold): carry on from here
    }
    return changes;
}

// Algorithm "Pitch changes + strong hits": see the description above.
static std::vector<size_t> findPitchAndHitSlices(const std::vector<float>& b, double sampleRate, size_t loopStart) {
    const size_t n = b.size();
    const size_t minLength = std::max<size_t>(1, size_t(sampleRate * kMinSliceSeconds));

    struct Boundary {
        size_t sample;
        bool isHit;     // a hit is placed more exactly than a pitch change, so it wins a clash
    };
    std::vector<Boundary> found;

    // Strong hits: a real rise in level that is big compared with the biggest hits in
    // this loop.  The reference is the 90th percentile of the rises rather than the
    // maximum, so one huge crash does not make every other hit look weak.
    {
        const std::vector<OnsetCandidate> onsets = findOnsetCandidates(b, sampleRate);
        std::vector<float> rises;
        for (size_t i = 0; i < onsets.size(); ++i)
            if (isRealHit(onsets[i], loopStart))
                rises.push_back(onsets[i].rise);
        if (!rises.empty()) {
            std::sort(rises.begin(), rises.end());
            const float reference = rises[size_t(0.9 * double(rises.size() - 1))];
            const float threshold = kStrongHitFraction * reference;
            for (size_t i = 0; i < onsets.size(); ++i) {
                if (isRealHit(onsets[i], loopStart) && onsets[i].rise >= threshold) {
                    Boundary c;
                    c.sample = onsets[i].sample;
                    c.isHit = true;
                    found.push_back(c);
                }
            }
        }
    }

    // Pitch changes.
    const std::vector<size_t> changes = findPitchChanges(trackPitch(b, sampleRate, loopStart),
                                                         size_t(sampleRate * kPitchMaxGapSeconds));
    for (size_t i = 0; i < changes.size(); ++i) {
        Boundary c;
        c.sample = changes[i];
        c.isHit = false;
        found.push_back(c);
    }

    std::sort(found.begin(), found.end(), [](const Boundary& a, const Boundary& c) {
        return a.sample != c.sample ? a.sample < c.sample : (a.isHit && !c.isHit);
    });

    // Merge in time order, keeping every slice at least kMinSliceSeconds long.  When a
    // hit lands inside the minimum length after a pitch change, the pitch change gives
    // way to it (the note's attack is the better place to cut).  Slice 0 is the first
    // transient and always stays.
    std::vector<Boundary> kept;
    Boundary first;
    first.sample = loopStart;
    first.isHit = true;
    kept.push_back(first);
    for (size_t i = 0; i < found.size(); ++i) {
        const Boundary& c = found[i];
        if (c.sample + minLength > n)
            continue;                                       // would leave a sliver at the very end
        Boundary& last = kept.back();
        if (c.sample >= last.sample + minLength)
            kept.push_back(c);
        else if (c.isHit && !last.isHit && kept.size() > 1)
            last = c;
    }

    std::vector<size_t> points;
    for (size_t i = 0; i < kept.size(); ++i)
        points.push_back(kept[i].sample);
    return points;
}

// Shortens `text` with "..." so that it fits in `maxWidth` pixels at the font
// and size currently selected on `vg`.
static std::string fitText(NVGcontext* vg, const std::string& text, float maxWidth) {
    if (maxWidth <= 0.f)
        return "";
    if (nvgTextBounds(vg, 0.f, 0.f, text.c_str(), NULL, NULL) <= maxWidth)
        return text;
    std::string s = text;
    while (s.size() > 1) {
        s.pop_back();
        std::string t = s + "...";
        if (nvgTextBounds(vg, 0.f, 0.f, t.c_str(), NULL, NULL) <= maxWidth)
            return t;
    }
    return "";
}

} // namespace

namespace DominicStudio {

bool loadWav(const std::string& path, std::shared_ptr<AudioData>* audio, std::string* error) {
    std::ifstream f(path.c_str(), std::ios::binary);
    if (!f) {
        if (error) *error = "Could not open WAV file";
        return false;
    }

    char riff[4] = {}, wave[4] = {};
    unsigned char sizeBytes[4] = {};
    f.read(riff, 4);
    f.read(reinterpret_cast<char*>(sizeBytes), 4);
    f.read(wave, 4);
    if (!f || std::memcmp(riff, "RIFF", 4) != 0 || std::memcmp(wave, "WAVE", 4) != 0) {
        if (error) *error = "Not a RIFF/WAVE file";
        return false;
    }

    uint16_t format = 0, channels = 0, bits = 0, blockAlign = 0;
    uint32_t sampleRate = 0;
    std::vector<unsigned char> data;

    while (f) {
        char id[4] = {};
        unsigned char bytes[4] = {};
        f.read(id, 4);
        f.read(reinterpret_cast<char*>(bytes), 4);
        if (!f)
            break;
        uint32_t n = readU32(bytes);

        if (std::memcmp(id, "fmt ", 4) == 0) {
            if (n < 16) {
                if (error) *error = "Invalid fmt chunk";
                return false;
            }
            std::vector<unsigned char> fmt(n);
            f.read(reinterpret_cast<char*>(fmt.data()), n);
            format = readU16(fmt.data());
            channels = readU16(fmt.data() + 2);
            sampleRate = readU32(fmt.data() + 4);
            blockAlign = readU16(fmt.data() + 12);
            bits = readU16(fmt.data() + 14);
        }
        else if (std::memcmp(id, "data", 4) == 0) {
            data.resize(n);
            f.read(reinterpret_cast<char*>(data.data()), n);
        }
        else {
            f.seekg(n, std::ios::cur);
        }
        if (n & 1u)
            f.seekg(1, std::ios::cur);
    }

    if (format != 1 || channels == 0 || sampleRate == 0 || blockAlign == 0 ||
        (bits != 8 && bits != 16 && bits != 24 && bits != 32) || data.empty()) {
        if (error) *error = "Unsupported WAV: PCM 8/16/24/32-bit required";
        return false;
    }

    size_t bytesPerSample = bits / 8;
    size_t frames = data.size() / blockAlign;
    std::shared_ptr<AudioData> out(new AudioData);
    out->sampleRate = double(sampleRate);
    out->left.assign(frames, 0.f);
    out->right.assign(frames, 0.f);

    for (size_t i = 0; i < frames; ++i) {
        const unsigned char* frame = data.data() + i * blockAlign;
        auto decode = [&](size_t channel) -> float {
            size_t offset = channel * bytesPerSample;
            if (offset + bytesPerSample > blockAlign)
                return 0.f;
            const unsigned char* p = frame + offset;
            if (bits == 8)
                return float(int(p[0]) - 128) / 128.f;
            if (bits == 16)
                return float(int16_t(readU16(p))) / 32768.f;
            if (bits == 24) {
                int32_t v = int32_t(p[0]) | (int32_t(p[1]) << 8) | (int32_t(p[2]) << 16);
                if (v & 0x800000)
                    v |= int32_t(0xff000000);
                return float(v) / 8388608.f;
            }
            return float(int32_t(readU32(p))) / 2147483648.f;
        };
        out->left[i] = clampAudio(decode(0));
        out->right[i] = channels > 1 ? clampAudio(decode(1)) : out->left[i];
    }

    *audio = out;
    return true;
}

bool loadScala(const std::string& path, std::string* name, std::vector<double>* cents, std::string* error) {
    std::ifstream f(path.c_str());
    if (!f) {
        if (error) *error = "Could not open Scala file";
        return false;
    }

    std::vector<std::string> lines;
    std::string line;
    while (std::getline(f, line)) {
        size_t comment = line.find('!');
        if (comment != std::string::npos)
            line.erase(comment);
        if (line.find_first_not_of(" \t\r\n") != std::string::npos)
            lines.push_back(line);
    }
    if (lines.size() < 2) {
        if (error) *error = "Incomplete Scala file";
        return false;
    }

    if (name)
        *name = lines[0];
    int count = 0;
    std::istringstream(lines[1]) >> count;
    if (count <= 0) {
        if (error) *error = "Invalid Scala degree count";
        return false;
    }

    cents->clear();
    cents->push_back(0.0);
    for (int i = 0; i < count; ++i) {
        if (size_t(i + 2) >= lines.size()) {
            if (error) *error = "Missing Scala intervals";
            cents->clear();
            return false;
        }
        std::string token;
        std::istringstream(lines[i + 2]) >> token;
        try {
            size_t slash = token.find('/');
            if (slash != std::string::npos) {
                double a = std::stod(token.substr(0, slash));
                double b = std::stod(token.substr(slash + 1));
                if (a <= 0.0 || b <= 0.0)
                    throw std::runtime_error("invalid ratio");
                cents->push_back(1200.0 * std::log2(a / b));
            }
            else {
                cents->push_back(std::stod(token));
            }
        }
        catch (...) {
            if (error) *error = "Invalid Scala interval: " + token;
            cents->clear();
            return false;
        }
    }

    // Scala files normally end with the period, so this vector is degree 0..period.
    if (cents->size() < 2 || cents->back() <= 0.0) {
        if (error) *error = "Scala scale has no positive period";
        cents->clear();
        return false;
    }
    return true;
}

bool loadTun(const std::string& path, std::string* name, std::vector<double>* cents, std::string* error) {
    std::ifstream f(path.c_str());
    if (!f) {
        if (error) *error = "Could not open TUN file";
        return false;
    }

    cents->clear();
    std::string line;
    while (std::getline(f, line)) {
        size_t comment = line.find_first_of("#;");
        if (comment != std::string::npos)
            line.erase(comment);

        size_t equals = line.find('=');
        if (equals != std::string::npos) {
            std::string key = line.substr(0, equals);
            if (name && key.find("name") != std::string::npos)
                *name = line.substr(equals + 1);
            continue;
        }

        std::istringstream ss(line);
        double v;
        if (ss >> v)
            cents->push_back(v);
    }

    if (cents->empty()) {
        if (error) *error = "No numeric intervals found in TUN";
        return false;
    }
    if (std::fabs(cents->front()) > 1e-6)
        cents->insert(cents->begin(), 0.0);
    if (cents->size() < 2 || cents->back() <= 0.0) {
        if (error) *error = "TUN scale has no positive period";
        cents->clear();
        return false;
    }
    return true;
}

} // namespace DominicStudio

BSLedDisplay::BSLedDisplay() {}

void BSLedDisplay::generateWaveformPoints(const std::vector<float>& buffer, const std::vector<size_t>& slices) {
    std::lock_guard<std::mutex> lock(waveformMutex);
    waveformPoints.clear();
    slicePoints = slices;
    if (buffer.empty() || box.size.x <= 2)
        return;

    int width = std::max(1, int(box.size.x));
    waveformPoints.reserve(size_t(width) * 2);
    for (int x = 0; x < width; ++x) {
        size_t a = std::min(buffer.size() - 1, size_t(double(x) / double(width) * buffer.size()));
        size_t z = std::min(buffer.size(), size_t(double(x + 1) / double(width) * buffer.size()));
        float lo = 1.f;
        float hi = -1.f;
        if (z <= a) {
            lo = hi = buffer[a];
        }
        else {
            for (size_t i = a; i < z; ++i) {
                lo = std::min(lo, buffer[i]);
                hi = std::max(hi, buffer[i]);
            }
        }
        waveformPoints.push_back(lo);
        waveformPoints.push_back(hi);
    }
}

// ---------------------------------------------------------------------------
// LED display helpers
// ---------------------------------------------------------------------------

namespace {

// Rack 2 has no font called "sans": nvgFontFace(vg, "sans") silently selects
// nothing, and every nvgText() call after it draws nothing.  Fonts must be loaded
// through the Window and selected by handle.  (This is why the header and footer
// text never appeared.)
static bool selectLedFont(NVGcontext* vg) {
    std::shared_ptr<window::Font> font = APP->window->loadFont(asset::system("res/fonts/ShareTechMono-Regular.ttf"));
    if (!font || font->handle < 0)
        return false;
    nvgFontFaceId(vg, font->handle);
    nvgTextLetterSpacing(vg, 0.f);
    return true;
}

// A dim label followed by a bright value, e.g. "CV" "2.727V".
struct LedSegment {
    std::string label;
    std::string value;
};

static float textWidth(NVGcontext* vg, const std::string& s) {
    return s.empty() ? 0.f : nvgTextBounds(vg, 0.f, 0.f, s.c_str(), NULL, NULL);
}

static float segmentsWidth(NVGcontext* vg, const std::vector<LedSegment>& segs, float gap) {
    const float space = textWidth(vg, "0");
    float total = 0.f;
    for (size_t i = 0; i < segs.size(); ++i) {
        total += textWidth(vg, segs[i].label);
        if (!segs[i].label.empty() && !segs[i].value.empty())
            total += space;
        total += textWidth(vg, segs[i].value);
        if (i + 1 < segs.size())
            total += gap;
    }
    return total;
}

static void drawSegments(NVGcontext* vg, float x, float y, const std::vector<LedSegment>& segs, float gap) {
    const float space = textWidth(vg, "0");
    nvgTextAlign(vg, NVG_ALIGN_LEFT | NVG_ALIGN_BASELINE);
    for (size_t i = 0; i < segs.size(); ++i) {
        if (!segs[i].label.empty()) {
            nvgFillColor(vg, nvgRGB(112, 122, 98));
            nvgText(vg, x, y, segs[i].label.c_str(), NULL);
            x += textWidth(vg, segs[i].label) + space;
        }
        nvgFillColor(vg, nvgRGB(214, 232, 140));
        nvgText(vg, x, y, segs[i].value.c_str(), NULL);
        x += textWidth(vg, segs[i].value) + gap;
    }
}

static std::string formatString(const char* fmt, double a) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), fmt, a);
    return buf;
}

// Pitch axis constants (see BSLedDisplay::updateViewport).
static const float kAxisFloorHz = 55.f;       // the bottom edge of the graph: A1.  Lower pitches are rarely useful
static const int kAxisMinOctaves = 4;         // the smallest span: 55 Hz .. 880 Hz
static const int kAxisMaxOctaves = 7;         // the largest span: 55 Hz .. 7.04 kHz
static const float kAxisCoverage = 0.90f;     // the span must hold at least this share of the bars ...
static const float kAxisHeadroom = 1.06f;     // ... with about a semitone to spare above the highest of them

// Flags (see BSLedDisplay::drawFlags).
static const float kFlagWidth = 8.f;          // the pennant, to the right of its pole
static const float kFlagHeight = 8.f;
static const float kFlagGrab = 2.f;           // extra pixels around a flag that still count as a hit
static const float kDoubleClickSlop = 4.f;    // two presses closer than this form a double-click

} // namespace

float BSLedDisplay::pixelsPerOctave() const {
    return std::max(1.f, axisBottom() - axisTop()) / float(std::max(1, viewOctaves));
}

float BSLedDisplay::pixelsPerDegree() const {
    const int degrees = (module && module->scaleCents.size() >= 2) ? int(module->scaleCents.size() - 1) : 12;
    const double period = (module && module->scaleCents.size() >= 2) ? module->scaleCents.back() : 1200.0;
    // One period is period/1200 octaves tall and holds `degrees` degrees.
    return float(double(pixelsPerOctave()) * (period / 1200.0) / double(std::max(1, degrees)));
}

float BSLedDisplay::yForFrequency(float hz) const {
    const float octaves = std::log2(std::max(hz, 1e-3f) / kAxisFloorHz);
    return axisBottom() - octaves * pixelsPerOctave();
}

float BSLedDisplay::frequencyAtY(float y) const {
    // Clamped to a sane range so a mouse dragged far off screen cannot overflow.
    const float octaves = math::clamp((axisBottom() - y) / pixelsPerOctave(), -20.f, 30.f);
    return kAxisFloorHz * std::exp2(octaves);
}

void BSLedDisplay::updateViewport() {
    if (!module)
        return;
    // Never move the axis while the user is dragging a bar.
    if (module->dragSlice >= 0 && viewValid)
        return;

    const size_t n = std::min(module->slicePoints.size(),
                              std::min(module->manualDegrees.size(),
                                       std::min(module->automaticDegrees.size(), module->detectedPitches.size())));
    const int degrees = module->scaleCents.size() >= 2 ? int(module->scaleCents.size() - 1) : 12;

    // Signature of everything that should re-fit the span: a new analysis, a
    // different tuning, slices added or removed.  Manual pitch drags are
    // deliberately NOT part of it, so editing never makes the axis jump.
    size_t sig = std::hash<std::string>()(module->scaleFilePath);
    sig = sig * 1099511628211ull ^ n;
    sig = sig * 1099511628211ull ^ size_t(degrees);
    sig = sig * 1099511628211ull ^ size_t(module->scaleCents.empty() ? 0.0 : module->scaleCents.back() * 100.0);
    for (size_t i = 0; i < n; ++i) {
        sig = sig * 1099511628211ull ^ size_t(module->automaticDegrees[i] + 100000);
        sig = sig * 1099511628211ull ^ (module->detectedPitches[i] > 0.f ? 0x9e37u : 0x11u);
    }
    if (viewValid && sig == viewSignature)
        return;
    viewSignature = sig;
    viewValid = true;

    // The smallest number of octaves above 55 Hz that holds kAxisCoverage of the
    // bars.  The few bars above it (usually detection octave errors) get an arrow.
    std::vector<float> hz;
    for (size_t i = 0; i < n; ++i)
        hz.push_back(module->frequencyForDegree(module->manualDegrees[i]));
    int octaves = kAxisMinOctaves;
    if (!hz.empty()) {
        std::sort(hz.begin(), hz.end());
        const size_t rank = std::min(hz.size() - 1, size_t(std::ceil(kAxisCoverage * float(hz.size()))) - 1);
        octaves = int(std::ceil(std::log2(hz[rank] * kAxisHeadroom / kAxisFloorHz)));
    }
    viewOctaves = math::clamp(octaves, kAxisMinOctaves, kAxisMaxOctaves);
}

void BSLedDisplay::drawPitchGrid(const rack::widget::Widget::DrawArgs& args) {
    if (!module)
        return;
    NVGcontext* vg = args.vg;
    const float w = box.size.x;
    const float top = graphTop();
    const float bottom = graphBottom();
    const int degrees = module->scaleCents.size() >= 2 ? int(module->scaleCents.size() - 1) : 12;
    const double period = module->scaleCents.size() >= 2 ? module->scaleCents.back() : 1200.0;

    // Which periods can be on screen?  Degree 0 is 440 Hz, so period k starts at
    // 1200*log2(f/440) = k*period cents.  A period either side is always checked.
    const double lowCents = 1200.0 * std::log2(double(kAxisFloorHz) / 440.0);
    const double highCents = lowCents + 1200.0 * double(viewOctaves);
    const int firstPeriod = int(std::floor(lowCents / period)) - 1;
    const int lastPeriod = int(std::ceil(highCents / period)) + 1;

    // One faint line per scale degree - unless they are so close together that they
    // would only make a haze - and a stronger one at every period boundary.
    const bool faintLines = pixelsPerDegree() >= 3.f;
    nvgBeginPath(vg);
    if (faintLines) {
        for (int d = firstPeriod * degrees; d <= (lastPeriod + 1) * degrees; ++d) {
            if (wrapIndex(d, degrees) == 0)
                continue;
            const float y = std::floor(yForFrequency(module->frequencyForDegree(d))) + 0.5f;
            if (y < top || y > bottom)
                continue;
            nvgMoveTo(vg, 0.f, y);
            nvgLineTo(vg, w, y);
        }
    }
    nvgStrokeColor(vg, nvgRGBA(175, 210, 44, 26));
    nvgStrokeWidth(vg, 0.5f);
    nvgStroke(vg);

    std::vector<std::pair<float, float>> periodLines;   // (y, Hz)
    nvgBeginPath(vg);
    for (int k = firstPeriod; k <= lastPeriod; ++k) {
        const float hz = module->frequencyForDegree(k * degrees);
        const float y = std::floor(yForFrequency(hz)) + 0.5f;
        if (y < top || y > bottom)
            continue;
        nvgMoveTo(vg, 0.f, y);
        nvgLineTo(vg, w, y);
        periodLines.push_back(std::make_pair(y, hz));
    }
    nvgStrokeColor(vg, nvgRGBA(175, 210, 44, 90));
    nvgStrokeWidth(vg, 0.8f);
    nvgStroke(vg);

    if (selectLedFont(vg)) {
        nvgFontSize(vg, 8.f);
        nvgTextAlign(vg, NVG_ALIGN_LEFT | NVG_ALIGN_BOTTOM);
        nvgFillColor(vg, nvgRGBA(175, 210, 44, 150));
        for (size_t i = 0; i < periodLines.size(); ++i) {
            const float y = periodLines[i].first;
            const float hz = periodLines[i].second;
            std::string label = hz >= 100.f ? formatString("%.0f Hz", hz) : formatString("%.1f Hz", hz);
            // Labels sit just above their line.  The top line is only a few pixels
            // below the edge of the graph, where a label would be cut off, so that one
            // hangs underneath its line instead.
            const bool hangBelow = (y - top) < 11.f;
            nvgTextAlign(vg, NVG_ALIGN_LEFT | (hangBelow ? NVG_ALIGN_TOP : NVG_ALIGN_BOTTOM));
            nvgText(vg, 3.f, hangBelow ? y + 2.f : y - 1.f, label.c_str(), NULL);
        }
    }
}

void BSLedDisplay::drawHeader(const rack::widget::Widget::DrawArgs& args) {
    NVGcontext* vg = args.vg;
    const float w = box.size.x;
    const float hh = headerHeight();

    nvgBeginPath(vg);
    nvgRect(vg, 1.f, 1.f, w - 2.f, hh - 1.f);
    nvgFillColor(vg, nvgRGB(17, 21, 15));
    nvgFill(vg);
    nvgBeginPath(vg);
    nvgMoveTo(vg, 1.f, hh + 0.5f);
    nvgLineTo(vg, w - 1.f, hh + 0.5f);
    nvgStrokeColor(vg, nvgRGB(62, 74, 40));
    nvgStrokeWidth(vg, 1.f);
    nvgStroke(vg);

    if (!selectLedFont(vg))
        return;
    nvgFontSize(vg, 10.f);

    std::string audioName = "NO AUDIO LOADED";
    std::string scaleDescription = "12TET";
    std::string tuningFile = "BUILT-IN";
    std::string loopInfo;
    int degrees = 12;
    double period = 1200.0;

    if (module) {
        std::shared_ptr<DominicStudio::AudioData> audio = std::atomic_load(&module->audioData);
        if (module->recording)
            audioName = "RECORDING...";
        else if (!module->currentAudioFile.empty())
            audioName = baseName(module->currentAudioFile);
        else if (audio)
            audioName = "RECORDED LOOP";

        const size_t count = module->getSliceCount();
        if (audio && count > 0 && module->audioSampleRate > 0.0) {
            const double sr = module->audioSampleRate;
            char buf[96];
            std::snprintf(buf, sizeof(buf), "LEN %.2fs  START %.3fs  %zu SLICES",
                          double(audio->left.size()) / sr, double(module->getSliceStart(0)) / sr, count);
            loopInfo = buf;
        }

        if (!module->scaleName.empty())
            scaleDescription = module->scaleName;
        if (!module->scaleFilePath.empty())
            tuningFile = baseName(module->scaleFilePath);
        if (module->scaleCents.size() >= 2) {
            degrees = int(module->scaleCents.size() - 1);
            period = module->scaleCents.back();
        }
    }

    const float margin = 7.f;
    const float gap = 14.f;
    const float halfWidth = w * 0.5f - margin - 6.f;
    const float labelW = textWidth(vg, "SCALE ");
    const float row1 = 14.f;
    const float row2 = 27.f;

    // Row 1 left: the audio file.  Row 1 right: the tuning's description.
    std::vector<LedSegment> audioRow{{"AUDIO", fitText(vg, audioName, halfWidth - labelW)}};
    drawSegments(vg, margin, row1, audioRow, gap);

    std::vector<LedSegment> scaleRow{{"SCALE", fitText(vg, scaleDescription, halfWidth - labelW)}};
    drawSegments(vg, w - margin - segmentsWidth(vg, scaleRow, gap), row1, scaleRow, gap);

    // Row 2 left: what was detected in the loop.  Row 2 right: the tuning file.
    if (!loopInfo.empty()) {
        std::vector<LedSegment> infoRow{{"", loopInfo}};
        drawSegments(vg, margin, row2, infoRow, gap);
    }

    char tuningInfo[64];
    std::snprintf(tuningInfo, sizeof(tuningInfo), "%d DEG  %.1fc", degrees, period);
    const float infoW = textWidth(vg, tuningInfo);
    std::vector<LedSegment> fileRow{{"", fitText(vg, tuningFile, halfWidth - infoW - gap)}};
    std::vector<LedSegment> degRow{{"", tuningInfo}};
    const float degX = w - margin - segmentsWidth(vg, degRow, gap);
    drawSegments(vg, degX, row2, degRow, gap);
    drawSegments(vg, degX - gap - segmentsWidth(vg, fileRow, gap), row2, fileRow, gap);
}

void BSLedDisplay::drawFooter(const rack::widget::Widget::DrawArgs& args) {
    NVGcontext* vg = args.vg;
    const float w = box.size.x;
    const float h = box.size.y;
    const float fh = footerHeight();

    nvgBeginPath(vg);
    nvgRect(vg, 1.f, h - fh, w - 2.f, fh - 1.f);
    nvgFillColor(vg, nvgRGB(17, 21, 15));
    nvgFill(vg);
    nvgBeginPath(vg);
    nvgMoveTo(vg, 1.f, h - fh - 0.5f);
    nvgLineTo(vg, w - 1.f, h - fh - 0.5f);
    nvgStrokeColor(vg, nvgRGB(62, 74, 40));
    nvgStrokeWidth(vg, 1.f);
    nvgStroke(vg);

    if (!selectLedFont(vg))
        return;
    nvgFontSize(vg, 10.5f);

    const float margin = 7.f;
    const float gap = 16.f;
    const float baseline = h - 9.f;

    std::vector<LedSegment> left;
    std::vector<LedSegment> right;
    const size_t count = module ? module->getSliceCount() : 0;
    if (module && count > 0) {
        const size_t slice = std::min(module->displaySlice.load(), count - 1);
        const float lengthMs = module->displayLength.load();
        const float detected = module->displayPitch.load();
        const float target = module->displayTargetPitch.load();
        char buf[48];

        std::snprintf(buf, sizeof(buf), "%zu/%zu", slice + 1, count);
        left.push_back({"SLICE", buf});
        // The exact voltage that selects this slice on the slice CV input.
        std::snprintf(buf, sizeof(buf), "%.3fV", double(module->displaySliceVoltage.load()));
        left.push_back({"CV", buf});
        left.push_back({"LEN", lengthMs >= 1000.f ? formatString("%.2fs", lengthMs / 1000.0) : formatString("%.1fms", lengthMs)});

        right.push_back({"DET", detected > 0.f ? formatString("%.1fHz", detected) : "---"});
        right.push_back({"TGT", target > 0.f ? formatString("%.1fHz", target) : "---"});
        std::snprintf(buf, sizeof(buf), "%+d", module->displayDegree.load());
        right.push_back({"DEG", buf});
    }
    else {
        left.push_back({"SLICE", "--/--"});
        left.push_back({"CV", "-.---V"});
        right.push_back({"DET", "---"});
        right.push_back({"TGT", "---"});
        right.push_back({"DEG", "--"});
    }

    drawSegments(vg, margin, baseline, left, gap);
    drawSegments(vg, w - margin - segmentsWidth(vg, right, gap), baseline, right, gap);
}

void BSLedDisplay::drawLayer(const rack::widget::Widget::DrawArgs& args, int layer) {
    if (layer != 1)
        return;

    NVGcontext* vg = args.vg;
    const float w = box.size.x;
    const float h = box.size.y;
    const float top = graphTop();
    const float bottom = graphBottom();
    const float graphHeight = bottom - top;
    const float middle = (top + bottom) * 0.5f;

    // Screen background.
    nvgBeginPath(vg);
    nvgRoundedRect(vg, 0, 0, w, h, 3.f);
    nvgFillColor(vg, nvgRGB(8, 10, 9));
    nvgFill(vg);

    updateViewport();
    std::lock_guard<std::mutex> lock(waveformMutex);

    // ---- Graph: everything between the header and footer strips -------------
    nvgSave(vg);
    nvgIntersectScissor(vg, 0.f, top, w, graphHeight);

    drawPitchGrid(args);

    if (!waveformPoints.empty()) {
        nvgBeginPath(vg);
        nvgStrokeColor(vg, nvgRGB(175, 210, 44));
        nvgStrokeWidth(vg, 0.8f);
        for (size_t i = 0; i + 1 < waveformPoints.size(); i += 2) {
            float x = float(i / 2);
            nvgMoveTo(vg, x, middle - waveformPoints[i + 1] * graphHeight * .45f);
            nvgLineTo(vg, x, middle - waveformPoints[i] * graphHeight * .45f);
        }
        nvgStroke(vg);
    }

    if (module && !slicePoints.empty()) {
        const size_t total = module->getSliceCount() ? module->getSliceEnd(module->getSliceCount() - 1) : 0;
        if (total > 0) {
            const size_t selected = module->displaySlice.load();
            const float barHeight = math::clamp(pixelsPerDegree() - 1.f, 4.f, 10.f);

            for (size_t i = 0; i < slicePoints.size(); ++i) {
                const float x0 = float(double(slicePoints[i]) / double(total) * w);
                const float x1 = i + 1 < slicePoints.size()
                    ? float(double(slicePoints[i + 1]) / double(total) * w)
                    : w;
                const bool isSelected = (i == selected);
                const int degree = (i < module->manualDegrees.size()) ? module->manualDegrees[i] : 0;
                const bool pitched = (i < module->detectedPitches.size()) && module->detectedPitches[i] > 0.f;
                NVGcolor c = degreeColour(degree);

                // Coloured slice band.
                nvgBeginPath(vg);
                nvgRect(vg, x0, top, std::max(1.f, x1 - x0), graphHeight);
                nvgFillColor(vg, nvgRGBAf(c.r, c.g, c.b, isSelected ? .20f : .08f));
                nvgFill(vg);

                // Slice boundary.
                nvgBeginPath(vg);
                nvgStrokeColor(vg, isSelected ? nvgRGB(255, 220, 90) : nvgRGB(65, 65, 65));
                nvgStrokeWidth(vg, isSelected ? 1.2f : .5f);
                nvgMoveTo(vg, x0, top);
                nvgLineTo(vg, x0, bottom);
                nvgStroke(vg);

                // Pitch bar: its height in the graph is the frequency of the slice's
                // scale degree, on the logarithmic pitch axis.
                if (i < module->manualDegrees.size()) {
                    const float y = yForFrequency(module->frequencyForDegree(degree));
                    const float bandWidth = std::max(2.f, x1 - x0 - 2.f);
                    // A slice with no detected pitch is drawn hollow: its bar still moves it, but
                    // as a transposition from A440 rather than to a pitch it was recorded at.
                    const float alpha = 1.f;
                    const float fillAlpha = pitched ? .58f : .16f;
                    if (y + barHeight * .5f < top || y - barHeight * .5f > bottom) {
                        // The user has dragged this bar out of the viewport: leave an
                        // arrow on the nearest edge so it can still be found.
                        const bool above = y < top;
                        const float cx = x0 + 1.f + bandWidth * .5f;
                        const float tw = std::min(5.f, bandWidth * .5f);
                        const float edge = above ? top + 1.f : bottom - 1.f;
                        const float baseY = above ? edge + 6.f : edge - 6.f;
                        nvgBeginPath(vg);
                        nvgMoveTo(vg, cx, edge);
                        nvgLineTo(vg, cx - tw, baseY);
                        nvgLineTo(vg, cx + tw, baseY);
                        nvgClosePath(vg);
                        nvgFillColor(vg, nvgRGBAf(c.r, c.g, c.b, .85f * alpha));
                        nvgFill(vg);
                    }
                    else {
                        nvgBeginPath(vg);
                        nvgRoundedRect(vg, x0 + 1.f, y - barHeight * .5f, bandWidth, barHeight, 2.f);
                        nvgFillColor(vg, nvgRGBAf(c.r, c.g, c.b, fillAlpha));
                        nvgFill(vg);
                        nvgStrokeColor(vg, nvgRGBAf(1.f, 1.f, 1.f, (isSelected ? .95f : .65f) * alpha));
                        nvgStrokeWidth(vg, isSelected ? 1.1f : .7f);
                        nvgStroke(vg);
                    }
                }
            }

            // Lead-in: audio before the first transient is not part of the loop.
            const float loopStartX = float(double(slicePoints.front()) / double(total) * w);
            if (loopStartX > 1.f) {
                nvgBeginPath(vg);
                nvgRect(vg, 0.f, top, loopStartX, graphHeight);
                nvgFillColor(vg, nvgRGBA(0, 0, 0, 150));
                nvgFill(vg);
            }

            // Playhead: it moves through the slice that is actually playing, so it
            // starts at that slice's left edge (not at the start of the loop).
            const float playhead = module->displayPlayhead.load();
            if (playhead >= 0.f) {
                const float px = math::clamp(playhead, 0.f, 1.f) * w;
                nvgBeginPath(vg);
                nvgStrokeColor(vg, nvgRGB(245, 245, 245));
                nvgStrokeWidth(vg, 1.2f);
                nvgMoveTo(vg, px, top);
                nvgLineTo(vg, px, bottom);
                nvgStroke(vg);
                nvgBeginPath(vg);
                nvgMoveTo(vg, px - 4.f, top);
                nvgLineTo(vg, px + 4.f, top);
                nvgLineTo(vg, px, top + 6.f);
                nvgClosePath(vg);
                nvgFillColor(vg, nvgRGB(245, 245, 245));
                nvgFill(vg);
            }

        }
    }

    nvgRestore(vg);

    // ---- Flag lane, header and footer ----------------------------------------
    drawFlags(args);
    drawHeader(args);
    drawFooter(args);
}

void BSLedDisplay::drawFlags(const rack::widget::Widget::DrawArgs& args) {
    NVGcontext* vg = args.vg;
    const float w = box.size.x;
    const float laneTop = flagLaneTop();
    const float laneBottom = graphTop();

    // The lane itself: a slightly darker strip so the flags read as a separate row.
    nvgBeginPath(vg);
    nvgRect(vg, 1.f, laneTop, w - 2.f, laneBottom - laneTop);
    nvgFillColor(vg, nvgRGB(12, 15, 11));
    nvgFill(vg);

    if (!module)
        return;
    const size_t count = module->getSliceCount();
    if (count == 0)
        return;

    nvgSave(vg);
    nvgIntersectScissor(vg, 0.f, laneTop, w, laneBottom - laneTop);

    // The audio before the first slice is never played.  It is named here, in the
    // part of the lane above it, which has no flags (and keeps the graph's own
    // top-left corner free for the pitch labels).
    const float loopStartX = sliceStartX(0);
    if (loopStartX > 52.f && selectLedFont(vg)) {
        nvgFontSize(vg, 8.f);
        nvgTextAlign(vg, NVG_ALIGN_LEFT | NVG_ALIGN_MIDDLE);
        nvgFillColor(vg, nvgRGBA(150, 150, 140, 190));
        nvgText(vg, 4.f, (laneTop + laneBottom) * 0.5f, "LEAD-IN", NULL);
    }

    const size_t selected = module->displaySlice.load();
    for (size_t pass = 0; pass < 2; ++pass) {          // the selected flag is drawn last, on top
        for (size_t i = 0; i < count; ++i) {
            const bool isSelected = (i == selected);
            if (isSelected != (pass == 1))
                continue;
            const float x = sliceStartX(i);
            if (x < 0.f)
                continue;
            const int degree = i < module->manualDegrees.size() ? module->manualDegrees[i] : 0;
            NVGcolor c = degreeColour(degree);
            // The band colours can be very dark; lift them so every flag is easy to see.
            c = nvgLerpRGBA(c, nvgRGBAf(1.f, 1.f, 1.f, 1.f), .45f);
            // Slice 0 is the start of the loop and can never be removed: it is drawn pale.
            NVGcolor pole = i == 0 ? nvgRGB(220, 220, 210) : nvgRGBAf(c.r, c.g, c.b, .9f);
            NVGcolor cloth = i == 0 ? nvgRGBA(220, 220, 210, 150) : nvgRGBAf(c.r, c.g, c.b, .85f);
            if (isSelected) {
                pole = nvgRGB(255, 220, 90);
                cloth = nvgRGB(255, 220, 90);
            }
            const float poleX = std::floor(x) + 0.5f;

            nvgBeginPath(vg);
            nvgMoveTo(vg, poleX, laneTop + 1.f);
            nvgLineTo(vg, poleX, laneBottom);
            nvgStrokeColor(vg, pole);
            nvgStrokeWidth(vg, isSelected ? 1.4f : 1.f);
            nvgStroke(vg);

            nvgBeginPath(vg);
            nvgMoveTo(vg, poleX, laneTop + 2.f);
            nvgLineTo(vg, poleX + kFlagWidth, laneTop + 2.f + kFlagHeight * .5f);
            nvgLineTo(vg, poleX, laneTop + 2.f + kFlagHeight);
            nvgClosePath(vg);
            nvgFillColor(vg, cloth);
            nvgFill(vg);
        }
    }
    nvgRestore(vg);

    // Lane separators.
    nvgBeginPath(vg);
    nvgMoveTo(vg, 1.f, laneBottom - 0.5f);
    nvgLineTo(vg, w - 1.f, laneBottom - 0.5f);
    nvgStrokeColor(vg, nvgRGB(46, 56, 32));
    nvgStrokeWidth(vg, 1.f);
    nvgStroke(vg);
}

float BSLedDisplay::sliceStartX(size_t index) const {
    if (!module || index >= module->getSliceCount() || box.size.x <= 0.f)
        return -1.f;
    const size_t total = module->getSliceEnd(module->getSliceCount() - 1);
    if (total == 0)
        return -1.f;
    return float(double(module->getSliceStart(index)) / double(total) * double(box.size.x));
}

int BSLedDisplay::flagAtX(float x) const {
    if (!module)
        return -1;
    int best = -1;
    float bestDistance = std::numeric_limits<float>::max();
    for (size_t i = 0; i < module->getSliceCount(); ++i) {
        const float fx = sliceStartX(i);
        if (fx < 0.f || x < fx - kFlagGrab || x > fx + kFlagWidth + kFlagGrab)
            continue;
        // Flags are only a few pixels wide and can overlap; the nearest one wins.
        const float d = std::fabs(x - (fx + 2.f));
        if (d < bestDistance) {
            bestDistance = d;
            best = int(i);
        }
    }
    return best;
}

void BSLedDisplay::onButton(const rack::event::Button& e) {
    if (!module || e.button != GLFW_MOUSE_BUTTON_LEFT || e.action != GLFW_PRESS) {
        rack::widget::TransparentWidget::onButton(e);
        return;
    }

    // Remember where the previous press was, so onDoubleClick() can tell a real
    // double-click (the same spot twice) from two quick clicks on different things.
    prevClickX = lastClickX;
    prevClickY = lastClickY;

    // ---- Flag lane -------------------------------------------------------------
    // A flag is a handle on the slice boundary it is planted on.
    if (e.pos.y >= flagLaneTop() && e.pos.y < graphTop()) {
        const int flag = module->getSliceCount() > 0 ? flagAtX(e.pos.x) : -1;
        if (flag < 0) {
            rack::widget::TransparentWidget::onButton(e);
            return;
        }
        lastClickX = e.pos.x;
        lastClickY = e.pos.y;
        module->dragSlice = -1;
        if (e.mods & GLFW_MOD_SHIFT)
            module->removeSlice(size_t(flag));      // slice 0 is protected by removeSlice()
        else if (!(e.mods & GLFW_MOD_CONTROL))      // Ctrl adds a slice: one already starts here
            module->selectSlice(size_t(flag));
        e.consume(this);
        return;
    }

    if (e.pos.y < graphTop() || e.pos.y > graphBottom() || module->getSliceCount() == 0) {
        rack::widget::TransparentWidget::onButton(e);
        return;
    }

    lastClickX = e.pos.x;
    lastClickY = e.pos.y;

    // The lead-in (before the first transient) belongs to no slice.
    if (module->sampleAtX(e.pos.x, box.size.x) < module->getSliceStart(0)) {
        module->dragSlice = -1;
        e.consume(this);
        return;
    }

    size_t index = module->sliceAtX(e.pos.x, box.size.x);
    if (index >= module->getSliceCount())
        return;

    // Keep the ordinary click behaviour for selecting and pitch-dragging.
    // Rack will subsequently issue DoubleClick because this Button event is
    // consumed; onDoubleClick() then turns the same gesture into slice editing.
    if (e.mods & GLFW_MOD_CONTROL) {
        module->addSlice(module->sampleAtX(e.pos.x, box.size.x));
        e.consume(this);
        return;
    }
    if (e.mods & GLFW_MOD_SHIFT) {
        module->removeSlice(index);
        e.consume(this);
        return;
    }

    module->selectSlice(index);
    module->dragSlice = int(index);
    // The drag starts from where this slice's bar is drawn (which may be off screen).
    module->dragStartY = index < module->manualDegrees.size()
        ? yForFrequency(module->frequencyForDegree(module->manualDegrees[index]))
        : e.pos.y;
    module->dragAccumulatedY = 0.f;
    e.consume(this);
}

void BSLedDisplay::onDoubleClick(const rack::event::DoubleClick& e) {
    if (!module)
        return;

    // Rack counts ANY two presses on this widget within half a second as a
    // double-click.  Only treat it as one when both presses were on the same spot;
    // otherwise clicking one flag and then another would remove the second.
    if (std::fabs(lastClickX - prevClickX) > kDoubleClickSlop || std::fabs(lastClickY - prevClickY) > kDoubleClickSlop)
        return;

    // Double-click is deliberately reserved for editing the slice map:
    //   * on a flag, or near an existing internal boundary -> remove that slice
    //   * elsewhere in the waveform -> add a new slice at the clicked sample
    // The DoubleClickEvent itself has no mouse position in Rack 2, so use the
    // position stored by the immediately preceding Button event.
    const float x = lastClickX;
    const float y = lastClickY;

    if (y >= flagLaneTop() && y < graphTop()) {
        const int flag = flagAtX(x);
        if (flag > 0)                                  // slice 0 always stays
            module->removeSlice(size_t(flag));
        module->dragSlice = -1;
        e.consume(this);
        return;
    }

    if (y < graphTop() || y > graphBottom() || box.size.x <= 0.f || module->getSliceCount() == 0)
        return;

    // Nothing can be added in (or removed from) the lead-in; slice 0 always stays.
    if (module->sampleAtX(x, box.size.x) < module->getSliceStart(0))
        return;

    int boundary = module->sliceBoundaryAtX(x, box.size.x, 7.f);
    if (boundary > 0) {
        module->removeSlice(size_t(boundary));
    }
    else {
        module->addSlice(module->sampleAtX(x, box.size.x));
    }

    module->dragSlice = -1;
    e.consume(this);
}

void BSLedDisplay::onDragMove(const rack::event::DragMove& e) {
    if (!module || e.button != GLFW_MOUSE_BUTTON_LEFT || module->dragSlice < 0) {
        rack::widget::TransparentWidget::onDragMove(e);
        return;
    }

    // The bar follows the mouse: it moves by the mouse's own distance from where it
    // started, and snaps to the nearest scale degree of the frequency it lands on.
    // This is the same axis the bars are drawn on, so a bar stays under the cursor.
    // The degree is not clamped, so a bar may be dragged beyond the edge of the
    // graph (it then shows as an arrow).  Up is higher pitch.
    module->dragAccumulatedY += e.mouseDelta.y;
    const float hz = frequencyAtY(module->dragStartY + module->dragAccumulatedY);
    module->setManualDegree(size_t(module->dragSlice), module->nearestDegreeForPitch(hz));
    e.consume(this);
}

void BSLedDisplay::onDragEnd(const rack::event::DragEnd& e) {
    if (module && e.button == GLFW_MOUSE_BUTTON_LEFT)
        module->dragSlice = -1;
    rack::widget::TransparentWidget::onDragEnd(e);
}

BeatSlicer::BeatSlicer() {
    config(NUM_PARAMS, NUM_INPUTS, NUM_OUTPUTS, NUM_LIGHTS);

    configParam(STRETCH_KNOB_PARAM, -1.f, 1.f, 0.f, "Stretch / reverse");
    configParam(SLICE_KNOB_PARAM, 0.f, 1.f, 0.f, "Slice");
    configButton(RECORD_BUTTON_PARAM, "Record");
    configParam(ENV_KNOB_PARAM, 0.f, 1.f, 0.08f, "Slice envelope");
    configSwitch(MODE_SWITCH_PARAM, 0.f, 2.f, 0.f, "Play mode", {"One shot", "Repeat", "Ping pong"});

    configInput(AUDIO_INPUT_LEFT_INPUT, "Audio left");
    configInput(AUDIO_INPUT_RIGHT_INPUT, "Audio right");
    configInput(GATE_INPUT_INPUT, "Gate");
    configInput(TRIGGER_INPUT_INPUT, "Trigger");
    configInput(ENV_INPUT_INPUT, "Envelope CV");
    configInput(RECORD_INPUT_INPUT, "Record trigger");
    configInput(SLICE_INPUT_INPUT, "Slice CV");
    configInput(MODE_INPUT_INPUT, "Mode CV");
    configInput(STRETCH_INPUT_INPUT, "Stretch CV");
    configOutput(AUDIO_OUTPUT_LEFT_OUTPUT, "Audio left");
    configOutput(AUDIO_OUTPUT_RIGHT_OUTPUT, "Audio right");
    configLight(RECORD_LIGHT_LIGHT, "Recording");

    // Default 12-TET has degree 0 at the A4 reference and period at 1200 cents.
    scaleCents.reserve(13);
    for (int i = 0; i <= 12; ++i)
        scaleCents.push_back(i * 100.0);

    maxRecordSamples = size_t(44100 * 5);
}

void BeatSlicer::onSampleRateChange(const SampleRateChangeEvent& e) {
    Module::onSampleRateChange(e);
    if (!recording)
        return;
    maxRecordSamples = size_t(e.sampleRate * 5.0);
}

void BeatSlicer::onReset(const ResetEvent& e) {
    Module::onReset(e);
    stopPlayback();
    pendingStart = false;
    recording = false;
    lights[RECORD_LIGHT_LIGHT].setBrightness(0.f);
}

size_t BeatSlicer::getSliceCount() const {
    return slicePoints.size();
}

size_t BeatSlicer::getSliceStart(size_t index) const {
    if (slicePoints.empty())
        return 0;
    return slicePoints[std::min(index, slicePoints.size() - 1)];
}

size_t BeatSlicer::getSliceEnd(size_t index) const {
    if (slicePoints.empty())
        return 0;

    std::shared_ptr<DominicStudio::AudioData> audio = std::atomic_load(&audioData);
    size_t total = audio ? audio->left.size() : recordingLeft.size();
    size_t start = getSliceStart(index);
    size_t end = index + 1 < slicePoints.size() ? slicePoints[index + 1] : total;
    return std::max(start + 1, end);
}

float BeatSlicer::getSliceLengthMs(size_t index) const {
    size_t a = getSliceStart(index);
    size_t z = getSliceEnd(index);
    return audioSampleRate > 0.0 && z > a ? float(double(z - a) * 1000.0 / audioSampleRate) : 0.f;
}

float BeatSlicer::getSliceVoltage(size_t index) const {
    const size_t count = getSliceCount();
    if (count <= 1)
        return 0.f;
    // The inverse of the mapping in getSliceForChannel(): slice i of N sits at
    // 10 * i / (N - 1) volts.
    return 10.f * float(std::min(index, count - 1)) / float(count - 1);
}

// Publishes everything the LED display shows about `slice`.  Called from process()
// but only every few dozen samples, since the display redraws at ~60 Hz.
void BeatSlicer::publishDisplay(size_t slice) {
    displaySlice = slice;
    displayLength = getSliceLengthMs(slice);
    const float detected = slice < detectedPitches.size() ? detectedPitches[slice] : 0.f;
    const bool haveDegree = slice < manualDegrees.size();
    displayPitch = detected;
    displayDegree = haveDegree ? manualDegrees[slice] : 0;
    // The pitch the slice really plays at: the detected pitch times the ratio the
    // audio thread uses.  That is the bar's own frequency unless the ratio hit its limit.
    displayTargetPitch = (detected > 0.f && slice < pitchRatios.size()) ? detected * pitchRatios[slice] : 0.f;
    displaySliceVoltage = getSliceVoltage(slice);
}

void BeatSlicer::startRecording(double sampleRate) {
    if (recording)
        return;

    std::atomic_store(&audioData, std::shared_ptr<DominicStudio::AudioData>());
    recordingLeft.clear();
    recordingRight.clear();
    recordingLeft.reserve(size_t(sampleRate * 5.0));
    recordingRight.reserve(size_t(sampleRate * 5.0));
    audioSampleRate = sampleRate;
    maxRecordSamples = size_t(sampleRate * 5.0);
    currentAudioFile.clear();
    slicePoints.clear();
    detectedPitches.clear();
    automaticDegrees.clear();
    manualDegrees.clear();
    pitchRatios.clear();
    stopPlayback();
    pendingStart = false;
    recording = true;
    lights[RECORD_LIGHT_LIGHT].setBrightness(1.f);
}

void BeatSlicer::stopRecording() {
    if (!recording)
        return;

    recording = false;
    lights[RECORD_LIGHT_LIGHT].setBrightness(0.f);

    if (recordingLeft.empty())
        return;

    std::shared_ptr<DominicStudio::AudioData> data(new DominicStudio::AudioData);
    data->left.swap(recordingLeft);
    data->right.swap(recordingRight);
    data->sampleRate = audioSampleRate;
    std::atomic_store(&audioData, data);
    autoDetectSlices();
}

void BeatSlicer::loadAudioFile(const std::string& path) {
    std::shared_ptr<DominicStudio::AudioData> data;
    std::string error;
    if (!DominicStudio::loadWav(path, &data, &error)) {
        WARN("beatSlicer: %s", error.c_str());
        return;
    }

    recordingLeft.clear();
    recordingRight.clear();
    audioSampleRate = data->sampleRate;
    currentAudioFile = path;
    std::atomic_store(&audioData, data);
    stopPlayback();
    autoDetectSlices();
}

void BeatSlicer::importScaleFile(const std::string& path) {
    std::string name;
    std::string error;
    std::vector<double> cents;
    std::string ext = extensionLower(path);
    bool ok = false;

    if (ext == "scl")
        ok = DominicStudio::loadScala(path, &name, &cents, &error);
    else if (ext == "tun")
        ok = DominicStudio::loadTun(path, &name, &cents, &error);
    else
        error = "Unknown tuning format";

    if (!ok || cents.size() < 2) {
        WARN("beatSlicer tuning import failed: %s", error.c_str());
        return;
    }

    scaleCents = cents;
    scaleName = name.empty() ? baseName(path) : name;
    scaleFilePath = path;
    currentScale = scaleName;
    rebuildSliceAnalysis();
}

void BeatSlicer::autoDetectSlices() {
    std::shared_ptr<DominicStudio::AudioData> audio = std::atomic_load(&audioData);
    const std::vector<float>* b = audio ? &audio->left : &recordingLeft;
    if (!b || b->empty()) {
        slicePoints.clear();
        rebuildSliceAnalysis();
        return;
    }

    // Slice 0 is always the first real transient, never the lead-in silence.  Any
    // audio before it is shown dimmed on the display and is never played.
    const size_t loopStart = findFirstTransient(*b, audioSampleRate);

    // The algorithm only decides where the OTHER slice boundaries go.  It is chosen
    // from the right-click menu (see appendContextMenu) and saved with the patch.
    if (sliceAlgorithm == SLICE_ALGORITHM_TRANSIENTS)
        slicePoints = findTransientSlices(*b, audioSampleRate, loopStart);
    else
        slicePoints = findPitchAndHitSlices(*b, audioSampleRate, loopStart);

    subdivideSparseLoop(slicePoints, loopStart, b->size(), audioSampleRate);
    rebuildSliceAnalysis();
}

void BeatSlicer::setSliceAlgorithm(int algorithm) {
    if (algorithm < 0 || algorithm >= NUM_SLICE_ALGORITHMS)
        algorithm = SLICE_ALGORITHM_PITCH_AND_HITS;
    if (algorithm == sliceAlgorithm)
        return;
    sliceAlgorithm = algorithm;
    // Different boundaries mean different slices, so the loop is sliced again (this
    // also discards any slices and pitch bars edited by hand).
    autoDetectSlices();
}

void BeatSlicer::rebuildSliceAnalysis() {
    detectedPitches.assign(slicePoints.size(), 0.f);
    automaticDegrees.assign(slicePoints.size(), 0);
    manualDegrees.assign(slicePoints.size(), 0);
    pitchRatios.assign(slicePoints.size(), 1.f);

    for (size_t i = 0; i < slicePoints.size(); ++i)
        analyseSlice(i);

    updatePitchRatios();
    if (currentSlice >= slicePoints.size())
        currentSlice = slicePoints.empty() ? 0 : slicePoints.size() - 1;
}

float BeatSlicer::detectPitch(const std::vector<float>& buffer, size_t start, size_t end, double sampleRate) const {
    if (sampleRate <= 0.0 || end <= start + 64)
        return 0.f;

    size_t length = end - start;
    size_t n = std::min<size_t>(length, 8192);
    size_t offset = start + (length > n ? (length - n) / 2 : 0);

    std::vector<float> x(n);
    double mean = 0.0;
    for (size_t i = 0; i < n; ++i)
        mean += buffer[offset + i];
    mean /= double(n);

    double rms = 0.0;
    for (size_t i = 0; i < n; ++i) {
        x[i] = float(buffer[offset + i] - mean);
        rms += double(x[i]) * double(x[i]);
    }
    rms = std::sqrt(rms / double(n));
    if (rms < .0025)
        return 0.f;

    // The pitch is found with the shared normalised-autocorrelation core (see
    // estimatePitchNccf above for why it takes the first strong peak and ignores
    // the edges of the search range).  40 Hz .. 1200 Hz is the range a slice can be
    // retuned from; 0.52 is how well a peak has to score to count as "pitched".
    PitchScratch scratch;
    return estimatePitchNccf(x.data(), n, sampleRate, 40.0, 1200.0, 0.52f, scratch);
}

int BeatSlicer::nearestDegreeForPitch(float pitch) const {
    if (pitch <= 0.f || scaleCents.size() < 2)
        return 0;

    const int count = int(scaleCents.size() - 1);
    const double period = scaleCents.back();
    const double cents = 1200.0 * std::log2(double(pitch) / 440.0);
    const int octave = int(std::floor(cents / period));
    const double wrapped = wrapCents(cents - octave * period, period);

    // Candidates are degree 0 .. count, where "degree count" is the root of the NEXT
    // period (scaleCents[count] is the period itself).  Without it, a pitch just
    // below a period boundary - say 10 cents flat of A in 12-TET - was matched to the
    // root of the period it is leaving, a whole octave away.
    double bestDistance = std::numeric_limits<double>::max();
    int best = 0;
    for (int i = 0; i <= count; ++i) {
        double d = std::fabs(scaleCents[size_t(i)] - wrapped);
        if (d < bestDistance) {
            bestDistance = d;
            best = i;
        }
    }
    return octave * count + best;
}

int BeatSlicer::degreeForPitch(float pitch) const {
    if (scaleCents.size() < 2)
        return 0;
    return nearestDegreeForPitch(pitch);
}

float BeatSlicer::frequencyForDegree(int degree) const {
    if (scaleCents.size() < 2)
        return 440.f;
    const int count = int(scaleCents.size() - 1);
    int octave = int(std::floor(double(degree) / double(count)));
    int index = degree - octave * count;
    if (index < 0) {
        index += count;
        --octave;
    }
    double cents = double(octave) * scaleCents.back() + scaleCents[size_t(index)];
    return float(440.0 * centsToRatio(cents));
}

void BeatSlicer::analyseSlice(size_t index) {
    std::shared_ptr<DominicStudio::AudioData> audio = std::atomic_load(&audioData);
    const std::vector<float>* b = audio ? &audio->left : &recordingLeft;
    if (!b || index >= slicePoints.size())
        return;

    float pitch = detectPitch(*b, getSliceStart(index), getSliceEnd(index), audioSampleRate);
    detectedPitches[index] = pitch;
    automaticDegrees[index] = degreeForPitch(pitch);
    manualDegrees[index] = automaticDegrees[index];
}

// How far slice `index` is retuned from the way it was recorded, as a frequency
// ratio.  This is the number the audio thread plays with, so it is also where the
// limits are applied.
float BeatSlicer::pitchRatioForSlice(size_t index) const {
    if (index >= manualDegrees.size() || index >= detectedPitches.size() || index >= automaticDegrees.size())
        return 1.f;

    double ratio = 1.0;
    const double target = double(frequencyForDegree(manualDegrees[index]));
    if (detectedPitches[index] > 0.f) {
        // A pitched slice is moved to the frequency of its bar.
        ratio = target / double(detectedPitches[index]);
    }
    else {
        // No pitch was found (drums, noise, very short slices), so there is no
        // recorded pitch to measure from.  The bar then means "transpose by the
        // distance I have moved it": the ratio is taken from where the bar started
        // (its automatic degree), and a bar that has not been moved plays unchanged.
        const double home = double(frequencyForDegree(automaticDegrees[index]));
        ratio = home > 0.0 ? target / home : 1.0;
    }
    if (!(ratio > 0.0))
        return 1.f;
    return math::clamp(float(ratio), kMinPitchRatio, kMaxPitchRatio);
}

// The ratios are rewritten in place, one element at a time.  (They used to be
// reset to 1.0 and refilled, so the audio thread could read the placeholder 1.0 in
// the middle of a drag.)  Only a change in the NUMBER of slices resizes the vector.
void BeatSlicer::updatePitchRatios() {
    if (pitchRatios.size() != slicePoints.size())
        pitchRatios.resize(slicePoints.size(), 1.f);
    for (size_t i = 0; i < slicePoints.size(); ++i)
        pitchRatios[i] = pitchRatioForSlice(i);
}

void BeatSlicer::addSlice(size_t samplePosition) {
    std::shared_ptr<DominicStudio::AudioData> audio = std::atomic_load(&audioData);
    size_t total = audio ? audio->left.size() : recordingLeft.size();
    // Nothing may be added at or before the first slice: the loop always starts at
    // the first transient (slice 0), and the lead-in before it is not part of the loop.
    if (total < 2 || slicePoints.empty() || samplePosition <= slicePoints.front() || samplePosition >= total - 1)
        return;

    if (std::find(slicePoints.begin(), slicePoints.end(), samplePosition) != slicePoints.end())
        return;

    std::vector<size_t>::iterator it = std::lower_bound(slicePoints.begin(), slicePoints.end(), samplePosition);
    size_t index = size_t(it - slicePoints.begin());

    // The slice being cut in two is index - 1.  If the user has retuned it, remember
    // by how much, so the cut does not undo that edit.
    int cutManual = 0;
    int cutOffset = 0;
    if (index > 0 && index - 1 < manualDegrees.size() && index - 1 < automaticDegrees.size()) {
        cutManual = manualDegrees[index - 1];
        cutOffset = manualDegrees[index - 1] - automaticDegrees[index - 1];
    }

    slicePoints.insert(it, samplePosition);
    detectedPitches.insert(detectedPitches.begin() + std::min(index, detectedPitches.size()), 0.f);
    automaticDegrees.insert(automaticDegrees.begin() + std::min(index, automaticDegrees.size()), 0);
    manualDegrees.insert(manualDegrees.begin() + std::min(index, manualDegrees.size()), 0);
    pitchRatios.insert(pitchRatios.begin() + std::min(index, pitchRatios.size()), 1.f);
    analyseSlice(index);
    if (index > 0)
        analyseSlice(index - 1);
    // analyseSlice() puts every bar back on its automatic degree.  Keep a retune the
    // user made: the front half stays exactly where it was, and the new back half
    // sits the same distance from ITS detected pitch.
    if (cutOffset != 0 && index > 0 && index < manualDegrees.size()) {
        manualDegrees[index - 1] = cutManual;
        manualDegrees[index] = automaticDegrees[index] + cutOffset;
    }
    updatePitchRatios();
}

void BeatSlicer::removeSlice(size_t index) {
    if (index >= slicePoints.size() || index == 0 || slicePoints.size() <= 1)
        return;

    slicePoints.erase(slicePoints.begin() + index);
    if (index < detectedPitches.size()) detectedPitches.erase(detectedPitches.begin() + index);
    if (index < automaticDegrees.size()) automaticDegrees.erase(automaticDegrees.begin() + index);
    if (index < manualDegrees.size()) manualDegrees.erase(manualDegrees.begin() + index);
    if (index < pitchRatios.size()) pitchRatios.erase(pitchRatios.begin() + index);
    if (currentSlice >= slicePoints.size())
        currentSlice = slicePoints.size() - 1;
    updatePitchRatios();
}

size_t BeatSlicer::sliceAtX(float x, float width) const {
    if (slicePoints.empty() || width <= 0.f)
        return 0;
    std::shared_ptr<DominicStudio::AudioData> audio = std::atomic_load(&audioData);
    size_t total = audio ? audio->left.size() : recordingLeft.size();
    if (total == 0)
        return 0;
    size_t sample = size_t(math::clamp(x / width, 0.f, 0.999999f) * float(total));
    std::vector<size_t>::const_iterator it = std::upper_bound(slicePoints.begin(), slicePoints.end(), sample);
    if (it == slicePoints.begin())
        return 0;
    return std::min(slicePoints.size() - 1, size_t(it - slicePoints.begin() - 1));
}

size_t BeatSlicer::sampleAtX(float x, float width) const {
    if (width <= 0.f)
        return 0;
    std::shared_ptr<DominicStudio::AudioData> audio = std::atomic_load(&audioData);
    size_t total = audio ? audio->left.size() : recordingLeft.size();
    if (total < 2)
        return 0;
    float normal = math::clamp(x / width, 0.f, 0.999999f);
    return size_t(normal * float(total - 1));
}

int BeatSlicer::sliceBoundaryAtX(float x, float width, float tolerancePx) const {
    if (slicePoints.size() < 2 || width <= 0.f)
        return -1;
    std::shared_ptr<DominicStudio::AudioData> audio = std::atomic_load(&audioData);
    size_t total = audio ? audio->left.size() : recordingLeft.size();
    if (total < 2)
        return -1;

    float target = math::clamp(x, 0.f, width);
    int best = -1;
    float bestDistance = tolerancePx;
    for (size_t i = 1; i < slicePoints.size(); ++i) {
        float bx = float(double(slicePoints[i]) / double(total) * double(width));
        float distance = std::fabs(target - bx);
        if (distance <= bestDistance) {
            bestDistance = distance;
            best = int(i);
        }
    }
    return best;
}

void BeatSlicer::setManualDegree(size_t index, int degree) {
    if (index >= manualDegrees.size())
        return;
    manualDegrees[index] = degree;
    // Only this slice's ratio changes, so only this one is rewritten.
    if (index < pitchRatios.size())
        pitchRatios[index] = pitchRatioForSlice(index);
    else
        updatePitchRatios();
}

void BeatSlicer::selectSlice(size_t index) {
    const size_t count = getSliceCount();
    if (count == 0)
        return;
    index = std::min(index, count - 1);
    currentSlice = index;
    displaySlice = index;
    // With nothing patched into the slice CV input the Slice knob is what selects the
    // slice, so move it (the inverse of getSliceForChannel()).  When a CV is patched
    // the CV decides and the knob is left alone.
    if (count > 1 && !inputs[SLICE_INPUT_INPUT].isConnected())
        params[SLICE_KNOB_PARAM].setValue(float(index) / float(count - 1));
}

size_t BeatSlicer::sliceToShow(size_t fallback) const {
    const int dragging = dragSlice;
    return (dragging >= 0 && size_t(dragging) < getSliceCount()) ? size_t(dragging) : fallback;
}

void BeatSlicer::startSlice(size_t index, int direction) {
    if (slicePoints.empty())
        return;
    playbackSlice = std::min(index, slicePoints.size() - 1);
    currentSlice = playbackSlice;
    playbackDirection = direction >= 0 ? 1 : -1;
    playbackTime = 0.0;
    playbackActive = true;
}

void BeatSlicer::stopPlayback() {
    playbackActive = false;
    playbackGateHeld = false;
    playbackTime = 0.0;
    displayProgress = 0.f;
    displayPlayhead = -1.f;
}

// Which slice does the slice knob / slice CV select?  0 V = first slice,
// 10 V = last slice, linear in between (see getSliceVoltage()).  A polyphonic
// slice CV gives each channel its own slice; a monophonic one drives them all.
int BeatSlicer::getSliceForChannel(int channel) {
    const size_t count = getSliceCount();
    if (!count)
        return 0;

    float cv = params[SLICE_KNOB_PARAM].getValue();
    if (inputs[SLICE_INPUT_INPUT].isConnected()) {
        const int c = channel < inputs[SLICE_INPUT_INPUT].getChannels() ? channel : 0;
        cv = inputs[SLICE_INPUT_INPUT].getVoltage(c) / 10.f;
    }
    cv = math::clamp(cv, 0.f, 1.f);
    return math::clamp(int(std::lround(cv * float(count - 1))), 0, int(count - 1));
}

int BeatSlicer::getSelectedSliceFromInputs() {
    return getSliceForChannel(0);
}

int BeatSlicer::getMode() {
    float mode = params[MODE_SWITCH_PARAM].getValue();
    if (inputs[MODE_INPUT_INPUT].isConnected())
        mode += inputs[MODE_INPUT_INPUT].getVoltage() / 5.f;
    return math::clamp(int(std::lround(mode)), 0, 2);
}

float BeatSlicer::getStretchRatio() {
    float c = params[STRETCH_KNOB_PARAM].getValue();
    if (inputs[STRETCH_INPUT_INPUT].isConnected())
        c += inputs[STRETCH_INPUT_INPUT].getVoltage() / 10.f;
    c = math::clamp(c, -1.f, 1.f);

    // Centre = normal. Positive = longer/slower. Negative = shorter/faster until
    // the full-negative endpoint, which is reserved for reverse playback.
    if (c >= 0.f)
        return 1.f + c;
    if (c > -0.95f)
        return std::max(.25f, 1.f + c);
    return 1.f;
}

float BeatSlicer::getEnvelope() {
    float env = params[ENV_KNOB_PARAM].getValue();
    if (inputs[ENV_INPUT_INPUT].isConnected())
        env *= math::clamp(inputs[ENV_INPUT_INPUT].getVoltage() / 10.f, 0.f, 1.f);
    return math::clamp(env, 0.f, 1.f);
}

// Granular pitch / time playback of one slice.
//
// periodSamples is the length of one cycle of the slice's detected pitch, in source
// samples (0 = no pitch known).  It matters whenever the sound is pitch-shifted or
// stretched, because of this:
//
//   Every grain plays its piece of the slice at the new speed, and neighbouring
//   grains overlap and are cross-faded.  Grain g+1 starts hop*(1 - pitchRatio*
//   stretchRatio) source samples "out of step" with grain g, which is a fraction
//   of a cycle of the tone.  If the two grains are out of phase, the cross-fade
//   drags the output back towards the ORIGINAL pitch: a shift smaller than about
//   half a cycle per hop (roughly sr/hop = 80 Hz of shift at 48 kHz) was simply not
//   heard, and bigger ones landed on multiples of 80 Hz instead of the bar's
//   pitch.  Moving a bar on one slice changed the sound and on the next did nothing.
//
//   The cure is to slide each grain's source position by up to half a cycle so
//   its neighbour starts in phase with it.  The slide is a closed-form function of
//   the grain number, so this function can stay stateless.
float BeatSlicer::renderGranular(const std::vector<float>& buffer, size_t sliceStart, size_t sliceEnd,
                                 double outputSample, double pitchRatio, double stretchRatio,
                                 int direction, double periodSamples) const {
    if (buffer.empty() || sliceEnd <= sliceStart + 2 || pitchRatio <= 0.0 || stretchRatio <= 0.0)
        return 0.f;

    const double grain = std::max(128.0, std::min(2048.0, audioSampleRate * .025));
    const double hop = grain * .5;
    const double outGrain = grain * stretchRatio;
    const double outHop = hop * stretchRatio;
    const double sourceStart = direction > 0 ? double(sliceStart) : double(sliceEnd - 1);
    const double sourceLimit = direction > 0 ? double(sliceEnd - 1) : double(sliceStart);
    // Source samples by which each grain drifts out of step with the one before it.
    const double driftPerGrain = hop * (1.0 - pitchRatio * stretchRatio);

    if (outputSample < 0.0)
        return 0.f;

    long baseGrain = long(std::floor(outputSample / outHop));
    double sum = 0.0;
    double weight = 0.0;

    // Two neighbouring grains are sufficient with 50% Hann overlap.
    for (long g = std::max<long>(0, baseGrain - 1); g <= baseGrain + 1; ++g) {
        double grainStartOut = double(g) * outHop;
        double local = outputSample - grainStartOut;
        if (local < 0.0 || local >= outGrain)
            continue;

        double phase = local / outGrain;
        double window = 0.5 - 0.5 * std::cos(2.0 * 3.14159265358979323846 * phase);
        double grainCenterOut = grainStartOut + outGrain * 0.5;
        // Slide the grain by the whole-cycle remainder of its accumulated drift, so
        // it stays within half a cycle of where time puts it and in phase with its
        // neighbours.  No slide at all when the pitch is unknown or nothing drifts.
        double alignment = 0.0;
        if (periodSamples > 1.0) {
            const double drift = double(g) * driftPerGrain;
            alignment = periodSamples * std::round(drift / periodSamples) - drift;
        }
        double sourceCenter = sourceStart + double(direction) * (grainCenterOut / stretchRatio + alignment);
        double localCentered = local - outGrain * 0.5;
        double source = sourceCenter + double(direction) * (localCentered * pitchRatio);

        bool valid = direction > 0 ? source < sourceLimit : source > sourceLimit;
        if (!valid)
            continue;
        sum += double(lerpSample(buffer, source)) * window;
        weight += window;
    }

    return weight > 1e-6 ? float(sum / weight) : 0.f;
}

void BeatSlicer::process(const ProcessArgs& args) {
    // Record button and external record trigger are edge triggered.
    float buttonSignal = params[RECORD_BUTTON_PARAM].getValue() > .5f ? 10.f : 0.f;
    if (recordButtonTrigger.process(buttonSignal)) {
        if (recording) stopRecording();
        else startRecording(args.sampleRate);
    }
    if (inputs[RECORD_INPUT_INPUT].isConnected() && recordInputTrigger.process(inputs[RECORD_INPUT_INPUT].getVoltage())) {
        if (recording) stopRecording();
        else startRecording(args.sampleRate);
    }

    if (recording) {
        if (recordingLeft.size() < maxRecordSamples) {
            float left = inputs[AUDIO_INPUT_LEFT_INPUT].isConnected() ? inputs[AUDIO_INPUT_LEFT_INPUT].getVoltage() / 10.f : 0.f;
            float right = inputs[AUDIO_INPUT_RIGHT_INPUT].isConnected() ? inputs[AUDIO_INPUT_RIGHT_INPUT].getVoltage() / 10.f : left;
            recordingLeft.push_back(clampAudio(left));
            recordingRight.push_back(clampAudio(right));
        }
        else {
            stopRecording();
        }
        outputs[AUDIO_OUTPUT_LEFT_OUTPUT].setVoltage(0.f);
        outputs[AUDIO_OUTPUT_RIGHT_OUTPUT].setVoltage(0.f);
        displayPlayhead = -1.f;
        return;
    }

    std::shared_ptr<DominicStudio::AudioData> audio = std::atomic_load(&audioData);
    if (!audio || audio->left.empty() || slicePoints.empty()) {
        outputs[AUDIO_OUTPUT_LEFT_OUTPUT].setVoltage(0.f);
        outputs[AUDIO_OUTPUT_RIGHT_OUTPUT].setVoltage(0.f);
        displayPlayhead = -1.f;
        pendingStart = false;
        return;
    }

    // The slice the knob / slice CV (channel 0) currently points at.  While idle
    // this is what the display shows.
    currentSlice = size_t(getSliceForChannel(0));

    // ---- Trigger and gate edges ---------------------------------------------
    //
    // An edge does NOT read the slice CV immediately.  Rack delivers every cable
    // value one sample after it was produced, so when one clock drives both a
    // sequencer and this module, our trigger arrives one sample BEFORE the
    // sequencer's new CV does.  Reading the CV at the edge therefore plays the
    // PREVIOUS step - the sequence only seems to register once it has already
    // moved on.  Instead an edge arms a short countdown (kSliceCvSettleSeconds)
    // and the slice is chosen from whatever the CV has settled to by then.
    const int settleSamples = std::max(1, int(args.sampleRate * kSliceCvSettleSeconds));
    auto armStart = [&](int channel, bool fromGate) {
        pendingFromGate = (pendingStart && pendingFromGate) || fromGate;
        if (!pendingStart) {
            pendingStart = true;
            pendingDelay = settleSamples;
        }
        pendingChannel = channel;
    };

    int triggerChannels = inputs[TRIGGER_INPUT_INPUT].isConnected() ? inputs[TRIGGER_INPUT_INPUT].getChannels() : 0;
    if (int(previousTriggerStates.size()) != triggerChannels)
        previousTriggerStates.assign(size_t(triggerChannels), false);
    for (int c = 0; c < triggerChannels; ++c) {
        bool high = inputs[TRIGGER_INPUT_INPUT].getVoltage(c) > 1.f;
        if (high && !previousTriggerStates[size_t(c)])
            armStart(c, false);
        previousTriggerStates[size_t(c)] = high;
    }

    int gateChannels = inputs[GATE_INPUT_INPUT].isConnected() ? inputs[GATE_INPUT_INPUT].getChannels() : 0;
    if (int(previousGateStates.size()) != gateChannels)
        previousGateStates.assign(size_t(gateChannels), false);
    bool anyGate = false;
    for (int c = 0; c < gateChannels; ++c) {
        bool high = inputs[GATE_INPUT_INPUT].getVoltage(c) > 1.f;
        anyGate = anyGate || high;
        if (high && !previousGateStates[size_t(c)])
            armStart(c, true);
        previousGateStates[size_t(c)] = high;
    }

    // Releasing the gate that started a slice ends it - but only in the looping
    // modes (Repeat, Ping pong).  A One-shot slice always plays to its end, so
    // a short sequencer gate no longer chops the slice off.
    if (playbackGateHeld && !anyGate && getMode() != 0)
        stopPlayback();

    // Countdown finished: choose the slice from the settled CV and start it.
    if (pendingStart && --pendingDelay <= 0) {
        pendingStart = false;
        startSlice(size_t(getSliceForChannel(pendingChannel)));
        playbackGateHeld = pendingFromGate && anyGate;
    }

    // The display only needs ~60 updates a second, so don't publish every sample.
    const bool publishNow = (args.frame & 63) == 0;

    if (!playbackActive) {
        outputs[AUDIO_OUTPUT_LEFT_OUTPUT].setVoltage(0.f);
        outputs[AUDIO_OUTPUT_RIGHT_OUTPUT].setVoltage(0.f);
        displayPlayhead = -1.f;
        if (publishNow)
            publishDisplay(sliceToShow(currentSlice));
        return;
    }

    size_t a = getSliceStart(playbackSlice);
    size_t z = getSliceEnd(playbackSlice);
    if (z <= a + 2) {
        stopPlayback();
        outputs[AUDIO_OUTPUT_LEFT_OUTPUT].setVoltage(0.f);
        outputs[AUDIO_OUTPUT_RIGHT_OUTPUT].setVoltage(0.f);
        return;
    }

    float pitchRatio = playbackSlice < pitchRatios.size() ? pitchRatios[playbackSlice] : 1.f;
    pitchRatio = math::clamp(pitchRatio, kMinPitchRatio, kMaxPitchRatio);
    // One cycle of the slice's detected pitch, in source samples; it lets the
    // granular engine keep its grains in phase (see renderGranular).  0 = unpitched.
    const float detectedHz = playbackSlice < detectedPitches.size() ? detectedPitches[playbackSlice] : 0.f;
    const double periodSamples = detectedHz > 0.f ? audioSampleRate / double(detectedHz) : 0.0;
    float stretchControl = params[STRETCH_KNOB_PARAM].getValue();
    if (inputs[STRETCH_INPUT_INPUT].isConnected())
        stretchControl += inputs[STRETCH_INPUT_INPUT].getVoltage() / 10.f;
    stretchControl = math::clamp(stretchControl, -1.f, 1.f);
    float stretchRatio = getStretchRatio();
    int direction = playbackDirection * (stretchControl < -.95f ? -1 : 1);

    float left = renderGranular(audio->left, a, z, playbackTime, pitchRatio, stretchRatio, direction, periodSamples);
    float right = renderGranular(audio->right, a, z, playbackTime, pitchRatio, stretchRatio, direction, periodSamples);

    // Envelope: a small crossfade at each end. At maximum, the whole slice is a
    // triangle; CV can dynamically shorten the envelope.
    float envAmount = getEnvelope();
    double outputLength = double(z - a) * stretchRatio;
    double fade = std::max(32.0, outputLength * (0.002 + .18 * envAmount));
    double remaining = outputLength - playbackTime;
    float gain = 1.f;
    if (fade > 1.0) {
        gain = float(std::min(1.0, playbackTime / fade));
        gain *= float(std::min(1.0, remaining / fade));
    }

    outputs[AUDIO_OUTPUT_LEFT_OUTPUT].setVoltage(left * gain * 10.f);
    outputs[AUDIO_OUTPUT_RIGHT_OUTPUT].setVoltage(right * gain * 10.f);

    playbackTime += 1.0;
    bool ended = playbackTime >= outputLength;
    if (ended) {
        int mode = getMode();
        if (mode == 0) {
            stopPlayback();
        }
        else if (mode == 1) {
            playbackTime = 0.0;
        }
        else {
            playbackDirection = -playbackDirection;
            playbackTime = 0.0;
        }
    }

    if (!playbackActive) {
        // A one-shot slice just ended.
        displayProgress = 0.f;
        displayPlayhead = -1.f;
        if (publishNow)
            publishDisplay(sliceToShow(currentSlice));
        return;
    }

    // Where is the playhead?  `progress` is how far through the playing slice we
    // are (0..1).  The display needs a position in the WHOLE loop, so place it
    // inside the playing slice - at that slice's left edge when it starts, moving
    // right (or left when playing in reverse).
    const double progress = math::clamp(float(playbackTime / std::max(1.0, outputLength)), 0.f, 1.f);
    const int directionNow = playbackDirection * (stretchControl < -.95f ? -1 : 1);
    const double sliceFraction = directionNow > 0 ? progress : 1.0 - progress;
    const double playheadSample = double(a) + sliceFraction * double(z - a);
    displayProgress = float(progress);
    displayPlayhead = float(playheadSample / double(audio->left.size()));

    if (publishNow)
        publishDisplay(sliceToShow(playbackSlice));
}

// The algorithm is saved by name rather than by number, so a patch stays readable and
// stays correct if the list of algorithms ever changes.
static const char* sliceAlgorithmKey(int algorithm) {
    return algorithm == BeatSlicer::SLICE_ALGORITHM_TRANSIENTS ? "transients" : "pitchAndHits";
}

static bool sliceAlgorithmFromKey(const char* key, int* algorithm) {
    if (!key)
        return false;
    if (std::string(key) == "pitchAndHits") {
        *algorithm = BeatSlicer::SLICE_ALGORITHM_PITCH_AND_HITS;
        return true;
    }
    if (std::string(key) == "transients") {
        *algorithm = BeatSlicer::SLICE_ALGORITHM_TRANSIENTS;
        return true;
    }
    return false;
}

json_t* BeatSlicer::dataToJson() {
    json_t* root = json_object();
    json_object_set_new(root, "sliceAlgorithm", json_string(sliceAlgorithmKey(sliceAlgorithm)));
    json_object_set_new(root, "audioPath", json_string(currentAudioFile.c_str()));
    json_object_set_new(root, "scaleName", json_string(scaleName.c_str()));
    json_object_set_new(root, "currentScale", json_string(currentScale.c_str()));
    json_object_set_new(root, "scaleFilePath", json_string(scaleFilePath.c_str()));

    json_t* slices = json_array();
    for (size_t p : slicePoints)
        json_array_append_new(slices, json_integer(json_int_t(p)));
    json_object_set_new(root, "slicePoints", slices);

    json_t* degrees = json_array();
    for (int d : manualDegrees)
        json_array_append_new(degrees, json_integer(d));
    json_object_set_new(root, "manualDegrees", degrees);
    return root;
}

void BeatSlicer::dataFromJson(json_t* root) {
    // This has to be known before the audio is loaded, because loading slices the audio.
    // A patch saved before the algorithm could be chosen has slices that were all made
    // by "All transients", so it keeps that: its saved slices are restored below either
    // way, and this way "Re-detect slices and pitches" gives it what it had.  Patches
    // without saved slices, and new modules, use the default.
    json_t* algorithmJ = json_object_get(root, "sliceAlgorithm");
    if (algorithmJ && json_is_string(algorithmJ)) {
        if (!sliceAlgorithmFromKey(json_string_value(algorithmJ), &sliceAlgorithm))
            sliceAlgorithm = SLICE_ALGORITHM_PITCH_AND_HITS;
    }
    else if (json_object_get(root, "slicePoints")) {
        sliceAlgorithm = SLICE_ALGORITHM_TRANSIENTS;
    }

    json_t* scaleJ = json_object_get(root, "currentScale");
    if (scaleJ && json_is_string(scaleJ)) currentScale = json_string_value(scaleJ);
    json_t* nameJ = json_object_get(root, "scaleName");
    if (nameJ && json_is_string(nameJ)) scaleName = json_string_value(nameJ);
    json_t* scalePathJ = json_object_get(root, "scaleFilePath");
    if (scalePathJ && json_is_string(scalePathJ)) scaleFilePath = json_string_value(scalePathJ);

    // Re-open the persisted tuning file when the patch is restored.  Older patches
    // without scaleFilePath continue to use their saved name for display but retain
    // the built-in 12TET interval table.
    if (!scaleFilePath.empty()) {
        std::string scaleError;
        std::string loadedName;
        std::vector<double> loadedCents;
        std::string ext = extensionLower(scaleFilePath);
        bool ok = false;
        if (ext == "scl")
            ok = DominicStudio::loadScala(scaleFilePath, &loadedName, &loadedCents, &scaleError);
        else if (ext == "tun")
            ok = DominicStudio::loadTun(scaleFilePath, &loadedName, &loadedCents, &scaleError);
        if (ok && loadedCents.size() >= 2) {
            scaleCents = loadedCents;
            if (!loadedName.empty())
                scaleName = loadedName;
            currentScale = scaleName;
        }
        else {
            WARN("beatSlicer: could not restore tuning %s: %s", scaleFilePath.c_str(), scaleError.c_str());
        }
    }

    json_t* pathJ = json_object_get(root, "audioPath");
    if (pathJ && json_is_string(pathJ) && *json_string_value(pathJ)) {
        loadAudioFile(json_string_value(pathJ));

        json_t* slicesJ = json_object_get(root, "slicePoints");
        if (slicesJ && json_is_array(slicesJ) && json_array_size(slicesJ) > 0) {
            std::shared_ptr<DominicStudio::AudioData> audio = std::atomic_load(&audioData);
            size_t total = audio ? audio->left.size() : 0;
            std::vector<size_t> restored;
            for (size_t i = 0; i < json_array_size(slicesJ); ++i) {
                json_t* v = json_array_get(slicesJ, i);
                if (json_is_integer(v)) {
                    size_t p = size_t(std::max<json_int_t>(0, json_integer_value(v)));
                    if (p < total)
                        restored.push_back(p);
                }
            }

            // Degrees are stored per slice, so read them before the slice list is
            // trimmed below and keep them in step with it.
            std::vector<int> restoredDegrees;
            json_t* degreesJ = json_object_get(root, "manualDegrees");
            if (degreesJ && json_is_array(degreesJ)) {
                for (size_t i = 0; i < json_array_size(degreesJ); ++i) {
                    json_t* d = json_array_get(degreesJ, i);
                    restoredDegrees.push_back(json_is_integer(d) ? int(json_integer_value(d)) : 0);
                }
            }

            // Patches saved before the first-transient rule have a slice 0 that
            // starts at sample 0 and holds the lead-in silence.  Apply the rule to
            // them too: drop slices that only contain lead-in and start the first
            // remaining slice at the first transient.
            if (audio && !restored.empty()) {
                trimLeadIn(restored, &restoredDegrees,
                           findFirstTransient(audio->left, audio->sampleRate),
                           size_t(audio->sampleRate * 0.025));
                slicePoints = restored;
                rebuildSliceAnalysis();
                size_t n = std::min(slicePoints.size(), restoredDegrees.size());
                for (size_t i = 0; i < n; ++i)
                    manualDegrees[i] = restoredDegrees[i];
                updatePitchRatios();
            }
        }
    }
}

BeatSlicerWidget::BeatSlicerWidget(BeatSlicer* module) {
    setModule(module);
    setPanel(APP->window->loadSvg(asset::plugin(pluginInstance, "res/beatSlicer.svg")));

    // Rack's usual four screws, one in each corner.  Each one fills a 15 px
    // (5.08 mm) grid cell at the edge of the panel, which is the position the
    // Rack plugin template uses.  The corner cells are empty on this panel: the
    // nearest artwork is the left-hand jacks and the display plate, which both
    // start further in than the screw cells end.
    addChild(createWidget<ScrewSilver>(Vec(RACK_GRID_WIDTH, 0)));
    addChild(createWidget<ScrewSilver>(Vec(box.size.x - 2 * RACK_GRID_WIDTH, 0)));
    addChild(createWidget<ScrewSilver>(Vec(RACK_GRID_WIDTH, RACK_GRID_HEIGHT - RACK_GRID_WIDTH)));
    addChild(createWidget<ScrewSilver>(Vec(box.size.x - 2 * RACK_GRID_WIDTH, RACK_GRID_HEIGHT - RACK_GRID_WIDTH)));

    // Every position below is the CENTRE of the matching circle/rectangle in the
    // SVG's "components" layer (mm).  The *Centered helpers are essential: the
    // plain createInput()/createOutput() helpers place the widget's TOP-LEFT
    // corner at the given point, which pushed every jack about 4 mm right and
    // down from its artwork.
    addInput(createInputCentered<PJ301MPort>(mm2px(Vec(16.037f, 19.543f)), module, BeatSlicer::AUDIO_INPUT_LEFT_INPUT));
    addInput(createInputCentered<PJ301MPort>(mm2px(Vec(24.574f, 19.523f)), module, BeatSlicer::AUDIO_INPUT_RIGHT_INPUT));
    addInput(createInputCentered<PJ301MPort>(mm2px(Vec(42.221f, 19.716f)), module, BeatSlicer::GATE_INPUT_INPUT));
    addInput(createInputCentered<PJ301MPort>(mm2px(Vec(51.480f, 19.698f)), module, BeatSlicer::TRIGGER_INPUT_INPUT));

    addParam(createParamCentered<LEDButton>(mm2px(Vec(16.891f, 42.893f)), module, BeatSlicer::RECORD_BUTTON_PARAM));
    addChild(createLightCentered<LargeLight<RedLight>>(mm2px(Vec(30.313f, 38.219f)), module, BeatSlicer::RECORD_LIGHT_LIGHT));
    addInput(createInputCentered<PJ301MPort>(mm2px(Vec(30.138f, 45.412f)), module, BeatSlicer::RECORD_INPUT_INPUT));

    addParam(createParamCentered<RoundBlackKnob>(mm2px(Vec(53.900f, 40.494f)), module, BeatSlicer::ENV_KNOB_PARAM));
    addInput(createInputCentered<PJ301MPort>(mm2px(Vec(41.880f, 40.500f)), module, BeatSlicer::ENV_INPUT_INPUT));

    addParam(createParamCentered<RoundBlackKnob>(mm2px(Vec(43.002f, 68.572f)), module, BeatSlicer::SLICE_KNOB_PARAM));
    addInput(createInputCentered<PJ301MPort>(mm2px(Vec(25.400f, 66.113f)), module, BeatSlicer::SLICE_INPUT_INPUT));

    addParam(createParamCentered<CKSSThreeHorizontal>(mm2px(Vec(16.669f, 85.459f)), module, BeatSlicer::MODE_SWITCH_PARAM));
    addInput(createInputCentered<PJ301MPort>(mm2px(Vec(34.326f, 85.518f)), module, BeatSlicer::MODE_INPUT_INPUT));

    addParam(createParamCentered<RoundBlackKnob>(mm2px(Vec(26.251f, 110.545f)), module, BeatSlicer::STRETCH_KNOB_PARAM));
    addInput(createInputCentered<PJ301MPort>(mm2px(Vec(14.347f, 110.229f)), module, BeatSlicer::STRETCH_INPUT_INPUT));
    addOutput(createOutputCentered<PJ301MPort>(mm2px(Vec(44.598f, 110.418f)), module, BeatSlicer::AUDIO_OUTPUT_LEFT_OUTPUT));
    addOutput(createOutputCentered<PJ301MPort>(mm2px(Vec(53.820f, 110.470f)), module, BeatSlicer::AUDIO_OUTPUT_RIGHT_OUTPUT));

    // The painted yellow plate in the SVG is 167.2425 x 110.4064 mm at
    // (66.8149, 8.4511).  The display sits in the middle of it with an even
    // 3.2 mm bezel on all four sides (the old numbers left 3.5 / 2.7 mm at the
    // left / right and 3.6 / 3.9 mm at the top / bottom).
    display = new BSLedDisplay;
    display->module = module;
    display->box.pos = mm2px(Vec(70.0149f, 11.6511f));
    display->box.size = mm2px(Vec(160.8425f, 104.0064f));
    addChild(display);
}

void BeatSlicerWidget::step() {
    ModuleWidget::step();
    if (!module || !display)
        return;

    BeatSlicer* slicer = dynamic_cast<BeatSlicer*>(module);
    if (!slicer)
        return;

    std::shared_ptr<DominicStudio::AudioData> audio = std::atomic_load(&slicer->audioData);
    const std::vector<float>* b = audio ? &audio->left : &slicer->recordingLeft;
    if (b && !b->empty())
        display->generateWaveformPoints(*b, slicer->slicePoints);
}

void BeatSlicerWidget::appendContextMenu(rack::ui::Menu* menu) {
    BeatSlicer* module = dynamic_cast<BeatSlicer*>(this->module);
    menu->addChild(new rack::ui::MenuSeparator);
    menu->addChild(createMenuLabel("beatSlicer"));

    menu->addChild(createMenuItem("Import WAV", "", [module]() {
        osdialog_filters* filters = osdialog_filters_parse("WAV files:wav,wave");
        char* path = osdialog_file(OSDIALOG_OPEN, NULL, NULL, filters);
        if (path) {
            if (module)
                module->loadAudioFile(path);
            std::free(path);
        }
        osdialog_filters_free(filters);
    }));

    menu->addChild(createMenuItem("Import Scala / TUN", "", [module]() {
        osdialog_filters* filters = osdialog_filters_parse("Tuning files:scl,tun");
        char* path = osdialog_file(OSDIALOG_OPEN, NULL, NULL, filters);
        if (path) {
            if (module)
                module->importScaleFile(path);
            std::free(path);
        }
        osdialog_filters_free(filters);
    }));

    // How the loop is cut into slices.  Choosing a different one slices the loop
    // again, which discards slices and pitch bars that were edited by hand.
    menu->addChild(createIndexSubmenuItem("Slicing algorithm",
        {"Pitch changes + strong hits (fewer slices)", "All transients (many slices)"},
        [module]() { return module ? size_t(module->sliceAlgorithm) : size_t(0); },
        [module](size_t index) {
            if (module)
                module->setSliceAlgorithm(int(index));
        }));

    menu->addChild(createMenuItem("Re-detect slices and pitches", "", [module]() {
        if (module)
            module->autoDetectSlices();
    }));

    menu->addChild(createMenuLabel("Waveform editing: double-click to add a slice; double-click a boundary or its flag to remove it. Shift-click removes a slice or flag; Ctrl-click adds one. Click a flag to select its slice."));
}

Model* modelBeatSlicer = createModel<BeatSlicer, BeatSlicerWidget>("beatSlicer");
