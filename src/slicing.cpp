#include "slicing.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

// Cutting a sample into slices.  This is the detection code that used to live in beatSlicer.cpp, moved here unchanged
// except where noted (the slice cap, and the functions being callable from the worker thread and from tests).
//
// Everything in this file uses only the standard library, so it is compiled and tested outside Rack.

namespace DominicStudio {

// a slice.  Returns 0 when the buffer is silent or already starts on a transient.
//
// This function only uses the standard library on purpose: it can be compiled and
// unit-tested outside Rack.
size_t findFirstTransient(const std::vector<float>& b, double sampleRate) {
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
void trimLeadIn(std::vector<size_t>& points, std::vector<int>* degrees, std::vector<float>* stretch,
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
        if (stretch && stretch->size() >= drop)
            stretch->erase(stretch->begin(), stretch->begin() + long(drop));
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

// The energy frames below are 8 ms long, so an onset found from them is up to a frame or two late - more for a low
// note, whose first cycle is slow to build up (a 55 Hz bass note started 16 ms before the detector saw it).  This moves
// the estimate back to where the sound really begins: the first sample, from 24 ms before the estimate on, that
// reaches a tenth of the onset's peak (the same rule findFirstTransient uses), less a millisecond so the front of the
// attack is not clipped.  It only does so when the 30 ms before the search is quieter than that threshold: otherwise a
// previous sound is still ringing, a threshold on the waveform cannot tell the two apart, and the energy estimate
// (which is good for drums, whose attacks are sharp) is left alone.
static size_t refineOnset(const std::vector<float>& b, double sampleRate, size_t estimate) {
    const size_t n = b.size();
    if (estimate >= n)
        return estimate;
    const size_t back = size_t(sampleRate * 0.024);
    const size_t quiet = size_t(sampleRate * 0.030);
    const size_t ahead = size_t(sampleRate * 0.030);
    const size_t from = estimate > back ? estimate - back : 0;
    float peak = 0.f;
    for (size_t i = estimate; i < std::min(n, estimate + ahead); ++i)
        peak = std::max(peak, std::fabs(b[i]));
    if (peak <= 0.f)
        return estimate;
    const float threshold = std::max(0.0015f, 0.10f * peak);
    float tail = 0.f;
    for (size_t i = from > quiet ? from - quiet : 0; i < from; ++i)
        tail = std::max(tail, std::fabs(b[i]));
    if (tail >= threshold)
        return estimate;
    // (Past the estimate too: when the estimate was walked back into the silence before the note, the note starts after
    // it.  The walk-back is at most four hops (16 ms) and the frame the detector found is 8 ms long, so the note can
    // begin up to 24 ms after the estimate; 28 ms covers that.  With a shorter window a note out of the very faint
    // noise of a lossy codec - which keeps the walk-back going - was missed by half a millisecond and the slice
    // stayed 20 ms early.)
    for (size_t i = from; i < std::min(n, estimate + size_t(sampleRate * 0.028)); ++i) {
        if (std::fabs(b[i]) >= threshold) {
            const size_t preRoll = size_t(sampleRate * 0.001);
            return i > preRoll ? i - preRoll : 0;
        }
    }
    return estimate;
}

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

            // A note that begins out of near-silence: the first frame that is a real fraction of what is about to
            // come (the next ~20 ms) after a quiet stretch (the previous ~32 ms).  This does not depend on what the
            // sound does afterwards.  The test above does: it compares the peak with the frames on BOTH sides, so a
            // sustained note, whose later frames are as loud as its peak, can fall just short of it - and did, at some
            // sample rates and not at others.
            float ahead = 0.f, quietBefore = 0.f;
            for (size_t j = k; j <= std::min(energy.size() - 1, k + 4); ++j)
                ahead = std::max(ahead, energy[j]);
            for (size_t j = k > 8 ? k - 8 : 0; j < k; ++j)
                quietBefore = std::max(quietBefore, energy[j]);
            const bool fromSilence = ahead > 0.012f && energy[k] >= 0.10f * ahead && quietBefore < 0.10f * ahead;

            if ((localMaximum && novelty > std::max(.009f, float(mean) * .50f)) || fromSilence) {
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
                const float peakEnergy = fromSilence ? ahead : energy[k];
                OnsetCandidate c;
                c.sample = refineOnset(b, sampleRate, std::min(n - 1, onsetFrame * hop));
                c.level = peakEnergy;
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
                c.rise = std::max(0.f, peakEnergy - float(before));
                c.strength = fromSilence ? std::max(novelty, 0.5f * c.rise) : novelty;
                candidates.push_back(c);
            }
        }
    }

    // Both tests can fire for one note, and so can neighbouring frames (the refinement above brings them to the same
    // sample): of candidates less than 20 ms apart keep the first, with the larger of their measurements.
    std::stable_sort(candidates.begin(), candidates.end(), [](const OnsetCandidate& x, const OnsetCandidate& y) { return x.sample < y.sample; });
    const size_t merge = std::max<size_t>(1, size_t(sampleRate * 0.020));
    std::vector<OnsetCandidate> merged;
    for (size_t i = 0; i < candidates.size(); ++i) {
        if (!merged.empty() && candidates[i].sample < merged.back().sample + merge) {
            OnsetCandidate& m = merged.back();
            m.strength = std::max(m.strength, candidates[i].strength);
            m.rise = std::max(m.rise, candidates[i].rise);
            m.level = std::max(m.level, candidates[i].level);
        } else {
            merged.push_back(candidates[i]);
        }
    }
    return merged;
}

// Algorithm "All transients": a slice at every onset the energy detector finds, as
// long as it is at least 20 ms after the previous slice.  The threshold is
// deliberately low (it favours recall) because slices can be removed by hand, and
// the many short slices it makes are what the ping-pong mode plays to good effect.
// This is the original detector, unchanged.
//
// New: at most `maxSlices` slices are returned.  When there are more onsets than that (a long loop), the strongest
// ones are kept (slice 0 always is), so the slices that go are the quietest hits.
std::vector<size_t> findTransientSlices(const std::vector<float>& b, double sampleRate, size_t loopStart, size_t maxSlices) {
    const size_t minDistance = std::max<size_t>(1, size_t(sampleRate * 0.020));
    std::vector<size_t> points(1, loopStart);
    std::vector<float> strengths(1, 1e30f);
    size_t last = loopStart;
    const std::vector<OnsetCandidate> candidates = findOnsetCandidates(b, sampleRate);
    for (size_t i = 0; i < candidates.size(); ++i) {
        if (candidates[i].sample >= last + minDistance) {
            points.push_back(candidates[i].sample);
            strengths.push_back(candidates[i].strength);
            last = candidates[i].sample;
        }
    }

    maxSlices = std::max<size_t>(1, maxSlices);
    if (points.size() > maxSlices) {
        // Rank the onsets after slice 0 by strength, keep the strongest maxSlices - 1, and restore time order.
        std::vector<size_t> order;
        for (size_t i = 1; i < points.size(); ++i)
            order.push_back(i);
        std::stable_sort(order.begin(), order.end(), [&](size_t a, size_t c) { return strengths[a] > strengths[c]; });
        order.resize(maxSlices - 1);
        std::sort(order.begin(), order.end());
        std::vector<size_t> kept(1, points[0]);
        for (size_t i = 0; i < order.size(); ++i)
            kept.push_back(points[order[i]]);
        points.swap(kept);
    }
    return points;
}

// If a very sparse signal produces no useful boundaries, divide it into a small
// number of musically useful regions rather than leaving the module unusable.
void subdivideSparseLoop(std::vector<size_t>& points, size_t loopStart, size_t total, double sampleRate) {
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

// ---- Notes that are not hits ----------------------------------------------------------------------------------
// A soft note that starts after a rest is a note all the same.  The strong-hit test compares every hit with the
// loudest ones in the loop, so a quiet pad or vowel chop fails it, and findPitchChanges() only sees a "change" when the
// pitch moves.  So an onset that is a real rise out of near-silence is also accepted when a steady pitch begins right
// after it.  (Hats, ghost notes and other unpitched taps never start one, so they stay out.)
static const float kSoftNoteFraction = 0.06f;      // the smallest rise that counts, as a fraction of the loop's big hits
static const double kSoftNoteWindowSeconds = 0.15; // the steady pitch must begin within this long after the onset

static bool startsSteadyPitch(const std::vector<PitchFrame>& track, size_t onset, size_t windowSamples) {
    std::vector<double> cents;
    for (size_t k = 0; k < track.size(); ++k) {
        if (track[k].centre < onset)
            continue;
        if (track[k].centre > onset + windowSamples)
            break;
        if (track[k].hz > 0.f)
            cents.push_back(1200.0 * std::log2(double(track[k].hz) / 55.0));
    }
    if (cents.size() < kPitchSteadyFrames)
        return false;
    std::vector<double> sorted(cents);
    std::sort(sorted.begin(), sorted.end());
    const double median = sorted[sorted.size() / 2];
    size_t close = 0;
    for (size_t i = 0; i < cents.size(); ++i)
        if (std::fabs(cents[i] - median) <= kPitchSteadyRange)
            ++close;
    return close >= kPitchSteadyFrames;
}

static float rmsOf(const std::vector<float>& b, size_t from, size_t to) {
    to = std::min(to, b.size());
    if (from >= to)
        return 0.f;
    double sum = 0.0;
    for (size_t i = from; i < to; ++i)
        sum += double(b[i]) * double(b[i]);
    return float(std::sqrt(sum / double(to - from)));
}

static float loudestFrameRms(const std::vector<float>& b, double sampleRate) {
    const size_t frame = std::max<size_t>(64, size_t(sampleRate * 0.008));
    float loudest = 0.f;
    for (size_t p = 0; p + frame <= b.size(); p += frame / 2)
        loudest = std::max(loudest, rmsOf(b, p, p + frame));
    return loudest;
}

// Algorithm "Pitch changes + strong hits": see the description above.
std::vector<size_t> findPitchAndHitSlices(const std::vector<float>& b, double sampleRate, size_t loopStart, size_t maxSlices) {
    const size_t n = b.size();
    const size_t minLength = std::max<size_t>(1, size_t(sampleRate * kMinSliceSeconds));

    struct Boundary {
        size_t sample;
        bool isHit;     // a hit is placed more exactly than a pitch change, so it wins a clash
    };
    std::vector<Boundary> found;

    const std::vector<OnsetCandidate> onsets = findOnsetCandidates(b, sampleRate);
    const std::vector<PitchFrame> track = trackPitch(b, sampleRate, loopStart);

    // Strong hits: a real rise in level that is big compared with the biggest hits in
    // this loop.  The reference is the 90th percentile of the rises rather than the
    // maximum, so one huge crash does not make every other hit look weak.  Soft notes (see above) join them.
    {
        std::vector<float> rises;
        for (size_t i = 0; i < onsets.size(); ++i)
            if (isRealHit(onsets[i], loopStart))
                rises.push_back(onsets[i].rise);
        if (!rises.empty()) {
            std::sort(rises.begin(), rises.end());
            const float reference = rises[size_t(0.9 * double(rises.size() - 1))];
            const float threshold = kStrongHitFraction * reference;
            for (size_t i = 0; i < onsets.size(); ++i) {
                if (!isRealHit(onsets[i], loopStart))
                    continue;
                const bool strong = onsets[i].rise >= threshold;
                const bool softNote = !strong && onsets[i].rise >= kSoftNoteFraction * reference &&
                                      startsSteadyPitch(track, onsets[i].sample, size_t(sampleRate * kSoftNoteWindowSeconds));
                if (strong || softNote) {
                    Boundary c;
                    c.sample = onsets[i].sample;
                    c.isHit = true;
                    found.push_back(c);
                }
            }
        }
    }

    // Pitch changes.  One that findPitchChanges() put in the middle of a stretch of silence (a note, a rest, a new note)
    // is moved to where the new note starts: the silence belongs with the old note, not with the new one, and a slice
    // that begins 100 ms before its sound plays 100 ms late.
    const size_t maxGapSamples = size_t(sampleRate * kPitchMaxGapSeconds);
    const std::vector<size_t> changes = findPitchChanges(track, maxGapSamples);
    const float loudest = loudestFrameRms(b, sampleRate);
    const size_t around = size_t(sampleRate * 0.005);
    for (size_t i = 0; i < changes.size(); ++i) {
        Boundary c;
        c.sample = changes[i];
        c.isHit = false;
        if (loudest > 0.f && rmsOf(b, changes[i] > around ? changes[i] - around : 0, changes[i] + around) < kPitchGate * loudest) {
            for (size_t j = 0; j < onsets.size(); ++j) {
                if (onsets[j].sample >= changes[i] && onsets[j].sample <= changes[i] + maxGapSamples) {
                    c.sample = onsets[j].sample;
                    c.isHit = true;
                    break;
                }
            }
        }
        found.push_back(c);
    }

    std::sort(found.begin(), found.end(), [](const Boundary& a, const Boundary& c) {
        return a.sample != c.sample ? a.sample < c.sample : (a.isHit && !c.isHit);
    });

    // Merge in time order, keeping every slice at least kMinSliceSeconds long.  When a
    // hit lands inside the minimum length after a pitch change, the pitch change gives
    // way to it (the note's attack is the better place to cut).  Slice 0 is the first
    // transient and always stays.
    maxSlices = std::max<size_t>(1, maxSlices);
    std::vector<Boundary> kept;
    {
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
    }

    // More than `maxSlices`: drop only the surplus, one boundary at a time.  Each step removes the boundary whose
    // removal makes the smallest merged slice (the two neighbouring slices joined), so the slices that are left stay
    // as even as the material allows.  (Raising the minimum slice length instead cannot stop at the cap: 130 notes
    // that are 0.3 s apart would all stay at a minimum of 0.3 s and be halved to 65 at anything longer.)  When two
    // boundaries would merge equally short, the pitch change goes before the hit.
    while (kept.size() > maxSlices) {
        size_t victim = 1;
        size_t shortest = ~size_t(0);
        bool victimIsHit = true;
        for (size_t i = 1; i < kept.size(); ++i) {
            const size_t after = i + 1 < kept.size() ? kept[i + 1].sample : n;
            const size_t merged = after - kept[i - 1].sample;
            if (merged < shortest || (merged == shortest && victimIsHit && !kept[i].isHit)) {
                shortest = merged;
                victim = i;
                victimIsHit = kept[i].isHit;
            }
        }
        kept.erase(kept.begin() + long(victim));
    }

    std::vector<size_t> points;
    for (size_t i = 0; i < kept.size(); ++i)
        points.push_back(kept[i].sample);
    return points;
}

}  // namespace DominicStudio
