#pragma once
// Pitch analysis of one slice.
//
// Every slice is described by a single reference frequency, because that is what the
// pitch bars on the display and the tuning system work from: a bar on a scale degree
// means "play this slice so that its reference pitch lands on that degree".  Three
// kinds of slice exist:
//
//   PITCH_PITCHED  the sound is periodic (a note, a bass, a voice): the reference is its
//                  fundamental frequency, measured to a fraction of a cent on steady tones.
//   PITCH_TONAL    not periodic, but one spectral peak clearly stands out (a kick, a tom,
//                  the body of a snare): the reference is the frequency of that peak.
//   PITCH_NONE     noise-like (hats, claps, breath): there is no pitch to measure.  The
//                  module then treats the bar as "transpose by this many degrees from
//                  A4" instead of an absolute pitch (see BeatSlicer::pitchRatioForSlice).
#include <cstddef>
#include <vector>

namespace DominicStudio {

enum PitchKind {
    PITCH_NONE = 0,
    PITCH_TONAL = 1,
    PITCH_PITCHED = 2
};

struct PitchResult {
    float hz = 0.f;               // reference frequency, 0 for PITCH_NONE
    float confidence = 0.f;       // 0..1
    int kind = PITCH_NONE;
    float periodSamples = 0.f;    // one cycle in samples (PITCH_PITCHED only), used to keep grains in phase
};

// Lowest and highest fundamental the analyser looks for.
extern const double kPitchMinHz;
extern const double kPitchMaxHz;

// Analyses one slice given as a single channel.  `count` samples at `sampleRate`.
PitchResult analysePitch(const float* mono, size_t count, double sampleRate);

// The slice's audio as one analysis channel: the average of the two channels, unless they
// (partly) cancel, in which case the louder channel is used.
void mixForAnalysis(const std::vector<float>& left, const std::vector<float>& right, size_t start, size_t end,
                    std::vector<float>& out);

// Radix-2 FFT helper shared with the rest of the analysis code.  `re`/`im` hold n values
// (n a power of two); the transform is done in place.  `inverse` scales by 1/n.
void fftInPlace(double* re, double* im, size_t n, bool inverse);

}  // namespace DominicStudio
