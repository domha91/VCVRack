#pragma once
// One playing slice: pitch shifting and time stretching by period-aligned granular synthesis.
//
// A Voice is a small state machine that renders ONE slice, one output sample at a time, at a
// chosen pitch ratio and stretch.  Everything it needs is copied in start(); it never allocates, so it
// is safe to run on the audio thread.  The module keeps a pool of voices (polyphony).
//
// How the sound is made
// ---------------------
// Playing a slice at pitch ratio r means reading it r times as fast (the line  v = r * t  through the
// slice).  Stretching it by T means the slice should last T times as long, which a plain read cannot
// do.  Instead the slice is cut into overlapping Hann-windowed GRAINS, each grain still read along
// the line v = r * t (so every grain has exactly the new pitch), but laid down so that the *middle*
// of the sound advances at the stretched rate.
//
// When the slice has a measured pitch (periodSamples > 0) each grain is moved along the source by a
// whole number of periods, never a fraction of one.  A displaced copy of a periodic signal is the
// same signal, so neighbouring grains are exactly in phase: the cross-fades are seamless and the
// output keeps a period of exactly (period / r).  That is what makes "bar on degree D" land on D's
// frequency instead of drifting.  Without a measured pitch the grains are placed freely.
//
// The first few milliseconds of a slice (the attack) are NOT granulated: they are read directly along
// the line v = r * t and cross-faded into the grains.  Stretching a drum hit therefore keeps its
// click; only the body is stretched.
#include <cstddef>
#include <vector>

namespace DominicStudio {

struct VoiceSetup {
    const float* left = nullptr;
    const float* right = nullptr;       // may be the same buffer as left (mono)
    size_t bufferSize = 0;
    size_t start = 0;                   // the slice is [start, end)
    size_t end = 0;
    double sampleRate = 48000.0;
    double pitchRatio = 1.0;            // 1 = as recorded, 2 = an octave up
    double stretch = 1.0;               // output length = slice length * stretch
    int direction = 1;                  // -1 plays the slice backwards
    double periodSamples = 0.0;         // one cycle of the slice's pitch in source samples; 0 = unknown
    double fadeInSamples = 24.0;        // declick ramps at the two ends of the output
    double fadeOutSamples = 96.0;
    bool preserveAttack = true;
};

class Voice {
public:
    // Begin playing.  A slice that is too short or a bad setup leaves the voice idle.
    void start(const VoiceSetup& setup);
    // Fade out over `samples` output samples and end.  A shorter fade replaces a longer one in progress.
    void release(double samples);
    void stop() { active_ = false; }

    bool active() const { return active_; }
    // Render the next sample into *l and *r (written, not added).  Returns false once the voice is finished.
    bool process(float* l, float* r);

    // For the display and for the module's loop logic.
    double outputLength() const { return outLength_; }
    double position() const { return t_; }                  // output samples played so far
    // Where in the slice the sound currently is, 0 (its first sample) .. 1 (its last), in the direction of play.
    double sourceFraction() const;
    int direction() const { return dir_; }
    size_t sliceStart() const { return start_; }
    size_t sliceEnd() const { return end_; }
    bool released() const { return releasing_; }

private:
    double anchorAt(double t) const;        // where in the slice (virtual, forward) the sound is at output time t
    void readVirtual(double v, float* l, float* r) const;
    bool grains(double t, float* l, float* r) const;

    const float* left_ = nullptr;
    const float* right_ = nullptr;
    size_t start_ = 0, end_ = 0;
    double sr_ = 48000.0;
    int dir_ = 1;

    double count_ = 0.0;        // slice length in samples
    double ratio_ = 1.0;
    double stretch_ = 1.0;
    double period_ = 0.0;
    double outLength_ = 0.0;
    double head_ = 0.0;         // length of the directly-read attack (output samples), 0 = none
    double cross_ = 0.0;        // cross-fade length between attack and grains
    double tailSlope_ = 1.0;    // source samples advanced per output sample after the attack
    double hop_ = 0.0;          // grain hop (output samples); a grain is 2 hops long
    double fadeIn_ = 0.0, fadeOut_ = 0.0;

    double t_ = 0.0;
    bool active_ = false;
    bool releasing_ = false;
    double releaseLeft_ = 0.0, releaseTotal_ = 1.0;
};

// Convenience for tests and tools: render a whole slice offline.
void renderSlice(const VoiceSetup& setup, std::vector<float>* left, std::vector<float>* right);

}  // namespace DominicStudio
