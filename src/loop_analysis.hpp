#pragma once
// Small, Rack-free helpers that work on a sample (an AudioData) and its slices.  They are used from the module's
// worker thread, from the display, and from the unit tests - never from the audio thread.
//
//   analyseSliceRange()      the pitch (or lack of one) of one slice
//   snapBackToZeroCrossing() moves a slice start back onto the nearest zero crossing, so a cut makes no click
//   WaveformPyramid          min/max summaries of the sample at several zoom levels, so the display can draw a
//                            60-second sample - zoomed in or out - without reading all of it every frame
#include "audio_file.hpp"
#include "pitch.hpp"

#include <memory>
#include <vector>

namespace DominicStudio {

struct SliceAnalysis {
    int kind = PITCH_NONE;        // PITCH_PITCHED, PITCH_TONAL or PITCH_NONE (see pitch.hpp)
    float hz = 0.f;               // the slice's reference frequency; 0 when kind is PITCH_NONE
    float confidence = 0.f;       // 0..1
    float periodSamples = 0.f;    // one cycle at the sample's own rate (PITCH_PITCHED only), else 0
};

// Analyses the slice [start, end) of `audio` (both channels are used).  The result is in the sample's own rate, so
// call it on the sample the module will actually play (already converted to the engine's rate).
SliceAnalysis analyseSliceRange(const AudioData& audio, size_t start, size_t end);

// If `position` is not already at a zero crossing of the sample (the two channels averaged), returns the nearest
// zero crossing at or before it that is no more than `maxBackSamples` away and not before `lowest`; otherwise
// returns `position` unchanged.  Cutting at a zero crossing keeps the start of a slice free of clicks even before
// the voice's own fade-in is applied.  It only ever moves backwards, so the front of a hit is never trimmed.
size_t snapBackToZeroCrossing(const AudioData& audio, size_t position, size_t lowest, size_t maxBackSamples);

// The sample's waveform at several resolutions.  build() is O(n) once; query() is then proportional to the number of
// columns drawn, however long the sample is.
class WaveformPyramid {
public:
    // Summarise the (left + right) / 2 signal of `audio`.  Keeps the audio alive while the pyramid exists.
    void build(const std::shared_ptr<const AudioData>& audio);
    void clear();
    bool empty() const { return !audio_; }
    // Which sample object this was built from (the display compares it with the module's to know when to rebuild).
    const AudioData* source() const { return audio_.get(); }
    size_t frames() const { return audio_ ? audio_->frames() : 0; }

    // Fills lo[c], hi[c] (c = 0 .. columns-1) with the lowest and highest sample value in the c-th of `columns` equal
    // parts of the range [start, start + span).  Parts beyond the end of the sample are 0.  When the range holds fewer
    // samples than columns, neighbouring columns repeat (the display then draws a stair).
    void query(double start, double span, int columns, std::vector<float>* lo, std::vector<float>* hi) const;

private:
    struct Level {
        size_t block;                       // samples summarised by one entry
        std::vector<float> lo, hi;
    };
    std::shared_ptr<const AudioData> audio_;
    std::vector<float> mono_;               // the signal summarised (only kept when the sample is stereo)
    std::vector<Level> levels_;
    const std::vector<float>& signal() const;
};

}  // namespace DominicStudio
