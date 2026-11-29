#pragma once
// Cutting a sample into slices: finding the first real transient and the other boundaries.  Standard library only.
#include <cstddef>
#include <vector>

namespace DominicStudio {

// The most slices a sample can be cut into.  The slice CV is 0..10 V, so N slices are 10 / (N - 1) volts apart: 128
// slices is 78.7 mV per step - wide enough to be selected reliably by a sequencer or quantiser (whose errors are
// millivolts), fine enough for a long loop, and close to one semitone at 1 V/oct (83.3 mV).
enum { kMaxSlices = 128 };

// The sample index where the first real transient (the first hit / note) begins; everything before it is lead-in
// silence or noise and is never played.  Returns 0 when the buffer is silent or already starts on a transient.
size_t findFirstTransient(const std::vector<float>& b, double sampleRate);

// Brings a slice list read from an older patch (where slice 0 started at sample 0 and held the lead-in) in line with
// the rule "the first slice starts at the first transient": slices that lie entirely in the lead-in are dropped
// (together with their entries in `degrees` and `stretch`, either of which may be null) and the first remaining
// slice is moved to `firstTransient`.
void trimLeadIn(std::vector<size_t>& points, std::vector<int>* degrees, std::vector<float>* stretch,
                size_t firstTransient, size_t toleranceSamples);

// Algorithm "All transients": a slice at every onset the energy detector finds (at least 20 ms apart).  At most
// `maxSlices` are returned (the strongest onsets are kept).  Slice 0 is always `loopStart`.
std::vector<size_t> findTransientSlices(const std::vector<float>& b, double sampleRate, size_t loopStart, size_t maxSlices);

// Algorithm "Pitch changes + strong hits": a slice at every strong hit and wherever the pitch moves to a new, steady
// note; never closer together than 100 ms; at most `maxSlices` (thinned evenly when there would be more).
std::vector<size_t> findPitchAndHitSlices(const std::vector<float>& b, double sampleRate, size_t loopStart, size_t maxSlices);

// A very sparse signal that produced no boundaries is divided into a few even regions so the module stays usable.
void subdivideSparseLoop(std::vector<size_t>& points, size_t loopStart, size_t total, double sampleRate);

}  // namespace DominicStudio
