#pragma once
// Reading, converting and writing audio files for the Beat Slicer.
//
//   decodeAudioFile()   WAV (PCM 8/16/24/32-bit, float 32/64, extensible, A-law, mu-law), AIFF / AIFC
//                       (PCM 8..32-bit, float, "sowt"), FLAC, MP3 and Ogg Vorbis, mono or stereo or
//                       more (the first two channels are used).
//   resampleAudio()     high-quality (Kaiser-windowed sinc) sample-rate conversion.
//   normalisePeak()     scale a sample so that its loudest peak lands on a target level.
//   writeWavFloat32()   save a sample (used to keep recordings inside the patch).
//
// Everything here is plain C++ with no dependency on Rack, so it runs (and is tested) on its own.
// None of it is meant for the audio thread: decoding and resampling allocate.
#include <memory>
#include <string>
#include <vector>

namespace DominicStudio {

// A sample as the module holds it: one or two channels of 32-bit float at one sample rate.
struct AudioData {
    std::vector<float> left;
    std::vector<float> right;        // empty for a mono sample (the left channel then plays on both sides)
    double sampleRate = 44100.0;
    bool truncated = false;          // the file was longer than the module's limit and only the start was kept
    bool isMono() const { return right.empty(); }
    const std::vector<float>& rightOrLeft() const { return right.empty() ? left : right; }
    size_t frames() const { return left.size(); }
};

// The longest sample the module keeps, in seconds (at the engine's rate).  Anything longer is cut.
extern const double kMaxSampleSeconds;

// File name extensions (lower case, without the dot) that decodeAudioFile() understands.
const std::vector<std::string>& audioFileExtensions();
bool isAudioFileName(const std::string& path);

// Decodes at most `maxSeconds` of the file (0 = no limit).  On failure returns false and says why in *error.
bool decodeAudioFile(const std::string& path, std::shared_ptr<AudioData>* out, std::string* error,
                     double maxSeconds = 0.0);

// Converts a buffer from one sample rate to another (windowed sinc, ~90 dB stop band).
void resampleBuffer(const std::vector<float>& in, double sourceRate, double targetRate, std::vector<float>* out);
// Converts a whole sample; a no-op when the rates already match.
void resampleAudio(AudioData* audio, double targetRate);

// Scales the sample so its loudest peak equals `targetPeak` (linear, 1.0 = full scale).  The gain is limited to
// `maxGain` so that near-silence is not blown up into noise.  Returns the gain that was applied (1 = untouched).
float normalisePeak(AudioData* audio, float targetPeak, float maxGain);

// Writes a 32-bit float WAV.  Returns false and sets *error on failure.
bool writeWavFloat32(const std::string& path, const AudioData& audio, std::string* error);

}  // namespace DominicStudio
