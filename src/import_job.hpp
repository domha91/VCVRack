#pragma once
// Getting a sample into the module: everything that takes real time, written so that it does not touch the module.
//
//   runImportJob()   decode a file (or take a recording), convert it to the engine's sample rate, normalise it, cut it
//                    into slices (or keep the slices it is given) and analyse the pitch of every slice.
//   ImportWorker     one background thread that runs these jobs, so the user interface never waits for them.  Only the
//                    newest request matters: submitting another makes a running job give up and a waiting one go away.
//
// No Rack headers are used here, so this is compiled and tested on its own.
#include "audio_file.hpp"
#include "loop_analysis.hpp"

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace DominicStudio {

struct ImportRequest {
    enum Kind {
        FILE,        // open `path`
        AUDIO,       // `audio` is a sample made elsewhere (a recording, or a WAV restored from a patch)
        RESAMPLE,    // `audio` is the current sample and the engine's rate has changed: convert it, keep its slices
        REDETECT     // `audio` is the current sample: cut it into slices again
    };
    Kind kind = FILE;
    uint64_t id = 0;
    std::string path;
    std::shared_ptr<AudioData> audio;                 // never modified by the job
    double engineRate = 48000.0;                      // the rate the result must be at
    bool normalise = false;
    float normaliseTarget = 0.891f;                   // -1 dBFS
    float normaliseMaxGain = 100.f;                   // +40 dB: a near-silent file is not blown up into noise
    int sliceAlgorithm = 0;                           // BeatSlicer::SliceAlgorithm
    size_t maxSlices = 128;

    // Slices to keep instead of detecting new ones (restoring a patch; converting the rate).
    bool useGivenSlices = false;
    std::vector<size_t> slicePoints;
    double slicePointsRate = 0.0;                     // the rate those positions are at; 0 = "the file's own rate" (an older patch)
    std::vector<int> degrees;                         // one per given slice, or empty
    std::vector<float> stretch;                       // one per given slice, or empty
    std::vector<SliceAnalysis> analysis;              // RESAMPLE: carried over (pitches do not depend on the rate)
};

struct ImportResult {
    uint64_t id = 0;
    ImportRequest::Kind kind = ImportRequest::FILE;
    bool ok = false;
    bool cancelled = false;
    std::string error;
    std::string path;
    std::shared_ptr<AudioData> audio;                 // at the engine's rate
    double nativeRate = 0.0;                          // the rate the file was at
    bool truncated = false;                           // the file was longer than kMaxSampleSeconds
    double gainDb = 0.0;                              // what normalising did (0 = untouched)
    std::vector<size_t> slicePoints;
    std::vector<SliceAnalysis> analysis;              // one per slice
    std::vector<int> degrees;                         // one per slice when the request carried degrees, else empty
    std::vector<float> stretch;                       // likewise
};

// Runs a request on the calling thread.  `latestId` (may be null) is the id of the newest request: when it no longer
// equals request.id the job stops early and the result is marked cancelled.
ImportResult runImportJob(const ImportRequest& request, const std::atomic<uint64_t>* latestId);

class ImportWorker {
public:
    ImportWorker();
    ~ImportWorker();                                  // waits for a running job (which gives up as soon as it can)
    ImportWorker(const ImportWorker&) = delete;
    ImportWorker& operator=(const ImportWorker&) = delete;

    void submit(const ImportRequest& request);
    // A finished result, if there is one (non-blocking).  Cancelled results are not returned.
    bool take(ImportResult* out);
    bool busy() const;                                // a request is waiting or running, or a result has not been taken
    // Waits until nothing is waiting or running (for tests); false if that takes longer than `milliseconds`.
    bool waitUntilIdle(int milliseconds);

private:
    void run();

    std::thread thread_;
    mutable std::mutex mutex_;
    std::condition_variable wake_;
    std::condition_variable idle_;
    bool quit_ = false;
    bool havePending_ = false;
    bool running_ = false;
    ImportRequest pending_;
    std::vector<ImportResult> done_;
    std::atomic<uint64_t> latest_;
};

}  // namespace DominicStudio
