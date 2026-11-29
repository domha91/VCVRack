#include "import_job.hpp"

#include "slicing.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace DominicStudio {

namespace {

enum { ALGORITHM_PITCH_AND_HITS = 0, ALGORITHM_TRANSIENTS = 1 };   // the same order as BeatSlicer::SliceAlgorithm

// How far back a slice start may be moved to land on a zero crossing.
const double kSnapSeconds = 0.0015;

bool isCancelled(const ImportRequest& r, const std::atomic<uint64_t>* latest) {
    return latest && latest->load() != r.id;
}

// The signal the slicer looks at: both channels averaged (the louder one if they cancel), so a loop that is only on
// one side, or out of phase, is sliced like any other.
void slicingSignal(const AudioData& a, std::vector<float>* mono) {
    mixForAnalysis(a.left, a.rightOrLeft(), 0, a.frames(), *mono);
}

std::vector<size_t> detectSlices(const AudioData& a, const std::vector<float>& mono, int algorithm, size_t maxSlices) {
    const double rate = a.sampleRate;
    const size_t loopStart = findFirstTransient(mono, rate);
    std::vector<size_t> points;
    if (algorithm == ALGORITHM_TRANSIENTS)
        points = findTransientSlices(mono, rate, loopStart, maxSlices);
    else
        points = findPitchAndHitSlices(mono, rate, loopStart, maxSlices);
    subdivideSparseLoop(points, loopStart, mono.size(), rate);

    // Cut each slice at a zero crossing just before the detected position, so no slice starts with a click.
    const size_t maxBack = size_t(rate * kSnapSeconds);
    for (size_t i = 0; i < points.size(); ++i) {
        const size_t lowest = i == 0 ? 0 : points[i - 1] + 1;
        points[i] = snapBackToZeroCrossing(a, points[i], lowest, maxBack);
    }
    return points;
}

struct GivenSlice {
    size_t position;
    int degree;
    float stretch;
};

}  // namespace

ImportResult runImportJob(const ImportRequest& r, const std::atomic<uint64_t>* latestId) {
    ImportResult res;
    res.id = r.id;
    res.kind = r.kind;
    res.path = r.path;

    // ---- 1. the sample ----------------------------------------------------------------------------------------
    std::shared_ptr<AudioData> audio;
    if (r.kind == ImportRequest::FILE) {
        std::string error;
        if (!decodeAudioFile(r.path, &audio, &error, kMaxSampleSeconds) || !audio || audio->left.empty()) {
            res.error = error.empty() ? "The file holds no audio" : error;
            return res;
        }
        res.nativeRate = audio->sampleRate;
        res.truncated = audio->truncated;
    }
    else {
        if (!r.audio || r.audio->left.empty()) {
            res.error = "There is no audio to work on";
            return res;
        }
        res.nativeRate = r.audio->sampleRate;
        res.truncated = r.audio->truncated;
        audio = (r.kind == ImportRequest::REDETECT) ? r.audio : std::make_shared<AudioData>(*r.audio);
        // A recording made from one patched input (the module copies it to the other side) or from two identical ones is
        // kept as mono, as a file with identical channels is: half the memory, half the work, and a mono loop.wav.
        if (r.kind == ImportRequest::AUDIO && !audio->right.empty() && audio->right.size() == audio->left.size() &&
            std::memcmp(audio->left.data(), audio->right.data(), audio->left.size() * sizeof(float)) == 0)
            std::vector<float>().swap(audio->right);
    }
    if (isCancelled(r, latestId)) {
        res.cancelled = true;
        return res;
    }

    // ---- 2. the engine's sample rate -----------------------------------------------------------------------------
    if (r.kind != ImportRequest::REDETECT && std::fabs(audio->sampleRate - r.engineRate) > 0.01)
        resampleAudio(audio.get(), r.engineRate);
    if (isCancelled(r, latestId)) {
        res.cancelled = true;
        return res;
    }

    // ---- 3. level ------------------------------------------------------------------------------------------------
    if (r.normalise && (r.kind == ImportRequest::FILE || r.kind == ImportRequest::AUDIO)) {
        const float gain = normalisePeak(audio.get(), r.normaliseTarget, r.normaliseMaxGain);
        res.gainDb = gain > 0.f ? 20.0 * std::log10(double(gain)) : 0.0;
    }

    // ---- 4. slices -----------------------------------------------------------------------------------------------
    const double rate = audio->sampleRate;
    const size_t frames = audio->frames();
    std::vector<float> mono;
    slicingSignal(*audio, &mono);

    std::vector<size_t> points;
    std::vector<int> degrees;
    std::vector<float> stretch;
    if (r.useGivenSlices && !r.slicePoints.empty()) {
        const double from = r.slicePointsRate > 0.0 ? r.slicePointsRate : res.nativeRate;
        const double scale = from > 0.0 ? rate / from : 1.0;
        const bool haveDegrees = r.degrees.size() == r.slicePoints.size();
        const bool haveStretch = r.stretch.size() == r.slicePoints.size();
        std::vector<GivenSlice> given;
        for (size_t i = 0; i < r.slicePoints.size(); ++i) {
            const size_t p = size_t(std::floor(double(r.slicePoints[i]) * scale + 0.5));
            if (p >= frames)
                continue;
            GivenSlice g;
            g.position = p;
            g.degree = haveDegrees ? r.degrees[i] : 0;
            g.stretch = haveStretch ? r.stretch[i] : 1.f;
            given.push_back(g);
        }
        std::stable_sort(given.begin(), given.end(), [](const GivenSlice& a, const GivenSlice& b) { return a.position < b.position; });
        for (size_t i = 0; i < given.size() && points.size() < r.maxSlices; ++i) {
            if (!points.empty() && given[i].position == points.back())
                continue;
            points.push_back(given[i].position);
            degrees.push_back(given[i].degree);
            stretch.push_back(given[i].stretch);
        }
        // A patch from before the first-transient rule (slice 0 at sample 0, holding the lead-in): bring it in line.
        if (r.slicePointsRate <= 0.0 && !points.empty())
            trimLeadIn(points, &degrees, &stretch, findFirstTransient(mono, rate), size_t(rate * 0.025));
        if (!haveDegrees)
            degrees.clear();
        if (!haveStretch)
            stretch.clear();
    }
    if (points.empty()) {
        points = detectSlices(*audio, mono, r.sliceAlgorithm, r.maxSlices);
        degrees.clear();
        stretch.clear();
    }
    if (isCancelled(r, latestId)) {
        res.cancelled = true;
        return res;
    }

    // ---- 5. pitch of every slice ---------------------------------------------------------------------------------
    res.analysis.resize(points.size());
    const bool carryOver = r.kind == ImportRequest::RESAMPLE && r.analysis.size() == points.size();
    for (size_t i = 0; i < points.size(); ++i) {
        if (carryOver) {
            // The pitch of a sound does not depend on the sample rate; only its period in samples does.
            SliceAnalysis a = r.analysis[i];
            if (a.kind == PITCH_PITCHED && a.hz > 0.f)
                a.periodSamples = float(rate / double(a.hz));
            res.analysis[i] = a;
        }
        else {
            const size_t end = i + 1 < points.size() ? points[i + 1] : frames;
            res.analysis[i] = analyseSliceRange(*audio, points[i], end);
        }
        if ((i & 7) == 7 && isCancelled(r, latestId)) {
            res.cancelled = true;
            return res;
        }
    }

    res.audio = audio;
    res.slicePoints.swap(points);
    res.degrees.swap(degrees);
    res.stretch.swap(stretch);
    res.ok = true;
    return res;
}

// ---- ImportWorker -----------------------------------------------------------------------------------------------

ImportWorker::ImportWorker() : latest_(0) {}

ImportWorker::~ImportWorker() {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        quit_ = true;
        latest_.store(~uint64_t(0));          // makes a running job give up at its next check
    }
    wake_.notify_all();
    if (thread_.joinable())
        thread_.join();
}

void ImportWorker::submit(const ImportRequest& request) {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (quit_)
            return;
        pending_ = request;
        havePending_ = true;
        latest_.store(request.id);
        if (!thread_.joinable())
            thread_ = std::thread(&ImportWorker::run, this);   // started on first use: most modules never need one
    }
    wake_.notify_one();
}

bool ImportWorker::take(ImportResult* out) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (done_.empty())
        return false;
    *out = std::move(done_.front());
    done_.erase(done_.begin());
    return true;
}

bool ImportWorker::busy() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return havePending_ || running_ || !done_.empty();
}

bool ImportWorker::waitUntilIdle(int milliseconds) {
    std::unique_lock<std::mutex> lock(mutex_);
    return idle_.wait_for(lock, std::chrono::milliseconds(milliseconds), [this] { return !havePending_ && !running_; });
}

void ImportWorker::run() {
    std::unique_lock<std::mutex> lock(mutex_);
    for (;;) {
        wake_.wait(lock, [this] { return quit_ || havePending_; });
        if (quit_)
            return;
        ImportRequest request = std::move(pending_);
        havePending_ = false;
        running_ = true;
        lock.unlock();

        ImportResult result = runImportJob(request, &latest_);

        lock.lock();
        running_ = false;
        if (!result.cancelled)
            done_.push_back(std::move(result));
        idle_.notify_all();
    }
}

}  // namespace DominicStudio
