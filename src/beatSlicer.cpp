// The Beat Slicer module and its panel.
//
// Threads.  Three things touch this module:
//   * the UI thread (the display, the menu, patch loading/saving, the keyboard) owns the "working copies": audioData,
//     slicePoints, manualDegrees, sliceStretch...  It changes them freely and calls publishSnapshot() after every change
//     that affects playback.
//   * the audio thread (process()) never looks at the working copies.  It plays from an immutable LoopSnapshot that the
//     UI thread hands over (pickUpSnapshot), keeps its own voices, and reports back through the display* atomics.
//   * one worker thread (DominicStudio::ImportWorker) decodes, converts, normalises, slices and analyses samples, so
//     importing a long file never freezes the interface.  The UI thread applies its results (pollWorker).
// Nothing in process() allocates (except once, when a recording starts), waits for a lock, or frees memory.

#include "beatSlicer.hpp"
#include "beatSlicer_util.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <string>

#include <osdialog.h>

namespace DS = DominicStudio;
using BSUtil::baseName;
using BSUtil::centsToRatio;
using BSUtil::clampAudio;
using BSUtil::extensionLower;
using BSUtil::wrapCents;

namespace {

// A trigger edge does not read the slice CV at once; see process().
const double kSliceCvSettleSeconds = 0.0003;
// How far a slice may be retuned from the way it was recorded: five octaves down and five up.
const float kMinPitchRatio = 1.f / 32.f;
const float kMaxPitchRatio = 32.f;
const float kMinSliceStretch = 0.25f;
const float kMaxSliceStretch = 4.f;
// A bar is a scale degree counted from A440.  Any real tuning keeps them within a few thousand of 0 (even 5 octaves of a
// 200-note scale is 1000); a patch that was edited by hand or damaged must not be able to push the arithmetic on them
// out of range, so they are held to +/- this many.
const int kMaxAbsDegree = 1 << 20;
int clampDegree(long long degree) {
    return int(std::max<long long>(-kMaxAbsDegree, std::min<long long>(kMaxAbsDegree, degree)));
}
// The most a bar's frequency may be from 440 Hz, whatever the scale: 60 octaves either way (4e-16 Hz .. 5e20 Hz, both
// finite as a float).  It only matters for degrees that nobody can reach.
const double kMaxAbsCents = 1200.0 * 60.0;
// A hand-placed slice boundary keeps at least this many samples on both sides.
const size_t kMinSliceSamples = 32;
// How far back a new slice start may move to land on a zero crossing.
const double kSnapBackSeconds = 0.0015;
// How long the footer keeps describing a slice the user has just selected, even while other slices play.
const double kSelectionHoldSeconds = 2.0;
// Fade-outs (seconds) when a voice is ended early: the same slice triggered again, or a loop / voice limit / gate.
const double kChokeSeconds = 0.0007;
const double kStealSeconds = 0.0013;
// Below this the Stretch control means "play backwards".
const float kReverseThreshold = -0.95f;
const char* const kRecordingFileName = "loop.wav";

float clampf(float x, float lo, float hi) {
    return x < lo ? lo : (x > hi ? hi : x);
}

std::string upperCase(std::string s) {
    for (size_t i = 0; i < s.size(); ++i)
        s[i] = char(std::toupper(static_cast<unsigned char>(s[i])));
    return s;
}

// The algorithm is saved by name rather than by number, so a patch stays readable and stays correct if the list of
// algorithms ever changes.
const char* sliceAlgorithmKey(int algorithm) {
    return algorithm == BeatSlicer::SLICE_ALGORITHM_TRANSIENTS ? "transients" : "pitchAndHits";
}

bool sliceAlgorithmFromKey(const char* key, int* algorithm) {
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

const char* cvModeKey(int mode) {
    return mode == BeatSlicer::CV_SEMITONES ? "semitones" : "spread";
}

// The voltage that selects slice `index` of `count`.
float sliceVoltageFor(size_t index, size_t count, int mode) {
    if (count <= 1)
        return 0.f;
    index = std::min(index, count - 1);
    if (mode == BeatSlicer::CV_SEMITONES)
        return float(index) / 12.f;
    return 10.f * float(index) / float(count - 1);
}

// A short message for the display from a decoder's explanation.
std::string statusForError(const std::string& error) {
    std::string text = upperCase(error);
    if (text.empty())
        return "IMPORT FAILED";
    if (text.size() > 58)
        text.resize(58);
    return "IMPORT FAILED: " + text;
}

}  // namespace

// =========================================================================================================
// Construction, lifecycle
// =========================================================================================================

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

    for (int k = 0; k < DS::kDisplayPlayheads; ++k)
        displayPlayheads[k].store(-1.f);

    worker.reset(new DS::ImportWorker);   // its thread only starts when the first job is submitted
    audioSampleRate = currentEngineRate();
    engineRate.store(audioSampleRate);
}

BeatSlicer::~BeatSlicer() {
    worker.reset();   // stops the worker thread before anything it might still hand back is destroyed
}

double BeatSlicer::currentEngineRate() const {
    double rate = engineRate.load();
    if (APP && APP->engine) {
        const double fromEngine = double(APP->engine->getSampleRate());
        if (fromEngine > 0.0)
            rate = fromEngine;
    }
    return rate > 0.0 ? rate : 48000.0;
}

void BeatSlicer::onAdd(const AddEvent& e) {
    Module::onAdd(e);
    engineRate.store(currentEngineRate());
    // A recording lives in the patch's storage folder, which only exists once the module has been added.
    if (!saved.recordingFile.empty() && !audioData)
        restoreSample(saved.recordingFile, true);
}

void BeatSlicer::onSampleRateChange(const SampleRateChangeEvent& e) {
    Module::onSampleRateChange(e);
    // The UI thread notices (pollWorker) and converts the sample to the new rate; until then process() compensates.
    engineRate.store(double(e.sampleRate));
}

void BeatSlicer::onReset(const ResetEvent& e) {
    Module::onReset(e);
    polyphony = 8;
    cvMode = CV_SPREAD;
    normaliseOnImport = true;
    keyPlayHeld.store(false);
    resetRequested.store(true);
    lights[RECORD_LIGHT_LIGHT].setBrightness(0.f);
}

void BeatSlicer::onSave(const SaveEvent& e) {
    Module::onSave(e);
    std::string dir;
    try {
        dir = recordedLoop && audioData ? createPatchStorageDirectory() : getPatchStorageDirectory();
    }
    catch (const std::exception& ex) {
        WARN("beatSlicer: no patch storage: %s", ex.what());
        return;
    }
    if (dir.empty())
        return;
    const std::string path = system::join(dir, kRecordingFileName);

    if (recordedLoop && audioData && !audioData->left.empty()) {
        // A recording is not a file on disk, so it is kept inside the patch.  It is written when it is new, and again
        // if the file has gone missing from the storage folder.
        if (recordingDirty || !system::exists(path)) {
            std::string error;
            if (DS::writeWavFloat32(path, *audioData, &error)) {
                recordingDirty = false;
            }
            else {
                WARN("beatSlicer: could not save the recording: %s", error.c_str());
                setStatus("RECORDING NOT SAVED");
            }
        }
    }
    else if (!recordedLoop && system::exists(path)) {
        system::remove(path);   // the recording was cleared or replaced
    }
}

// =========================================================================================================
// Status line
// =========================================================================================================

void BeatSlicer::setStatus(const std::string& text, double seconds) {
    std::lock_guard<std::mutex> lock(statusMutex);
    statusText = text;
    statusUntil = std::chrono::steady_clock::now() + std::chrono::milliseconds(long(seconds * 1000.0));
}

std::string BeatSlicer::statusMessage() const {
    std::lock_guard<std::mutex> lock(statusMutex);
    if (statusText.empty() || std::chrono::steady_clock::now() >= statusUntil)
        return std::string();
    return statusText;
}

// =========================================================================================================
// Slices: reading
// =========================================================================================================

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
    const size_t total = audioData ? audioData->frames() : 0;
    const size_t start = getSliceStart(index);
    const size_t end = index + 1 < slicePoints.size() ? slicePoints[index + 1] : total;
    return std::max(start + 1, end);
}

float BeatSlicer::getSliceLengthMs(size_t index) const {
    const size_t a = getSliceStart(index);
    const size_t z = getSliceEnd(index);
    return audioSampleRate > 0.0 && z > a ? float(double(z - a) * 1000.0 / audioSampleRate) : 0.f;
}

float BeatSlicer::getSliceVoltage(size_t index) const {
    return sliceVoltageFor(index, getSliceCount(), cvMode.load());
}

// Which of `count` slices a CV of `volts` selects.  The two mappings are the inverse of getSliceVoltage().
int BeatSlicer::sliceIndexForCv(float volts, size_t count) const {
    if (count == 0)
        return 0;
    if (!(volts == volts))
        volts = 0.f;   // NaN
    double position;
    if (cvMode.load() == CV_SEMITONES)
        position = double(volts) * 12.0;
    else
        position = double(clampf(volts / 10.f, 0.f, 1.f)) * double(count - 1);
    position = std::max(0.0, std::min(double(count - 1), position));
    return int(std::floor(position + 0.5));
}

// Which slice does the slice knob / slice CV select for trigger lane `channel`?  A polyphonic slice CV gives each lane
// its own slice; a monophonic one drives them all; with nothing patched the knob decides.
int BeatSlicer::sliceIndexFromInputs(int channel, size_t count) {
    if (count == 0)
        return 0;
    rack::engine::Input& in = inputs[SLICE_INPUT_INPUT];
    if (in.isConnected()) {
        const int c = channel < in.getChannels() ? channel : 0;
        return sliceIndexForCv(in.getVoltage(c), count);
    }
    const float knob = clampf(params[SLICE_KNOB_PARAM].getValue(), 0.f, 1.f);
    return std::max(0, std::min(int(count) - 1, int(std::floor(double(knob) * double(count - 1) + 0.5))));
}

int BeatSlicer::getSliceForChannel(int channel) {
    return sliceIndexFromInputs(channel, getSliceCount());
}

size_t BeatSlicer::sliceToShow(size_t fallback) const {
    const int dragging = dragSlice;
    return (dragging >= 0 && size_t(dragging) < getSliceCount()) ? size_t(dragging) : fallback;
}

// =========================================================================================================
// Display values
// =========================================================================================================

// From the UI thread's own copies.  (The audio thread does the same from its snapshot, every few dozen samples.)
void BeatSlicer::publishDisplay(size_t slice) {
    displaySlice = slice;
    displayLength = getSliceLengthMs(slice);
    const float detected = slice < detectedPitches.size() ? detectedPitches[slice] : 0.f;
    const float ratio = slice < pitchRatios.size() ? pitchRatios[slice] : 1.f;
    displayPitch = detected;
    // The pitch the slice really plays at: the detected pitch times the ratio the audio thread uses.  That is the
    // bar's own frequency unless the ratio hit its limit.
    displayTargetPitch = detected > 0.f ? detected * ratio : 0.f;
    displayDegree = slice < manualDegrees.size() ? manualDegrees[slice] : 0;
    displayStretch = slice < sliceStretch.size() ? sliceStretch[slice] : 1.f;
    displayKind = slice < sliceKinds.size() ? sliceKinds[slice] : int(DS::PITCH_NONE);
    displaySliceVoltage = getSliceVoltage(slice);
}

void BeatSlicer::publishDisplayFromSnapshot(const DS::LoopSnapshot& snap, size_t slice) {
    if (slice >= snap.count() || !snap.audio)
        return;
    const double rate = snap.audio->sampleRate > 0.0 ? snap.audio->sampleRate : 48000.0;
    const float detected = snap.detectedHz[slice];
    displaySlice.store(slice, std::memory_order_relaxed);
    displayLength.store(float(double(snap.end(slice) - snap.starts[slice]) * 1000.0 / rate), std::memory_order_relaxed);
    displayPitch.store(detected, std::memory_order_relaxed);
    displayTargetPitch.store(detected > 0.f ? detected * snap.ratio[slice] : 0.f, std::memory_order_relaxed);
    displayDegree.store(snap.degree[slice], std::memory_order_relaxed);
    displayStretch.store(snap.stretch[slice], std::memory_order_relaxed);
    displayKind.store(int(snap.kind[slice]), std::memory_order_relaxed);
    displaySliceVoltage.store(sliceVoltageFor(slice, snap.count(), cvMode.load()), std::memory_order_relaxed);
}

// =========================================================================================================
// Handing the loop to the audio thread
// =========================================================================================================

void BeatSlicer::publishSnapshot() {
    std::shared_ptr<DS::LoopSnapshot> snap(new DS::LoopSnapshot);
    const size_t n = slicePoints.size();
    if (audioData && !audioData->left.empty() && n > 0) {
        snap->audio = audioData;
        snap->starts = slicePoints;
        snap->ratio.assign(n, 1.f);
        snap->period.assign(n, 0.f);
        snap->stretch.assign(n, 1.f);
        snap->detectedHz.assign(n, 0.f);
        snap->degree.assign(n, 0);
        snap->kind.assign(n, uint8_t(DS::PITCH_NONE));
        for (size_t i = 0; i < n; ++i) {
            const int kind = i < sliceKinds.size() ? sliceKinds[i] : int(DS::PITCH_NONE);
            snap->kind[i] = uint8_t(kind);
            if (i < pitchRatios.size())
                snap->ratio[i] = pitchRatios[i];
            if (kind == DS::PITCH_PITCHED && i < slicePeriods.size())
                snap->period[i] = slicePeriods[i];
            if (i < sliceStretch.size())
                snap->stretch[i] = clampf(sliceStretch[i], kMinSliceStretch, kMaxSliceStretch);
            if (i < detectedPitches.size())
                snap->detectedHz[i] = detectedPitches[i];
            if (i < manualDegrees.size())
                snap->degree[i] = manualDegrees[i];
        }
    }

    std::shared_ptr<const DS::AudioData> oldAudio;
    {
        std::lock_guard<std::mutex> lock(snapshotMutex);
        if (published) {
            oldAudio = published->audio;
            snapshotGraveyard.push_back(published);
        }
        published = snap;
        publishedVersion.fetch_add(1, std::memory_order_release);
    }
    if (oldAudio && oldAudio != snap->audio)
        audioGraveyard.push_back(oldAudio);   // voices may still be reading it: the audio thread must never free it
    pruneGraveyards();
}

// Old snapshots and samples are only released here, on the UI thread, once nothing else holds them.  (Nothing can
// start holding one that has been replaced, so a count of one is final.)
void BeatSlicer::pruneGraveyards() {
    snapshotGraveyard.erase(
        std::remove_if(snapshotGraveyard.begin(), snapshotGraveyard.end(),
                       [](const std::shared_ptr<const DS::LoopSnapshot>& p) { return p.use_count() <= 1; }),
        snapshotGraveyard.end());
    audioGraveyard.erase(
        std::remove_if(audioGraveyard.begin(), audioGraveyard.end(),
                       [](const std::shared_ptr<const DS::AudioData>& p) { return p.use_count() <= 1; }),
        audioGraveyard.end());
}

// =========================================================================================================
// Importing, clearing
// =========================================================================================================

DS::ImportRequest BeatSlicer::baseRequest(DS::ImportRequest::Kind kind) {
    DS::ImportRequest request;
    request.kind = kind;
    request.engineRate = currentEngineRate();
    request.normalise = normaliseOnImport;
    request.sliceAlgorithm = sliceAlgorithm;
    request.maxSlices = size_t(DS::kMaxSlices);
    return request;
}

void BeatSlicer::submitRequest(DS::ImportRequest& request) {
    request.id = ++latestRequest;
    worker->submit(request);
}

bool BeatSlicer::workerBusy() const {
    return worker && worker->busy();
}

// Puts a finished job's sample and slices into the module.  Returns false (and says why on the display) if the job
// failed, leaving whatever was loaded before untouched.
bool BeatSlicer::applyImportResult(DS::ImportResult& r, bool asRecording) {
    if (!r.ok || !r.audio) {
        WARN("beatSlicer: could not load %s: %s", r.path.c_str(), r.error.c_str());
        setStatus(statusForError(r.error));
        return false;
    }

    const size_t n = r.slicePoints.size();
    audioData = r.audio;
    audioSampleRate = r.audio->sampleRate;
    sampleTruncated = r.truncated;

    if (r.kind == DS::ImportRequest::FILE) {
        currentAudioFile = r.path;
        recordedLoop = false;
        recordingDirty = false;
        missingFile.clear();
        lastNormaliseDb = r.gainDb;
    }
    else if (r.kind == DS::ImportRequest::AUDIO) {
        currentAudioFile.clear();
        recordedLoop = true;
        recordingDirty = true;
        missingFile.clear();
        lastNormaliseDb = r.gainDb;
    }
    if (asRecording) {   // restoring a patch's recording from its storage folder
        currentAudioFile.clear();
        recordedLoop = true;
        recordingDirty = false;
    }

    slicePoints = r.slicePoints;
    sliceStretch.assign(n, 1.f);
    resizeSliceData(n);
    for (size_t i = 0; i < n; ++i)
        applyAnalysis(i, r.analysis[i]);
    if (r.degrees.size() == n)
        for (size_t i = 0; i < n; ++i)
            manualDegrees[i] = clampDegree(r.degrees[i]);
    if (r.stretch.size() == n)
        for (size_t i = 0; i < n; ++i)
            sliceStretch[i] = clampf(r.stretch[i], kMinSliceStretch, kMaxSliceStretch);
    recomputeRatios();

    if (r.kind != DS::ImportRequest::RESAMPLE)
        currentSlice = 0;
    else if (currentSlice >= n)
        currentSlice = n ? n - 1 : 0;
    dragSlice = -1;
    saved = SavedSample();
    publishSnapshot();
    publishDisplay(std::min(currentSlice.load(), n ? n - 1 : size_t(0)));

    if (r.kind == DS::ImportRequest::FILE || r.kind == DS::ImportRequest::AUDIO) {
        if (r.truncated)
            setStatus(string::f("CUT TO %.0fs", DS::kMaxSampleSeconds));
        else if (r.gainDb > 0.05 || r.gainDb < -0.05)
            setStatus(string::f("NORMALISED %+.1fdB", r.gainDb));
        else
            setStatus("LOADED");
    }
    else if (r.kind == DS::ImportRequest::REDETECT) {
        setStatus(string::f("%d SLICES", int(n)));
    }
    return true;
}

bool BeatSlicer::loadAudioFile(const std::string& path) {
    if (recording.load()) {
        setStatus("STOP RECORDING FIRST");
        return false;
    }
    DS::ImportRequest request = baseRequest(DS::ImportRequest::FILE);
    request.path = path;
    request.id = ++latestRequest;
    DS::ImportResult result = DS::runImportJob(request, nullptr);
    return applyImportResult(result);
}

void BeatSlicer::importAudioFile(const std::string& path) {
    if (recording.load()) {
        setStatus("STOP RECORDING FIRST");
        return;
    }
    DS::ImportRequest request = baseRequest(DS::ImportRequest::FILE);
    request.path = path;
    submitRequest(request);
}

// Forgets the sample and everything cut from it (not the tuning).
void BeatSlicer::clearSampleState() {
    ++latestRequest;   // a job that is still running has nothing to deliver any more
    audioData.reset();
    audioSampleRate = currentEngineRate();
    currentAudioFile.clear();
    recordedLoop = false;
    recordingDirty = false;
    sampleTruncated = false;
    lastNormaliseDb = 0.0;
    missingFile.clear();
    saved = SavedSample();
    clearSliceData();
    dragSlice = -1;
    displaySlice = 0;
    displayLength = 0.f;
    displayPitch = 0.f;
    displayTargetPitch = 0.f;
    displayDegree = 0;
    displayStretch = 1.f;
    displayKind = 0;
    displaySliceVoltage = 0.f;
    displayProgress = 0.f;
    displayPlayhead = -1.f;
    for (int k = 0; k < DS::kDisplayPlayheads; ++k)
        displayPlayheads[k].store(-1.f);
    publishSnapshot();
}

void BeatSlicer::clearSample() {
    if (recording.load()) {
        setStatus("STOP RECORDING FIRST");
        return;
    }
    clearSampleState();
    setStatus("SAMPLE CLEARED");
}

// Called about 60 times a second by the widget (and by the tests): applies whatever the background work has finished.
bool BeatSlicer::pollWorker(bool wait) {
    bool changed = false;

    // A new recording has started: the old sample is gone.
    const uint32_t starts = recordStarts.load();
    if (starts != recordStartsSeen) {
        recordStartsSeen = starts;
        clearSampleState();
        changed = true;
    }

    // A recording has finished: have it analysed like any other sample.
    {
        std::vector<float> left, right;
        double rate = 0.0;
        bool have = false;
        {
            std::lock_guard<std::mutex> lock(recordMutex);
            if (handoffReady) {
                left.swap(handoffLeft);
                right.swap(handoffRight);
                rate = handoffRate;
                handoffReady = false;
                have = true;
            }
        }
        if (have && !left.empty()) {
            std::shared_ptr<DS::AudioData> audio(new DS::AudioData);
            audio->left.swap(left);
            audio->right.swap(right);
            audio->sampleRate = rate > 0.0 ? rate : currentEngineRate();
            DS::ImportRequest request = baseRequest(DS::ImportRequest::AUDIO);
            request.audio = audio;
            request.normalise = false;   // a recording is kept exactly as it was played in
            submitRequest(request);
            changed = true;
        }
    }

    if (wait)
        worker->waitUntilIdle(120000);
    DS::ImportResult result;
    while (worker->take(&result)) {
        if (result.id != latestRequest)
            continue;   // a newer request has replaced this one
        applyImportResult(result);
        changed = true;
    }

    submitConversionIfNeeded();
    pruneGraveyards();
    return changed;
}

// The engine's sample rate changed since the sample was converted: convert it again (on the worker), keeping the
// slices, bars and stretches.  Until it arrives the audio thread compensates, so nothing sounds wrong.
void BeatSlicer::submitConversionIfNeeded() {
    if (!audioData || recording.load() || worker->busy())
        return;
    const double rate = engineRate.load();
    if (!(rate > 0.0) || std::fabs(audioSampleRate - rate) <= 0.01)
        return;
    DS::ImportRequest request = baseRequest(DS::ImportRequest::RESAMPLE);
    request.engineRate = rate;
    request.audio = audioData;
    request.path = currentAudioFile;
    request.useGivenSlices = true;
    request.slicePoints = slicePoints;
    request.slicePointsRate = audioSampleRate;
    request.degrees = manualDegrees;
    request.stretch = sliceStretch;
    request.analysis.resize(slicePoints.size());
    for (size_t i = 0; i < slicePoints.size(); ++i) {
        DS::SliceAnalysis a;
        a.kind = i < sliceKinds.size() ? sliceKinds[i] : int(DS::PITCH_NONE);
        a.hz = i < detectedPitches.size() ? detectedPitches[i] : 0.f;
        a.periodSamples = i < slicePeriods.size() ? slicePeriods[i] : 0.f;
        request.analysis[i] = a;
    }
    submitRequest(request);
}

// A sample named in a patch.  `path` is a file on disk, or (isRecording) the name of the recording inside the patch's
// storage folder.  Runs on the calling thread, so the module is ready as soon as the patch has loaded.
void BeatSlicer::restoreSample(const std::string& path, bool isRecording) {
    std::string full = path;
    if (isRecording) {
        std::string dir;
        try {
            dir = getPatchStorageDirectory();
        }
        catch (const std::exception&) {
        }
        // The recording is a plain file name inside the patch's own storage folder (we only ever write "loop.wav").
        // A name that points anywhere else did not come from us, so it is treated like a missing file.
        const bool plainName = !path.empty() && path != "." && path != ".." && path.find_first_of("/\\") == std::string::npos;
        full = (dir.empty() || !plainName) ? std::string() : system::join(dir, path);
    }
    if (full.empty() || !system::exists(full)) {
        missingFile = path;
        setStatus("FILE NOT FOUND", 8.0);
        return;
    }

    DS::ImportRequest request = baseRequest(DS::ImportRequest::FILE);
    request.path = full;
    if (isRecording)
        request.normalise = false;
    if (!saved.points.empty()) {
        request.useGivenSlices = true;
        request.slicePoints = saved.points;
        request.slicePointsRate = saved.rate;
        request.degrees = saved.degrees;
        request.stretch = saved.stretch;
    }
    request.id = ++latestRequest;
    DS::ImportResult result = DS::runImportJob(request, nullptr);
    const SavedSample keep = saved;
    if (!applyImportResult(result, isRecording)) {
        saved = keep;   // so that saving the patch again does not lose its slices
        missingFile = path;
    }
}

// =========================================================================================================
// Tunings
// =========================================================================================================

void BeatSlicer::importScaleFile(const std::string& path) {
    std::string name;
    std::string error;
    std::vector<double> cents;
    const std::string ext = extensionLower(path);
    bool ok = false;

    if (ext == "scl")
        ok = DS::loadScala(path, &name, &cents, &error);
    else if (ext == "tun")
        ok = DS::loadTun(path, &name, &cents, &error);
    else
        error = "Unknown tuning format";

    if (!ok || cents.size() < 2) {
        WARN("beatSlicer tuning import failed: %s", error.c_str());
        setStatus("TUNING FAILED: " + upperCase(error.substr(0, 40)));
        return;
    }

    scaleCents = cents;
    scaleName = name.empty() ? baseName(path) : name;
    scaleFilePath = path;
    currentScale = scaleName;
    rebuildDegrees();
    setStatus("TUNING: " + upperCase(scaleName.substr(0, 40)));
}

int BeatSlicer::nearestDegreeForPitch(float pitch) const {
    if (pitch <= 0.f || scaleCents.size() < 2)
        return 0;

    const int count = int(scaleCents.size() - 1);
    const double period = scaleCents.back();
    const double cents = 1200.0 * std::log2(double(pitch) / 440.0);
    const int octave = int(std::floor(cents / period));
    const double wrapped = wrapCents(cents - octave * period, period);

    // Candidates are degree 0 .. count, where "degree count" is the root of the NEXT period (scaleCents[count] is the
    // period itself).  Without it, a pitch just below a period boundary - say 10 cents flat of A in 12-TET - would be
    // matched to the root of the period it is leaving, a whole octave away.
    double bestDistance = std::numeric_limits<double>::max();
    int best = 0;
    for (int i = 0; i <= count; ++i) {
        const double d = std::fabs(scaleCents[size_t(i)] - wrapped);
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
    const long long count = static_cast<long long>(scaleCents.size() - 1);
    long long octave = static_cast<long long>(std::floor(double(degree) / double(count)));
    long long index = static_cast<long long>(degree) - octave * count;
    if (index < 0) {
        index += count;
        --octave;
    }
    else if (index >= count) {
        index -= count;
        ++octave;
    }
    double cents = double(octave) * scaleCents.back() + scaleCents[size_t(index)];
    cents = std::max(-kMaxAbsCents, std::min(kMaxAbsCents, cents));
    return float(440.0 * centsToRatio(cents));
}

// =========================================================================================================
// Pitch analysis and the pitch of every slice
// =========================================================================================================

void BeatSlicer::clearSliceData() {
    slicePoints.clear();
    detectedPitches.clear();
    sliceKinds.clear();
    slicePeriods.clear();
    automaticDegrees.clear();
    manualDegrees.clear();
    pitchRatios.clear();
    sliceStretch.clear();
    currentSlice = 0;
}

// Brings every per-slice vector to `n` entries.  Entries that already exist are kept.
void BeatSlicer::resizeSliceData(size_t n) {
    detectedPitches.resize(n, 0.f);
    sliceKinds.resize(n, int(DS::PITCH_NONE));
    slicePeriods.resize(n, 0.f);
    automaticDegrees.resize(n, 0);
    manualDegrees.resize(n, 0);
    pitchRatios.resize(n, 1.f);
    sliceStretch.resize(n, 1.f);
}

void BeatSlicer::eraseSliceEntry(size_t index) {
    if (index < slicePoints.size()) slicePoints.erase(slicePoints.begin() + index);
    if (index < detectedPitches.size()) detectedPitches.erase(detectedPitches.begin() + index);
    if (index < sliceKinds.size()) sliceKinds.erase(sliceKinds.begin() + index);
    if (index < slicePeriods.size()) slicePeriods.erase(slicePeriods.begin() + index);
    if (index < automaticDegrees.size()) automaticDegrees.erase(automaticDegrees.begin() + index);
    if (index < manualDegrees.size()) manualDegrees.erase(manualDegrees.begin() + index);
    if (index < pitchRatios.size()) pitchRatios.erase(pitchRatios.begin() + index);
    if (index < sliceStretch.size()) sliceStretch.erase(sliceStretch.begin() + index);
}

void BeatSlicer::insertSliceEntry(size_t index, size_t position) {
    slicePoints.insert(slicePoints.begin() + std::min(index, slicePoints.size()), position);
    detectedPitches.insert(detectedPitches.begin() + std::min(index, detectedPitches.size()), 0.f);
    sliceKinds.insert(sliceKinds.begin() + std::min(index, sliceKinds.size()), int(DS::PITCH_NONE));
    slicePeriods.insert(slicePeriods.begin() + std::min(index, slicePeriods.size()), 0.f);
    automaticDegrees.insert(automaticDegrees.begin() + std::min(index, automaticDegrees.size()), 0);
    manualDegrees.insert(manualDegrees.begin() + std::min(index, manualDegrees.size()), 0);
    pitchRatios.insert(pitchRatios.begin() + std::min(index, pitchRatios.size()), 1.f);
    sliceStretch.insert(sliceStretch.begin() + std::min(index, sliceStretch.size()), 1.f);
}

// Stores an analysis result for a slice and puts the slice's bar on the degree that matches it.
void BeatSlicer::applyAnalysis(size_t index, const DS::SliceAnalysis& a) {
    if (index >= slicePoints.size())
        return;
    if (detectedPitches.size() < slicePoints.size())
        resizeSliceData(slicePoints.size());
    const bool pitched = a.kind != DS::PITCH_NONE && a.hz > 0.f;
    sliceKinds[index] = pitched ? a.kind : int(DS::PITCH_NONE);
    detectedPitches[index] = pitched ? a.hz : 0.f;
    slicePeriods[index] = (pitched && a.kind == DS::PITCH_PITCHED) ? a.periodSamples : 0.f;
    // A slice with no pitch starts on degree 0 (A4): its bar then means "transpose by this many degrees".
    automaticDegrees[index] = pitched ? degreeForPitch(a.hz) : 0;
    manualDegrees[index] = automaticDegrees[index];
}

void BeatSlicer::analyseSlice(size_t index) {
    if (!audioData || index >= slicePoints.size())
        return;
    applyAnalysis(index, DS::analyseSliceRange(*audioData, getSliceStart(index), getSliceEnd(index)));
}

// Every slice analysed again, every bar back on its automatic degree.  (Blocking: used by the tests and when a patch
// without stored analysis is loaded; the interface uses the background job instead.)
void BeatSlicer::rebuildSliceAnalysis() {
    resizeSliceData(slicePoints.size());
    for (size_t i = 0; i < slicePoints.size(); ++i)
        analyseSlice(i);
    recomputeRatios();
    if (currentSlice >= slicePoints.size())
        currentSlice = slicePoints.empty() ? 0 : slicePoints.size() - 1;
    publishSnapshot();
}

// A new tuning: the analysis stays, but every bar moves to the degree of the new scale that is nearest its slice.
void BeatSlicer::rebuildDegrees() {
    resizeSliceData(slicePoints.size());
    for (size_t i = 0; i < slicePoints.size(); ++i) {
        const bool pitched = sliceKinds[i] != DS::PITCH_NONE && detectedPitches[i] > 0.f;
        automaticDegrees[i] = pitched ? degreeForPitch(detectedPitches[i]) : 0;
        manualDegrees[i] = automaticDegrees[i];
    }
    recomputeRatios();
    publishSnapshot();
    if (!slicePoints.empty())
        publishDisplay(std::min(currentSlice.load(), slicePoints.size() - 1));
}

// How far slice `index` is retuned from the way it was recorded, as a frequency ratio.  This is the number the audio
// thread plays with, so it is also where the limits are applied.
float BeatSlicer::pitchRatioForSlice(size_t index) const {
    if (index >= manualDegrees.size() || index >= detectedPitches.size() || index >= automaticDegrees.size())
        return 1.f;

    double ratio = 1.0;
    const double target = double(frequencyForDegree(manualDegrees[index]));
    // (A slice whose kind is not recorded counts as pitched when it has a pitch.)
    const int kind = index < sliceKinds.size() ? sliceKinds[index]
                                               : (detectedPitches[index] > 0.f ? int(DS::PITCH_PITCHED) : int(DS::PITCH_NONE));
    if (kind != DS::PITCH_NONE && detectedPitches[index] > 0.f) {
        // A pitched (or tonal) slice is moved to the frequency of its bar.
        ratio = target / double(detectedPitches[index]);
    }
    else {
        // No pitch was found (hats, noise, very short slices), so there is no recorded pitch to measure from.  The
        // bar then means "transpose by the distance I have moved it": the ratio is taken from where the bar started
        // (its automatic degree), and a bar that has not been moved plays unchanged.
        const double home = double(frequencyForDegree(automaticDegrees[index]));
        ratio = home > 0.0 ? target / home : 1.0;
    }
    if (std::isnan(ratio))
        return 1.f;
    return clampf(float(std::max(ratio, 0.0)), kMinPitchRatio, kMaxPitchRatio);
}

// The ratios are rewritten in place, one element at a time.  Only a change in the NUMBER of slices resizes the vector.
void BeatSlicer::recomputeRatios() {
    if (pitchRatios.size() != slicePoints.size())
        pitchRatios.resize(slicePoints.size(), 1.f);
    for (size_t i = 0; i < slicePoints.size(); ++i)
        pitchRatios[i] = pitchRatioForSlice(i);
}

void BeatSlicer::updatePitchRatios() {
    recomputeRatios();
    publishSnapshot();
}

// =========================================================================================================
// Slicing
// =========================================================================================================

// Cuts the current sample again, on the calling thread.
void BeatSlicer::autoDetectSlices() {
    if (!audioData || audioData->left.empty()) {
        clearSliceData();
        publishSnapshot();
        return;
    }
    DS::ImportRequest request = baseRequest(DS::ImportRequest::REDETECT);
    request.audio = audioData;
    request.id = ++latestRequest;
    DS::ImportResult result = DS::runImportJob(request, nullptr);
    applyImportResult(result);
}

// The same on the worker thread; the result is applied by pollWorker().
void BeatSlicer::redetectSlices() {
    if (!audioData || audioData->left.empty() || recording.load())
        return;
    DS::ImportRequest request = baseRequest(DS::ImportRequest::REDETECT);
    request.audio = audioData;
    submitRequest(request);
}

void BeatSlicer::setSliceAlgorithm(int algorithm) {
    if (algorithm < 0 || algorithm >= NUM_SLICE_ALGORITHMS)
        algorithm = SLICE_ALGORITHM_PITCH_AND_HITS;
    if (algorithm == sliceAlgorithm)
        return;
    sliceAlgorithm = algorithm;
    // Different boundaries mean different slices, so the loop is sliced again (this also discards any slices and pitch
    // bars edited by hand).
    autoDetectSlices();
}

// Plants a new slice start.  The position is moved back onto a zero crossing so the new slice starts without a click,
// and the retune the user gave the slice that is being cut is kept on both halves.
int BeatSlicer::insertSlice(size_t samplePosition) {
    const size_t total = audioData ? audioData->frames() : 0;
    if (total < 2 || slicePoints.empty())
        return -1;
    // The loop starts at slice 0 (the first transient): nothing is added at or before it, nor at the very end.
    if (samplePosition <= slicePoints.front() || samplePosition + 1 >= total)
        return -1;
    if (slicePoints.size() >= size_t(DS::kMaxSlices)) {
        setStatus(string::f("%d SLICES MAX", int(DS::kMaxSlices)));
        return -1;
    }

    // The slice being cut in two is the one that holds the position.
    const std::vector<size_t>::iterator after = std::upper_bound(slicePoints.begin(), slicePoints.end(), samplePosition);
    const size_t front = size_t(after - slicePoints.begin()) - 1;
    const size_t frontStart = slicePoints[front];
    const size_t backEnd = after != slicePoints.end() ? *after : total;

    // The search may reach back over the front slice's own start (which was cut on a zero crossing, and a crossing is
    // a pair of neighbouring samples, hence the extra sample), so clicking again just after a slice was planted finds
    // that same crossing and adds nothing, instead of planting a second slice a few samples further along.
    const size_t maxBack = size_t(audioSampleRate * kSnapBackSeconds);
    size_t position = DS::snapBackToZeroCrossing(*audioData, samplePosition, frontStart > 0 ? frontStart - 1 : 0, maxBack);
    position = std::max(position, frontStart);
    if (position < frontStart + kMinSliceSamples || position + kMinSliceSamples > backEnd)
        return -1;   // a slice starts here already, or the new one would be tiny

    resizeSliceData(slicePoints.size());
    const size_t index = front + 1;
    const int cutManual = manualDegrees[front];
    const int cutOffset = manualDegrees[front] - automaticDegrees[front];
    const float cutStretch = sliceStretch[front];

    insertSliceEntry(index, position);
    sliceStretch[index] = cutStretch;
    analyseSlice(front);
    analyseSlice(index);
    // analyseSlice() puts every bar back on its automatic degree.  Keep a retune the user made: the front half stays
    // exactly where it was, and the new back half sits the same distance from ITS detected pitch.
    if (cutOffset != 0) {
        manualDegrees[front] = cutManual;
        manualDegrees[index] = automaticDegrees[index] + cutOffset;
    }
    recomputeRatios();

    size_t selected = currentSlice.load();
    if (selected >= index)
        ++selected;   // the selected sound is now one place further along
    publishSnapshot();
    selectSlice(selected);
    return int(index);
}

void BeatSlicer::removeSlice(size_t index) {
    if (index == 0 || index >= slicePoints.size() || slicePoints.size() <= 1)
        return;

    // The slice before this one grows to take its place, so its pitch is measured again; a retune it had is kept.
    const size_t front = index - 1;
    resizeSliceData(slicePoints.size());
    const int offset = manualDegrees[front] - automaticDegrees[front];
    eraseSliceEntry(index);
    analyseSlice(front);
    if (offset != 0)
        manualDegrees[front] = automaticDegrees[front] + offset;
    recomputeRatios();

    size_t selected = currentSlice.load();
    if (selected > index)
        --selected;
    else if (selected == index)
        selected = front;
    publishSnapshot();
    selectSlice(selected);
}

void BeatSlicer::setManualDegree(size_t index, int degree) {
    if (index >= manualDegrees.size())
        return;
    manualDegrees[index] = clampDegree(degree);
    // Only this slice's ratio changes, so only this one is rewritten.
    if (index < pitchRatios.size())
        pitchRatios[index] = pitchRatioForSlice(index);
    else
        recomputeRatios();
    publishSnapshot();
    publishDisplay(index);
}

void BeatSlicer::setSliceStretch(size_t index, float multiplier) {
    if (index >= sliceStretch.size())
        return;
    if (!(multiplier > 0.f))
        multiplier = 1.f;
    sliceStretch[index] = clampf(multiplier, kMinSliceStretch, kMaxSliceStretch);
    publishSnapshot();
    publishDisplay(index);
}

void BeatSlicer::selectSlice(size_t index) {
    const size_t count = getSliceCount();
    if (count == 0)
        return;
    index = std::min(index, count - 1);
    currentSlice = index;
    selectionHold.store(int(currentEngineRate() * kSelectionHoldSeconds));
    // With nothing patched into the slice CV input the Slice knob is what selects the slice, so move it (the inverse of
    // sliceIndexFromInputs()).  When a CV is patched the CV decides and the knob is left alone.
    if (count > 1 && !inputs[SLICE_INPUT_INPUT].isConnected())
        params[SLICE_KNOB_PARAM].setValue(float(index) / float(count - 1));
    publishDisplay(index);
}

void BeatSlicer::selectNextSlice(int step) {
    const size_t count = getSliceCount();
    if (count == 0)
        return;
    selectSlice(size_t(BSUtil::wrapIndex(int(currentSlice.load()) + step, int(count))));
}

// The Space key over the screen.  The audio thread plays the selected slice for every new press (see process()).
void BeatSlicer::pressPlayKey() {
    keyPlayHeld.store(true, std::memory_order_relaxed);
    keyPlayCount.fetch_add(1, std::memory_order_release);
}

void BeatSlicer::releasePlayKey() {
    keyPlayHeld.store(false, std::memory_order_relaxed);
}

// =========================================================================================================
// Controls
// =========================================================================================================

int BeatSlicer::getMode() {
    float mode = params[MODE_SWITCH_PARAM].getValue();
    if (inputs[MODE_INPUT_INPUT].isConnected())
        mode += inputs[MODE_INPUT_INPUT].getVoltage() / 5.f;
    return std::max(0, std::min(2, int(std::lround(mode))));
}

float BeatSlicer::stretchControl() {
    float c = params[STRETCH_KNOB_PARAM].getValue();
    if (inputs[STRETCH_INPUT_INPUT].isConnected())
        c += inputs[STRETCH_INPUT_INPUT].getVoltage() / 10.f;
    return clampf(c, -1.f, 1.f);
}

// Centre = normal.  Positive = longer / slower.  Negative = shorter / faster until the full-negative end, which is
// reserved for reverse playback.
float BeatSlicer::getStretchRatio() {
    const float c = stretchControl();
    if (c >= 0.f)
        return 1.f + c;
    if (c > kReverseThreshold)
        return std::max(.25f, 1.f + c);
    return 1.f;
}

float BeatSlicer::getEnvelope() {
    float env = params[ENV_KNOB_PARAM].getValue();
    if (inputs[ENV_INPUT_INPUT].isConnected())
        env *= clampf(inputs[ENV_INPUT_INPUT].getVoltage() / 10.f, 0.f, 1.f);
    return clampf(env, 0.f, 1.f);
}

// =========================================================================================================
// Recording (audio thread)
// =========================================================================================================

void BeatSlicer::startRecording(double sampleRate) {
    if (recording.load())
        return;
    if (!(sampleRate > 0.0))
        sampleRate = 48000.0;
    recordRate = sampleRate;
    recordLimit = size_t(sampleRate * DS::kMaxSampleSeconds);
    recordingLeft.clear();
    recordingRight.clear();
    // The one allocation the audio thread makes: room for the longest recording, so that recording itself never
    // allocates.  (Pages are only touched as the recording fills them.)
    try {
        recordingLeft.reserve(recordLimit);
        recordingRight.reserve(recordLimit);
    }
    catch (const std::exception&) {
        recordLimit = std::min(recordingLeft.capacity(), recordingRight.capacity());
    }
    handoffPending = false;
    for (int i = 0; i < DS::kVoiceSlots; ++i)
        voices[i].voice.stop();   // the output is silent while recording
    recordStarts.fetch_add(1);    // tells the UI thread to forget the old sample
    recording.store(true);
    lights[RECORD_LIGHT_LIGHT].setBrightness(1.f);
}

void BeatSlicer::stopRecording() {
    if (!recording.load())
        return;
    recording.store(false);
    lights[RECORD_LIGHT_LIGHT].setBrightness(0.f);
    if (recordingLeft.empty())
        return;
    handoffPending = true;
    tryHandoffRecording();
}

// Gives the finished recording to the UI thread.  The UI only holds the lock for an instant, so if it is busy the
// audio thread just tries again on the next sample.
void BeatSlicer::tryHandoffRecording() {
    if (!handoffPending)
        return;
    std::unique_lock<std::mutex> lock(recordMutex, std::try_to_lock);
    if (!lock.owns_lock())
        return;
    handoffLeft.swap(recordingLeft);
    handoffRight.swap(recordingRight);
    handoffRate = recordRate;
    handoffReady = true;
    handoffPending = false;
    recordingLeft.clear();
    recordingRight.clear();
}

// =========================================================================================================
// The audio thread: voices
// =========================================================================================================

void BeatSlicer::releaseAllVoices(double samples) {
    for (int i = 0; i < DS::kVoiceSlots; ++i)
        if (voices[i].voice.active())
            voices[i].voice.release(samples);
}

// Takes the newest snapshot the UI thread has published (if the UI thread is busy publishing at this very moment, the
// next sample will do).  A new sample object means every voice is reading the old one, so they are all faded out.
void BeatSlicer::pickUpSnapshot() {
    if (publishedVersion.load(std::memory_order_acquire) == activeVersion)
        return;
    std::unique_lock<std::mutex> lock(snapshotMutex, std::try_to_lock);
    if (!lock.owns_lock())
        return;
    std::shared_ptr<const DS::LoopSnapshot> next = published;
    const uint64_t version = publishedVersion.load(std::memory_order_relaxed);
    lock.unlock();

    const DS::AudioData* oldAudio = active ? active->audio.get() : nullptr;
    const DS::AudioData* newAudio = next ? next->audio.get() : nullptr;
    if (oldAudio != newAudio)
        releaseAllVoices(std::max(16.0, double(lastEngineRate) * kStealSeconds));
    active = next;
    activeVersion = version;
}

// Fills in how voice `slice` of `snap` is played right now.  The Stretch and Envelope controls are read here, so a
// voice keeps the settings it started with.
bool BeatSlicer::makeSetup(const DS::LoopSnapshot& snap, size_t slice, int direction, DS::VoiceSetup* s) {
    if (!snap.audio || slice >= snap.count())
        return false;
    const DS::AudioData& a = *snap.audio;
    const double engine = lastEngineRate > 0.f ? double(lastEngineRate) : a.sampleRate;
    // 1 when the sample is at the engine's rate.  If it is not (the rate has just changed and the sample has not been
    // converted yet) the slice is played faster / slower to keep its pitch and its length.
    const double mismatch = a.sampleRate > 0.0 ? a.sampleRate / engine : 1.0;

    s->left = a.left.data();
    s->right = a.rightOrLeft().data();
    s->bufferSize = a.frames();
    s->start = snap.starts[slice];
    s->end = snap.end(slice);
    s->sampleRate = engine;
    s->pitchRatio = double(snap.ratio[slice]) * mismatch;
    s->stretch = double(snap.stretch[slice]) * double(getStretchRatio()) / mismatch;
    s->direction = direction;
    s->periodSamples = double(snap.period[slice]);
    s->preserveAttack = true;

    // The envelope knob sets the fades at both ends of the slice (a share of the slice's length), never shorter than a
    // few hundred microseconds, so that no slice starts or ends with a click.
    const double length = double(s->end > s->start ? s->end - s->start : 0) * s->stretch;
    const double fade = length * (0.002 + 0.18 * double(getEnvelope()));
    s->fadeInSamples = std::max(24.0, fade);
    s->fadeOutSamples = std::max(96.0, fade);
    return s->end >= s->start + 3 && s->end <= s->bufferSize;
}

// Starts slice `slice` on trigger lane `lane`.
//   * Triggering the slice that is already sounding ends the old one quickly (it would only double itself).
//   * In the looping modes a new start on a lane ends that lane's loop.
//   * At the polyphony limit the oldest voice makes way.
void BeatSlicer::startVoice(int lane, size_t slice, int direction, bool fromGate, bool gateHeld) {
    const DS::LoopSnapshot* snap = active.get();
    if (!snap || !snap->audio || slice >= snap->count())
        return;
    DS::VoiceSetup setup;
    const int effective = direction * (stretchControl() <= kReverseThreshold ? -1 : 1);
    if (!makeSetup(*snap, slice, effective, &setup))
        return;

    const double rate = lastEngineRate > 0.f ? double(lastEngineRate) : snap->audio->sampleRate;
    const double choke = std::max(8.0, rate * kChokeSeconds);
    const double steal = std::max(16.0, rate * kStealSeconds);
    const int mode = getMode();
    const int limit = std::max(1, std::min(int(DS::kMaxPolyphony), polyphony.load()));

    for (int i = 0; i < DS::kVoiceSlots; ++i) {
        PlayingVoice& v = voices[i];
        if (!v.voice.active() || v.voice.released())
            continue;
        if (v.slice == slice)
            v.voice.release(choke);
        else if (mode != 0 && v.lane == lane)
            v.voice.release(steal);
    }

    for (;;) {
        int sounding = 0;
        int oldest = -1;
        for (int i = 0; i < DS::kVoiceSlots; ++i) {
            const PlayingVoice& v = voices[i];
            if (!v.voice.active() || v.voice.released())
                continue;
            ++sounding;
            if (oldest < 0 || v.order < voices[oldest].order)
                oldest = i;
        }
        if (sounding < limit || oldest < 0)
            break;
        voices[oldest].voice.release(steal);
    }

    int slot = -1;
    for (int i = 0; i < DS::kVoiceSlots && slot < 0; ++i)
        if (!voices[i].voice.active())
            slot = i;
    if (slot < 0) {
        // Every slot is busy (a lot of voices are fading): take the oldest of the fading ones.
        for (int i = 0; i < DS::kVoiceSlots; ++i)
            if (voices[i].voice.released() && (slot < 0 || voices[i].order < voices[slot].order))
                slot = i;
        if (slot < 0)
            slot = 0;
        voices[slot].voice.stop();
    }

    PlayingVoice& pv = voices[slot];
    pv.audio = snap->audio;
    pv.voice.start(setup);
    if (!pv.voice.active())
        return;
    pv.lane = lane;
    pv.slice = slice;
    pv.direction = direction;
    pv.fromGate = fromGate;
    pv.gateHeld = gateHeld;
    pv.order = ++voiceCounter;
    displayCounter = 63;   // the display hears about a new voice at once, not up to a frame later
}

// A looping voice has reached the end of its slice: play it again, with whatever the slice is like now.
bool BeatSlicer::restartVoice(PlayingVoice& v) {
    const DS::LoopSnapshot* snap = active.get();
    if (!snap || !snap->audio || snap->audio != v.audio || v.slice >= snap->count())
        return false;
    DS::VoiceSetup setup;
    const int effective = v.direction * (stretchControl() <= kReverseThreshold ? -1 : 1);
    if (!makeSetup(*snap, v.slice, effective, &setup))
        return false;
    v.voice.start(setup);
    return v.voice.active();
}

void BeatSlicer::process(const ProcessArgs& args) {
    // ---- housekeeping ---------------------------------------------------------------------------------------
    const float rate = args.sampleRate;
    if (rate != lastEngineRate) {
        lastEngineRate = rate;
        engineRate.store(double(rate), std::memory_order_relaxed);
        for (int i = 0; i < DS::kVoiceSlots; ++i)
            voices[i].voice.stop();   // a sound set up for another rate would be wrong
    }
    if (resetRequested.load(std::memory_order_relaxed) && resetRequested.exchange(false)) {
        for (int i = 0; i < DS::kVoiceSlots; ++i)
            voices[i].voice.stop();
        for (int c = 0; c < DS::kLanes; ++c)
            laneArmed[c] = false;
        if (recording.load()) {
            recording.store(false);
            recordingLeft.clear();
            recordingRight.clear();
            handoffPending = false;
        }
    }
    tryHandoffRecording();

    // ---- record button / record input (edge triggered) --------------------------------------------------------
    bool toggle = recordButtonTrigger.process(params[RECORD_BUTTON_PARAM].getValue() > .5f ? 10.f : 0.f);
    if (inputs[RECORD_INPUT_INPUT].isConnected() && recordInputTrigger.process(inputs[RECORD_INPUT_INPUT].getVoltage()))
        toggle = true;
    if (toggle) {
        if (recording.load())
            stopRecording();
        else
            startRecording(double(rate));
    }
    const bool isRecording = recording.load();

    // ---- trigger and gate edges --------------------------------------------------------------------------------
    //
    // Both inputs are polyphonic: channel c starts slices on "lane" c.  An edge does NOT read the slice CV
    // immediately.  Rack delivers every cable value one sample after it was produced, so when one clock drives both a
    // sequencer and this module, our trigger arrives one sample BEFORE the sequencer's new CV does.  Reading the CV at
    // the edge therefore plays the PREVIOUS step - the sequence only seems to register once it has already moved on.
    // Instead an edge arms a short countdown (kSliceCvSettleSeconds) and the slice is chosen from whatever the CV has
    // settled to by then.
    const int settleSamples = std::max(1, int(double(rate) * kSliceCvSettleSeconds));
    const int triggerChannels = inputs[TRIGGER_INPUT_INPUT].isConnected() ? inputs[TRIGGER_INPUT_INPUT].getChannels() : 0;
    const int gateChannels = inputs[GATE_INPUT_INPUT].isConnected() ? inputs[GATE_INPUT_INPUT].getChannels() : 0;
    bool gateHigh[DS::kLanes + 1];
    for (int c = 0; c < DS::kLanes; ++c) {
        const bool t = c < triggerChannels && inputs[TRIGGER_INPUT_INPUT].getVoltage(c) > 1.f;
        const bool g = c < gateChannels && inputs[GATE_INPUT_INPUT].getVoltage(c) > 1.f;
        gateHigh[c] = g;
        const bool gateEdge = g && !prevGate[c];
        if (!isRecording && ((t && !prevTrigger[c]) || gateEdge)) {
            laneFromGate[c] = (laneArmed[c] && laneFromGate[c]) || gateEdge;
            if (!laneArmed[c]) {
                laneArmed[c] = true;
                laneDelay[c] = settleSamples;
            }
        }
        prevTrigger[c] = t;
        prevGate[c] = g;
    }
    // The Space key is one more lane, with its own gate.  The press count is read BEFORE the held flag: the UI thread sets
    // the flag first and then counts the press, so a press that is seen is always seen with its flag.
    const uint32_t keyPresses = keyPlayCount.load(std::memory_order_acquire);
    gateHigh[DS::kKeyLane] = keyPlayHeld.load(std::memory_order_relaxed);

    // ---- recording -------------------------------------------------------------------------------------------
    if (isRecording) {
        if (recordingLeft.size() < recordLimit) {
            const float left = inputs[AUDIO_INPUT_LEFT_INPUT].isConnected() ? inputs[AUDIO_INPUT_LEFT_INPUT].getVoltage() / 10.f : 0.f;
            const float right = inputs[AUDIO_INPUT_RIGHT_INPUT].isConnected() ? inputs[AUDIO_INPUT_RIGHT_INPUT].getVoltage() / 10.f : left;
            recordingLeft.push_back(clampAudio(left));
            recordingRight.push_back(clampAudio(right));
        }
        else {
            stopRecording();
        }
        for (int c = 0; c < DS::kLanes; ++c)
            laneArmed[c] = false;
        keyPlaySeen = keyPresses;   // a key press while recording plays nothing, now or later
        outputs[AUDIO_OUTPUT_LEFT_OUTPUT].setVoltage(0.f);
        outputs[AUDIO_OUTPUT_RIGHT_OUTPUT].setVoltage(0.f);
        playbackActive.store(false, std::memory_order_relaxed);
        displayPlayhead.store(-1.f, std::memory_order_relaxed);
        return;
    }

    // ---- the loop -------------------------------------------------------------------------------------------
    pickUpSnapshot();
    const DS::LoopSnapshot* snap = active.get();
    const size_t count = (snap && snap->audio) ? snap->count() : 0;
    const int mode = getMode();

    if (count > 0) {
        // The slice the knob / slice CV points at.  The selection follows it whenever it MOVES, so a slice chosen with
        // the mouse or Tab stays selected until the knob or CV is moved again.
        const int cvSlice = sliceIndexFromInputs(0, count);
        if (cvSlice != lastCvSlice) {
            lastCvSlice = cvSlice;
            currentSlice.store(size_t(cvSlice), std::memory_order_relaxed);
        }
        // Countdown finished: choose the slice from the settled CV and start it.
        for (int c = 0; c < DS::kLanes; ++c) {
            if (!laneArmed[c] || --laneDelay[c] > 0)
                continue;
            laneArmed[c] = false;
            startVoice(c, size_t(sliceIndexFromInputs(c, count)), 1, laneFromGate[c], laneFromGate[c] && gateHigh[c]);
        }
        // The Space key plays the slice that is selected right now (the one the footer describes), at once: there is no
        // CV to wait for.  The voice starts with its gate "held"; if the key has already been let go, the release check
        // below ends it again in the looping modes, exactly as a very short gate would.
        if (keyPresses != keyPlaySeen) {
            keyPlaySeen = keyPresses;
            startVoice(DS::kKeyLane, std::min(currentSlice.load(std::memory_order_relaxed), count - 1), 1, true, true);
        }
    }
    else {
        lastCvSlice = -1;
        keyPlaySeen = keyPresses;   // nothing to play
        for (int c = 0; c < DS::kLanes; ++c)
            laneArmed[c] = false;
    }

    // Releasing the gate that started a slice ends it - but only in the looping modes (Repeat, Ping pong).  A One-shot
    // slice always plays to its end, so a short sequencer gate does not chop the slice off.
    const double stealSamples = std::max(16.0, double(rate) * kStealSeconds);
    for (int i = 0; i < DS::kVoiceSlots; ++i) {
        PlayingVoice& v = voices[i];
        if (v.gateHeld && !gateHigh[v.lane]) {
            v.gateHeld = false;
            if (v.voice.active() && mode != 0)
                v.voice.release(stealSamples);
        }
    }

    // Mix every voice.  A looping voice that reaches the end of its slice starts again (Ping pong turns around).
    float outLeft = 0.f;
    float outRight = 0.f;
    int sounding = 0;
    int newest = -1;
    for (int i = 0; i < DS::kVoiceSlots; ++i) {
        PlayingVoice& v = voices[i];
        if (!v.voice.active()) {
            // A finished voice lets go of its sample, so that clearing or replacing the sample really frees its memory.
            // (This is never the last reference: the UI thread keeps the old sample in audioGraveyard and frees it.)
            if (v.audio)
                v.audio.reset();
            continue;
        }
        float l = 0.f;
        float r = 0.f;
        bool ok = v.voice.process(&l, &r);
        if (!ok && mode != 0 && !v.voice.released()) {
            if (mode == 2)
                v.direction = -v.direction;
            if (restartVoice(v))
                ok = v.voice.process(&l, &r);
        }
        if (!ok)
            continue;
        outLeft += l;
        outRight += r;
        ++sounding;
        if (newest < 0 || v.order > voices[newest].order)
            newest = i;
    }
    outputs[AUDIO_OUTPUT_LEFT_OUTPUT].setVoltage(BSUtil::softLimitVolts(outLeft * 10.f));
    outputs[AUDIO_OUTPUT_RIGHT_OUTPUT].setVoltage(BSUtil::softLimitVolts(outRight * 10.f));

    playbackActive.store(sounding > 0, std::memory_order_relaxed);
    if (newest >= 0)
        playbackSlice.store(voices[newest].slice, std::memory_order_relaxed);

    // ---- what the display shows (about 60 updates a second is plenty) ----------------------------------------------
    displayCounter = (displayCounter + 1) & 63u;
    if (displayCounter != 0)
        return;

    float progress = 0.f;
    if (newest >= 0) {
        const DS::Voice& nv = voices[newest].voice;
        progress = clampf(float(nv.position() / std::max(1.0, nv.outputLength())), 0.f, 1.f);
    }
    displayProgress.store(progress, std::memory_order_relaxed);

    // Playheads, newest voice first.
    int order[DS::kVoiceSlots];
    int playing = 0;
    for (int i = 0; i < DS::kVoiceSlots; ++i) {
        if (!voices[i].voice.active())
            continue;
        int k = playing++;
        while (k > 0 && voices[order[k - 1]].order < voices[i].order) {
            order[k] = order[k - 1];
            --k;
        }
        order[k] = i;
    }
    const double total = (snap && snap->audio) ? double(snap->audio->frames()) : 0.0;
    for (int k = 0; k < DS::kDisplayPlayheads; ++k) {
        float head = -1.f;
        if (k < playing && total > 0.0) {
            const DS::Voice& pv = voices[order[k]].voice;
            const double a = double(pv.sliceStart());
            const double z = double(pv.sliceEnd());
            const double f = pv.sourceFraction();
            const double position = pv.direction() > 0 ? a + f * (z - a) : z - f * (z - a);
            head = float(position / total);
        }
        displayPlayheads[k].store(head, std::memory_order_relaxed);
    }
    displayPlayhead.store(displayPlayheads[0].load(std::memory_order_relaxed), std::memory_order_relaxed);

    // The footer describes the bar being dragged; else the slice the user has just selected; else the newest voice's
    // slice; else the slice the knob / CV is on.
    if (count > 0) {
        const int hold = selectionHold.load(std::memory_order_relaxed);
        if (hold > 0)
            selectionHold.store(std::max(0, hold - 64), std::memory_order_relaxed);
        const size_t current = std::min(currentSlice.load(std::memory_order_relaxed), count - 1);
        const int dragging = dragSlice.load(std::memory_order_relaxed);
        size_t shown = current;
        if (dragging >= 0 && size_t(dragging) < count)
            shown = size_t(dragging);
        else if (hold <= 0 && newest >= 0)
            shown = std::min(voices[newest].slice, count - 1);
        publishDisplayFromSnapshot(*snap, shown);
    }
}

// =========================================================================================================
// Patch files
// =========================================================================================================

json_t* BeatSlicer::dataToJson() {
    json_t* root = json_object();
    json_object_set_new(root, "version", json_integer(2));
    json_object_set_new(root, "sliceAlgorithm", json_string(sliceAlgorithmKey(sliceAlgorithm)));
    json_object_set_new(root, "normaliseOnImport", json_boolean(normaliseOnImport));
    json_object_set_new(root, "polyphony", json_integer(polyphony.load()));
    json_object_set_new(root, "cvMode", json_string(cvModeKey(cvMode.load())));
    json_object_set_new(root, "scaleName", json_string(scaleName.c_str()));
    json_object_set_new(root, "currentScale", json_string(currentScale.c_str()));
    json_object_set_new(root, "scaleFilePath", json_string(scaleFilePath.c_str()));

    std::string audioPath;
    std::string recordingFile;
    double rate = 0.0;
    std::vector<size_t> points;
    std::vector<int> degrees;
    std::vector<float> stretch;
    if (audioData && !audioData->left.empty()) {
        // What is loaded now.
        if (recordedLoop)
            recordingFile = kRecordingFileName;
        else
            audioPath = currentAudioFile;
        rate = audioSampleRate;
        points = slicePoints;
        degrees = manualDegrees;
        stretch = sliceStretch;
    }
    else {
        // Nothing is loaded: either there is no sample, or the patch's sample could not be found.  In that case keep
        // what the patch said, so saving it again does not lose the slices.
        audioPath = saved.audioPath;
        recordingFile = saved.recordingFile;
        rate = saved.rate;
        points = saved.points;
        degrees = saved.degrees;
        stretch = saved.stretch;
    }

    if (!audioPath.empty())
        json_object_set_new(root, "audioPath", json_string(audioPath.c_str()));
    if (!recordingFile.empty())
        json_object_set_new(root, "recordingFile", json_string(recordingFile.c_str()));
    if (rate > 0.0)
        json_object_set_new(root, "sampleRate", json_real(rate));

    json_t* slices = json_array();
    for (size_t p : points)
        json_array_append_new(slices, json_integer(json_int_t(p)));
    json_object_set_new(root, "slicePoints", slices);

    json_t* degreesJ = json_array();
    for (int d : degrees)
        json_array_append_new(degreesJ, json_integer(d));
    json_object_set_new(root, "manualDegrees", degreesJ);

    json_t* stretchJ = json_array();
    for (float s : stretch)
        json_array_append_new(stretchJ, json_real(double(s)));
    json_object_set_new(root, "sliceStretch", stretchJ);
    return root;
}

void BeatSlicer::dataFromJson(json_t* root) {
    // The patch replaces whatever the module held.
    clearSampleState();

    // This has to be known before the audio is loaded, because loading slices the audio.  A patch saved before the
    // algorithm could be chosen has slices that were all made by "All transients", so it keeps that: its saved slices
    // are restored below either way, and this way "Re-detect slices and pitches" gives it what it had.  Patches
    // without saved slices, and new modules, use the default.
    json_t* algorithmJ = json_object_get(root, "sliceAlgorithm");
    if (algorithmJ && json_is_string(algorithmJ)) {
        if (!sliceAlgorithmFromKey(json_string_value(algorithmJ), &sliceAlgorithm))
            sliceAlgorithm = SLICE_ALGORITHM_PITCH_AND_HITS;
    }
    else if (json_object_get(root, "slicePoints")) {
        sliceAlgorithm = SLICE_ALGORITHM_TRANSIENTS;
    }

    json_t* normaliseJ = json_object_get(root, "normaliseOnImport");
    normaliseOnImport = normaliseJ ? json_is_true(normaliseJ) : true;
    // A patch from before polyphony existed was monophonic and keeps sounding that way.
    json_t* polyphonyJ = json_object_get(root, "polyphony");
    if (polyphonyJ && json_is_integer(polyphonyJ))
        polyphony = std::max(1, std::min(int(DS::kMaxPolyphony), int(json_integer_value(polyphonyJ))));
    else
        polyphony = 1;
    json_t* cvModeJ = json_object_get(root, "cvMode");
    cvMode = (cvModeJ && json_is_string(cvModeJ) && std::string(json_string_value(cvModeJ)) == "semitones") ? CV_SEMITONES : CV_SPREAD;

    json_t* scaleJ = json_object_get(root, "currentScale");
    if (scaleJ && json_is_string(scaleJ)) currentScale = json_string_value(scaleJ);
    json_t* nameJ = json_object_get(root, "scaleName");
    if (nameJ && json_is_string(nameJ)) scaleName = json_string_value(nameJ);
    json_t* scalePathJ = json_object_get(root, "scaleFilePath");
    if (scalePathJ && json_is_string(scalePathJ)) scaleFilePath = json_string_value(scalePathJ);

    // Re-open the persisted tuning file when the patch is restored.  Older patches without scaleFilePath continue to
    // use their saved name for display but retain the built-in 12TET interval table.
    if (!scaleFilePath.empty()) {
        std::string scaleError;
        std::string loadedName;
        std::vector<double> loadedCents;
        const std::string ext = extensionLower(scaleFilePath);
        bool ok = false;
        if (ext == "scl")
            ok = DS::loadScala(scaleFilePath, &loadedName, &loadedCents, &scaleError);
        else if (ext == "tun")
            ok = DS::loadTun(scaleFilePath, &loadedName, &loadedCents, &scaleError);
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

    // What the patch says about its sample.
    SavedSample s;
    json_t* pathJ = json_object_get(root, "audioPath");
    if (pathJ && json_is_string(pathJ))
        s.audioPath = json_string_value(pathJ);
    json_t* recordingJ = json_object_get(root, "recordingFile");
    if (recordingJ && json_is_string(recordingJ))
        s.recordingFile = json_string_value(recordingJ);
    json_t* rateJ = json_object_get(root, "sampleRate");
    if (rateJ && json_is_number(rateJ))
        s.rate = json_number_value(rateJ);   // absent in older patches: their positions are at the file's own rate

    json_t* slicesJ = json_object_get(root, "slicePoints");
    if (slicesJ && json_is_array(slicesJ)) {
        for (size_t i = 0; i < json_array_size(slicesJ); ++i) {
            json_t* v = json_array_get(slicesJ, i);
            if (json_is_integer(v))
                s.points.push_back(size_t(std::max<json_int_t>(0, json_integer_value(v))));
        }
    }
    // Degrees and stretches are stored per slice; keep them in step with the slice list.
    s.degrees.assign(s.points.size(), 0);
    s.stretch.assign(s.points.size(), 1.f);
    json_t* degreesJ = json_object_get(root, "manualDegrees");
    if (degreesJ && json_is_array(degreesJ)) {
        for (size_t i = 0; i < json_array_size(degreesJ) && i < s.degrees.size(); ++i) {
            json_t* d = json_array_get(degreesJ, i);
            s.degrees[i] = json_is_integer(d) ? clampDegree(json_integer_value(d)) : 0;
        }
    }
    json_t* stretchJ = json_object_get(root, "sliceStretch");
    if (stretchJ && json_is_array(stretchJ)) {
        for (size_t i = 0; i < json_array_size(stretchJ) && i < s.stretch.size(); ++i) {
            json_t* v = json_array_get(stretchJ, i);
            if (json_is_number(v))
                s.stretch[i] = float(std::max(-1e6, std::min(1e6, json_number_value(v))));   // (applied clamped to 0.25 .. 4)
        }
    }
    saved = s;

    // A file on disk is opened right away.  A recording is opened in onAdd(), when the patch storage exists.
    if (!saved.audioPath.empty())
        restoreSample(saved.audioPath, false);
}

// =========================================================================================================
// Files from the user: the file dialogs and drag-and-drop
// =========================================================================================================

namespace {

std::string& lastDialogDirectory() {
    static std::string directory;
    return directory;
}

// "Audio files:wav,WAV,wave,..." in osdialog's filter syntax.  Both cases are listed because some platforms match the
// extension case-sensitively.
std::string audioFilterString() {
    std::string list;
    const std::vector<std::string>& extensions = DS::audioFileExtensions();
    for (size_t i = 0; i < extensions.size(); ++i) {
        if (!list.empty())
            list += ",";
        list += extensions[i] + "," + upperCase(extensions[i]);
    }
    return "Audio files:" + list;
}

}  // namespace

void beatSlicerChooseSample(BeatSlicer* module) {
    if (!module)
        return;
    osdialog_filters* filters = osdialog_filters_parse(audioFilterString().c_str());
    const std::string directory = lastDialogDirectory();
    char* path = osdialog_file(OSDIALOG_OPEN, directory.empty() ? NULL : directory.c_str(), NULL, filters);
    osdialog_filters_free(filters);
    if (path) {
        lastDialogDirectory() = system::getDirectory(path);
        module->importAudioFile(path);
        std::free(path);
    }
}

void beatSlicerChooseTuning(BeatSlicer* module) {
    if (!module)
        return;
    osdialog_filters* filters = osdialog_filters_parse("Tuning files:scl,SCL,tun,TUN");
    const std::string directory = lastDialogDirectory();
    char* path = osdialog_file(OSDIALOG_OPEN, directory.empty() ? NULL : directory.c_str(), NULL, filters);
    osdialog_filters_free(filters);
    if (path) {
        lastDialogDirectory() = system::getDirectory(path);
        module->importScaleFile(path);
        std::free(path);
    }
}

// Files dropped onto the module.  The first tuning file and the first audio file are used (a drop of both sets both).
// Returns false when there was nothing the module understands, so that Rack can deal with the drop itself.
bool beatSlicerHandleDroppedPaths(BeatSlicer* module, const std::vector<std::string>& paths) {
    if (!module || paths.empty())
        return false;
    std::string audioPath;
    std::string tuningPath;
    for (size_t i = 0; i < paths.size(); ++i) {
        if (tuningPath.empty() && BSUtil::isTuningFile(paths[i]))
            tuningPath = paths[i];
        else if (audioPath.empty() && DS::isAudioFileName(paths[i]))
            audioPath = paths[i];
    }
    if (audioPath.empty() && tuningPath.empty()) {
        module->setStatus("UNSUPPORTED FILE");
        return false;
    }
    if (!tuningPath.empty())
        module->importScaleFile(tuningPath);
    if (!audioPath.empty()) {
        lastDialogDirectory() = system::getDirectory(audioPath);
        module->importAudioFile(audioPath);
    }
    return true;
}

// =========================================================================================================
// The panel
// =========================================================================================================

BeatSlicerWidget::BeatSlicerWidget(BeatSlicer* module) {
    setModule(module);
    setPanel(APP->window->loadSvg(asset::plugin(pluginInstance, "res/beatSlicer.svg")));

    // Rack's usual four screws, one in each corner.  Each one fills a 15 px (5.08 mm) grid cell at the edge of the
    // panel, which is the position the Rack plugin template uses.  The corner cells are empty on this panel: the
    // nearest artwork is the left-hand jacks and the display plate, which both start further in than the screw cells
    // end.
    addChild(createWidget<ScrewSilver>(Vec(RACK_GRID_WIDTH, 0)));
    addChild(createWidget<ScrewSilver>(Vec(box.size.x - 2 * RACK_GRID_WIDTH, 0)));
    addChild(createWidget<ScrewSilver>(Vec(RACK_GRID_WIDTH, RACK_GRID_HEIGHT - RACK_GRID_WIDTH)));
    addChild(createWidget<ScrewSilver>(Vec(box.size.x - 2 * RACK_GRID_WIDTH, RACK_GRID_HEIGHT - RACK_GRID_WIDTH)));

    // Every position below is the CENTRE of the matching circle/rectangle in the SVG's "components" layer (mm).  The
    // *Centered helpers are essential: the plain createInput()/createOutput() helpers place the widget's TOP-LEFT
    // corner at the given point, which pushed every jack about 4 mm right and down from its artwork.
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

    // The painted yellow plate in the SVG is 167.2425 x 110.4064 mm at (66.8149, 8.4511).  The display sits in the
    // middle of it with an even 3.2 mm bezel on all four sides.
    display = new BSLedDisplay;
    display->module = module;
    display->box.pos = mm2px(Vec(70.0149f, 11.6511f));
    display->box.size = mm2px(Vec(160.8425f, 104.0064f));
    addChild(display);
}

void BeatSlicerWidget::step() {
    ModuleWidget::step();
    BeatSlicer* slicer = dynamic_cast<BeatSlicer*>(module);
    if (slicer)
        slicer->pollWorker();
}

// A file dropped anywhere on the module.  (Dropping on the display works too: it has the same handler.)
void BeatSlicerWidget::onPathDrop(const rack::event::PathDrop& e) {
    BeatSlicer* slicer = dynamic_cast<BeatSlicer*>(module);
    if (slicer && beatSlicerHandleDroppedPaths(slicer, e.paths)) {
        e.consume(this);
        return;
    }
    ModuleWidget::onPathDrop(e);
}

void BeatSlicerWidget::appendContextMenu(rack::ui::Menu* menu) {
    BeatSlicer* module = dynamic_cast<BeatSlicer*>(this->module);
    if (!module)
        return;
    menu->addChild(new rack::ui::MenuSeparator);
    menu->addChild(createMenuLabel("Beat Slicer"));

    menu->addChild(createMenuItem("Import sample...", "I", [module]() { beatSlicerChooseSample(module); }));
    menu->addChild(createMenuItem("Import tuning (.scl / .tun)...", "T", [module]() { beatSlicerChooseTuning(module); }));
    menu->addChild(createMenuItem("Clear sample", "Shift+C", [module]() { module->clearSample(); }));

    menu->addChild(createBoolMenuItem("Normalise samples on import", "",
        [module]() { return module->normaliseOnImport; },
        [module](bool state) { module->normaliseOnImport = state; }));

    // How many slices can sound at once.  1 behaves like a monophonic sampler: each new slice cuts the previous one.
    menu->addChild(createIndexSubmenuItem("Polyphony",
        {"1 voice", "2 voices", "4 voices", "8 voices", "16 voices"},
        [module]() {
            const int p = module->polyphony.load();
            return size_t(p <= 1 ? 0 : p <= 2 ? 1 : p <= 4 ? 2 : p <= 8 ? 3 : 4);
        },
        [module](size_t index) {
            static const int values[] = {1, 2, 4, 8, 16};
            module->polyphony = values[std::min<size_t>(index, 4)];
        }));

    menu->addChild(createIndexSubmenuItem("Slice CV",
        {"Spread over 0-10 V", "1 V/oct: one slice per semitone"},
        [module]() { return size_t(module->cvMode.load()); },
        [module](size_t index) {
            module->cvMode = index == 1 ? int(BeatSlicer::CV_SEMITONES) : int(BeatSlicer::CV_SPREAD);
        }));

    // How the loop is cut into slices.  Choosing a different one slices the loop again, which discards slices and
    // pitch bars that were edited by hand.
    menu->addChild(createIndexSubmenuItem("Slicing algorithm",
        {"Pitch changes + strong hits (fewer slices)", "All transients (many slices)"},
        [module]() { return size_t(module->sliceAlgorithm); },
        [module](size_t index) {
            if (int(index) != module->sliceAlgorithm && index < size_t(BeatSlicer::NUM_SLICE_ALGORITHMS)) {
                module->sliceAlgorithm = int(index);
                module->redetectSlices();
            }
        }));

    menu->addChild(createMenuItem("Re-detect slices and pitches", "", [module]() { module->redetectSlices(); }));

    const size_t count = module->getSliceCount();
    const size_t selected = std::min(module->currentSlice.load(), count ? count - 1 : size_t(0));
    const float currentStretch = selected < module->sliceStretch.size() ? module->sliceStretch[selected] : 1.f;
    menu->addChild(createSubmenuItem("Stretch of selected slice", count ? string::f("x%.2f", double(currentStretch)) : "", [module, selected](rack::ui::Menu* sub) {
        static const float values[] = {0.25f, 0.5f, 0.75f, 1.f, 1.5f, 2.f, 3.f, 4.f};
        for (size_t k = 0; k < sizeof(values) / sizeof(values[0]); ++k) {
            const float v = values[k];
            sub->addChild(createCheckMenuItem(string::f("x%.2f", double(v)), "",
                [module, selected, v]() { return selected < module->sliceStretch.size() && std::fabs(module->sliceStretch[selected] - v) < 0.01f; },
                [module, selected, v]() { module->setSliceStretch(selected, v); }));
        }
    }, count == 0));

    menu->addChild(createMenuLabel("Drop an audio or tuning file on the module. Press H over the display for the keyboard shortcuts."));
}

Model* modelBeatSlicer = createModel<BeatSlicer, BeatSlicerWidget>("beatSlicer");
