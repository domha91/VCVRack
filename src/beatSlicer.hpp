#pragma once

#include "plugin.hpp"
#include "audio_file.hpp"
#include "import_job.hpp"
#include "loop_analysis.hpp"
#include "slicing.hpp"
#include "tuning.hpp"
#include "voice.hpp"

#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

struct BeatSlicer;

namespace DominicStudio {

// ---- Limits ---------------------------------------------------------------------------------------------------
// (kMaxSlices, the most slices a sample can have, is in slicing.hpp.)
// The most voices that can sound at once (the right-click menu offers 1, 2, 4, 8 and 16), and how many voice objects
// exist: the extra ones let a voice that is being stolen or choked fade out while its replacement already plays.
enum { kMaxPolyphony = 16, kVoiceSlots = 24 };
// Trigger / gate cables are polyphonic; channel c starts slices on "lane" c.  The Space key (which plays the selected
// slice) has a lane of its own, kKeyLane, so it never interferes with what the cables are doing.
enum { kLanes = 16, kKeyLane = 16 };
// How the display shows the playheads of several voices at once.
enum { kDisplayPlayheads = 8 };

// ---- What the audio thread plays -------------------------------------------------------------------------------
// An immutable description of the loop.  The UI thread builds a new one whenever anything that affects playback
// changes (a new sample, a slice added or removed, a bar moved...) and hands it to the audio thread; the audio thread
// never looks at the UI's own (changing) copies.  A voice that is already sounding keeps the old numbers until it ends.
struct LoopSnapshot {
    std::shared_ptr<const AudioData> audio;     // the sample, already at the engine's sample rate
    std::vector<size_t> starts;                 // slice i is [starts[i], starts[i + 1]); the last one ends with the sample
    std::vector<float> ratio;                   // pitch ratio: played pitch / recorded pitch
    std::vector<float> period;                  // one cycle in samples for periodic slices, else 0
    std::vector<float> stretch;                 // per-slice stretch (1 = as long as it was recorded)
    std::vector<float> detectedHz;              // reference frequency of the slice (0 = unpitched)
    std::vector<int> degree;                    // the slice's bar: scale degree
    std::vector<uint8_t> kind;                  // PitchKind
    size_t count() const { return starts.size(); }
    size_t end(size_t i) const {
        const size_t total = audio ? audio->frames() : 0;
        const size_t e = i + 1 < starts.size() ? starts[i + 1] : total;
        return e > starts[i] ? e : starts[i] + 1;
    }
};

}  // namespace DominicStudio

struct BSLedDisplay : rack::widget::TransparentWidget {
    BeatSlicer* module = nullptr;
    float lastClickX = 0.f;
    float lastClickY = 0.f;

    // ---- Screen layout (all in this widget's local pixels) -----------------
    // The screen is split into four zones from top to bottom: a header strip
    // (audio / tuning information), a thin flag lane (one flag per slice), the graph
    // (waveform + slice pitch bars) and a footer strip (selected slice information).
    // Click handling and drawing both use these helpers so the interactive area
    // always matches what is drawn.
    float headerHeight() const { return 32.f; }
    float footerHeight() const { return 26.f; }
    float flagLaneTop() const { return headerHeight() + 3.f; }
    float flagLaneHeight() const { return 13.f; }
    float graphTop() const { return flagLaneTop() + flagLaneHeight(); }
    float graphBottom() const { return box.size.y - footerHeight() - 3.f; }

    // ---- Pitch axis -----------------------------------------------------------
    // The vertical axis is LOGARITHMIC frequency, so an octave is the same height
    // wherever it is.  55 Hz (A1) is always the bottom of the axis and
    // 55 Hz * 2^viewOctaves the top, where viewOctaves (4..7) is the smallest span
    // that holds almost all of the loop's bars.  The axis stops a few pixels short
    // of the graph's edges so a bar sitting exactly on 55 Hz (or on the top line) is
    // drawn whole.  Bars outside the graph get an arrow on the nearest edge.  The
    // span is only re-fitted when a new analysis or tuning arrives, never while a
    // bar is being dragged.
    float axisPadding() const { return 7.f; }
    float axisTop() const { return graphTop() + axisPadding(); }
    float axisBottom() const { return graphBottom() - axisPadding(); }
    int viewOctaves = 4;
    size_t viewSignature = 0;
    bool viewValid = false;
    float pixelsPerOctave() const;
    // Average height of one scale degree (the scale's degrees are not always equal).
    float pixelsPerDegree() const;
    float yForFrequency(float hz) const;     // not clamped: bars may sit beyond the edges
    float frequencyAtY(float y) const;
    void updateViewport();

    // ---- Time axis and zoom ---------------------------------------------------
    // The graph shows the sample from viewStart for viewSpan samples (viewSpan 0 = all of it).  Ctrl + mouse wheel
    // zooms around the pointer, Ctrl + Shift + wheel scrolls, key 0 shows everything again.  Everything that turns a
    // sample position into an x (the waveform, the flags, the bars, the playheads) and back goes through the helpers
    // below, so the picture and the mouse always agree.
    double viewStart = 0.0;
    double viewSpan = 0.0;
    double totalSamples() const;             // length of the sample (0 when there is none)
    double visibleSpan() const;              // samples on screen
    double visibleStart() const;             // first sample on screen (kept inside the sample)
    float xForSample(double sample) const;   // not clamped
    double sampleForX(float x) const;        // clamped to the sample
    size_t sliceIndexAtX(float x) const;
    int boundaryAtX(float x, float tolerancePx) const;   // internal slice boundary near x, or -1
    void zoomAround(float x, double factor); // factor > 1 zooms in
    void panBy(double samples);
    void resetZoom();
    void ensureVisible(size_t firstSample, size_t lastSample);
    // Tests set this to pretend a modifier key is held during a wheel event (-1 = ask the window).
    static int modsOverride;

    // ---- Flags --------------------------------------------------------------
    // Every slice has a little flag in the flag lane, planted on the slice's first
    // sample.  Clicking one acts on that slice boundary.
    float sliceStartX(size_t index) const;   // x of a slice's left edge (may be off screen), or -1 when there is no audio
    int flagAtX(float x) const;              // slice whose flag is under x, or -1
    float prevClickX = -100.f;               // the press before the latest one: a double-click only counts
    float prevClickY = -100.f;               // when both presses land on (nearly) the same spot
    bool pressAdded = false;                 // the latest press planted a new flag ...
    bool prevPressAdded = false;             // ... and the one before it did (so a double-click there must not remove it)

    bool helpVisible = false;                // the keyboard help overlay (key H)

    // ---- Playing the selected slice from the keyboard -----------------------
    // Space acts like a gate: pressed = high, released = low (see BeatSlicer::pressPlayKey).  The release is delivered to
    // onHoverKey() only while the pointer is still over the screen, so step() also asks the keyboard whether the key is
    // really still down, and lets go if it is not.  Tests set playKeyOverride to 0 / 1 to say the key is up / down
    // (-1 = ask the window).
    bool playKeyDown = false;
    static int playKeyOverride;
    bool playKeyPhysicallyDown() const;
    void stopPlayKey();
    void checkPlayKey();

    BSLedDisplay();
    void drawLayer(const rack::widget::Widget::DrawArgs& args, int layer) override;
    void drawHeader(const rack::widget::Widget::DrawArgs& args);
    void drawFooter(const rack::widget::Widget::DrawArgs& args);
    void drawPitchGrid(const rack::widget::Widget::DrawArgs& args);
    void drawWaveform(const rack::widget::Widget::DrawArgs& args);
    void drawFlags(const rack::widget::Widget::DrawArgs& args);
    void drawHelp(const rack::widget::Widget::DrawArgs& args);
    void onButton(const rack::event::Button& e) override;
    void onDoubleClick(const rack::event::DoubleClick& e) override;
    void onDragMove(const rack::event::DragMove& e) override;
    void onDragEnd(const rack::event::DragEnd& e) override;
    void onHoverScroll(const rack::event::HoverScroll& e) override;
    void onHoverKey(const rack::event::HoverKey& e) override;
    void onPathDrop(const rack::event::PathDrop& e) override;
    void step() override;

    // What the waveform drawing keeps between frames.
    DominicStudio::WaveformPyramid pyramid;
    std::vector<float> columnLo, columnHi;
    const DominicStudio::AudioData* columnSource = nullptr;
    double columnStart = -1.0, columnSpan = -1.0;
    int columnCount = -1;
};

struct BeatSlicer : rack::engine::Module {
    enum ParamIds {
        STRETCH_KNOB_PARAM,
        SLICE_KNOB_PARAM,
        RECORD_BUTTON_PARAM,
        ENV_KNOB_PARAM,
        MODE_SWITCH_PARAM,
        NUM_PARAMS
    };
    enum InputIds {
        AUDIO_INPUT_LEFT_INPUT,
        AUDIO_INPUT_RIGHT_INPUT,
        GATE_INPUT_INPUT,
        TRIGGER_INPUT_INPUT,
        ENV_INPUT_INPUT,
        RECORD_INPUT_INPUT,
        SLICE_INPUT_INPUT,
        MODE_INPUT_INPUT,
        STRETCH_INPUT_INPUT,
        NUM_INPUTS
    };
    enum OutputIds {
        AUDIO_OUTPUT_LEFT_OUTPUT,
        AUDIO_OUTPUT_RIGHT_OUTPUT,
        NUM_OUTPUTS
    };
    enum LightIds {
        RECORD_LIGHT_LIGHT,
        NUM_LIGHTS
    };

    // How autoDetectSlices() places the slice boundaries.  Chosen in the right-click
    // menu (in this order) and saved with the patch.
    enum SliceAlgorithm {
        SLICE_ALGORITHM_PITCH_AND_HITS,   // the default: slices at pitch changes and strong hits - far fewer
        SLICE_ALGORITHM_TRANSIENTS,       // a slice at every transient - many short slices (the original)
        NUM_SLICE_ALGORITHMS
    };
    int sliceAlgorithm = SLICE_ALGORITHM_PITCH_AND_HITS;

    // How the slice CV input picks a slice (right-click menu, saved with the patch).
    enum CvMode {
        CV_SPREAD,          // 0..10 V is spread over all the slices: slice i is at 10 * i / (N - 1) volts
        CV_SEMITONES,       // 1 V/oct: slice i is at i / 12 volts, so a keyboard / quantiser plays one slice per key
        NUM_CV_MODES
    };
    std::atomic<int> cvMode{CV_SPREAD};

    // ======================================================================================================
    // Everything from here to the audio-thread section belongs to the UI thread (the display, the menu, the
    // tests).  The audio thread only ever sees the immutable LoopSnapshot built from it.
    // ======================================================================================================

    // The sample as it is played: at the engine's sample rate, peak-normalised if that was asked for on import.
    std::shared_ptr<DominicStudio::AudioData> audioData;
    double audioSampleRate = 48000.0;          // the rate audioData is at
    std::string currentAudioFile;              // path of the imported file ("" for a recording or no sample)
    bool recordedLoop = false;                 // the sample came from the Record button
    bool recordingDirty = false;               // a recording that is not yet saved in the patch's storage folder
    bool sampleTruncated = false;              // the file was longer than the limit and its end was dropped
    bool normaliseOnImport = true;
    double lastNormaliseDb = 0.0;              // the gain the last import was given, for the header
    std::string missingFile;                   // a patch's sample that could not be found

    std::vector<size_t> slicePoints;           // first sample of each slice (slice 0 = the first transient)
    std::vector<float> detectedPitches;        // reference Hz of each slice, 0 = none
    std::vector<int> sliceKinds;               // DominicStudio::PitchKind of each slice
    std::vector<float> slicePeriods;           // one cycle in samples (periodic slices)
    std::vector<int> automaticDegrees;         // the scale degree each slice was analysed at
    std::vector<int> manualDegrees;            // the degree its bar is on now
    std::vector<float> pitchRatios;            // played / recorded frequency, derived from the above
    std::vector<float> sliceStretch;           // per-slice stretch, 0.25 .. 4
    std::atomic<size_t> currentSlice{0};

    // Playing the selected slice from the keyboard (the Space key over the screen).  pressPlayKey() starts it and
    // releasePlayKey() lets go, like a gate going high and then low; the UI thread calls both.  The audio thread notices
    // a new press as a change of keyPlayCount and plays the slice that is selected at that moment, on lane kKeyLane.
    void pressPlayKey();
    void releasePlayKey();
    std::atomic<uint32_t> keyPlayCount{0};     // how many times the key has been pressed
    std::atomic<bool> keyPlayHeld{false};      // the key is down right now

    std::string currentScale = "12TET";
    std::string scaleName = "12TET";
    std::string scaleFilePath;
    std::vector<double> scaleCents;

    // How many slices can sound at once (right-click menu).  1 behaves like a monophonic sampler: each new slice cuts
    // the previous one.
    std::atomic<int> polyphony{8};

    // Used by the display's vertical pitch drag gesture.  dragStartY is where the
    // bar was drawn when the drag began and dragAccumulatedY how far the mouse has
    // moved since, so the bar follows the mouse and snaps to the nearest degree.
    std::atomic<int> dragSlice{-1};
    float dragStartY = 0.f;
    float dragAccumulatedY = 0.f;

    BeatSlicer();
    ~BeatSlicer() override;

    void process(const ProcessArgs& args) override;
    void onAdd(const AddEvent& e) override;
    void onSampleRateChange(const SampleRateChangeEvent& e) override;
    void onReset(const ResetEvent& e) override;
    void onSave(const SaveEvent& e) override;
    json_t* dataToJson() override;
    void dataFromJson(json_t* rootJ) override;

    // ---- Importing, clearing, tunings --------------------------------------------------------------------------
    // Both import calls decode the file (WAV, AIFF, FLAC, MP3, Ogg), convert it to the engine's sample rate, normalise
    // it (unless switched off), cut it into slices and analyse their pitch.  loadAudioFile() does all that before it
    // returns (used when a patch loads, and by the tests); importAudioFile() does it on a worker thread so the
    // interface stays responsive, and the result is picked up by pollWorker().
    bool loadAudioFile(const std::string& path);
    void importAudioFile(const std::string& path);
    void clearSample();
    void importScaleFile(const std::string& path);
    // Applies the results of finished background jobs.  Called by the widget about 60 times a second; the tests call
    // it with wait = true to let the job finish first.  Returns true if something changed.
    bool pollWorker(bool wait = false);
    bool workerBusy() const;
    // One line of feedback shown on the display for a few seconds ("IMPORT FAILED", "128 SLICES MAX"...).
    void setStatus(const std::string& text, double seconds = 3.5);
    std::string statusMessage() const;

    // Recording.  The audio thread fills a buffer; stopping hands it to the UI thread, which has it analysed.
    void startRecording(double sampleRate);
    void stopRecording();

    // ---- Slices and tuning ------------------------------------------------------------------------------------
    void autoDetectSlices();                   // cut the current sample again (blocking)
    void redetectSlices();                     // the same on the worker thread
    void setSliceAlgorithm(int algorithm);
    void rebuildSliceAnalysis();               // re-analyse every slice and put every bar on its automatic degree
    void rebuildDegrees();                     // keep the analysis, but put every bar on its automatic degree (new tuning)
    void analyseSlice(size_t index);
    // Frequency ratio slice `index` is played at (retune from its recorded pitch).
    float pitchRatioForSlice(size_t index) const;
    void updatePitchRatios();

    int degreeForPitch(float pitch) const;
    int nearestDegreeForPitch(float pitch) const;
    float frequencyForDegree(int degree) const;

    size_t getSliceCount() const;
    size_t getSliceStart(size_t index) const;
    size_t getSliceEnd(size_t index) const;
    float getSliceLengthMs(size_t index) const;
    // Voltage on the slice CV input that selects slice `index` (depends on the CV mode).
    float getSliceVoltage(size_t index) const;
    // The slice that CV channel `channel` currently selects (or the knob when nothing is patched).
    int getSliceForChannel(int channel);
    // Which of `count` slices a CV of `volts` selects.
    int sliceIndexForCv(float volts, size_t count) const;
    // Fills the footer's readout atomics for `slice` (from the UI's own copies).
    void publishDisplay(size_t slice);

    // Plants a new slice start at `samplePosition` (moved back onto a zero crossing).  Returns the new slice's index, or
    // -1 when nothing was added: the sample is full (kMaxSlices), the position is before the loop starts, or a slice
    // already starts there.
    int insertSlice(size_t samplePosition);
    bool addSlice(size_t samplePosition) { return insertSlice(samplePosition) >= 0; }
    void removeSlice(size_t index);
    void setManualDegree(size_t index, int degree);
    void setSliceStretch(size_t index, float multiplier);
    // Make `index` the selected slice (moves the Slice knob when no CV is patched).
    void selectSlice(size_t index);
    void selectNextSlice(int step);            // +1 / -1, wrapping around
    // The slice the display should describe: the bar being dragged, else `fallback`.
    size_t sliceToShow(size_t fallback) const;

    int getMode();
    float stretchControl();                    // the Stretch knob + CV, -1 .. 1 (the bottom of the range plays in reverse)
    float getStretchRatio();                   // the global stretch the control asks for (0.25 .. 2); slices add their own
    float getEnvelope();

    // Hands the current state to the audio thread.  Called after every change that affects playback.
    void publishSnapshot();

    // ---- Values published by process() for the display to read -----------------------------------------------
    std::atomic<size_t> displaySlice{0};
    std::atomic<float> displayLength{0.f};
    std::atomic<float> displayPitch{0.f};       // detected Hz of the slice (0 = none)
    std::atomic<float> displayTargetPitch{0.f}; // Hz of the degree it is retuned to (0 = none)
    std::atomic<int> displayDegree{0};          // signed manual scale degree (0 = scale root)
    std::atomic<float> displayStretch{1.f};     // the slice's own stretch multiplier
    std::atomic<int> displayKind{0};            // PitchKind of the slice
    std::atomic<float> displayProgress{0.f};    // 0..1 progress through the newest voice's slice
    std::atomic<float> displaySliceVoltage{0.f};// slice-CV voltage that selects this slice
    // Playhead positions as a fraction (0..1) of the WHOLE loop, or -1: the newest voice first, then older ones.
    std::atomic<float> displayPlayhead{-1.f};
    std::atomic<float> displayPlayheads[DominicStudio::kDisplayPlayheads];
    // True while any voice sounds, and the slice of the newest one (the tests and the display read these).
    std::atomic<bool> playbackActive{false};
    std::atomic<size_t> playbackSlice{0};
    std::atomic<bool> recording{false};

    // ======================================================================================================
    // The audio thread.
    // ======================================================================================================
    struct PlayingVoice {
        DominicStudio::Voice voice;
        std::shared_ptr<const DominicStudio::AudioData> audio;   // keeps the buffer alive while the voice reads it
        int lane = 0;
        size_t slice = 0;
        int direction = 1;          // direction of the current pass (ping-pong flips it)
        bool fromGate = false;      // started by a gate edge...
        bool gateHeld = false;      // ...and that gate is still high
        uint64_t order = 0;         // start order, for stealing the oldest
    };

private:
    // snapshot hand-over (UI thread -> audio thread)
    std::mutex snapshotMutex;
    std::shared_ptr<const DominicStudio::LoopSnapshot> published;   // guarded by snapshotMutex
    // Old snapshots and old samples wait here until nothing else holds them, so the audio thread only ever drops
    // references and never has to free memory: the last reference is always dropped by the UI thread.
    std::vector<std::shared_ptr<const DominicStudio::LoopSnapshot>> snapshotGraveyard;
    std::vector<std::shared_ptr<const DominicStudio::AudioData>> audioGraveyard;
    std::atomic<uint64_t> publishedVersion{0};
    std::shared_ptr<const DominicStudio::LoopSnapshot> active;      // audio thread only
    uint64_t activeVersion = 0;

    PlayingVoice voices[DominicStudio::kVoiceSlots];
    uint64_t voiceCounter = 0;
    bool prevTrigger[DominicStudio::kLanes] = {};
    bool prevGate[DominicStudio::kLanes] = {};
    bool laneArmed[DominicStudio::kLanes] = {};
    int laneDelay[DominicStudio::kLanes] = {};
    bool laneFromGate[DominicStudio::kLanes] = {};
    uint32_t keyPlaySeen = 0;                                // the keyPlayCount the audio thread has dealt with
    float lastEngineRate = 0.f;
    int lastCvSlice = -1;                                    // the slice the knob / CV chose on the previous sample
    unsigned displayCounter = 0;
    std::atomic<bool> resetRequested{false};                 // onReset() asks the audio thread to stop everything
    std::atomic<int> selectionHold{0};                       // samples during which the footer keeps showing the selected slice

    // recording
    std::vector<float> recordingLeft, recordingRight;       // audio thread only
    double recordRate = 48000.0;
    std::size_t recordLimit = 0;
    rack::dsp::SchmittTrigger recordButtonTrigger;
    rack::dsp::SchmittTrigger recordInputTrigger;
    std::mutex recordMutex;                                  // guards the hand-over below
    std::vector<float> handoffLeft, handoffRight;
    double handoffRate = 0.0;
    bool handoffReady = false;
    bool handoffPending = false;                             // audio thread: the buffers are not handed over yet
    std::atomic<uint32_t> recordStarts{0};                   // counts Record presses, so the UI can clear the old sample
    uint32_t recordStartsSeen = 0;

    // background jobs
    std::unique_ptr<DominicStudio::ImportWorker> worker;
    std::atomic<double> engineRate{48000.0};
    uint64_t latestRequest = 0;

    // status line
    std::string statusText;
    std::chrono::steady_clock::time_point statusUntil;
    mutable std::mutex statusMutex;

    // What a patch said about its sample.  Kept until the sample is restored (a recording is restored in onAdd(), once
    // the module has a patch storage folder) and, if the sample could not be found, kept so that saving the patch again
    // does not throw the slices away.
    struct SavedSample {
        std::string audioPath;
        std::string recordingFile;
        double rate = 0.0;
        std::vector<size_t> points;
        std::vector<int> degrees;
        std::vector<float> stretch;
    };
    SavedSample saved;

    double currentEngineRate() const;
    DominicStudio::ImportRequest baseRequest(DominicStudio::ImportRequest::Kind kind);
    bool makeSetup(const DominicStudio::LoopSnapshot& snap, size_t slice, int direction, DominicStudio::VoiceSetup* out);
    void startVoice(int lane, size_t slice, int direction, bool fromGate, bool gateHeld);
    bool restartVoice(PlayingVoice& v);
    void releaseAllVoices(double samples);
    void pickUpSnapshot();
    void tryHandoffRecording();
    bool applyImportResult(DominicStudio::ImportResult& result, bool asRecording = false);
    void submitRequest(DominicStudio::ImportRequest& request);
    void applyAnalysis(size_t index, const DominicStudio::SliceAnalysis& analysis);
    void clearSliceData();
    void recomputeRatios();                    // pitchRatios from the bars (no publishing: callers publish once)
    void resizeSliceData(size_t n);
    void eraseSliceEntry(size_t index);
    void insertSliceEntry(size_t index, size_t position);
    void clearSampleState();
    int sliceIndexFromInputs(int channel, size_t count);
    void publishDisplayFromSnapshot(const DominicStudio::LoopSnapshot& snap, size_t slice);
    void submitConversionIfNeeded();
    void pruneGraveyards();
    void restoreSample(const std::string& path, bool isRecording);
};

struct BeatSlicerWidget : rack::app::ModuleWidget {
    BSLedDisplay* display = nullptr;
    BeatSlicerWidget(BeatSlicer* module);
    void appendContextMenu(rack::ui::Menu* menu) override;
    void step() override;
    void onPathDrop(const rack::event::PathDrop& e) override;
};

// What a dropped file is, and what the module does with a list of dropped paths (shared by the panel and the display).
bool beatSlicerHandleDroppedPaths(BeatSlicer* module, const std::vector<std::string>& paths);
// The file dialogs used by the menu and the keyboard shortcuts.
void beatSlicerChooseSample(BeatSlicer* module);
void beatSlicerChooseTuning(BeatSlicer* module);
