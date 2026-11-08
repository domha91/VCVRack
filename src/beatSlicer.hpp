#pragma once

#include "plugin.hpp"
#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

struct BeatSlicer;

struct BSLedDisplay : rack::widget::TransparentWidget {
    BeatSlicer* module = nullptr;
    std::vector<float> waveformPoints;
    std::vector<size_t> slicePoints;
    std::mutex waveformMutex;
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

    // ---- Flags --------------------------------------------------------------
    // Every slice has a little flag in the flag lane, planted on the slice's first
    // sample.  Clicking one acts on that slice boundary.
    float sliceStartX(size_t index) const;   // x of a slice's left edge, or -1 when there is no audio
    int flagAtX(float x) const;              // slice whose flag is under x, or -1
    float prevClickX = -100.f;               // the press before the latest one: a double-click only counts
    float prevClickY = -100.f;               // when both presses land on (nearly) the same spot

    BSLedDisplay();
    void generateWaveformPoints(const std::vector<float>& buffer, const std::vector<size_t>& slices);
    void drawLayer(const rack::widget::Widget::DrawArgs& args, int layer) override;
    void drawHeader(const rack::widget::Widget::DrawArgs& args);
    void drawFooter(const rack::widget::Widget::DrawArgs& args);
    void drawPitchGrid(const rack::widget::Widget::DrawArgs& args);
    void drawFlags(const rack::widget::Widget::DrawArgs& args);
    void onButton(const rack::event::Button& e) override;
    void onDoubleClick(const rack::event::DoubleClick& e) override;
    void onDragMove(const rack::event::DragMove& e) override;
    void onDragEnd(const rack::event::DragEnd& e) override;
};

namespace DominicStudio {
struct AudioData {
    std::vector<float> left;
    std::vector<float> right;
    double sampleRate = 44100.0;
};

bool loadWav(const std::string& path, std::shared_ptr<AudioData>* audio, std::string* error);
bool loadScala(const std::string& path, std::string* name, std::vector<double>* cents, std::string* error);
bool loadTun(const std::string& path, std::string* name, std::vector<double>* cents, std::string* error);
}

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

    // UI/imported audio is published as an immutable snapshot for the DSP thread.
    std::shared_ptr<DominicStudio::AudioData> audioData;
    std::mutex audioMutex;

    // Engine-thread recording buffer.
    std::vector<float> recordingLeft;
    std::vector<float> recordingRight;
    bool recording = false;
    double audioSampleRate = 44100.0;
    size_t maxRecordSamples = 0;

    // How autoDetectSlices() places the slice boundaries.  Chosen in the right-click
    // menu (in this order) and saved with the patch.
    enum SliceAlgorithm {
        SLICE_ALGORITHM_PITCH_AND_HITS,   // the default: slices at pitch changes and strong hits - far fewer
        SLICE_ALGORITHM_TRANSIENTS,       // a slice at every transient - many short slices (the original)
        NUM_SLICE_ALGORITHMS
    };
    int sliceAlgorithm = SLICE_ALGORITHM_PITCH_AND_HITS;

    std::vector<size_t> slicePoints;
    std::vector<float> detectedPitches;
    std::vector<int> automaticDegrees;
    std::vector<int> manualDegrees;
    std::vector<float> pitchRatios;
    size_t currentSlice = 0;

    std::string currentScale = "12TET";
    std::string scaleName = "12TET";
    std::string scaleFilePath;
    std::vector<double> scaleCents;
    std::string currentAudioFile;

    // Values published by process() for the display to read.
    std::atomic<size_t> displaySlice{0};
    std::atomic<float> displayLength{0.f};
    std::atomic<float> displayPitch{0.f};       // detected Hz of the slice (0 = none)
    std::atomic<float> displayTargetPitch{0.f}; // Hz of the degree it is retuned to (0 = none)
    std::atomic<int> displayDegree{0};          // signed manual scale degree (0 = scale root)
    std::atomic<float> displayProgress{0.f};    // 0..1 progress through the playing slice
    std::atomic<float> displaySliceVoltage{0.f};// slice-CV voltage that selects this slice
    // Playhead position as a fraction (0..1) of the WHOLE loop, or -1 when idle.
    std::atomic<float> displayPlayhead{-1.f};

    bool playbackActive = false;
    size_t playbackSlice = 0;
    int playbackDirection = 1;
    double playbackTime = 0.0;

    // A trigger/gate edge does not start a slice immediately.  It arms a short
    // "settle" countdown and the slice CV is read when it expires, so a sequencer
    // whose CV arrives a few samples after its gate still selects the right step.
    bool pendingStart = false;
    int pendingDelay = 0;
    int pendingChannel = 0;
    bool pendingFromGate = false;
    // True while the gate that started the current slice is still being held.
    bool playbackGateHeld = false;

    rack::dsp::SchmittTrigger recordButtonTrigger;
    rack::dsp::SchmittTrigger recordInputTrigger;
    std::vector<bool> previousTriggerStates;
    std::vector<bool> previousGateStates;

    // Used by the display's vertical pitch drag gesture.  dragStartY is where the
    // bar was drawn when the drag began and dragAccumulatedY how far the mouse has
    // moved since, so the bar follows the mouse and snaps to the nearest degree.
    int dragSlice = -1;
    float dragStartY = 0.f;
    float dragAccumulatedY = 0.f;

    BeatSlicer();

    void process(const ProcessArgs& args) override;
    void onSampleRateChange(const SampleRateChangeEvent& e) override;
    void onReset(const ResetEvent& e) override;

    void loadAudioFile(const std::string& path);
    void importScaleFile(const std::string& path);
    void startRecording(double sampleRate);
    void stopRecording();

    void autoDetectSlices();
    // Switch the slicing algorithm and slice the loop again with it.
    void setSliceAlgorithm(int algorithm);
    void rebuildSliceAnalysis();
    void analyseSlice(size_t index);
    // Frequency ratio slice `index` is played at (retune from its recorded pitch).
    float pitchRatioForSlice(size_t index) const;
    void updatePitchRatios();

    float detectPitch(const std::vector<float>& buffer, size_t start, size_t end, double sampleRate) const;
    int degreeForPitch(float pitch) const;
    int nearestDegreeForPitch(float pitch) const;
    float frequencyForDegree(int degree) const;

    size_t getSliceCount() const;
    size_t getSliceStart(size_t index) const;
    size_t getSliceEnd(size_t index) const;
    float getSliceLengthMs(size_t index) const;
    // Voltage on the slice CV input that selects slice `index` (0 V .. 10 V).
    float getSliceVoltage(size_t index) const;
    // Slice that a given CV channel currently selects (or the knob when unpatched).
    int getSliceForChannel(int channel);
    void publishDisplay(size_t slice);

    void addSlice(size_t samplePosition);
    void removeSlice(size_t index);
    size_t sliceAtX(float x, float width) const;
    int sliceBoundaryAtX(float x, float width, float tolerancePx) const;
    size_t sampleAtX(float x, float width) const;
    void setManualDegree(size_t index, int degree);
    // Make `index` the selected slice (moves the Slice knob when no CV is patched).
    void selectSlice(size_t index);
    // The slice the display should describe: the bar being dragged, else `fallback`.
    size_t sliceToShow(size_t fallback) const;

    void startSlice(size_t index, int direction = 1);
    void stopPlayback();
    int getSelectedSliceFromInputs();
    int getMode();
    float getStretchRatio();
    float getEnvelope();

    // Fast granular pitch/time playback. It is intentionally a first functional
    // DSP baseline rather than a final phase-vocoder/WSOLA-quality stretcher.
    float renderGranular(const std::vector<float>& buffer, size_t sliceStart, size_t sliceEnd,
                         double outputSample, double pitchRatio, double stretchRatio,
                         int direction, double periodSamples = 0.0) const;

    json_t* dataToJson() override;
    void dataFromJson(json_t* rootJ) override;
};

struct BeatSlicerWidget : rack::app::ModuleWidget {
    BSLedDisplay* display = nullptr;
    BeatSlicerWidget(BeatSlicer* module);
    void appendContextMenu(rack::ui::Menu* menu) override;
    void step() override;
};
