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

    BSLedDisplay();
    void generateWaveformPoints(const std::vector<float>& buffer, const std::vector<size_t>& slices);
    void drawLayer(const rack::widget::Widget::DrawArgs& args, int layer) override;
    void onButton(const rack::event::Button& e) override;
    void onDoubleClick(const rack::event::DoubleClick& e) override;
    void onDragMove(const rack::event::DragMove& e) override;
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

    std::atomic<size_t> displaySlice{0};
    std::atomic<float> displayLength{0.f};
    std::atomic<float> displayPitch{0.f};
    std::atomic<int> displayDegree{0};
    std::atomic<float> displayProgress{0.f};

    bool playbackActive = false;
    size_t playbackSlice = 0;
    int playbackDirection = 1;
    double playbackTime = 0.0;

    rack::dsp::SchmittTrigger recordButtonTrigger;
    rack::dsp::SchmittTrigger recordInputTrigger;
    std::vector<bool> previousTriggerStates;
    std::vector<bool> previousGateStates;

    // Used by the display's vertical pitch/scale-degree drag gesture.
    int dragSlice = -1;
    float dragStartY = 0.f;
    float dragAccumulatedY = 0.f;
    int dragStartDegree = 0;

    BeatSlicer();

    void process(const ProcessArgs& args) override;
    void onSampleRateChange(const SampleRateChangeEvent& e) override;
    void onReset(const ResetEvent& e) override;

    void loadAudioFile(const std::string& path);
    void importScaleFile(const std::string& path);
    void startRecording(double sampleRate);
    void stopRecording();

    void autoDetectSlices();
    void rebuildSliceAnalysis();
    void analyseSlice(size_t index);
    void updatePitchRatios();

    float detectPitch(const std::vector<float>& buffer, size_t start, size_t end, double sampleRate) const;
    int degreeForPitch(float pitch) const;
    int nearestDegreeForPitch(float pitch) const;
    float frequencyForDegree(int degree) const;

    size_t getSliceCount() const;
    size_t getSliceStart(size_t index) const;
    size_t getSliceEnd(size_t index) const;
    float getSliceLengthMs(size_t index) const;

    void addSlice(size_t samplePosition);
    void removeSlice(size_t index);
    size_t sliceAtX(float x, float width) const;
    int sliceBoundaryAtX(float x, float width, float tolerancePx) const;
    size_t sampleAtX(float x, float width) const;
    void setManualDegree(size_t index, int degree);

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
                         int direction) const;

    json_t* dataToJson() override;
    void dataFromJson(json_t* rootJ) override;
};

struct BeatSlicerWidget : rack::app::ModuleWidget {
    BSLedDisplay* display = nullptr;
    BeatSlicerWidget(BeatSlicer* module);
    void appendContextMenu(rack::ui::Menu* menu) override;
    void step() override;
};
