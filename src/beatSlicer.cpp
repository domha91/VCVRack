#include "beatSlicer.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cctype>
#include <fstream>
#include <limits>
#include <sstream>

#include <osdialog.h>

namespace {

static uint16_t readU16(const unsigned char* p) {
    return uint16_t(p[0]) | (uint16_t(p[1]) << 8);
}

static uint32_t readU32(const unsigned char* p) {
    return uint32_t(p[0]) | (uint32_t(p[1]) << 8) | (uint32_t(p[2]) << 16) | (uint32_t(p[3]) << 24);
}

static float clampAudio(float x) {
    return std::max(-1.f, std::min(1.f, x));
}

static std::string baseName(const std::string& path) {
    size_t p = path.find_last_of("/\\");
    return p == std::string::npos ? path : path.substr(p + 1);
}

static std::string extensionLower(const std::string& path) {
    size_t p = path.find_last_of('.');
    if (p == std::string::npos)
        return "";
    std::string e = path.substr(p + 1);
    std::transform(e.begin(), e.end(), e.begin(), [](unsigned char c) { return char(std::tolower(c)); });
    return e;
}

static double centsToRatio(double cents) {
    return std::pow(2.0, cents / 1200.0);
}

static double wrapCents(double cents, double period) {
    double r = std::fmod(cents, period);
    if (r < 0.0)
        r += period;
    return r;
}

static int wrapIndex(int value, int count) {
    if (count <= 0)
        return 0;
    int r = value % count;
    return r < 0 ? r + count : r;
}

static NVGcolor degreeColour(int degree) {
    // Stable pseudo-random palette. The same scale degree always receives the same colour.
    uint32_t x = uint32_t(degree * 2654435761u + 2246822519u);
    x ^= x >> 13;
    x *= 1274126177u;
    float r = 0.30f + 0.55f * float((x >> 0) & 0xff) / 255.f;
    float g = 0.30f + 0.55f * float((x >> 8) & 0xff) / 255.f;
    float b = 0.30f + 0.55f * float((x >> 16) & 0xff) / 255.f;
    return nvgRGBAf(r, g, b, 1.f);
}

static float lerpSample(const std::vector<float>& b, double p) {
    if (b.empty() || p < 0.0 || p >= double(b.size() - 1))
        return 0.f;
    size_t i = size_t(p);
    float f = float(p - double(i));
    return b[i] + (b[i + 1] - b[i]) * f;
}

} // namespace

namespace DominicStudio {

bool loadWav(const std::string& path, std::shared_ptr<AudioData>* audio, std::string* error) {
    std::ifstream f(path.c_str(), std::ios::binary);
    if (!f) {
        if (error) *error = "Could not open WAV file";
        return false;
    }

    char riff[4] = {}, wave[4] = {};
    unsigned char sizeBytes[4] = {};
    f.read(riff, 4);
    f.read(reinterpret_cast<char*>(sizeBytes), 4);
    f.read(wave, 4);
    if (!f || std::memcmp(riff, "RIFF", 4) != 0 || std::memcmp(wave, "WAVE", 4) != 0) {
        if (error) *error = "Not a RIFF/WAVE file";
        return false;
    }

    uint16_t format = 0, channels = 0, bits = 0, blockAlign = 0;
    uint32_t sampleRate = 0;
    std::vector<unsigned char> data;

    while (f) {
        char id[4] = {};
        unsigned char bytes[4] = {};
        f.read(id, 4);
        f.read(reinterpret_cast<char*>(bytes), 4);
        if (!f)
            break;
        uint32_t n = readU32(bytes);

        if (std::memcmp(id, "fmt ", 4) == 0) {
            if (n < 16) {
                if (error) *error = "Invalid fmt chunk";
                return false;
            }
            std::vector<unsigned char> fmt(n);
            f.read(reinterpret_cast<char*>(fmt.data()), n);
            format = readU16(fmt.data());
            channels = readU16(fmt.data() + 2);
            sampleRate = readU32(fmt.data() + 4);
            blockAlign = readU16(fmt.data() + 12);
            bits = readU16(fmt.data() + 14);
        }
        else if (std::memcmp(id, "data", 4) == 0) {
            data.resize(n);
            f.read(reinterpret_cast<char*>(data.data()), n);
        }
        else {
            f.seekg(n, std::ios::cur);
        }
        if (n & 1u)
            f.seekg(1, std::ios::cur);
    }

    if (format != 1 || channels == 0 || sampleRate == 0 || blockAlign == 0 ||
        (bits != 8 && bits != 16 && bits != 24 && bits != 32) || data.empty()) {
        if (error) *error = "Unsupported WAV: PCM 8/16/24/32-bit required";
        return false;
    }

    size_t bytesPerSample = bits / 8;
    size_t frames = data.size() / blockAlign;
    std::shared_ptr<AudioData> out(new AudioData);
    out->sampleRate = double(sampleRate);
    out->left.assign(frames, 0.f);
    out->right.assign(frames, 0.f);

    for (size_t i = 0; i < frames; ++i) {
        const unsigned char* frame = data.data() + i * blockAlign;
        auto decode = [&](size_t channel) -> float {
            size_t offset = channel * bytesPerSample;
            if (offset + bytesPerSample > blockAlign)
                return 0.f;
            const unsigned char* p = frame + offset;
            if (bits == 8)
                return float(int(p[0]) - 128) / 128.f;
            if (bits == 16)
                return float(int16_t(readU16(p))) / 32768.f;
            if (bits == 24) {
                int32_t v = int32_t(p[0]) | (int32_t(p[1]) << 8) | (int32_t(p[2]) << 16);
                if (v & 0x800000)
                    v |= int32_t(0xff000000);
                return float(v) / 8388608.f;
            }
            return float(int32_t(readU32(p))) / 2147483648.f;
        };
        out->left[i] = clampAudio(decode(0));
        out->right[i] = channels > 1 ? clampAudio(decode(1)) : out->left[i];
    }

    *audio = out;
    return true;
}

bool loadScala(const std::string& path, std::string* name, std::vector<double>* cents, std::string* error) {
    std::ifstream f(path.c_str());
    if (!f) {
        if (error) *error = "Could not open Scala file";
        return false;
    }

    std::vector<std::string> lines;
    std::string line;
    while (std::getline(f, line)) {
        size_t comment = line.find('!');
        if (comment != std::string::npos)
            line.erase(comment);
        if (line.find_first_not_of(" \t\r\n") != std::string::npos)
            lines.push_back(line);
    }
    if (lines.size() < 2) {
        if (error) *error = "Incomplete Scala file";
        return false;
    }

    if (name)
        *name = lines[0];
    int count = 0;
    std::istringstream(lines[1]) >> count;
    if (count <= 0) {
        if (error) *error = "Invalid Scala degree count";
        return false;
    }

    cents->clear();
    cents->push_back(0.0);
    for (int i = 0; i < count; ++i) {
        if (size_t(i + 2) >= lines.size()) {
            if (error) *error = "Missing Scala intervals";
            cents->clear();
            return false;
        }
        std::string token;
        std::istringstream(lines[i + 2]) >> token;
        try {
            size_t slash = token.find('/');
            if (slash != std::string::npos) {
                double a = std::stod(token.substr(0, slash));
                double b = std::stod(token.substr(slash + 1));
                if (a <= 0.0 || b <= 0.0)
                    throw std::runtime_error("invalid ratio");
                cents->push_back(1200.0 * std::log2(a / b));
            }
            else {
                cents->push_back(std::stod(token));
            }
        }
        catch (...) {
            if (error) *error = "Invalid Scala interval: " + token;
            cents->clear();
            return false;
        }
    }

    // Scala files normally end with the period, so this vector is degree 0..period.
    if (cents->size() < 2 || cents->back() <= 0.0) {
        if (error) *error = "Scala scale has no positive period";
        cents->clear();
        return false;
    }
    return true;
}

bool loadTun(const std::string& path, std::string* name, std::vector<double>* cents, std::string* error) {
    std::ifstream f(path.c_str());
    if (!f) {
        if (error) *error = "Could not open TUN file";
        return false;
    }

    cents->clear();
    std::string line;
    while (std::getline(f, line)) {
        size_t comment = line.find_first_of("#;");
        if (comment != std::string::npos)
            line.erase(comment);

        size_t equals = line.find('=');
        if (equals != std::string::npos) {
            std::string key = line.substr(0, equals);
            if (name && key.find("name") != std::string::npos)
                *name = line.substr(equals + 1);
            continue;
        }

        std::istringstream ss(line);
        double v;
        if (ss >> v)
            cents->push_back(v);
    }

    if (cents->empty()) {
        if (error) *error = "No numeric intervals found in TUN";
        return false;
    }
    if (std::fabs(cents->front()) > 1e-6)
        cents->insert(cents->begin(), 0.0);
    if (cents->size() < 2 || cents->back() <= 0.0) {
        if (error) *error = "TUN scale has no positive period";
        cents->clear();
        return false;
    }
    return true;
}

} // namespace DominicStudio

BSLedDisplay::BSLedDisplay() {}

void BSLedDisplay::generateWaveformPoints(const std::vector<float>& buffer, const std::vector<size_t>& slices) {
    std::lock_guard<std::mutex> lock(waveformMutex);
    waveformPoints.clear();
    slicePoints = slices;
    if (buffer.empty() || box.size.x <= 2)
        return;

    int width = std::max(1, int(box.size.x));
    waveformPoints.reserve(size_t(width) * 2);
    for (int x = 0; x < width; ++x) {
        size_t a = std::min(buffer.size() - 1, size_t(double(x) / double(width) * buffer.size()));
        size_t z = std::min(buffer.size(), size_t(double(x + 1) / double(width) * buffer.size()));
        float lo = 1.f;
        float hi = -1.f;
        if (z <= a) {
            lo = hi = buffer[a];
        }
        else {
            for (size_t i = a; i < z; ++i) {
                lo = std::min(lo, buffer[i]);
                hi = std::max(hi, buffer[i]);
            }
        }
        waveformPoints.push_back(lo);
        waveformPoints.push_back(hi);
    }
}

void BSLedDisplay::drawLayer(const rack::widget::Widget::DrawArgs& args, int layer) {
    if (layer != 1)
        return;

    const float w = box.size.x;
    const float h = box.size.y;
    // Reserve a compact status/header strip above the waveform.  The SVG artwork
    // deliberately leaves this area visible so the imported tuning can be read
    // without covering the waveform itself.
    const float headerBottom = 31.f;
    const float top = headerBottom + 2.f;
    const float bottom = h - 25.f;
    const float centre = (top + bottom) * 0.5f;

    nvgBeginPath(args.vg);
    nvgRoundedRect(args.vg, 0, 0, w, h, 3.f);
    nvgFillColor(args.vg, nvgRGB(8, 10, 9));
    nvgFill(args.vg);

    std::lock_guard<std::mutex> lock(waveformMutex);

    if (!waveformPoints.empty()) {
        float graphHeight = bottom - top;
        nvgBeginPath(args.vg);
        nvgStrokeColor(args.vg, nvgRGB(175, 210, 44));
        nvgStrokeWidth(args.vg, 0.8f);
        for (size_t i = 0; i + 1 < waveformPoints.size(); i += 2) {
            float x = float(i / 2);
            nvgMoveTo(args.vg, x, centre - waveformPoints[i + 1] * graphHeight * .45f);
            nvgLineTo(args.vg, x, centre - waveformPoints[i] * graphHeight * .45f);
        }
        nvgStroke(args.vg);
    }

    if (module && !slicePoints.empty()) {
        size_t total = module->getSliceCount() ? module->getSliceEnd(module->getSliceCount() - 1) : 0;
        if (total > 0) {
            // Coloured slice bands show the currently assigned scale degree.
            for (size_t i = 0; i < slicePoints.size(); ++i) {
                float x0 = float(double(slicePoints[i]) / double(total) * w);
                float x1 = i + 1 < slicePoints.size()
                    ? float(double(slicePoints[i + 1]) / double(total) * w)
                    : w;
                int degree = (i < module->manualDegrees.size()) ? module->manualDegrees[i] : 0;
                NVGcolor c = degreeColour(degree);
                nvgBeginPath(args.vg);
                nvgRect(args.vg, x0, top, std::max(1.f, x1 - x0), bottom - top);
                nvgFillColor(args.vg, nvgRGBAf(c.r, c.g, c.b, i == module->displaySlice.load() ? .20f : .08f));
                nvgFill(args.vg);

                nvgBeginPath(args.vg);
                nvgStrokeColor(args.vg, i == module->displaySlice.load() ? nvgRGB(255, 220, 90) : nvgRGB(65, 65, 65));
                nvgStrokeWidth(args.vg, i == module->displaySlice.load() ? 1.2f : .5f);
                nvgMoveTo(args.vg, x0, top);
                nvgLineTo(args.vg, x0, bottom);
                nvgStroke(args.vg);

                // Translucent vertical pitch slider. Centre is degree 0 (scale root).
                if (i < module->manualDegrees.size()) {
                    const int d = module->manualDegrees[i];
                    const float pixelsPerDegree = 8.f;
                    float y = centre - float(d) * pixelsPerDegree;
                    if (y >= top - 8.f && y <= bottom + 8.f) {
                        nvgBeginPath(args.vg);
                        nvgRoundedRect(args.vg, x0 + 1.f, y - 4.f, std::max(2.f, x1 - x0 - 2.f), 8.f, 2.f);
                        nvgFillColor(args.vg, nvgRGBAf(c.r, c.g, c.b, .58f));
                        nvgFill(args.vg);
                        nvgStrokeColor(args.vg, nvgRGBAf(1.f, 1.f, 1.f, .65f));
                        nvgStrokeWidth(args.vg, .7f);
                        nvgStroke(args.vg);
                    }
                }
            }

            float px = module->displayProgress.load() * w;
            nvgBeginPath(args.vg);
            nvgStrokeColor(args.vg, nvgRGB(245, 245, 245));
            nvgStrokeWidth(args.vg, 1.f);
            nvgMoveTo(args.vg, px, top);
            nvgLineTo(args.vg, px, bottom);
            nvgStroke(args.vg);
        }
    }

    nvgFontFace(args.vg, "sans");

    std::string file = "NO AUDIO";
    std::string tuning = "12TET";
    std::string tuningFile = "Built-in 12TET";
    int tuningDegrees = 12;
    double tuningPeriod = 1200.0;
    if (module) {
        if (!module->currentAudioFile.empty())
            file = baseName(module->currentAudioFile);
        tuning = module->scaleName.empty() ? "12TET" : module->scaleName;
        if (!module->scaleFilePath.empty())
            tuningFile = baseName(module->scaleFilePath);
        else if (module->scaleName != "12TET" && !module->scaleName.empty())
            tuningFile = "Imported scale";
        if (module->scaleCents.size() >= 2) {
            tuningDegrees = int(module->scaleCents.size() - 1);
            tuningPeriod = module->scaleCents.back();
        }
    }

    // Dedicated tuning status area.  In particular, show the actual imported
    // .scl/.tun filename rather than only the Scala description/name.
    nvgBeginPath(args.vg);
    nvgRoundedRect(args.vg, 2.f, 2.f, w - 4.f, headerBottom - 4.f, 2.f);
    nvgFillColor(args.vg, nvgRGBAf(.08f, .08f, .08f, .92f));
    nvgFill(args.vg);

    nvgFontSize(args.vg, 8.5f);
    nvgFillColor(args.vg, nvgRGB(230, 230, 230));
    nvgTextAlign(args.vg, NVG_ALIGN_LEFT | NVG_ALIGN_BASELINE);
    std::string audioLabel = std::string("AUDIO  ") + file;
    nvgText(args.vg, 5.f, 11.f, audioLabel.c_str(), nullptr);

    std::string scaleLabel = std::string("SCALE  ") + tuning;
    nvgText(args.vg, 5.f, 23.f, scaleLabel.c_str(), nullptr);

    nvgTextAlign(args.vg, NVG_ALIGN_RIGHT | NVG_ALIGN_BASELINE);
    std::string importedLabel = std::string("SCL/TUN  ") + tuningFile;
    nvgText(args.vg, w - 5.f, 11.f, importedLabel.c_str(), nullptr);

    char tuningInfo[96];
    std::snprintf(tuningInfo, sizeof(tuningInfo), "%d DEG  %.1f C PERIOD", tuningDegrees, tuningPeriod);
    nvgText(args.vg, w - 5.f, 23.f, tuningInfo, nullptr);

    char info[128];
    char pitch[128];
    std::snprintf(info, sizeof(info), "SLICE %zu/%zu   %.1f ms",
                  module ? module->displaySlice.load() + 1 : 0,
                  module ? module->getSliceCount() : 0,
                  module ? module->displayLength.load() : 0.f);
    std::snprintf(pitch, sizeof(pitch), "PITCH %.1f Hz   DEG %d",
                  module ? module->displayPitch.load() : 0.f,
                  module ? module->displayDegree.load() : 0);

    nvgFontSize(args.vg, 9.f);
    nvgFillColor(args.vg, nvgRGB(205, 205, 205));
    nvgTextAlign(args.vg, NVG_ALIGN_LEFT | NVG_ALIGN_BASELINE);
    nvgText(args.vg, 4, h - 12, pitch, nullptr);
    nvgTextAlign(args.vg, NVG_ALIGN_RIGHT | NVG_ALIGN_BASELINE);
    nvgText(args.vg, w - 4, h - 12, info, nullptr);
}

void BSLedDisplay::onButton(const rack::event::Button& e) {
    if (!module || e.button != GLFW_MOUSE_BUTTON_LEFT || e.action != GLFW_PRESS) {
        rack::widget::TransparentWidget::onButton(e);
        return;
    }

    const float graphTop = 35.f;
    const float graphBottom = box.size.y - 25.f;
    if (e.pos.y < graphTop || e.pos.y > graphBottom || module->getSliceCount() == 0) {
        rack::widget::TransparentWidget::onButton(e);
        return;
    }

    lastClickX = e.pos.x;
    lastClickY = e.pos.y;
    size_t index = module->sliceAtX(e.pos.x, box.size.x);
    if (index >= module->getSliceCount())
        return;

    // Keep the ordinary click behaviour for selecting and pitch-dragging.
    // Rack will subsequently issue DoubleClick because this Button event is
    // consumed; onDoubleClick() then turns the same gesture into slice editing.
    if (e.mods & GLFW_MOD_CONTROL) {
        module->addSlice(module->sampleAtX(e.pos.x, box.size.x));
        e.consume(this);
        return;
    }
    if (e.mods & GLFW_MOD_SHIFT) {
        module->removeSlice(index);
        e.consume(this);
        return;
    }

    module->currentSlice = index;
    module->displaySlice = index;
    module->dragSlice = int(index);
    module->dragStartY = e.pos.y;
    module->dragAccumulatedY = 0.f;
    module->dragStartDegree = index < module->manualDegrees.size() ? module->manualDegrees[index] : 0;
    e.consume(this);
}

void BSLedDisplay::onDoubleClick(const rack::event::DoubleClick& e) {
    if (!module)
        return;

    // Double-click is deliberately reserved for editing the slice map:
    //   * near an existing internal boundary -> remove that slice
    //   * elsewhere in the waveform -> add a new slice at the clicked sample
    // The DoubleClickEvent itself has no mouse position in Rack 2, so use the
    // position stored by the immediately preceding Button event.
    const float x = lastClickX;
    const float y = lastClickY;
    const float graphTop = 35.f;
    const float graphBottom = box.size.y - 25.f;
    if (y < graphTop || y > graphBottom || box.size.x <= 0.f)
        return;

    int boundary = module->sliceBoundaryAtX(x, box.size.x, 7.f);
    if (boundary > 0) {
        module->removeSlice(size_t(boundary));
    }
    else {
        module->addSlice(module->sampleAtX(x, box.size.x));
    }

    module->dragSlice = -1;
    e.consume(this);
}

void BSLedDisplay::onDragMove(const rack::event::DragMove& e) {
    if (!module || e.button != GLFW_MOUSE_BUTTON_LEFT || module->dragSlice < 0) {
        rack::widget::TransparentWidget::onDragMove(e);
        return;
    }

    // One scale degree per eight display pixels. Up is higher pitch.
    module->dragAccumulatedY += e.mouseDelta.y;
    int delta = int(std::lround(-module->dragAccumulatedY / 8.f));
    int degree = module->dragStartDegree + delta;
    module->setManualDegree(size_t(module->dragSlice), degree);
    e.consume(this);
}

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

    maxRecordSamples = size_t(44100 * 5);
}

void BeatSlicer::onSampleRateChange(const SampleRateChangeEvent& e) {
    Module::onSampleRateChange(e);
    if (!recording)
        return;
    maxRecordSamples = size_t(e.sampleRate * 5.0);
}

void BeatSlicer::onReset(const ResetEvent& e) {
    Module::onReset(e);
    stopPlayback();
    recording = false;
    lights[RECORD_LIGHT_LIGHT].setBrightness(0.f);
}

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

    std::shared_ptr<DominicStudio::AudioData> audio = std::atomic_load(&audioData);
    size_t total = audio ? audio->left.size() : recordingLeft.size();
    size_t start = getSliceStart(index);
    size_t end = index + 1 < slicePoints.size() ? slicePoints[index + 1] : total;
    return std::max(start + 1, end);
}

float BeatSlicer::getSliceLengthMs(size_t index) const {
    size_t a = getSliceStart(index);
    size_t z = getSliceEnd(index);
    return audioSampleRate > 0.0 && z > a ? float(double(z - a) * 1000.0 / audioSampleRate) : 0.f;
}

void BeatSlicer::startRecording(double sampleRate) {
    if (recording)
        return;

    std::atomic_store(&audioData, std::shared_ptr<DominicStudio::AudioData>());
    recordingLeft.clear();
    recordingRight.clear();
    recordingLeft.reserve(size_t(sampleRate * 5.0));
    recordingRight.reserve(size_t(sampleRate * 5.0));
    audioSampleRate = sampleRate;
    maxRecordSamples = size_t(sampleRate * 5.0);
    currentAudioFile.clear();
    slicePoints.clear();
    detectedPitches.clear();
    automaticDegrees.clear();
    manualDegrees.clear();
    pitchRatios.clear();
    stopPlayback();
    recording = true;
    lights[RECORD_LIGHT_LIGHT].setBrightness(1.f);
}

void BeatSlicer::stopRecording() {
    if (!recording)
        return;

    recording = false;
    lights[RECORD_LIGHT_LIGHT].setBrightness(0.f);

    if (recordingLeft.empty())
        return;

    std::shared_ptr<DominicStudio::AudioData> data(new DominicStudio::AudioData);
    data->left.swap(recordingLeft);
    data->right.swap(recordingRight);
    data->sampleRate = audioSampleRate;
    std::atomic_store(&audioData, data);
    autoDetectSlices();
}

void BeatSlicer::loadAudioFile(const std::string& path) {
    std::shared_ptr<DominicStudio::AudioData> data;
    std::string error;
    if (!DominicStudio::loadWav(path, &data, &error)) {
        WARN("beatSlicer: %s", error.c_str());
        return;
    }

    recordingLeft.clear();
    recordingRight.clear();
    audioSampleRate = data->sampleRate;
    currentAudioFile = path;
    std::atomic_store(&audioData, data);
    stopPlayback();
    autoDetectSlices();
}

void BeatSlicer::importScaleFile(const std::string& path) {
    std::string name;
    std::string error;
    std::vector<double> cents;
    std::string ext = extensionLower(path);
    bool ok = false;

    if (ext == "scl")
        ok = DominicStudio::loadScala(path, &name, &cents, &error);
    else if (ext == "tun")
        ok = DominicStudio::loadTun(path, &name, &cents, &error);
    else
        error = "Unknown tuning format";

    if (!ok || cents.size() < 2) {
        WARN("beatSlicer tuning import failed: %s", error.c_str());
        return;
    }

    scaleCents = cents;
    scaleName = name.empty() ? baseName(path) : name;
    scaleFilePath = path;
    currentScale = scaleName;
    rebuildSliceAnalysis();
}

void BeatSlicer::autoDetectSlices() {
    std::shared_ptr<DominicStudio::AudioData> audio = std::atomic_load(&audioData);
    const std::vector<float>* b = audio ? &audio->left : &recordingLeft;
    if (!b || b->empty()) {
        slicePoints.clear();
        rebuildSliceAnalysis();
        return;
    }

    const size_t n = b->size();
    const size_t frame = std::max<size_t>(64, size_t(audioSampleRate * 0.008));
    const size_t hop = std::max<size_t>(32, frame / 2);
    // Keep the detector useful for fast breakbeats as well as slower loops.
    // Manual double-click editing is available when the transient detector needs
    // to be corrected, so this threshold intentionally favours recall.
    const size_t minDistance = std::max<size_t>(1, size_t(audioSampleRate * 0.020));

    std::vector<float> energy;
    for (size_t p = 0; p + frame <= n; p += hop) {
        double sum = 0.0;
        for (size_t i = p; i < p + frame; ++i)
            sum += double((*b)[i]) * double((*b)[i]);
        energy.push_back(float(std::sqrt(sum / double(frame))));
    }

    slicePoints.clear();
    slicePoints.push_back(0);
    size_t last = 0;

    if (energy.size() >= 5) {
        for (size_t k = 2; k + 2 < energy.size(); ++k) {
            size_t lo = k > 8 ? k - 8 : 0;
            size_t hi = std::min(energy.size() - 1, k + 8);
            double mean = 0.0;
            int count = 0;
            for (size_t j = lo; j <= hi; ++j) {
                if (j == k)
                    continue;
                mean += energy[j];
                ++count;
            }
            mean /= double(std::max(1, count));
            float novelty = std::max(0.f, energy[k] - float(mean));
            bool localMaximum = energy[k] >= energy[k - 1] && energy[k] >= energy[k + 1];
            if (localMaximum && novelty > std::max(.009f, float(mean) * .50f)) {
                // Search a few frames backwards for the actual energy rise so the
                // slice is placed closer to the transient rather than at the centre
                // of the analysis frame.
                size_t onsetFrame = k;
                size_t searchStart = k > 4 ? k - 4 : 1;
                for (size_t j = k; j > searchStart; --j) {
                    if (energy[j] > energy[j - 1] * 1.03f)
                        onsetFrame = j - 1;
                    else
                        break;
                }
                size_t sample = std::min(n - 1, onsetFrame * hop);
                if (sample >= last + minDistance) {
                    slicePoints.push_back(sample);
                    last = sample;
                }
            }
        }
    }

    // If a very sparse signal produces no useful transients, divide it into a small
    // number of musically useful regions rather than leaving the module unusable.
    if (slicePoints.size() == 1 && n > size_t(audioSampleRate * .15)) {
        size_t pieces = std::min<size_t>(16, std::max<size_t>(2, n / std::max<size_t>(1, size_t(audioSampleRate * .25))));
        for (size_t i = 1; i < pieces; ++i)
            slicePoints.push_back(n * i / pieces);
    }

    rebuildSliceAnalysis();
}

void BeatSlicer::rebuildSliceAnalysis() {
    detectedPitches.assign(slicePoints.size(), 0.f);
    automaticDegrees.assign(slicePoints.size(), 0);
    manualDegrees.assign(slicePoints.size(), 0);
    pitchRatios.assign(slicePoints.size(), 1.f);

    for (size_t i = 0; i < slicePoints.size(); ++i)
        analyseSlice(i);

    updatePitchRatios();
    if (currentSlice >= slicePoints.size())
        currentSlice = slicePoints.empty() ? 0 : slicePoints.size() - 1;
}

float BeatSlicer::detectPitch(const std::vector<float>& buffer, size_t start, size_t end, double sampleRate) const {
    if (sampleRate <= 0.0 || end <= start + 64)
        return 0.f;

    size_t length = end - start;
    size_t n = std::min<size_t>(length, 8192);
    size_t offset = start + (length > n ? (length - n) / 2 : 0);

    std::vector<float> x(n);
    double mean = 0.0;
    for (size_t i = 0; i < n; ++i)
        mean += buffer[offset + i];
    mean /= double(n);

    double rms = 0.0;
    for (size_t i = 0; i < n; ++i) {
        x[i] = float(buffer[offset + i] - mean);
        rms += double(x[i]) * double(x[i]);
    }
    rms = std::sqrt(rms / double(n));
    if (rms < .0025)
        return 0.f;

    // Difference-function / normalized autocorrelation pitch detector. It is cheap,
    // deterministic, and substantially less octave-prone than a single zero-crossing
    // measurement for harmonic loop material.
    size_t minLag = std::max<size_t>(2, size_t(sampleRate / 1200.0));
    size_t maxLag = std::min<size_t>(n / 2, size_t(sampleRate / 40.0));
    if (maxLag <= minLag)
        return 0.f;

    float bestScore = -1.f;
    size_t bestLag = 0;
    for (size_t lag = minLag; lag <= maxLag; ++lag) {
        double dot = 0.0;
        double a = 0.0;
        double b = 0.0;
        size_t m = n - lag;
        for (size_t i = 0; i < m; ++i) {
            dot += double(x[i]) * x[i + lag];
            a += double(x[i]) * x[i];
            b += double(x[i + lag]) * x[i + lag];
        }
        if (a <= 1e-12 || b <= 1e-12)
            continue;
        float score = float(dot / std::sqrt(a * b));
        if (score > bestScore) {
            bestScore = score;
            bestLag = lag;
        }
    }

    if (bestLag == 0 || bestScore < .52f)
        return 0.f;

    // Small parabolic refinement around the best lag.
    double refinedLag = double(bestLag);
    if (bestLag > minLag && bestLag < maxLag) {
        auto corr = [&](size_t lag) {
            double dot = 0.0, a = 0.0, b = 0.0;
            size_t m = n - lag;
            for (size_t i = 0; i < m; ++i) {
                dot += double(x[i]) * x[i + lag];
                a += double(x[i]) * x[i];
                b += double(x[i + lag]) * x[i + lag];
            }
            return (a > 1e-12 && b > 1e-12) ? dot / std::sqrt(a * b) : -1.0;
        };
        double ym = corr(bestLag - 1);
        double y0 = corr(bestLag);
        double yp = corr(bestLag + 1);
        double denom = ym - 2.0 * y0 + yp;
        if (std::fabs(denom) > 1e-9)
            refinedLag += 0.5 * (ym - yp) / denom;
    }

    if (refinedLag <= 0.0)
        return 0.f;
    return float(sampleRate / refinedLag);
}

int BeatSlicer::nearestDegreeForPitch(float pitch) const {
    if (pitch <= 0.f || scaleCents.size() < 2)
        return 0;

    const int count = int(scaleCents.size() - 1);
    const double period = scaleCents.back();
    const double cents = 1200.0 * std::log2(double(pitch) / 440.0);
    const int octave = int(std::floor(cents / period));
    const double wrapped = wrapCents(cents - octave * period, period);

    double bestDistance = std::numeric_limits<double>::max();
    int best = 0;
    for (int i = 0; i < count; ++i) {
        double d = std::fabs(scaleCents[size_t(i)] - wrapped);
        d = std::min(d, period - d);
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
    const int count = int(scaleCents.size() - 1);
    int octave = int(std::floor(double(degree) / double(count)));
    int index = degree - octave * count;
    if (index < 0) {
        index += count;
        --octave;
    }
    double cents = double(octave) * scaleCents.back() + scaleCents[size_t(index)];
    return float(440.0 * centsToRatio(cents));
}

void BeatSlicer::analyseSlice(size_t index) {
    std::shared_ptr<DominicStudio::AudioData> audio = std::atomic_load(&audioData);
    const std::vector<float>* b = audio ? &audio->left : &recordingLeft;
    if (!b || index >= slicePoints.size())
        return;

    float pitch = detectPitch(*b, getSliceStart(index), getSliceEnd(index), audioSampleRate);
    detectedPitches[index] = pitch;
    automaticDegrees[index] = degreeForPitch(pitch);
    manualDegrees[index] = automaticDegrees[index];
}

void BeatSlicer::updatePitchRatios() {
    pitchRatios.assign(slicePoints.size(), 1.f);
    for (size_t i = 0; i < slicePoints.size(); ++i) {
        if (detectedPitches[i] > 0.f) {
            float target = frequencyForDegree(manualDegrees[i]);
            pitchRatios[i] = target > 0.f ? target / detectedPitches[i] : 1.f;
        }
    }
}

void BeatSlicer::addSlice(size_t samplePosition) {
    std::shared_ptr<DominicStudio::AudioData> audio = std::atomic_load(&audioData);
    size_t total = audio ? audio->left.size() : recordingLeft.size();
    if (total < 2 || samplePosition == 0 || samplePosition >= total - 1)
        return;

    if (std::find(slicePoints.begin(), slicePoints.end(), samplePosition) != slicePoints.end())
        return;

    std::vector<size_t>::iterator it = std::lower_bound(slicePoints.begin(), slicePoints.end(), samplePosition);
    size_t index = size_t(it - slicePoints.begin());
    slicePoints.insert(it, samplePosition);
    detectedPitches.insert(detectedPitches.begin() + std::min(index, detectedPitches.size()), 0.f);
    automaticDegrees.insert(automaticDegrees.begin() + std::min(index, automaticDegrees.size()), 0);
    manualDegrees.insert(manualDegrees.begin() + std::min(index, manualDegrees.size()), 0);
    pitchRatios.insert(pitchRatios.begin() + std::min(index, pitchRatios.size()), 1.f);
    analyseSlice(index);
    if (index > 0)
        analyseSlice(index - 1);
    updatePitchRatios();
}

void BeatSlicer::removeSlice(size_t index) {
    if (index >= slicePoints.size() || index == 0 || slicePoints.size() <= 1)
        return;

    slicePoints.erase(slicePoints.begin() + index);
    if (index < detectedPitches.size()) detectedPitches.erase(detectedPitches.begin() + index);
    if (index < automaticDegrees.size()) automaticDegrees.erase(automaticDegrees.begin() + index);
    if (index < manualDegrees.size()) manualDegrees.erase(manualDegrees.begin() + index);
    if (index < pitchRatios.size()) pitchRatios.erase(pitchRatios.begin() + index);
    if (currentSlice >= slicePoints.size())
        currentSlice = slicePoints.size() - 1;
    updatePitchRatios();
}

size_t BeatSlicer::sliceAtX(float x, float width) const {
    if (slicePoints.empty() || width <= 0.f)
        return 0;
    std::shared_ptr<DominicStudio::AudioData> audio = std::atomic_load(&audioData);
    size_t total = audio ? audio->left.size() : recordingLeft.size();
    if (total == 0)
        return 0;
    size_t sample = size_t(math::clamp(x / width, 0.f, 0.999999f) * float(total));
    std::vector<size_t>::const_iterator it = std::upper_bound(slicePoints.begin(), slicePoints.end(), sample);
    if (it == slicePoints.begin())
        return 0;
    return std::min(slicePoints.size() - 1, size_t(it - slicePoints.begin() - 1));
}

size_t BeatSlicer::sampleAtX(float x, float width) const {
    if (width <= 0.f)
        return 0;
    std::shared_ptr<DominicStudio::AudioData> audio = std::atomic_load(&audioData);
    size_t total = audio ? audio->left.size() : recordingLeft.size();
    if (total < 2)
        return 0;
    float normal = math::clamp(x / width, 0.f, 0.999999f);
    return size_t(normal * float(total - 1));
}

int BeatSlicer::sliceBoundaryAtX(float x, float width, float tolerancePx) const {
    if (slicePoints.size() < 2 || width <= 0.f)
        return -1;
    std::shared_ptr<DominicStudio::AudioData> audio = std::atomic_load(&audioData);
    size_t total = audio ? audio->left.size() : recordingLeft.size();
    if (total < 2)
        return -1;

    float target = math::clamp(x, 0.f, width);
    int best = -1;
    float bestDistance = tolerancePx;
    for (size_t i = 1; i < slicePoints.size(); ++i) {
        float bx = float(double(slicePoints[i]) / double(total) * double(width));
        float distance = std::fabs(target - bx);
        if (distance <= bestDistance) {
            bestDistance = distance;
            best = int(i);
        }
    }
    return best;
}

void BeatSlicer::setManualDegree(size_t index, int degree) {
    if (index >= manualDegrees.size())
        return;
    manualDegrees[index] = degree;
    updatePitchRatios();
}

void BeatSlicer::startSlice(size_t index, int direction) {
    if (slicePoints.empty())
        return;
    playbackSlice = std::min(index, slicePoints.size() - 1);
    currentSlice = playbackSlice;
    playbackDirection = direction >= 0 ? 1 : -1;
    playbackTime = 0.0;
    playbackActive = true;
}

void BeatSlicer::stopPlayback() {
    playbackActive = false;
    playbackTime = 0.0;
    displayProgress = 0.f;
}

int BeatSlicer::getSelectedSliceFromInputs() {
    size_t count = getSliceCount();
    if (!count)
        return 0;

    float cv = params[SLICE_KNOB_PARAM].getValue();
    if (inputs[SLICE_INPUT_INPUT].isConnected())
        cv = inputs[SLICE_INPUT_INPUT].getVoltage() / 10.f;
    cv = math::clamp(cv, 0.f, 1.f);
    return math::clamp(int(std::lround(cv * float(count - 1))), 0, int(count - 1));
}

int BeatSlicer::getMode() {
    float mode = params[MODE_SWITCH_PARAM].getValue();
    if (inputs[MODE_INPUT_INPUT].isConnected())
        mode += inputs[MODE_INPUT_INPUT].getVoltage() / 5.f;
    return math::clamp(int(std::lround(mode)), 0, 2);
}

float BeatSlicer::getStretchRatio() {
    float c = params[STRETCH_KNOB_PARAM].getValue();
    if (inputs[STRETCH_INPUT_INPUT].isConnected())
        c += inputs[STRETCH_INPUT_INPUT].getVoltage() / 10.f;
    c = math::clamp(c, -1.f, 1.f);

    // Centre = normal. Positive = longer/slower. Negative = shorter/faster until
    // the full-negative endpoint, which is reserved for reverse playback.
    if (c >= 0.f)
        return 1.f + c;
    if (c > -0.95f)
        return std::max(.25f, 1.f + c);
    return 1.f;
}

float BeatSlicer::getEnvelope() {
    float env = params[ENV_KNOB_PARAM].getValue();
    if (inputs[ENV_INPUT_INPUT].isConnected())
        env *= math::clamp(inputs[ENV_INPUT_INPUT].getVoltage() / 10.f, 0.f, 1.f);
    return math::clamp(env, 0.f, 1.f);
}

float BeatSlicer::renderGranular(const std::vector<float>& buffer, size_t sliceStart, size_t sliceEnd,
                                 double outputSample, double pitchRatio, double stretchRatio,
                                 int direction) const {
    if (buffer.empty() || sliceEnd <= sliceStart + 2 || pitchRatio <= 0.0 || stretchRatio <= 0.0)
        return 0.f;

    const double grain = std::max(128.0, std::min(2048.0, audioSampleRate * .025));
    const double hop = grain * .5;
    const double outGrain = grain * stretchRatio;
    const double outHop = hop * stretchRatio;
    const double sourceStart = direction > 0 ? double(sliceStart) : double(sliceEnd - 1);
    const double sourceLimit = direction > 0 ? double(sliceEnd - 1) : double(sliceStart);

    if (outputSample < 0.0)
        return 0.f;

    long baseGrain = long(std::floor(outputSample / outHop));
    double sum = 0.0;
    double weight = 0.0;

    // Two neighbouring grains are sufficient with 50% Hann overlap.
    for (long g = std::max<long>(0, baseGrain - 1); g <= baseGrain + 1; ++g) {
        double grainStartOut = double(g) * outHop;
        double local = outputSample - grainStartOut;
        if (local < 0.0 || local >= outGrain)
            continue;

        double phase = local / outGrain;
        double window = 0.5 - 0.5 * std::cos(2.0 * 3.14159265358979323846 * phase);
        double grainCenterOut = grainStartOut + outGrain * 0.5;
        double sourceCenter = sourceStart + double(direction) * (grainCenterOut / stretchRatio);
        double localCentered = local - outGrain * 0.5;
        double source = sourceCenter + double(direction) * (localCentered * pitchRatio);

        bool valid = direction > 0 ? source < sourceLimit : source > sourceLimit;
        if (!valid)
            continue;
        sum += double(lerpSample(buffer, source)) * window;
        weight += window;
    }

    return weight > 1e-6 ? float(sum / weight) : 0.f;
}

void BeatSlicer::process(const ProcessArgs& args) {
    // Record button and external record trigger are edge triggered.
    float buttonSignal = params[RECORD_BUTTON_PARAM].getValue() > .5f ? 10.f : 0.f;
    if (recordButtonTrigger.process(buttonSignal)) {
        if (recording) stopRecording();
        else startRecording(args.sampleRate);
    }
    if (inputs[RECORD_INPUT_INPUT].isConnected() && recordInputTrigger.process(inputs[RECORD_INPUT_INPUT].getVoltage())) {
        if (recording) stopRecording();
        else startRecording(args.sampleRate);
    }

    if (recording) {
        if (recordingLeft.size() < maxRecordSamples) {
            float left = inputs[AUDIO_INPUT_LEFT_INPUT].isConnected() ? inputs[AUDIO_INPUT_LEFT_INPUT].getVoltage() / 10.f : 0.f;
            float right = inputs[AUDIO_INPUT_RIGHT_INPUT].isConnected() ? inputs[AUDIO_INPUT_RIGHT_INPUT].getVoltage() / 10.f : left;
            recordingLeft.push_back(clampAudio(left));
            recordingRight.push_back(clampAudio(right));
        }
        else {
            stopRecording();
        }
        outputs[AUDIO_OUTPUT_LEFT_OUTPUT].setVoltage(0.f);
        outputs[AUDIO_OUTPUT_RIGHT_OUTPUT].setVoltage(0.f);
        return;
    }

    std::shared_ptr<DominicStudio::AudioData> audio = std::atomic_load(&audioData);
    if (!audio || audio->left.empty() || slicePoints.empty()) {
        outputs[AUDIO_OUTPUT_LEFT_OUTPUT].setVoltage(0.f);
        outputs[AUDIO_OUTPUT_RIGHT_OUTPUT].setVoltage(0.f);
        return;
    }

    // Polyphonic slice selection: a channel's CV selects the corresponding slice.
    int selected = getSelectedSliceFromInputs();
    if (inputs[SLICE_INPUT_INPUT].isConnected()) {
        int channels = inputs[SLICE_INPUT_INPUT].getChannels();
        if (channels > 0)
            selected = math::clamp(int(std::lround(math::clamp(inputs[SLICE_INPUT_INPUT].getVoltage(0) / 10.f, 0.f, 1.f) * float(getSliceCount() - 1))), 0, int(getSliceCount() - 1));
    }
    currentSlice = size_t(selected);

    int triggerChannels = inputs[TRIGGER_INPUT_INPUT].isConnected() ? inputs[TRIGGER_INPUT_INPUT].getChannels() : 0;
    if (int(previousTriggerStates.size()) != triggerChannels)
        previousTriggerStates.assign(size_t(triggerChannels), false);
    for (int c = 0; c < triggerChannels; ++c) {
        bool high = inputs[TRIGGER_INPUT_INPUT].getVoltage(c) > 1.f;
        if (high && !previousTriggerStates[size_t(c)]) {
            int s = currentSlice;
            if (inputs[SLICE_INPUT_INPUT].isConnected() && c < inputs[SLICE_INPUT_INPUT].getChannels()) {
                float v = math::clamp(inputs[SLICE_INPUT_INPUT].getVoltage(c) / 10.f, 0.f, 1.f);
                s = math::clamp(int(std::lround(v * float(getSliceCount() - 1))), 0, int(getSliceCount() - 1));
            }
            startSlice(size_t(s));
        }
        previousTriggerStates[size_t(c)] = high;
    }

    int gateChannels = inputs[GATE_INPUT_INPUT].isConnected() ? inputs[GATE_INPUT_INPUT].getChannels() : 0;
    if (int(previousGateStates.size()) != gateChannels)
        previousGateStates.assign(size_t(gateChannels), false);
    bool anyGate = false;
    for (int c = 0; c < gateChannels; ++c) {
        bool high = inputs[GATE_INPUT_INPUT].getVoltage(c) > 1.f;
        anyGate = anyGate || high;
        if (high && !previousGateStates[size_t(c)]) {
            int s = currentSlice;
            if (inputs[SLICE_INPUT_INPUT].isConnected() && c < inputs[SLICE_INPUT_INPUT].getChannels()) {
                float v = math::clamp(inputs[SLICE_INPUT_INPUT].getVoltage(c) / 10.f, 0.f, 1.f);
                s = math::clamp(int(std::lround(v * float(getSliceCount() - 1))), 0, int(getSliceCount() - 1));
            }
            startSlice(size_t(s));
        }
        previousGateStates[size_t(c)] = high;
    }
    if (!anyGate && gateChannels > 0 && getMode() != 2)
        stopPlayback();

    if (!playbackActive) {
        outputs[AUDIO_OUTPUT_LEFT_OUTPUT].setVoltage(0.f);
        outputs[AUDIO_OUTPUT_RIGHT_OUTPUT].setVoltage(0.f);
        displaySlice = currentSlice;
        displayLength = getSliceLengthMs(currentSlice);
        displayPitch = currentSlice < detectedPitches.size() ? detectedPitches[currentSlice] : 0.f;
        displayDegree = (currentSlice < manualDegrees.size() && scaleCents.size() > 1) ? wrapIndex(manualDegrees[currentSlice], int(scaleCents.size() - 1)) + 1 : 0;
        return;
    }

    size_t a = getSliceStart(playbackSlice);
    size_t z = getSliceEnd(playbackSlice);
    if (z <= a + 2) {
        stopPlayback();
        outputs[AUDIO_OUTPUT_LEFT_OUTPUT].setVoltage(0.f);
        outputs[AUDIO_OUTPUT_RIGHT_OUTPUT].setVoltage(0.f);
        return;
    }

    float pitchRatio = playbackSlice < pitchRatios.size() ? pitchRatios[playbackSlice] : 1.f;
    pitchRatio = math::clamp(pitchRatio, .125f, 8.f);
    float stretchControl = params[STRETCH_KNOB_PARAM].getValue();
    if (inputs[STRETCH_INPUT_INPUT].isConnected())
        stretchControl += inputs[STRETCH_INPUT_INPUT].getVoltage() / 10.f;
    stretchControl = math::clamp(stretchControl, -1.f, 1.f);
    float stretchRatio = getStretchRatio();
    int direction = playbackDirection * (stretchControl < -.95f ? -1 : 1);

    float left = renderGranular(audio->left, a, z, playbackTime, pitchRatio, stretchRatio, direction);
    float right = renderGranular(audio->right, a, z, playbackTime, pitchRatio, stretchRatio, direction);

    // Envelope: a small crossfade at each end. At maximum, the whole slice is a
    // triangle; CV can dynamically shorten the envelope.
    float envAmount = getEnvelope();
    double outputLength = double(z - a) * stretchRatio;
    double fade = std::max(32.0, outputLength * (0.002 + .18 * envAmount));
    double remaining = outputLength - playbackTime;
    float gain = 1.f;
    if (fade > 1.0) {
        gain = float(std::min(1.0, playbackTime / fade));
        gain *= float(std::min(1.0, remaining / fade));
    }

    outputs[AUDIO_OUTPUT_LEFT_OUTPUT].setVoltage(left * gain * 10.f);
    outputs[AUDIO_OUTPUT_RIGHT_OUTPUT].setVoltage(right * gain * 10.f);

    playbackTime += 1.0;
    bool ended = playbackTime >= outputLength;
    if (ended) {
        int mode = getMode();
        if (mode == 0) {
            stopPlayback();
        }
        else if (mode == 1) {
            playbackTime = 0.0;
        }
        else {
            playbackDirection = -playbackDirection;
            playbackTime = 0.0;
        }
    }

    displaySlice = playbackSlice;
    displayLength = float(double(z - a) * 1000.0 / std::max(1.0, audioSampleRate));
    displayPitch = playbackSlice < detectedPitches.size() ? detectedPitches[playbackSlice] : 0.f;
    displayDegree = (playbackSlice < manualDegrees.size() && scaleCents.size() > 1) ? wrapIndex(manualDegrees[playbackSlice], int(scaleCents.size() - 1)) + 1 : 0;
    displayProgress = float(math::clamp(float(playbackTime / std::max(1.0, outputLength)), 0.f, 1.f));
}

json_t* BeatSlicer::dataToJson() {
    json_t* root = json_object();
    json_object_set_new(root, "audioPath", json_string(currentAudioFile.c_str()));
    json_object_set_new(root, "scaleName", json_string(scaleName.c_str()));
    json_object_set_new(root, "currentScale", json_string(currentScale.c_str()));
    json_object_set_new(root, "scaleFilePath", json_string(scaleFilePath.c_str()));

    json_t* slices = json_array();
    for (size_t p : slicePoints)
        json_array_append_new(slices, json_integer(json_int_t(p)));
    json_object_set_new(root, "slicePoints", slices);

    json_t* degrees = json_array();
    for (int d : manualDegrees)
        json_array_append_new(degrees, json_integer(d));
    json_object_set_new(root, "manualDegrees", degrees);
    return root;
}

void BeatSlicer::dataFromJson(json_t* root) {
    json_t* scaleJ = json_object_get(root, "currentScale");
    if (scaleJ && json_is_string(scaleJ)) currentScale = json_string_value(scaleJ);
    json_t* nameJ = json_object_get(root, "scaleName");
    if (nameJ && json_is_string(nameJ)) scaleName = json_string_value(nameJ);
    json_t* scalePathJ = json_object_get(root, "scaleFilePath");
    if (scalePathJ && json_is_string(scalePathJ)) scaleFilePath = json_string_value(scalePathJ);

    // Re-open the persisted tuning file when the patch is restored.  Older patches
    // without scaleFilePath continue to use their saved name for display but retain
    // the built-in 12TET interval table.
    if (!scaleFilePath.empty()) {
        std::string scaleError;
        std::string loadedName;
        std::vector<double> loadedCents;
        std::string ext = extensionLower(scaleFilePath);
        bool ok = false;
        if (ext == "scl")
            ok = DominicStudio::loadScala(scaleFilePath, &loadedName, &loadedCents, &scaleError);
        else if (ext == "tun")
            ok = DominicStudio::loadTun(scaleFilePath, &loadedName, &loadedCents, &scaleError);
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

    json_t* pathJ = json_object_get(root, "audioPath");
    if (pathJ && json_is_string(pathJ) && *json_string_value(pathJ)) {
        loadAudioFile(json_string_value(pathJ));

        json_t* slicesJ = json_object_get(root, "slicePoints");
        if (slicesJ && json_is_array(slicesJ) && json_array_size(slicesJ) > 0) {
            std::shared_ptr<DominicStudio::AudioData> audio = std::atomic_load(&audioData);
            size_t total = audio ? audio->left.size() : 0;
            slicePoints.clear();
            for (size_t i = 0; i < json_array_size(slicesJ); ++i) {
                json_t* v = json_array_get(slicesJ, i);
                if (json_is_integer(v)) {
                    size_t p = size_t(std::max<json_int_t>(0, json_integer_value(v)));
                    if (p < total)
                        slicePoints.push_back(p);
                }
            }
            if (!slicePoints.empty()) {
                rebuildSliceAnalysis();
                json_t* degreesJ = json_object_get(root, "manualDegrees");
                if (degreesJ && json_is_array(degreesJ)) {
                    size_t n = std::min(slicePoints.size(), json_array_size(degreesJ));
                    for (size_t i = 0; i < n; ++i) {
                        json_t* d = json_array_get(degreesJ, i);
                        if (json_is_integer(d))
                            manualDegrees[i] = int(json_integer_value(d));
                    }
                    updatePitchRatios();
                }
            }
        }
    }
}

BeatSlicerWidget::BeatSlicerWidget(BeatSlicer* module) {
    setModule(module);
    setPanel(APP->window->loadSvg(asset::plugin(pluginInstance, "res/beatSlicer.svg")));

    // Coordinates are in mm and match the original 48HP panel artwork.
    addInput(createInput<PJ301MPort>(mm2px(Vec(16.037f, 19.543f)), module, BeatSlicer::AUDIO_INPUT_LEFT_INPUT));
    addInput(createInput<PJ301MPort>(mm2px(Vec(24.574f, 19.523f)), module, BeatSlicer::AUDIO_INPUT_RIGHT_INPUT));
    addInput(createInput<PJ301MPort>(mm2px(Vec(42.221f, 19.716f)), module, BeatSlicer::GATE_INPUT_INPUT));
    addInput(createInput<PJ301MPort>(mm2px(Vec(51.480f, 19.698f)), module, BeatSlicer::TRIGGER_INPUT_INPUT));

    addParam(createParamCentered<LEDButton>(mm2px(Vec(16.891f, 42.893f)), module, BeatSlicer::RECORD_BUTTON_PARAM));
    addChild(createLightCentered<LargeLight<RedLight>>(mm2px(Vec(30.313f, 38.219f)), module, BeatSlicer::RECORD_LIGHT_LIGHT));
    addInput(createInput<PJ301MPort>(mm2px(Vec(30.138f, 45.412f)), module, BeatSlicer::RECORD_INPUT_INPUT));

    addParam(createParamCentered<RoundBlackKnob>(mm2px(Vec(53.900f, 40.494f)), module, BeatSlicer::ENV_KNOB_PARAM));
    addInput(createInput<PJ301MPort>(mm2px(Vec(41.880f, 40.500f)), module, BeatSlicer::ENV_INPUT_INPUT));

    addParam(createParamCentered<RoundBlackKnob>(mm2px(Vec(43.002f, 68.572f)), module, BeatSlicer::SLICE_KNOB_PARAM));
    addInput(createInput<PJ301MPort>(mm2px(Vec(25.400f, 66.113f)), module, BeatSlicer::SLICE_INPUT_INPUT));

    addParam(createParamCentered<CKSSThreeHorizontal>(mm2px(Vec(16.669f, 85.459f)), module, BeatSlicer::MODE_SWITCH_PARAM));
    addInput(createInput<PJ301MPort>(mm2px(Vec(34.326f, 85.518f)), module, BeatSlicer::MODE_INPUT_INPUT));

    addParam(createParamCentered<RoundBlackKnob>(mm2px(Vec(26.251f, 110.545f)), module, BeatSlicer::STRETCH_KNOB_PARAM));
    addInput(createInput<PJ301MPort>(mm2px(Vec(14.347f, 110.229f)), module, BeatSlicer::STRETCH_INPUT_INPUT));
    addOutput(createOutput<PJ301MPort>(mm2px(Vec(44.598f, 110.418f)), module, BeatSlicer::AUDIO_OUTPUT_LEFT_OUTPUT));
    addOutput(createOutput<PJ301MPort>(mm2px(Vec(53.820f, 110.470f)), module, BeatSlicer::AUDIO_OUTPUT_RIGHT_OUTPUT));

    // Leave a narrow yellow artwork border visible around the interactive display.
    display = new BSLedDisplay;
    display->module = module;
    // The SVG waveform artwork is 164.0417 x 105.8333 mm at (68.7917, 10.5833).
    // Keep a precise 1.5 mm inset so its yellow border remains visible.
    display->box.pos = mm2px(Vec(70.291664f, 12.083333f));
    display->box.size = mm2px(Vec(161.04167f, 102.83333f));
    addChild(display);
}

void BeatSlicerWidget::step() {
    ModuleWidget::step();
    if (!module || !display)
        return;

    BeatSlicer* slicer = dynamic_cast<BeatSlicer*>(module);
    if (!slicer)
        return;

    std::shared_ptr<DominicStudio::AudioData> audio = std::atomic_load(&slicer->audioData);
    const std::vector<float>* b = audio ? &audio->left : &slicer->recordingLeft;
    if (b && !b->empty())
        display->generateWaveformPoints(*b, slicer->slicePoints);
}

void BeatSlicerWidget::appendContextMenu(rack::ui::Menu* menu) {
    BeatSlicer* module = dynamic_cast<BeatSlicer*>(this->module);
    menu->addChild(new rack::ui::MenuSeparator);
    menu->addChild(createMenuLabel("beatSlicer"));

    menu->addChild(createMenuItem("Import WAV", "", [module]() {
        osdialog_filters* filters = osdialog_filters_parse("WAV files:wav,wave");
        char* path = osdialog_file(OSDIALOG_OPEN, NULL, NULL, filters);
        if (path) {
            if (module)
                module->loadAudioFile(path);
            std::free(path);
        }
        osdialog_filters_free(filters);
    }));

    menu->addChild(createMenuItem("Import Scala / TUN", "", [module]() {
        osdialog_filters* filters = osdialog_filters_parse("Tuning files:scl,tun");
        char* path = osdialog_file(OSDIALOG_OPEN, NULL, NULL, filters);
        if (path) {
            if (module)
                module->importScaleFile(path);
            std::free(path);
        }
        osdialog_filters_free(filters);
    }));

    menu->addChild(createMenuItem("Re-detect slices and pitches", "", [module]() {
        if (module)
            module->autoDetectSlices();
    }));

    menu->addChild(createMenuLabel("Waveform editing: double-click to add a slice; double-click an existing boundary to remove it. Shift-click removes a slice; Ctrl-click adds one."));
}

Model* modelBeatSlicer = createModel<BeatSlicer, BeatSlicerWidget>("beatSlicer");
