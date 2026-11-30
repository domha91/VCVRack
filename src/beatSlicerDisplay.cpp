#include "beatSlicer.hpp"
#include "beatSlicer_util.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <limits>

using BSUtil::baseName;
using BSUtil::wrapIndex;

// ---------------------------------------------------------------------------
// LED display helpers
// ---------------------------------------------------------------------------

namespace {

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

// Shortens `text` with "..." so that it fits in `maxWidth` pixels at the font
// and size currently selected on `vg`.
static std::string fitText(NVGcontext* vg, const std::string& text, float maxWidth) {
    if (maxWidth <= 0.f)
        return "";
    if (nvgTextBounds(vg, 0.f, 0.f, text.c_str(), NULL, NULL) <= maxWidth)
        return text;
    std::string s = text;
    while (s.size() > 1) {
        s.pop_back();
        std::string t = s + "...";
        if (nvgTextBounds(vg, 0.f, 0.f, t.c_str(), NULL, NULL) <= maxWidth)
            return t;
    }
    return "";
}

// Rack 2 has no font called "sans": nvgFontFace(vg, "sans") silently selects
// nothing, and every nvgText() call after it draws nothing.  Fonts must be loaded
// through the Window and selected by handle.  (This is why the header and footer
// text never appeared.)
static bool selectLedFont(NVGcontext* vg) {
    std::shared_ptr<window::Font> font = APP->window->loadFont(asset::system("res/fonts/ShareTechMono-Regular.ttf"));
    if (!font || font->handle < 0)
        return false;
    nvgFontFaceId(vg, font->handle);
    nvgTextLetterSpacing(vg, 0.f);
    return true;
}

// A dim label followed by a bright value, e.g. "CV" "2.727V".
struct LedSegment {
    std::string label;
    std::string value;
};

static float textWidth(NVGcontext* vg, const std::string& s) {
    return s.empty() ? 0.f : nvgTextBounds(vg, 0.f, 0.f, s.c_str(), NULL, NULL);
}

static float segmentsWidth(NVGcontext* vg, const std::vector<LedSegment>& segs, float gap) {
    const float space = textWidth(vg, "0");
    float total = 0.f;
    for (size_t i = 0; i < segs.size(); ++i) {
        total += textWidth(vg, segs[i].label);
        if (!segs[i].label.empty() && !segs[i].value.empty())
            total += space;
        total += textWidth(vg, segs[i].value);
        if (i + 1 < segs.size())
            total += gap;
    }
    return total;
}

static void drawSegments(NVGcontext* vg, float x, float y, const std::vector<LedSegment>& segs, float gap) {
    const float space = textWidth(vg, "0");
    nvgTextAlign(vg, NVG_ALIGN_LEFT | NVG_ALIGN_BASELINE);
    for (size_t i = 0; i < segs.size(); ++i) {
        if (!segs[i].label.empty()) {
            nvgFillColor(vg, nvgRGB(112, 122, 98));
            nvgText(vg, x, y, segs[i].label.c_str(), NULL);
            x += textWidth(vg, segs[i].label) + space;
        }
        nvgFillColor(vg, nvgRGB(214, 232, 140));
        nvgText(vg, x, y, segs[i].value.c_str(), NULL);
        x += textWidth(vg, segs[i].value) + gap;
    }
}

static std::string formatString(const char* fmt, double a) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), fmt, a);
    return buf;
}

// Pitch axis constants (see BSLedDisplay::updateViewport).
static const float kAxisFloorHz = 55.f;       // the bottom edge of the graph: A1.  Lower pitches are rarely useful
static const int kAxisMinOctaves = 4;         // the smallest span: 55 Hz .. 880 Hz
static const int kAxisMaxOctaves = 7;         // the largest span: 55 Hz .. 7.04 kHz
static const float kAxisCoverage = 0.90f;     // the span must hold at least this share of the bars ...
static const float kAxisHeadroom = 1.06f;     // ... with about a semitone to spare above the highest of them

// Flags (see BSLedDisplay::drawFlags).
static const float kFlagWidth = 8.f;          // the pennant, to the right of its pole
static const float kFlagHeight = 8.f;
static const float kFlagGrab = 2.f;           // extra pixels around a flag that still count as a hit
static const float kDoubleClickSlop = 4.f;    // two presses closer than this form a double-click

// Zoom: the smallest number of samples that can fill the screen, and how much one wheel notch zooms.
static const double kMinViewSamples = 48.0;
static const double kZoomPerNotch = 1.35;

}  // namespace

int BSLedDisplay::modsOverride = -1;
int BSLedDisplay::playKeyOverride = -1;

BSLedDisplay::BSLedDisplay() {}

float BSLedDisplay::pixelsPerOctave() const {
    return std::max(1.f, axisBottom() - axisTop()) / float(std::max(1, viewOctaves));
}

float BSLedDisplay::pixelsPerDegree() const {
    const int degrees = (module && module->scaleCents.size() >= 2) ? int(module->scaleCents.size() - 1) : 12;
    const double period = (module && module->scaleCents.size() >= 2) ? module->scaleCents.back() : 1200.0;
    // One period is period/1200 octaves tall and holds `degrees` degrees.
    return float(double(pixelsPerOctave()) * (period / 1200.0) / double(std::max(1, degrees)));
}

float BSLedDisplay::yForFrequency(float hz) const {
    const float octaves = std::log2(std::max(hz, 1e-3f) / kAxisFloorHz);
    return axisBottom() - octaves * pixelsPerOctave();
}

float BSLedDisplay::frequencyAtY(float y) const {
    // Clamped to a sane range so a mouse dragged far off screen cannot overflow.
    const float octaves = math::clamp((axisBottom() - y) / pixelsPerOctave(), -20.f, 30.f);
    return kAxisFloorHz * std::exp2(octaves);
}

void BSLedDisplay::updateViewport() {
    if (!module)
        return;
    // Never move the axis while the user is dragging a bar.
    if (module->dragSlice >= 0 && viewValid)
        return;

    const size_t n = std::min(module->slicePoints.size(),
                              std::min(module->manualDegrees.size(),
                                       std::min(module->automaticDegrees.size(), module->detectedPitches.size())));
    const int degrees = module->scaleCents.size() >= 2 ? int(module->scaleCents.size() - 1) : 12;

    // Signature of everything that should re-fit the span: a new analysis, a
    // different tuning, slices added or removed.  Manual pitch drags are
    // deliberately NOT part of it, so editing never makes the axis jump.
    size_t sig = std::hash<std::string>()(module->scaleFilePath);
    sig = sig * 1099511628211ull ^ n;
    sig = sig * 1099511628211ull ^ size_t(degrees);
    sig = sig * 1099511628211ull ^ size_t(module->scaleCents.empty() ? 0.0 : module->scaleCents.back() * 100.0);
    for (size_t i = 0; i < n; ++i) {
        sig = sig * 1099511628211ull ^ size_t(module->automaticDegrees[i] + 100000);
        sig = sig * 1099511628211ull ^ (module->detectedPitches[i] > 0.f ? 0x9e37u : 0x11u);
    }
    if (viewValid && sig == viewSignature)
        return;
    viewSignature = sig;
    viewValid = true;

    // The smallest number of octaves above 55 Hz that holds kAxisCoverage of the
    // bars.  The few bars above it (usually detection octave errors) get an arrow.
    std::vector<float> hz;
    for (size_t i = 0; i < n; ++i)
        hz.push_back(module->frequencyForDegree(module->manualDegrees[i]));
    int octaves = kAxisMinOctaves;
    if (!hz.empty()) {
        std::sort(hz.begin(), hz.end());
        const size_t rank = std::min(hz.size() - 1, size_t(std::ceil(kAxisCoverage * float(hz.size()))) - 1);
        octaves = int(std::ceil(std::log2(hz[rank] * kAxisHeadroom / kAxisFloorHz)));
    }
    viewOctaves = math::clamp(octaves, kAxisMinOctaves, kAxisMaxOctaves);
}

// ---------------------------------------------------------------------------
// Time axis and zoom
// ---------------------------------------------------------------------------

double BSLedDisplay::totalSamples() const {
    if (!module || !module->audioData)
        return 0.0;
    return double(module->audioData->frames());
}

double BSLedDisplay::visibleSpan() const {
    const double total = totalSamples();
    if (total <= 0.0)
        return 1.0;
    const double span = viewSpan > 0.0 ? viewSpan : total;
    return std::max(std::min(kMinViewSamples, total), std::min(span, total));
}

double BSLedDisplay::visibleStart() const {
    const double total = totalSamples();
    return std::max(0.0, std::min(viewStart, std::max(0.0, total - visibleSpan())));
}

float BSLedDisplay::xForSample(double sample) const {
    return float((sample - visibleStart()) / visibleSpan() * double(box.size.x));
}

double BSLedDisplay::sampleForX(float x) const {
    const double total = totalSamples();
    if (total <= 1.0 || box.size.x <= 0.f)
        return 0.0;
    const double s = visibleStart() + double(x) / double(box.size.x) * visibleSpan();
    return std::max(0.0, std::min(total - 1.0, s));
}

size_t BSLedDisplay::sliceIndexAtX(float x) const {
    if (!module || module->slicePoints.empty())
        return 0;
    const size_t sample = size_t(sampleForX(x));
    std::vector<size_t>::const_iterator it = std::upper_bound(module->slicePoints.begin(), module->slicePoints.end(), sample);
    if (it == module->slicePoints.begin())
        return 0;
    return std::min(module->slicePoints.size() - 1, size_t(it - module->slicePoints.begin() - 1));
}

int BSLedDisplay::boundaryAtX(float x, float tolerancePx) const {
    if (!module || module->slicePoints.size() < 2 || box.size.x <= 0.f)
        return -1;
    int best = -1;
    float bestDistance = tolerancePx;
    for (size_t i = 1; i < module->slicePoints.size(); ++i) {
        const float distance = std::fabs(x - xForSample(double(module->slicePoints[i])));
        if (distance <= bestDistance) {
            bestDistance = distance;
            best = int(i);
        }
    }
    return best;
}

void BSLedDisplay::resetZoom() {
    viewStart = 0.0;
    viewSpan = 0.0;
}

void BSLedDisplay::zoomAround(float x, double factor) {
    const double total = totalSamples();
    if (total <= 0.0 || box.size.x <= 0.f || !(factor > 0.0))
        return;
    const double span = visibleSpan();
    const double focus = visibleStart() + double(x) / double(box.size.x) * span;
    double newSpan = std::max(std::min(kMinViewSamples, total), std::min(total, span / factor));
    if (newSpan >= total * 0.999) {
        resetZoom();
        return;
    }
    viewSpan = newSpan;
    viewStart = std::max(0.0, std::min(total - newSpan, focus - double(x) / double(box.size.x) * newSpan));
}

void BSLedDisplay::panBy(double samples) {
    const double total = totalSamples();
    if (total <= 0.0 || viewSpan <= 0.0)
        return;
    viewStart = std::max(0.0, std::min(total - visibleSpan(), visibleStart() + samples));
}

void BSLedDisplay::ensureVisible(size_t firstSample, size_t lastSample) {
    const double total = totalSamples();
    if (total <= 0.0 || viewSpan <= 0.0)
        return;                                         // everything is visible already
    const double span = visibleSpan();
    double start = visibleStart();
    const double a = double(firstSample), z = double(std::max(firstSample, lastSample));
    if (z - a >= span)
        start = a;                                      // it does not fit: show its beginning
    else if (a < start)
        start = a - 0.1 * span;
    else if (z > start + span)
        start = z - 0.9 * span;
    viewStart = std::max(0.0, std::min(total - span, start));
}

float BSLedDisplay::sliceStartX(size_t index) const {
    if (!module || index >= module->getSliceCount() || box.size.x <= 0.f || totalSamples() <= 0.0)
        return -1.f;
    return xForSample(double(module->getSliceStart(index)));
}

int BSLedDisplay::flagAtX(float x) const {
    if (!module)
        return -1;
    int best = -1;
    float bestDistance = std::numeric_limits<float>::max();
    for (size_t i = 0; i < module->getSliceCount(); ++i) {
        const float fx = sliceStartX(i);
        if (fx < -kFlagWidth - kFlagGrab || x < fx - kFlagGrab || x > fx + kFlagWidth + kFlagGrab)
            continue;
        // Flags are only a few pixels wide and can overlap; the nearest one wins.
        const float d = std::fabs(x - (fx + 2.f));
        if (d < bestDistance) {
            bestDistance = d;
            best = int(i);
        }
    }
    return best;
}

// ---------------------------------------------------------------------------
// Drawing
// ---------------------------------------------------------------------------

void BSLedDisplay::drawPitchGrid(const rack::widget::Widget::DrawArgs& args) {
    if (!module)
        return;
    NVGcontext* vg = args.vg;
    const float w = box.size.x;
    const float top = graphTop();
    const float bottom = graphBottom();
    const int degrees = module->scaleCents.size() >= 2 ? int(module->scaleCents.size() - 1) : 12;
    const double period = module->scaleCents.size() >= 2 ? module->scaleCents.back() : 1200.0;

    // Which periods can be on screen?  Degree 0 is 440 Hz, so period k starts at
    // 1200*log2(f/440) = k*period cents.  A period either side is always checked.
    const double lowCents = 1200.0 * std::log2(double(kAxisFloorHz) / 440.0);
    const double highCents = lowCents + 1200.0 * double(viewOctaves);
    const int firstPeriod = int(std::floor(lowCents / period)) - 1;
    const int lastPeriod = int(std::ceil(highCents / period)) + 1;

    // One faint line per scale degree - unless they are so close together that they
    // would only make a haze - and a stronger one at every period boundary.
    const bool faintLines = pixelsPerDegree() >= 3.f;
    nvgBeginPath(vg);
    if (faintLines) {
        for (int d = firstPeriod * degrees; d <= (lastPeriod + 1) * degrees; ++d) {
            if (wrapIndex(d, degrees) == 0)
                continue;
            const float y = std::floor(yForFrequency(module->frequencyForDegree(d))) + 0.5f;
            if (y < top || y > bottom)
                continue;
            nvgMoveTo(vg, 0.f, y);
            nvgLineTo(vg, w, y);
        }
    }
    nvgStrokeColor(vg, nvgRGBA(175, 210, 44, 26));
    nvgStrokeWidth(vg, 0.5f);
    nvgStroke(vg);

    std::vector<std::pair<float, float>> periodLines;   // (y, Hz)
    nvgBeginPath(vg);
    for (int k = firstPeriod; k <= lastPeriod; ++k) {
        const float hz = module->frequencyForDegree(k * degrees);
        const float y = std::floor(yForFrequency(hz)) + 0.5f;
        if (y < top || y > bottom)
            continue;
        nvgMoveTo(vg, 0.f, y);
        nvgLineTo(vg, w, y);
        periodLines.push_back(std::make_pair(y, hz));
    }
    nvgStrokeColor(vg, nvgRGBA(175, 210, 44, 90));
    nvgStrokeWidth(vg, 0.8f);
    nvgStroke(vg);

    if (selectLedFont(vg)) {
        nvgFontSize(vg, 8.f);
        nvgTextAlign(vg, NVG_ALIGN_LEFT | NVG_ALIGN_BOTTOM);
        nvgFillColor(vg, nvgRGBA(175, 210, 44, 150));
        for (size_t i = 0; i < periodLines.size(); ++i) {
            const float y = periodLines[i].first;
            const float hz = periodLines[i].second;
            std::string label = hz >= 100.f ? formatString("%.0f Hz", hz) : formatString("%.1f Hz", hz);
            // Labels sit just above their line.  The top line is only a few pixels
            // below the edge of the graph, where a label would be cut off, so that one
            // hangs underneath its line instead.
            const bool hangBelow = (y - top) < 11.f;
            nvgTextAlign(vg, NVG_ALIGN_LEFT | (hangBelow ? NVG_ALIGN_TOP : NVG_ALIGN_BOTTOM));
            nvgText(vg, 3.f, hangBelow ? y + 2.f : y - 1.f, label.c_str(), NULL);
        }
    }
}

void BSLedDisplay::drawHeader(const rack::widget::Widget::DrawArgs& args) {
    NVGcontext* vg = args.vg;
    const float w = box.size.x;
    const float hh = headerHeight();

    nvgBeginPath(vg);
    nvgRect(vg, 1.f, 1.f, w - 2.f, hh - 1.f);
    nvgFillColor(vg, nvgRGB(17, 21, 15));
    nvgFill(vg);
    nvgBeginPath(vg);
    nvgMoveTo(vg, 1.f, hh + 0.5f);
    nvgLineTo(vg, w - 1.f, hh + 0.5f);
    nvgStrokeColor(vg, nvgRGB(62, 74, 40));
    nvgStrokeWidth(vg, 1.f);
    nvgStroke(vg);

    if (!selectLedFont(vg))
        return;
    nvgFontSize(vg, 10.f);

    std::string audioName = "NO AUDIO LOADED";
    std::string scaleDescription = "12TET";
    std::string tuningFile = "BUILT-IN";
    std::string loopInfo;
    int degrees = 12;
    double period = 1200.0;

    if (module) {
        const std::shared_ptr<DominicStudio::AudioData>& audio = module->audioData;
        if (module->recording)
            audioName = "RECORDING...";
        else if (module->workerBusy())
            audioName = "LOADING...";
        else if (!module->currentAudioFile.empty())
            audioName = baseName(module->currentAudioFile);
        else if (module->recordedLoop && audio)
            audioName = "RECORDED LOOP";
        else if (!module->missingFile.empty())
            audioName = "MISSING: " + baseName(module->missingFile);

        const size_t count = module->getSliceCount();
        if (audio && count > 0 && module->audioSampleRate > 0.0) {
            const double sr = module->audioSampleRate;
            char buf[96];
            std::snprintf(buf, sizeof(buf), "LEN %.2fs  START %.3fs  %zu SLICES%s",
                          double(audio->left.size()) / sr, double(module->getSliceStart(0)) / sr, count,
                          module->sampleTruncated ? "  (CUT)" : "");
            loopInfo = buf;
        }
        const std::string status = module->statusMessage();
        if (!status.empty())
            loopInfo = status;

        if (!module->scaleName.empty())
            scaleDescription = module->scaleName;
        if (!module->scaleFilePath.empty())
            tuningFile = baseName(module->scaleFilePath);
        if (module->scaleCents.size() >= 2) {
            degrees = int(module->scaleCents.size() - 1);
            period = module->scaleCents.back();
        }
    }

    const float margin = 7.f;
    const float gap = 14.f;
    const float halfWidth = w * 0.5f - margin - 6.f;
    const float labelW = textWidth(vg, "SCALE ");
    const float row1 = 14.f;
    const float row2 = 27.f;

    // Row 1 left: the audio file.  Row 1 right: the tuning's description.
    std::vector<LedSegment> audioRow{{"AUDIO", fitText(vg, audioName, halfWidth - labelW)}};
    drawSegments(vg, margin, row1, audioRow, gap);

    std::vector<LedSegment> scaleRow{{"SCALE", fitText(vg, scaleDescription, halfWidth - labelW)}};
    drawSegments(vg, w - margin - segmentsWidth(vg, scaleRow, gap), row1, scaleRow, gap);

    // Row 2 left: what was detected in the loop (or a message).  Row 2 right: the tuning file.
    char tuningInfo[64];
    std::snprintf(tuningInfo, sizeof(tuningInfo), "%d DEG  %.1fc", degrees, period);
    const float infoW = textWidth(vg, tuningInfo);
    if (!loopInfo.empty()) {
        std::vector<LedSegment> infoRow{{"", fitText(vg, loopInfo, w * 0.5f - margin)}};
        drawSegments(vg, margin, row2, infoRow, gap);
    }
    std::vector<LedSegment> fileRow{{"", fitText(vg, tuningFile, halfWidth - infoW - gap)}};
    std::vector<LedSegment> degRow{{"", tuningInfo}};
    const float degX = w - margin - segmentsWidth(vg, degRow, gap);
    drawSegments(vg, degX, row2, degRow, gap);
    drawSegments(vg, degX - gap - segmentsWidth(vg, fileRow, gap), row2, fileRow, gap);
}

void BSLedDisplay::drawFooter(const rack::widget::Widget::DrawArgs& args) {
    NVGcontext* vg = args.vg;
    const float w = box.size.x;
    const float h = box.size.y;
    const float fh = footerHeight();

    nvgBeginPath(vg);
    nvgRect(vg, 1.f, h - fh, w - 2.f, fh - 1.f);
    nvgFillColor(vg, nvgRGB(17, 21, 15));
    nvgFill(vg);
    nvgBeginPath(vg);
    nvgMoveTo(vg, 1.f, h - fh - 0.5f);
    nvgLineTo(vg, w - 1.f, h - fh - 0.5f);
    nvgStrokeColor(vg, nvgRGB(62, 74, 40));
    nvgStrokeWidth(vg, 1.f);
    nvgStroke(vg);

    if (!selectLedFont(vg))
        return;
    nvgFontSize(vg, 10.5f);

    const float margin = 7.f;
    const float gap = 13.f;
    const float baseline = h - 9.f;

    std::vector<LedSegment> left;
    std::vector<LedSegment> right;
    const size_t count = module ? module->getSliceCount() : 0;
    if (module && count > 0) {
        const size_t slice = std::min(module->displaySlice.load(), count - 1);
        const float lengthMs = module->displayLength.load();
        const float detected = module->displayPitch.load();
        const float target = module->displayTargetPitch.load();
        const int kind = module->displayKind.load();
        char buf[48];

        std::snprintf(buf, sizeof(buf), "%zu/%zu", slice + 1, count);
        left.push_back({"SLICE", buf});
        // The exact voltage that selects this slice on the slice CV input.
        std::snprintf(buf, sizeof(buf), "%.3fV", double(module->displaySliceVoltage.load()));
        left.push_back({"CV", buf});
        left.push_back({"LEN", lengthMs >= 1000.f ? formatString("%.2fs", lengthMs / 1000.0) : formatString("%.1fms", lengthMs)});
        left.push_back({"STR", formatString("x%.2f", module->displayStretch.load())});

        // PITCHED: DET is the fundamental.  TONAL (a drum): TON is the strongest spectral peak.  UNPITCHED: there is
        // no pitch to retune from, so the bar moves the slice by a number of semitones instead (TGT).
        if (kind == DominicStudio::PITCH_NONE) {
            const float ratio = slice < module->pitchRatios.size() ? module->pitchRatios[slice] : 1.f;
            right.push_back({"DET", "---"});
            right.push_back({"TGT", formatString("%+.1fst", 12.0 * std::log2(double(std::max(ratio, 1e-4f))))});
        }
        else {
            right.push_back({kind == DominicStudio::PITCH_TONAL ? "TON" : "DET", detected > 0.f ? formatString("%.1fHz", detected) : "---"});
            right.push_back({"TGT", target > 0.f ? formatString("%.1fHz", target) : "---"});
        }
        std::snprintf(buf, sizeof(buf), "%+d", module->displayDegree.load());
        right.push_back({"DEG", buf});
    }
    else {
        left.push_back({"SLICE", "--/--"});
        left.push_back({"CV", "-.---V"});
        right.push_back({"DET", "---"});
        right.push_back({"TGT", "---"});
        right.push_back({"DEG", "--"});
    }

    drawSegments(vg, margin, baseline, left, gap);
    drawSegments(vg, w - margin - segmentsWidth(vg, right, gap), baseline, right, gap);
}

void BSLedDisplay::drawWaveform(const rack::widget::Widget::DrawArgs& args) {
    if (!module || !module->audioData || module->audioData->left.empty()) {
        // No sample (or no module): let go of the old one.  The summary keeps its sample alive, so without this a
        // cleared sample would stay in memory until the next one was loaded.
        if (!pyramid.empty()) {
            pyramid.clear();
            columnSource = nullptr;
            columnCount = -1;
            resetZoom();
        }
        return;
    }
    if (box.size.x <= 2.f)
        return;
    NVGcontext* vg = args.vg;
    const float w = box.size.x;
    const float top = graphTop();
    const float graphHeight = graphBottom() - top;
    const float middle = top + graphHeight * 0.5f;

    if (pyramid.source() != module->audioData.get()) {
        if (!pyramid.empty())
            resetZoom();      // a different sample: show all of it
        pyramid.build(module->audioData);
        columnSource = nullptr;
    }
    const int columns = std::max(1, int(w));
    const double start = visibleStart(), span = visibleSpan();
    if (columnSource != module->audioData.get() || columnStart != start || columnSpan != span || columnCount != columns) {
        pyramid.query(start, span, columns, &columnLo, &columnHi);
        columnSource = module->audioData.get();
        columnStart = start;
        columnSpan = span;
        columnCount = columns;
    }

    const float scale = graphHeight * .45f;
    nvgBeginPath(vg);
    nvgStrokeColor(vg, nvgRGB(175, 210, 44));
    nvgStrokeWidth(vg, 0.8f);
    if (span / double(columns) < 2.0) {
        // Zoomed in far enough to see the samples themselves: draw the waveform as a line.
        for (int c = 0; c < columns; ++c) {
            const float x = float(c) + 0.5f;
            const float y = middle - columnHi[size_t(c)] * scale;
            if (c == 0)
                nvgMoveTo(vg, x, y);
            else
                nvgLineTo(vg, x, y);
        }
    }
    else {
        for (int c = 0; c < columns; ++c) {
            const float x = float(c) + 0.5f;
            nvgMoveTo(vg, x, middle - columnHi[size_t(c)] * scale);
            nvgLineTo(vg, x, middle - std::min(columnLo[size_t(c)], columnHi[size_t(c)] - 0.5f / std::max(1.f, scale)) * scale);
        }
    }
    nvgStroke(vg);
}

void BSLedDisplay::drawLayer(const rack::widget::Widget::DrawArgs& args, int layer) {
    if (layer != 1)
        return;

    NVGcontext* vg = args.vg;
    const float w = box.size.x;
    const float h = box.size.y;
    const float top = graphTop();
    const float bottom = graphBottom();
    const float graphHeight = bottom - top;

    // Screen background.
    nvgBeginPath(vg);
    nvgRoundedRect(vg, 0, 0, w, h, 3.f);
    nvgFillColor(vg, nvgRGB(8, 10, 9));
    nvgFill(vg);

    updateViewport();

    // ---- Graph: everything between the header and footer strips -------------
    nvgSave(vg);
    nvgIntersectScissor(vg, 0.f, top, w, graphHeight);

    drawPitchGrid(args);
    drawWaveform(args);

    const size_t sliceCount = module ? module->getSliceCount() : 0;
    if (module && sliceCount > 0 && totalSamples() > 0.0) {
        const size_t selected = module->displaySlice.load();
        const float barHeight = math::clamp(pixelsPerDegree() - 1.f, 4.f, 10.f);

        for (size_t i = 0; i < sliceCount; ++i) {
            const float x0 = xForSample(double(module->getSliceStart(i)));
            const float x1 = xForSample(double(module->getSliceEnd(i)));
            if (x1 < 0.f || x0 > w)
                continue;                                   // off screen (zoomed in)
            const bool isSelected = (i == selected);
            const int degree = (i < module->manualDegrees.size()) ? module->manualDegrees[i] : 0;
            const bool pitched = (i < module->detectedPitches.size()) && module->detectedPitches[i] > 0.f;
            NVGcolor c = degreeColour(degree);

            // Coloured slice band.
            nvgBeginPath(vg);
            nvgRect(vg, x0, top, std::max(1.f, x1 - x0), graphHeight);
            nvgFillColor(vg, nvgRGBAf(c.r, c.g, c.b, isSelected ? .20f : .08f));
            nvgFill(vg);

            // Slice boundary.
            nvgBeginPath(vg);
            nvgStrokeColor(vg, isSelected ? nvgRGB(255, 220, 90) : nvgRGB(65, 65, 65));
            nvgStrokeWidth(vg, isSelected ? 1.2f : .5f);
            nvgMoveTo(vg, x0, top);
            nvgLineTo(vg, x0, bottom);
            nvgStroke(vg);

            // Pitch bar: its height in the graph is the frequency of the slice's
            // scale degree, on the logarithmic pitch axis.
            if (i < module->manualDegrees.size()) {
                const float y = yForFrequency(module->frequencyForDegree(degree));
                const float bandWidth = std::max(2.f, x1 - x0 - 2.f);
                const float alpha = 1.f;
                // A slice with no detected pitch is drawn hollow: its bar still moves it, but
                // as a transposition from A440 rather than to a pitch it was recorded at.
                const float fillAlpha = pitched ? .58f : .16f;
                if (y + barHeight * .5f < top || y - barHeight * .5f > bottom) {
                    // The user has dragged this bar out of the viewport: leave an
                    // arrow on the nearest edge so it can still be found.
                    const bool above = y < top;
                    const float cx = x0 + 1.f + bandWidth * .5f;
                    const float tw = std::min(5.f, bandWidth * .5f);
                    const float edge = above ? top + 1.f : bottom - 1.f;
                    const float baseY = above ? edge + 6.f : edge - 6.f;
                    nvgBeginPath(vg);
                    nvgMoveTo(vg, cx, edge);
                    nvgLineTo(vg, cx - tw, baseY);
                    nvgLineTo(vg, cx + tw, baseY);
                    nvgClosePath(vg);
                    nvgFillColor(vg, nvgRGBAf(c.r, c.g, c.b, .85f * alpha));
                    nvgFill(vg);
                }
                else {
                    nvgBeginPath(vg);
                    nvgRoundedRect(vg, x0 + 1.f, y - barHeight * .5f, bandWidth, barHeight, 2.f);
                    nvgFillColor(vg, nvgRGBAf(c.r, c.g, c.b, fillAlpha));
                    nvgFill(vg);
                    nvgStrokeColor(vg, nvgRGBAf(1.f, 1.f, 1.f, (isSelected ? .95f : .65f) * alpha));
                    nvgStrokeWidth(vg, isSelected ? 1.1f : .7f);
                    nvgStroke(vg);
                }
            }
        }

        // Lead-in: audio before the first transient is not part of the loop.
        const float loopStartX = xForSample(double(module->getSliceStart(0)));
        if (loopStartX > 1.f) {
            nvgBeginPath(vg);
            nvgRect(vg, 0.f, top, std::min(w, loopStartX), graphHeight);
            nvgFillColor(vg, nvgRGBA(0, 0, 0, 150));
            nvgFill(vg);
        }

        // Playheads: one per sounding voice, each inside the slice it is playing (the newest in white, the others
        // dimmer).  They start at that slice's left edge and move right (or left when playing in reverse).
        const double total = totalSamples();
        for (int k = 0; k < DominicStudio::kDisplayPlayheads; ++k) {
            const float playhead = module->displayPlayheads[k].load();
            if (playhead < 0.f)
                continue;
            const float px = xForSample(double(math::clamp(playhead, 0.f, 1.f)) * total);
            if (px < -8.f || px > w + 8.f)
                continue;
            const int shade = k == 0 ? 245 : 170;
            nvgBeginPath(vg);
            nvgStrokeColor(vg, nvgRGB(shade, shade, shade));
            nvgStrokeWidth(vg, k == 0 ? 1.2f : 0.9f);
            nvgMoveTo(vg, px, top);
            nvgLineTo(vg, px, bottom);
            nvgStroke(vg);
            nvgBeginPath(vg);
            nvgMoveTo(vg, px - 4.f, top);
            nvgLineTo(vg, px + 4.f, top);
            nvgLineTo(vg, px, top + 6.f);
            nvgClosePath(vg);
            nvgFillColor(vg, nvgRGB(shade, shade, shade));
            nvgFill(vg);
        }

        // A zoomed view says so: the visible stretch of the sample, bottom right.
        if (viewSpan > 0.0 && selectLedFont(vg)) {
            const double sr = module->audioSampleRate > 0.0 ? module->audioSampleRate : 48000.0;
            nvgFontSize(vg, 8.f);
            nvgTextAlign(vg, NVG_ALIGN_RIGHT | NVG_ALIGN_BOTTOM);
            nvgFillColor(vg, nvgRGBA(214, 232, 140, 190));
            const std::string zoomText = formatString("ZOOM %.3fs", visibleSpan() / sr) + formatString("  AT %.3fs", visibleStart() / sr);
            nvgText(vg, w - 4.f, bottom - 2.f, zoomText.c_str(), NULL);
        }
    }

    nvgRestore(vg);

    // ---- Flag lane, header and footer ----------------------------------------
    drawFlags(args);
    drawHeader(args);
    drawFooter(args);
    if (helpVisible)
        drawHelp(args);
}

void BSLedDisplay::drawFlags(const rack::widget::Widget::DrawArgs& args) {
    NVGcontext* vg = args.vg;
    const float w = box.size.x;
    const float laneTop = flagLaneTop();
    const float laneBottom = graphTop();

    // The lane itself: a slightly darker strip so the flags read as a separate row.
    nvgBeginPath(vg);
    nvgRect(vg, 1.f, laneTop, w - 2.f, laneBottom - laneTop);
    nvgFillColor(vg, nvgRGB(12, 15, 11));
    nvgFill(vg);

    if (!module)
        return;
    const size_t count = module->getSliceCount();
    if (count == 0)
        return;

    nvgSave(vg);
    nvgIntersectScissor(vg, 0.f, laneTop, w, laneBottom - laneTop);

    // The audio before the first slice is never played.  It is named here, in the
    // part of the lane above it, which has no flags (and keeps the graph's own
    // top-left corner free for the pitch labels).
    const float loopStartX = sliceStartX(0);
    if (loopStartX > 52.f && selectLedFont(vg)) {
        nvgFontSize(vg, 8.f);
        nvgTextAlign(vg, NVG_ALIGN_LEFT | NVG_ALIGN_MIDDLE);
        nvgFillColor(vg, nvgRGBA(150, 150, 140, 190));
        nvgText(vg, 4.f, (laneTop + laneBottom) * 0.5f, "LEAD-IN", NULL);
    }

    const size_t selected = module->displaySlice.load();
    for (size_t pass = 0; pass < 2; ++pass) {          // the selected flag is drawn last, on top
        for (size_t i = 0; i < count; ++i) {
            const bool isSelected = (i == selected);
            if (isSelected != (pass == 1))
                continue;
            const float x = sliceStartX(i);
            if (x < -kFlagWidth || x > w)
                continue;
            const int degree = i < module->manualDegrees.size() ? module->manualDegrees[i] : 0;
            NVGcolor c = degreeColour(degree);
            // The band colours can be very dark; lift them so every flag is easy to see.
            c = nvgLerpRGBA(c, nvgRGBAf(1.f, 1.f, 1.f, 1.f), .45f);
            // Slice 0 is the start of the loop and can never be removed: it is drawn pale.
            NVGcolor pole = i == 0 ? nvgRGB(220, 220, 210) : nvgRGBAf(c.r, c.g, c.b, .9f);
            NVGcolor cloth = i == 0 ? nvgRGBA(220, 220, 210, 150) : nvgRGBAf(c.r, c.g, c.b, .85f);
            if (isSelected) {
                pole = nvgRGB(255, 220, 90);
                cloth = nvgRGB(255, 220, 90);
            }
            const float poleX = std::floor(x) + 0.5f;

            nvgBeginPath(vg);
            nvgMoveTo(vg, poleX, laneTop + 1.f);
            nvgLineTo(vg, poleX, laneBottom);
            nvgStrokeColor(vg, pole);
            nvgStrokeWidth(vg, isSelected ? 1.4f : 1.f);
            nvgStroke(vg);

            nvgBeginPath(vg);
            nvgMoveTo(vg, poleX, laneTop + 2.f);
            nvgLineTo(vg, poleX + kFlagWidth, laneTop + 2.f + kFlagHeight * .5f);
            nvgLineTo(vg, poleX, laneTop + 2.f + kFlagHeight);
            nvgClosePath(vg);
            nvgFillColor(vg, cloth);
            nvgFill(vg);
        }
    }
    nvgRestore(vg);

    // Lane separators.
    nvgBeginPath(vg);
    nvgMoveTo(vg, 1.f, laneBottom - 0.5f);
    nvgLineTo(vg, w - 1.f, laneBottom - 0.5f);
    nvgStrokeColor(vg, nvgRGB(46, 56, 32));
    nvgStrokeWidth(vg, 1.f);
    nvgStroke(vg);
}

void BSLedDisplay::drawHelp(const rack::widget::Widget::DrawArgs& args) {
    NVGcontext* vg = args.vg;
    static const char* const kLines[][2] = {
        {"TAB / SHIFT+TAB", "next / previous slice"},
        {"SPACE", "play the selected slice"},
        {"1  2  3", "one-shot / repeat / ping-pong"},
        {"A", "add a slice at the pointer"},
        {"X", "remove the selected slice"},
        {", .", "bar down / up a degree (+SHIFT: octave)"},
        {"[ ]", "shorter / longer slice (+SHIFT: finer)"},
        {"\\", "reset the slice's stretch"},
        {"I   T", "import a sample / a tuning file"},
        {"SHIFT+C", "clear the sample"},
        {"CTRL+WHEEL", "zoom   (+SHIFT: scroll)"},
        {"0  - =", "show all / zoom out / zoom in"},
        {"H", "hide this help"},
    };
    const int rows = int(sizeof(kLines) / sizeof(kLines[0]));
    const float lineH = 13.f;
    const float panelW = std::min(box.size.x - 24.f, 380.f);
    const float panelH = float(rows + 2) * lineH + 8.f;
    const float x = (box.size.x - panelW) * 0.5f;
    const float y = graphTop() + 8.f;

    nvgBeginPath(vg);
    nvgRoundedRect(vg, x, y, panelW, panelH, 4.f);
    nvgFillColor(vg, nvgRGBA(10, 14, 8, 238));
    nvgFill(vg);
    nvgStrokeColor(vg, nvgRGB(120, 140, 60));
    nvgStrokeWidth(vg, 1.f);
    nvgStroke(vg);

    if (!selectLedFont(vg))
        return;
    nvgFontSize(vg, 9.5f);
    nvgTextAlign(vg, NVG_ALIGN_LEFT | NVG_ALIGN_BASELINE);
    nvgFillColor(vg, nvgRGB(214, 232, 140));
    nvgText(vg, x + 10.f, y + lineH + 2.f, "KEYBOARD  (pointer over the screen)", NULL);
    for (int i = 0; i < rows; ++i) {
        const float by = y + lineH * float(i + 2) + 4.f;
        nvgFillColor(vg, nvgRGB(255, 220, 90));
        nvgText(vg, x + 10.f, by, kLines[i][0], NULL);
        nvgFillColor(vg, nvgRGB(190, 200, 160));
        nvgText(vg, x + 118.f, by, kLines[i][1], NULL);
    }
}

// ---------------------------------------------------------------------------
// Mouse, wheel, keyboard, drops
// ---------------------------------------------------------------------------

void BSLedDisplay::onButton(const rack::event::Button& e) {
    if (!module || e.button != GLFW_MOUSE_BUTTON_LEFT || e.action != GLFW_PRESS) {
        rack::widget::TransparentWidget::onButton(e);
        return;
    }

    // Remember where the previous press was, so onDoubleClick() can tell a real
    // double-click (the same spot twice) from two quick clicks on different things.
    prevClickX = lastClickX;
    prevClickY = lastClickY;
    prevPressAdded = pressAdded;
    pressAdded = false;

    // ---- Flag lane -------------------------------------------------------------
    // A flag is a handle on the slice boundary it is planted on.  Clicking a flag selects its slice (Shift removes
    // it); clicking the lane anywhere else adds a slice there, like clicking the waveform with Ctrl held.
    if (e.pos.y >= flagLaneTop() && e.pos.y < graphTop()) {
        if (module->getSliceCount() == 0) {
            rack::widget::TransparentWidget::onButton(e);
            return;
        }
        lastClickX = e.pos.x;
        lastClickY = e.pos.y;
        module->dragSlice = -1;
        const int flag = flagAtX(e.pos.x);
        if (flag >= 0) {
            if (e.mods & GLFW_MOD_SHIFT)
                module->removeSlice(size_t(flag));      // slice 0 is protected by removeSlice()
            else if (!(e.mods & GLFW_MOD_CONTROL))      // Ctrl adds a slice: one already starts here
                module->selectSlice(size_t(flag));
        }
        else if (!(e.mods & GLFW_MOD_SHIFT)) {
            const int added = module->insertSlice(size_t(sampleForX(e.pos.x)));
            if (added >= 0) {
                module->selectSlice(size_t(added));
                pressAdded = true;
            }
        }
        e.consume(this);
        return;
    }

    if (e.pos.y < graphTop() || e.pos.y > graphBottom() || module->getSliceCount() == 0) {
        rack::widget::TransparentWidget::onButton(e);
        return;
    }

    lastClickX = e.pos.x;
    lastClickY = e.pos.y;

    // The lead-in (before the first transient) belongs to no slice.
    if (size_t(sampleForX(e.pos.x)) < module->getSliceStart(0)) {
        module->dragSlice = -1;
        e.consume(this);
        return;
    }

    const size_t index = sliceIndexAtX(e.pos.x);
    if (index >= module->getSliceCount())
        return;

    // Keep the ordinary click behaviour for selecting and pitch-dragging.
    // Rack will subsequently issue DoubleClick because this Button event is
    // consumed; onDoubleClick() then turns the same gesture into slice editing.
    if (e.mods & GLFW_MOD_CONTROL) {
        module->addSlice(size_t(sampleForX(e.pos.x)));
        e.consume(this);
        return;
    }
    if (e.mods & GLFW_MOD_SHIFT) {
        module->removeSlice(index);
        e.consume(this);
        return;
    }

    module->selectSlice(index);
    module->dragSlice = int(index);
    // The drag starts from where this slice's bar is drawn (which may be off screen).
    module->dragStartY = index < module->manualDegrees.size()
        ? yForFrequency(module->frequencyForDegree(module->manualDegrees[index]))
        : e.pos.y;
    module->dragAccumulatedY = 0.f;
    e.consume(this);
}

void BSLedDisplay::onDoubleClick(const rack::event::DoubleClick& e) {
    if (!module)
        return;

    // Rack counts ANY two presses on this widget within half a second as a
    // double-click.  Only treat it as one when both presses were on the same spot;
    // otherwise clicking one flag and then another would remove the second.
    if (std::fabs(lastClickX - prevClickX) > kDoubleClickSlop || std::fabs(lastClickY - prevClickY) > kDoubleClickSlop)
        return;

    // Double-click is deliberately reserved for editing the slice map:
    //   * on a flag, or near an existing internal boundary -> remove that slice
    //   * elsewhere in the waveform -> add a new slice at the clicked sample
    // The DoubleClickEvent itself has no mouse position in Rack 2, so use the
    // position stored by the immediately preceding Button event.
    const float x = lastClickX;
    const float y = lastClickY;

    if (y >= flagLaneTop() && y < graphTop()) {
        // The first click of this pair may have just planted this very flag; do not take it straight out again.
        if (prevPressAdded) {
            e.consume(this);
            return;
        }
        const int flag = flagAtX(x);
        if (flag > 0)                                  // slice 0 always stays
            module->removeSlice(size_t(flag));
        module->dragSlice = -1;
        e.consume(this);
        return;
    }

    if (y < graphTop() || y > graphBottom() || box.size.x <= 0.f || module->getSliceCount() == 0)
        return;

    // Nothing can be added in (or removed from) the lead-in; slice 0 always stays.
    if (size_t(sampleForX(x)) < module->getSliceStart(0))
        return;

    const int boundary = boundaryAtX(x, 7.f);
    if (boundary > 0)
        module->removeSlice(size_t(boundary));
    else
        module->addSlice(size_t(sampleForX(x)));

    module->dragSlice = -1;
    e.consume(this);
}

void BSLedDisplay::onDragMove(const rack::event::DragMove& e) {
    if (!module || e.button != GLFW_MOUSE_BUTTON_LEFT || module->dragSlice < 0) {
        rack::widget::TransparentWidget::onDragMove(e);
        return;
    }

    // The bar follows the mouse: it moves by the mouse's own distance from where it
    // started, and snaps to the nearest scale degree of the frequency it lands on.
    // This is the same axis the bars are drawn on, so a bar stays under the cursor.
    // The degree is not clamped, so a bar may be dragged beyond the edge of the
    // graph (it then shows as an arrow).  Up is higher pitch.
    module->dragAccumulatedY += e.mouseDelta.y;
    const float hz = frequencyAtY(module->dragStartY + module->dragAccumulatedY);
    module->setManualDegree(size_t(module->dragSlice), module->nearestDegreeForPitch(hz));
    e.consume(this);
}

void BSLedDisplay::onDragEnd(const rack::event::DragEnd& e) {
    if (module && e.button == GLFW_MOUSE_BUTTON_LEFT)
        module->dragSlice = -1;
    rack::widget::TransparentWidget::onDragEnd(e);
}

void BSLedDisplay::onHoverScroll(const rack::event::HoverScroll& e) {
    if (!module || totalSamples() <= 0.0) {
        rack::widget::TransparentWidget::onHoverScroll(e);
        return;
    }
    const int mods = (modsOverride >= 0 ? modsOverride : ((APP && APP->window) ? APP->window->getMods() : 0)) & RACK_MOD_MASK;
    // Only Ctrl (Cmd on a Mac) and Ctrl + Shift are ours.  A plain wheel must reach Rack, which scrolls the rack with
    // it; Rack zooms the whole rack with Ctrl + wheel, but only when nobody inside consumed the event - so consuming
    // it here is what keeps the rack from zooming while the pointer is over the waveform.
    if (mods == RACK_MOD_CTRL) {
        zoomAround(e.pos.x, std::pow(kZoomPerNotch, double(e.scrollDelta.y) / 50.0));
        e.consume(this);
    }
    else if (mods == (RACK_MOD_CTRL | GLFW_MOD_SHIFT)) {
        panBy(-double(e.scrollDelta.y) / 50.0 * 0.15 * visibleSpan());
        e.consume(this);
    }
    else {
        rack::widget::TransparentWidget::onHoverScroll(e);
    }
}

void BSLedDisplay::onHoverKey(const rack::event::HoverKey& e) {
    // Letting go of Space ends the slice it started (in the looping modes), whatever the modifier keys are by now.
    if (module && playKeyDown && e.key == GLFW_KEY_SPACE && e.action == GLFW_RELEASE) {
        stopPlayKey();
        e.consume(this);
        return;
    }
    if (!module || (e.action != GLFW_PRESS && e.action != GLFW_REPEAT)) {
        rack::widget::TransparentWidget::onHoverKey(e);
        return;
    }
    // Rack's own shortcuts all use Ctrl (Cmd) or Alt, and it keeps Delete / Backspace / the arrow keys for itself, so
    // everything here is a plain key or Shift + key, and none of those.
    const int mods = e.mods & RACK_MOD_MASK;
    const bool shift = (mods & GLFW_MOD_SHIFT) != 0;
    if (mods & ~GLFW_MOD_SHIFT) {
        rack::widget::TransparentWidget::onHoverKey(e);
        return;
    }
    const bool press = e.action == GLFW_PRESS;
    const std::string name = e.keyName;
    auto isLetter = [&](char c, int glfwKey) { return name.size() == 1 ? (std::tolower(static_cast<unsigned char>(name[0])) == c) : (e.key == glfwKey); };
    // A shortcut that has nothing to act on (no sample, no slices) is not ours: the key goes on to Rack untouched.
    const bool hasSample = totalSamples() > 0.0;
    const bool hasSlices = module->getSliceCount() > 0;

    const size_t count = module->getSliceCount();
    const size_t selected = count > 0 ? std::min(module->currentSlice.load(), count - 1) : size_t(0);

    bool handled = true;
    if (e.key == GLFW_KEY_TAB && hasSlices) {
        module->selectNextSlice(shift ? -1 : 1);
        const size_t s = std::min(module->currentSlice.load(), count - 1);
        ensureVisible(module->getSliceStart(s), module->getSliceEnd(s));      // a zoomed view follows the selection
    }
    else if (e.key == GLFW_KEY_SPACE && hasSlices) {
        // Space plays the selected slice, like a gate: down = high, up = low.  Only the first press counts, so the
        // keyboard's auto-repeat (which arrives as GLFW_REPEAT) does not retrigger the slice.  The key is consumed
        // either way, so Rack does not get it.
        if (press && !playKeyDown) {
            playKeyDown = true;
            module->pressPlayKey();
        }
    }
    else if (press && ((e.key >= GLFW_KEY_1 && e.key <= GLFW_KEY_3) || (e.key >= GLFW_KEY_KP_1 && e.key <= GLFW_KEY_KP_3))) {
        // Shift is allowed here: on some layouts (AZERTY, for one) the digits are typed with Shift.
        const int number = e.key >= GLFW_KEY_KP_1 ? e.key - GLFW_KEY_KP_1 : e.key - GLFW_KEY_1;
        module->params[BeatSlicer::MODE_SWITCH_PARAM].setValue(float(number));
    }
    else if (isLetter('a', GLFW_KEY_A) && press && !shift && hasSlices) {
        module->insertSlice(size_t(sampleForX(e.pos.x)));                     // at the pointer; the selection stays where it was
    }
    else if (isLetter('x', GLFW_KEY_X) && press && !shift && hasSlices) {
        module->removeSlice(selected);
    }
    else if ((e.key == GLFW_KEY_COMMA || e.key == GLFW_KEY_PERIOD) && hasSlices) {
        const int degrees = module->scaleCents.size() >= 2 ? int(module->scaleCents.size() - 1) : 12;   // one octave
        const int step = (e.key == GLFW_KEY_PERIOD ? 1 : -1) * (shift ? degrees : 1);
        module->setManualDegree(selected, module->manualDegrees[selected] + step);
    }
    else if ((e.key == GLFW_KEY_LEFT_BRACKET || e.key == GLFW_KEY_RIGHT_BRACKET) && hasSlices) {
        const double step = std::pow(2.0, (shift ? 1.0 / 24.0 : 1.0 / 4.0));
        module->setSliceStretch(selected, float(module->sliceStretch[selected] * (e.key == GLFW_KEY_RIGHT_BRACKET ? step : 1.0 / step)));
    }
    else if (e.key == GLFW_KEY_BACKSLASH && press && hasSlices) {
        module->setSliceStretch(selected, 1.f);
    }
    else if (isLetter('i', GLFW_KEY_I) && press && !shift) {
        beatSlicerChooseSample(module);
    }
    else if (isLetter('t', GLFW_KEY_T) && press && !shift) {
        beatSlicerChooseTuning(module);
    }
    else if (isLetter('c', GLFW_KEY_C) && press && shift && (hasSample || module->workerBusy())) {
        module->clearSample();
    }
    else if (isLetter('h', GLFW_KEY_H) && press && !shift) {
        helpVisible = !helpVisible;
    }
    else if ((e.key == GLFW_KEY_0 || e.key == GLFW_KEY_KP_0) && press && hasSample) {
        resetZoom();
    }
    else if ((e.key == GLFW_KEY_EQUAL || e.key == GLFW_KEY_KP_ADD) && hasSample) {
        zoomAround(e.pos.x, kZoomPerNotch);
    }
    else if ((e.key == GLFW_KEY_MINUS || e.key == GLFW_KEY_KP_SUBTRACT) && hasSample) {
        zoomAround(e.pos.x, 1.0 / kZoomPerNotch);
    }
    else {
        handled = false;
    }

    if (handled)
        e.consume(this);
    else
        rack::widget::TransparentWidget::onHoverKey(e);
}

// Does the keyboard itself say Space is still down?  (If the window cannot be asked - in the tests - the answer is
// "yes", and only a release event ends the key.)
bool BSLedDisplay::playKeyPhysicallyDown() const {
    if (playKeyOverride >= 0)
        return playKeyOverride != 0;
    if (!APP || !APP->window || !APP->window->win)
        return true;
    return glfwGetKey(APP->window->win, GLFW_KEY_SPACE) == GLFW_PRESS;
}

void BSLedDisplay::stopPlayKey() {
    if (!playKeyDown)
        return;
    playKeyDown = false;
    if (module)
        module->releasePlayKey();
}

// The key-up event only reaches the screen while the pointer is over it.  If Space was let go somewhere else the slice
// would keep looping (Repeat, Ping pong) until the next press, so every frame the keyboard is asked as well.
void BSLedDisplay::checkPlayKey() {
    if (playKeyDown && !playKeyPhysicallyDown())
        stopPlayKey();
}

void BSLedDisplay::step() {
    rack::widget::TransparentWidget::step();
    checkPlayKey();
}

void BSLedDisplay::onPathDrop(const rack::event::PathDrop& e) {
    if (beatSlicerHandleDroppedPaths(module, e.paths))
        e.consume(this);
    else
        rack::widget::TransparentWidget::onPathDrop(e);
}
