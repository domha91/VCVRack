#include "loop_analysis.hpp"

#include <algorithm>
#include <cmath>

namespace DominicStudio {

SliceAnalysis analyseSliceRange(const AudioData& audio, size_t start, size_t end) {
    SliceAnalysis out;
    const size_t frames = audio.frames();
    end = std::min(end, frames);
    if (audio.sampleRate <= 0.0 || end <= start + 64)
        return out;

    std::vector<float> mono;
    mixForAnalysis(audio.left, audio.rightOrLeft(), start, end, mono);
    if (mono.empty())
        return out;

    const PitchResult r = analysePitch(mono.data(), mono.size(), audio.sampleRate);
    out.kind = r.kind;
    out.confidence = r.confidence;
    if (r.kind != PITCH_NONE)
        out.hz = r.hz;
    if (r.kind == PITCH_PITCHED)
        out.periodSamples = r.periodSamples;
    return out;
}

size_t snapBackToZeroCrossing(const AudioData& audio, size_t position, size_t lowest, size_t maxBackSamples) {
    const size_t n = audio.frames();
    if (n < 2 || position >= n || position < lowest || maxBackSamples == 0)
        return position;
    const std::vector<float>& L = audio.left;
    const std::vector<float>& R = audio.rightOrLeft();
    const size_t floorPos = std::max(lowest, position > maxBackSamples ? position - maxBackSamples : size_t(0));

    // Walk backwards from the position; the first pair of neighbours that straddle zero is the crossing.  Of the
    // two samples the one closer to zero is where the cut goes.
    for (size_t i = position; i > floorPos; --i) {
        const float a = 0.5f * (L[i] + R[i]);
        const float b = 0.5f * (L[i - 1] + R[i - 1]);
        const bool crosses = (a == 0.f) || (a > 0.f && b <= 0.f) || (a < 0.f && b >= 0.f);
        if (crosses)
            return std::fabs(a) <= std::fabs(b) ? i : i - 1;
    }
    return position;
}

// ---- WaveformPyramid --------------------------------------------------------------------------------------------

namespace {
const size_t kBaseBlock = 16;      // samples per entry of the finest level
const size_t kLevelStep = 4;       // each coarser level summarises this many entries of the one below
}

const std::vector<float>& WaveformPyramid::signal() const {
    return (audio_->isMono() || mono_.empty()) ? audio_->left : mono_;
}

void WaveformPyramid::clear() {
    audio_.reset();
    mono_.clear();
    mono_.shrink_to_fit();
    levels_.clear();
}

void WaveformPyramid::build(const std::shared_ptr<const AudioData>& audio) {
    clear();
    if (!audio || audio->left.empty())
        return;
    audio_ = audio;
    const size_t n = audio_->frames();
    if (!audio_->isMono()) {
        mono_.resize(n);
        const std::vector<float>& R = audio_->right;
        for (size_t i = 0; i < n; ++i)
            mono_[i] = 0.5f * (audio_->left[i] + (i < R.size() ? R[i] : audio_->left[i]));
    }
    const std::vector<float>& s = signal();

    Level base;
    base.block = kBaseBlock;
    const size_t entries = (n + kBaseBlock - 1) / kBaseBlock;
    base.lo.resize(entries);
    base.hi.resize(entries);
    for (size_t e = 0; e < entries; ++e) {
        const size_t a = e * kBaseBlock, z = std::min(n, a + kBaseBlock);
        float lo = s[a], hi = s[a];
        for (size_t i = a + 1; i < z; ++i) {
            lo = std::min(lo, s[i]);
            hi = std::max(hi, s[i]);
        }
        base.lo[e] = lo;
        base.hi[e] = hi;
    }
    levels_.push_back(base);

    while (levels_.back().lo.size() > 32) {
        const Level& prev = levels_.back();
        Level next;
        next.block = prev.block * kLevelStep;
        const size_t count = (prev.lo.size() + kLevelStep - 1) / kLevelStep;
        next.lo.resize(count);
        next.hi.resize(count);
        for (size_t e = 0; e < count; ++e) {
            const size_t a = e * kLevelStep, z = std::min(prev.lo.size(), a + kLevelStep);
            float lo = prev.lo[a], hi = prev.hi[a];
            for (size_t i = a + 1; i < z; ++i) {
                lo = std::min(lo, prev.lo[i]);
                hi = std::max(hi, prev.hi[i]);
            }
            next.lo[e] = lo;
            next.hi[e] = hi;
        }
        levels_.push_back(next);
    }
}

void WaveformPyramid::query(double start, double span, int columns, std::vector<float>* lo, std::vector<float>* hi) const {
    lo->assign(size_t(std::max(0, columns)), 0.f);
    hi->assign(size_t(std::max(0, columns)), 0.f);
    if (!audio_ || columns <= 0 || !(span > 0.0))
        return;

    const size_t n = frames();
    const std::vector<float>& s = signal();
    const double perColumn = span / double(columns);

    // The coarsest level that still gives every column at least two entries to merge; none (the raw samples) when
    // the columns are narrower than that.
    int level = -1;
    for (int k = int(levels_.size()) - 1; k >= 0; --k) {
        if (double(levels_[size_t(k)].block) * 2.0 <= perColumn) {
            level = k;
            break;
        }
    }

    for (int c = 0; c < columns; ++c) {
        const double a = start + double(c) * perColumn;
        const double b = a + perColumn;
        if (b <= 0.0 || a >= double(n))
            continue;

        if (perColumn < 1.0) {
            // More columns than samples: the value of the (interpolated) waveform at the middle of the column.
            const double p = std::max(0.0, std::min(double(n - 1), a + 0.5 * perColumn));
            const size_t i = size_t(p);
            const double f = p - double(i);
            const float v = i + 1 < n ? float(double(s[i]) * (1.0 - f) + double(s[i + 1]) * f) : s[i];
            (*lo)[size_t(c)] = (*hi)[size_t(c)] = v;
            continue;
        }

        const size_t ia = size_t(std::max(0.0, std::floor(a)));
        size_t ib = size_t(std::min(double(n), std::ceil(b)));
        if (ib <= ia)
            ib = std::min(n, ia + 1);
        float mn = 1e30f, mx = -1e30f;
        if (level < 0) {
            for (size_t i = ia; i < ib; ++i) {
                mn = std::min(mn, s[i]);
                mx = std::max(mx, s[i]);
            }
        }
        else {
            const Level& L = levels_[size_t(level)];
            const size_t ea = ia / L.block;
            const size_t eb = std::min(L.lo.size(), (ib + L.block - 1) / L.block);
            for (size_t e = ea; e < eb; ++e) {
                mn = std::min(mn, L.lo[e]);
                mx = std::max(mx, L.hi[e]);
            }
        }
        if (mn > mx)
            mn = mx = 0.f;
        (*lo)[size_t(c)] = mn;
        (*hi)[size_t(c)] = mx;
    }
}

}  // namespace DominicStudio
