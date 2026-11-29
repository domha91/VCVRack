#include "pitch.hpp"

#include <algorithm>
#include <cmath>

namespace DominicStudio {

const double kPitchMinHz = 30.0;
const double kPitchMaxHz = 4000.0;

namespace {

const double kPi = 3.14159265358979323846;

// ---- FFT ------------------------------------------------------------------------------------
struct FftPlan {
    size_t n;
    std::vector<double> cosT, sinT;
    std::vector<size_t> rev;

    explicit FftPlan(size_t size) : n(size), cosT(size / 2), sinT(size / 2), rev(size) {
        for (size_t i = 0; i < n / 2; ++i) {
            const double a = -2.0 * kPi * double(i) / double(n);
            cosT[i] = std::cos(a);
            sinT[i] = std::sin(a);
        }
        size_t bits = 0;
        while ((size_t(1) << bits) < n)
            ++bits;
        for (size_t i = 0; i < n; ++i) {
            size_t r = 0;
            for (size_t b = 0; b < bits; ++b)
                if (i & (size_t(1) << b))
                    r |= size_t(1) << (bits - 1 - b);
            rev[i] = r;
        }
    }

    void run(double* re, double* im, bool inverse) const {
        for (size_t i = 0; i < n; ++i) {
            const size_t j = rev[i];
            if (i < j) {
                std::swap(re[i], re[j]);
                std::swap(im[i], im[j]);
            }
        }
        for (size_t len = 2; len <= n; len <<= 1) {
            const size_t half = len / 2, step = n / len;
            for (size_t i = 0; i < n; i += len) {
                for (size_t k = 0; k < half; ++k) {
                    const double wr = cosT[k * step];
                    const double wi = inverse ? -sinT[k * step] : sinT[k * step];
                    const size_t a = i + k, b = i + k + half;
                    const double tr = re[b] * wr - im[b] * wi;
                    const double ti = re[b] * wi + im[b] * wr;
                    re[b] = re[a] - tr;
                    im[b] = im[a] - ti;
                    re[a] += tr;
                    im[a] += ti;
                }
            }
        }
        if (inverse) {
            const double s = 1.0 / double(n);
            for (size_t i = 0; i < n; ++i) {
                re[i] *= s;
                im[i] *= s;
            }
        }
    }
};

size_t nextPow2(size_t v) {
    size_t p = 1;
    while (p < v)
        p <<= 1;
    return p;
}

double centsBetween(double a, double b) {
    return 1200.0 * std::log2(a / b);
}

// ---- One window of periodicity analysis ------------------------------------------------------
struct WindowEstimate {
    double hz = 0.0;
    double score = 0.0;    // normalised autocorrelation at the chosen lag (0..1)
    double power = 0.0;    // mean square of the window
};

// Normalised correlation of x[0 .. n-lag) with x[lag .. n), computed directly.
double nccfAt(const std::vector<double>& x, const std::vector<double>& energy, size_t lag) {
    const size_t n = x.size();
    if (lag >= n)
        return -1.0;
    const size_t m = n - lag;
    double dot = 0.0;
    for (size_t i = 0; i < m; ++i)
        dot += x[i] * x[i + lag];
    const double a = energy[m];
    const double b = energy[n] - energy[lag];
    return (a > 1e-18 && b > 1e-18) ? dot / std::sqrt(a * b) : -1.0;
}

// The best (fractional) lag near `centre`, from integer-lag correlations and a parabola.
double refineLagNear(const std::vector<double>& x, const std::vector<double>& energy, double centre, int reach) {
    const long c = long(std::floor(centre + 0.5));
    long bestLag = c;
    double best = -2.0;
    double vals[64];
    const int count = 2 * reach + 1;
    for (int j = 0; j < count && j < 64; ++j) {
        const long lag = c - reach + j;
        vals[j] = lag > 1 ? nccfAt(x, energy, size_t(lag)) : -2.0;
        if (vals[j] > best) {
            best = vals[j];
            bestLag = lag;
        }
    }
    const int bi = int(bestLag - (c - reach));
    double frac = 0.0;
    if (bi > 0 && bi + 1 < count && vals[bi - 1] > -1.5 && vals[bi + 1] > -1.5) {
        const double ym = vals[bi - 1], y0 = vals[bi], yp = vals[bi + 1];
        const double denom = ym - 2.0 * y0 + yp;
        if (std::fabs(denom) > 1e-12)
            frac = std::max(-0.5, std::min(0.5, 0.5 * (ym - yp) / denom));
    }
    return double(bestLag) + frac;
}

bool estimateWindow(const FftPlan& plan, const float* src, size_t n, double sr, double minHz, double maxHz,
                    double threshold, std::vector<double>& re, std::vector<double>& im, WindowEstimate* out) {
    if (n < 64 || sr <= 0.0 || maxHz <= minHz)
        return false;
    const size_t minLag = std::max<size_t>(2, size_t(sr / maxHz));
    const size_t maxLag = std::min<size_t>(n / 2, size_t(sr / minHz));
    if (maxLag < minLag + 3 || 2 * n > plan.n)
        return false;

    std::vector<double> x(n);
    double mean = 0.0;
    for (size_t i = 0; i < n; ++i)
        mean += src[i];
    mean /= double(n);
    for (size_t i = 0; i < n; ++i)
        x[i] = double(src[i]) - mean;

    std::vector<double> energy(n + 1);
    energy[0] = 0.0;
    for (size_t i = 0; i < n; ++i)
        energy[i + 1] = energy[i] + x[i] * x[i];
    out->power = energy[n] / double(n);
    if (out->power < 1e-12)
        return false;

    // Autocorrelation by FFT: ac[lag] = sum_i x[i] x[i+lag].
    std::fill(re.begin(), re.begin() + long(plan.n), 0.0);
    std::fill(im.begin(), im.begin() + long(plan.n), 0.0);
    for (size_t i = 0; i < n; ++i)
        re[i] = x[i];
    plan.run(re.data(), im.data(), false);
    for (size_t i = 0; i < plan.n; ++i) {
        re[i] = re[i] * re[i] + im[i] * im[i];
        im[i] = 0.0;
    }
    plan.run(re.data(), im.data(), true);

    std::vector<double> score(maxLag + 2, -1.0);
    for (size_t lag = minLag - 1; lag <= maxLag + 1; ++lag) {
        const size_t m = n - lag;
        const double a = energy[m];
        const double b = energy[n] - energy[lag];
        if (a > 1e-18 && b > 1e-18)
            score[lag] = re[lag] / std::sqrt(a * b);
    }
    auto isPeak = [&](size_t lag) { return score[lag] > score[lag - 1] && score[lag] >= score[lag + 1]; };

    double best = -1.0;
    for (size_t lag = minLag; lag <= maxLag; ++lag)
        if (isPeak(lag) && score[lag] > best)
            best = score[lag];
    if (best < threshold)
        return false;

    // The FIRST peak that is nearly as good as the best one: a steady tone scores about as well
    // at two, three, four periods as at one, and which of those is "best" is rounding noise.
    size_t chosen = 0;
    for (size_t lag = minLag; lag <= maxLag; ++lag) {
        if (isPeak(lag) && score[lag] >= 0.9 * best) {
            chosen = lag;
            break;
        }
    }
    if (chosen == 0)
        return false;

    // Parabolic refinement at one period ...
    double period = double(chosen);
    {
        const double ym = score[chosen - 1], y0 = score[chosen], yp = score[chosen + 1];
        const double denom = ym - 2.0 * y0 + yp;
        if (std::fabs(denom) > 1e-12)
            period += std::max(-1.0, std::min(1.0, 0.5 * (ym - yp) / denom));
    }
    // ... then by doubling: the peak near k periods is found to within a couple of samples and
    // divided by k, so a rounding error of a fraction of a sample becomes a fraction of
    // (a fraction of a sample / k).  This is what makes a steady tone accurate to well under a cent.
    for (size_t k = 2; k <= 16; k *= 2) {
        if (double(k) * period > double(n) / 2.0)
            break;
        const double lag = refineLagNear(x, energy, double(k) * period, 2);
        const double candidate = lag / double(k);
        if (std::fabs(candidate - period) > 0.75)   // a different peak: keep the coarser answer
            break;
        period = candidate;
    }
    if (period <= 1.0)
        return false;
    out->hz = sr / period;
    out->score = best;
    return true;
}

// ---- Spectral peak (for sounds that are not periodic but have one dominant frequency) ---------
bool spectralPeak(const float* src, size_t n, double sr, double* hzOut, double* promDb) {
    if (n < 256)
        return false;
    n = std::min<size_t>(n, 16384);
    const size_t N = nextPow2(n * 2);
    FftPlan plan(N);
    std::vector<double> re(N, 0.0), im(N, 0.0);
    double mean = 0.0;
    for (size_t i = 0; i < n; ++i)
        mean += src[i];
    mean /= double(n);
    for (size_t i = 0; i < n; ++i) {
        const double w = 0.5 - 0.5 * std::cos(2.0 * kPi * (double(i) + 0.5) / double(n));
        re[i] = (double(src[i]) - mean) * w;
    }
    plan.run(re.data(), im.data(), false);
    const size_t half = N / 2;
    std::vector<double> pow(half);
    for (size_t k = 0; k < half; ++k)
        pow[k] = re[k] * re[k] + im[k] * im[k];
    const double binHz = sr / double(N);

    const size_t lo = std::max<size_t>(3, size_t(40.0 / binHz));
    const size_t hi = std::min<size_t>(half - 3, size_t(1500.0 / binHz));
    if (hi <= lo + 8)
        return false;
    size_t peak = lo;
    for (size_t k = lo; k <= hi; ++k)
        if (pow[k] > pow[peak])
            peak = k;
    if (peak <= lo + 1 || peak >= hi - 1 || pow[peak] <= 0.0)
        return false;

    // Local level: the mean power in 0.6 .. 1.7 times the peak's frequency, leaving out the peak's own skirt.
    const double fp = double(peak) * binHz;
    const size_t a = std::max<size_t>(2, size_t(0.6 * fp / binHz)), b = std::min<size_t>(half - 1, size_t(1.7 * fp / binHz));
    const size_t skirt = std::max<size_t>(4, size_t(0.12 * fp / binHz));
    double sum = 0.0;
    size_t cnt = 0;
    for (size_t k = a; k <= b; ++k) {
        if (k + skirt >= peak && k <= peak + skirt)
            continue;
        sum += pow[k];
        ++cnt;
    }
    if (cnt < 4 || sum <= 0.0)
        return false;
    const double prominence = 10.0 * std::log10(pow[peak] / (sum / double(cnt)));

    // Parabolic refinement of the peak position (on log power).
    const double lm = std::log(pow[peak - 1] + 1e-30), l0 = std::log(pow[peak] + 1e-30), lp = std::log(pow[peak + 1] + 1e-30);
    const double denom = lm - 2.0 * l0 + lp;
    const double d = std::fabs(denom) > 1e-12 ? std::max(-0.5, std::min(0.5, 0.5 * (lm - lp) / denom)) : 0.0;
    *hzOut = (double(peak) + d) * binHz;
    *promDb = prominence;
    return true;
}

}  // namespace

void fftInPlace(double* re, double* im, size_t n, bool inverse) {
    FftPlan plan(n);
    plan.run(re, im, inverse);
}

void mixForAnalysis(const std::vector<float>& left, const std::vector<float>& right, size_t start, size_t end,
                    std::vector<float>& out) {
    out.clear();
    if (end > left.size())
        end = left.size();
    if (start >= end)
        return;
    const bool haveRight = right.size() >= end;
    out.resize(end - start);
    double eL = 0.0, eR = 0.0, eM = 0.0;
    for (size_t i = start; i < end; ++i) {
        const double l = left[i];
        const double r = haveRight ? right[i] : l;
        eL += l * l;
        eR += r * r;
        const double m = 0.5 * (l + r);
        eM += m * m;
        out[i - start] = float(m);
    }
    const double loudest = std::max(eL, eR);
    if (haveRight && loudest > 0.0 && eM < 0.3 * loudest) {
        // The channels (partly) cancel: take the louder one rather than the near-silence of their sum.
        const std::vector<float>& pick = eL >= eR ? left : right;
        for (size_t i = start; i < end; ++i)
            out[i - start] = pick[i];
    }
}

PitchResult analysePitch(const float* x, size_t count, double sr) {
    PitchResult result;
    if (!x || count < 256 || sr < 8000.0)
        return result;

    // ---- Where is the sound?  5 ms RMS blocks; the analysis looks from the loudest block
    // (after the attack's noise) to where the sound has died away.
    const size_t block = std::max<size_t>(32, size_t(sr * 0.005));
    const size_t nBlocks = count / block;
    if (nBlocks < 4)
        return result;
    std::vector<double> env(nBlocks);
    double peakEnv = 0.0;
    size_t peakBlock = 0;
    for (size_t b = 0; b < nBlocks; ++b) {
        double s = 0.0;
        for (size_t i = 0; i < block; ++i) {
            const double v = x[b * block + i];
            s += v * v;
        }
        env[b] = std::sqrt(s / double(block));
        if (env[b] > peakEnv) {
            peakEnv = env[b];
            peakBlock = b;
        }
    }
    if (peakEnv < 0.0015)
        return result;                                   // silence
    const double gate = std::max(0.0008, 0.05 * peakEnv);
    size_t firstBlock = 0, lastBlock = nBlocks - 1;
    while (firstBlock < nBlocks && env[firstBlock] < gate)
        ++firstBlock;
    while (lastBlock > firstBlock && env[lastBlock] < gate)
        --lastBlock;
    size_t a = std::max(firstBlock, peakBlock);
    if (lastBlock > a + 14)
        a += 2;                                          // a further 10 ms past the loudest block
    const size_t from = a * block;
    const size_t to = std::min(count, (lastBlock + 1) * block);
    if (to <= from + 128)
        return result;
    const size_t regionLen = to - from;

    // ---- Periodicity in several windows across the sound.
    const size_t fullWindow = size_t(sr * 0.15);
    const size_t n = std::min(regionLen, fullWindow);
    const double minHz = std::max(kPitchMinHz, 2.5 * sr / double(n));
    const double maxHz = std::min(kPitchMaxHz, sr / 12.0);
    std::vector<size_t> starts;
    if (regionLen <= n + n / 4) {
        starts.push_back(from);
    }
    else {
        const size_t maxWindows = 8;
        const size_t hop = std::max<size_t>(n / 2, (regionLen - n) / (maxWindows - 1));
        for (size_t s = from; s + n <= to && starts.size() < maxWindows; s += hop)
            starts.push_back(s);
        // Make sure the very end of the region is covered too.
        if (starts.empty() || starts.back() + n + hop / 2 < to)
            if (starts.size() < maxWindows)
                starts.push_back(to - n);
    }

    const FftPlan plan(nextPow2(2 * n));
    std::vector<double> re(plan.n), im(plan.n);
    std::vector<WindowEstimate> estimates;
    double totalLoud = 0.0;
    for (size_t s : starts) {
        WindowEstimate e;
        double power = 0.0;
        for (size_t i = 0; i < n; ++i)
            power += double(x[s + i]) * double(x[s + i]);
        power /= double(n);
        totalLoud += std::sqrt(power);
        if (estimateWindow(plan, x + s, n, sr, minHz, maxHz, 0.52, re, im, &e))
            estimates.push_back(e);
    }

    if (!estimates.empty() && totalLoud > 0.0) {
        // The most supported pitch: the one the most (loudest, most periodic) windows agree on, within 50 cents.
        size_t bestIdx = 0;
        double bestSupport = -1.0;
        for (size_t j = 0; j < estimates.size(); ++j) {
            double support = 0.0;
            for (size_t k = 0; k < estimates.size(); ++k)
                if (std::fabs(centsBetween(estimates[k].hz, estimates[j].hz)) < 50.0)
                    support += std::sqrt(estimates[k].power) * estimates[k].score;
            if (support > bestSupport) {
                bestSupport = support;
                bestIdx = j;
            }
        }
        double sumW = 0.0, sumLog = 0.0, sumScore = 0.0, loud = 0.0;
        for (size_t k = 0; k < estimates.size(); ++k) {
            if (std::fabs(centsBetween(estimates[k].hz, estimates[bestIdx].hz)) < 50.0) {
                const double w = std::sqrt(estimates[k].power) * estimates[k].score;
                sumW += w;
                sumLog += w * std::log2(estimates[k].hz);
                sumScore += estimates[k].score;
                loud += std::sqrt(estimates[k].power);
                (void) sumScore;
            }
        }
        const double share = loud / totalLoud;
        if (sumW > 0.0 && share >= 0.4) {
            const double hz = std::pow(2.0, sumLog / sumW);
            result.hz = float(hz);
            result.kind = PITCH_PITCHED;
            result.periodSamples = float(sr / hz);
            result.confidence = float(std::min(1.0, share * (bestSupport / std::max(1e-12, loud))));
            return result;
        }
    }

    // ---- Not periodic.  Is there still one frequency that stands out?
    double hz = 0.0, prom = 0.0;
    if (spectralPeak(x + from, regionLen, sr, &hz, &prom) && prom >= 17.0) {
        result.hz = float(hz);
        result.kind = PITCH_TONAL;
        result.confidence = float(std::min(1.0, (prom - 12.0) / 25.0));
        return result;
    }
    return result;
}

}  // namespace DominicStudio
