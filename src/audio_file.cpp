#include "audio_file.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>

#if defined(_WIN32)
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#endif

// Declarations only: the decoders themselves are compiled in decoders_impl.cpp.  The same configuration
// macros have to be defined here so both files agree about what exists.
#define DR_FLAC_NO_STDIO
#define DR_FLAC_NO_OGG
#include "third_party/dr_flac.h"
#define DR_MP3_NO_STDIO
#include "third_party/dr_mp3.h"
#define STB_VORBIS_HEADER_ONLY
#define STB_VORBIS_NO_STDIO
#define STB_VORBIS_NO_INTEGER_CONVERSION
#define STB_VORBIS_NO_PUSHDATA_API
#include "third_party/stb_vorbis.c"

namespace DominicStudio {

const double kMaxSampleSeconds = 60.0;

namespace {

// Sample rates a file may declare.  Real audio is between 8 kHz and 768 kHz; anything outside 1 kHz .. 1 MHz is a
// damaged header (and would make the sample-rate conversion allocate gigabytes).
const double kMinFileRate = 1000.0;
const double kMaxFileRate = 1000000.0;
inline bool usableRate(double rate) { return rate >= kMinFileRate && rate <= kMaxFileRate; }

const double kPi = 3.14159265358979323846;

// ---- files -----------------------------------------------------------------------------------
FILE* openFile(const std::string& path, bool write) {
#if defined(_WIN32)
    // Rack paths are UTF-8; fopen() would read them as the system code page and fail on any non-ASCII name.
    const int n = MultiByteToWideChar(CP_UTF8, 0, path.c_str(), -1, NULL, 0);
    if (n <= 0)
        return NULL;
    std::vector<wchar_t> w(size_t(n));
    MultiByteToWideChar(CP_UTF8, 0, path.c_str(), -1, w.data(), n);
    return _wfopen(w.data(), write ? L"wb" : L"rb");
#else
    return std::fopen(path.c_str(), write ? "wb" : "rb");
#endif
}

struct File {
    FILE* f;
    explicit File(const std::string& path) : f(openFile(path, false)) {}
    ~File() { if (f) std::fclose(f); }
    bool ok() const { return f != NULL; }
    size_t read(void* dst, size_t n) { return std::fread(dst, 1, n, f); }
    bool readExact(void* dst, size_t n) { return read(dst, n) == n; }
    void skip(uint64_t n) {
        while (n > 0) {
            const long step = long(std::min<uint64_t>(n, 1u << 28));
            if (std::fseek(f, step, SEEK_CUR) != 0)
                return;
            n -= uint64_t(step);
        }
    }
};

inline uint16_t le16(const unsigned char* p) { return uint16_t(p[0] | (p[1] << 8)); }
inline uint32_t le32(const unsigned char* p) { return uint32_t(p[0]) | (uint32_t(p[1]) << 8) | (uint32_t(p[2]) << 16) | (uint32_t(p[3]) << 24); }
inline uint16_t be16(const unsigned char* p) { return uint16_t((p[0] << 8) | p[1]); }
inline uint32_t be32(const unsigned char* p) { return (uint32_t(p[0]) << 24) | (uint32_t(p[1]) << 16) | (uint32_t(p[2]) << 8) | uint32_t(p[3]); }

std::string lowerExtension(const std::string& path) {
    const size_t dot = path.find_last_of('.');
    const size_t slash = path.find_last_of("/\\");
    if (dot == std::string::npos || (slash != std::string::npos && dot < slash))
        return "";
    std::string e = path.substr(dot + 1);
    for (size_t i = 0; i < e.size(); ++i)
        if (e[i] >= 'A' && e[i] <= 'Z')
            e[i] = char(e[i] - 'A' + 'a');
    return e;
}

bool fail(std::string* error, const std::string& message) {
    if (error)
        *error = message;
    return false;
}

// ---- turning interleaved frames into an AudioData ------------------------------------------------
// The first two channels are kept; a mono source stays mono.
struct FrameSink {
    AudioData* audio;
    int channels;
    size_t maxFrames;       // 0 = unlimited
    bool full() const { return maxFrames > 0 && audio->left.size() >= maxFrames; }
    // Adds up to `frames` interleaved frames; returns how many were taken.
    size_t push(const float* interleaved, size_t frames) {
        if (maxFrames > 0 && audio->left.size() + frames > maxFrames)
            frames = maxFrames - audio->left.size();
        const size_t before = audio->left.size();
        audio->left.resize(before + frames);
        if (channels >= 2)
            audio->right.resize(before + frames);
        for (size_t i = 0; i < frames; ++i) {
            audio->left[before + i] = interleaved[i * size_t(channels)];
            if (channels >= 2)
                audio->right[before + i] = interleaved[i * size_t(channels) + 1];
        }
        return frames;
    }
};

// ---- PCM sample formats --------------------------------------------------------------------------
enum SampleFormat { FMT_U8, FMT_S16LE, FMT_S24LE, FMT_S32LE, FMT_F32LE, FMT_F64LE, FMT_ALAW, FMT_ULAW,
                    FMT_S8, FMT_S16BE, FMT_S24BE, FMT_S32BE, FMT_F32BE, FMT_F64BE, FMT_NONE };

inline float alawToFloat(unsigned char a) {
    a ^= 0x55;
    int t = (a & 0x0f) << 4;
    const int seg = (a & 0x70) >> 4;
    if (seg == 0) t += 8;
    else if (seg == 1) t += 0x108;
    else { t += 0x108; t <<= (seg - 1); }
    return float((a & 0x80) ? t : -t) / 32768.f;
}

inline float ulawToFloat(unsigned char u) {
    u = ~u;
    int t = ((u & 0x0f) << 3) + 0x84;
    t <<= (u & 0x70) >> 4;
    t = (u & 0x80) ? (0x84 - t) : (t - 0x84);
    return float(t) / 32768.f;
}

size_t bytesPerSample(SampleFormat f) {
    switch (f) {
        case FMT_U8: case FMT_S8: case FMT_ALAW: case FMT_ULAW: return 1;
        case FMT_S16LE: case FMT_S16BE: return 2;
        case FMT_S24LE: case FMT_S24BE: return 3;
        case FMT_F64LE: case FMT_F64BE: return 8;
        default: return 4;
    }
}

void convertSamples(const unsigned char* p, size_t count, SampleFormat f, float* out) {
    switch (f) {
        case FMT_U8: for (size_t i = 0; i < count; ++i) out[i] = (float(p[i]) - 128.f) / 128.f; break;
        case FMT_S8: for (size_t i = 0; i < count; ++i) out[i] = float(int8_t(p[i])) / 128.f; break;
        case FMT_ALAW: for (size_t i = 0; i < count; ++i) out[i] = alawToFloat(p[i]); break;
        case FMT_ULAW: for (size_t i = 0; i < count; ++i) out[i] = ulawToFloat(p[i]); break;
        case FMT_S16LE: for (size_t i = 0; i < count; ++i) out[i] = float(int16_t(le16(p + 2 * i))) / 32768.f; break;
        case FMT_S16BE: for (size_t i = 0; i < count; ++i) out[i] = float(int16_t(be16(p + 2 * i))) / 32768.f; break;
        case FMT_S24LE:
            for (size_t i = 0; i < count; ++i) {
                int32_t v = int32_t((uint32_t(p[3 * i]) << 8) | (uint32_t(p[3 * i + 1]) << 16) | (uint32_t(p[3 * i + 2]) << 24));
                out[i] = float(double(v) / 2147483648.0);
            }
            break;
        case FMT_S24BE:
            for (size_t i = 0; i < count; ++i) {
                int32_t v = int32_t((uint32_t(p[3 * i]) << 24) | (uint32_t(p[3 * i + 1]) << 16) | (uint32_t(p[3 * i + 2]) << 8));
                out[i] = float(double(v) / 2147483648.0);
            }
            break;
        case FMT_S32LE: for (size_t i = 0; i < count; ++i) out[i] = float(double(int32_t(le32(p + 4 * i))) / 2147483648.0); break;
        case FMT_S32BE: for (size_t i = 0; i < count; ++i) out[i] = float(double(int32_t(be32(p + 4 * i))) / 2147483648.0); break;
        case FMT_F32LE:
            for (size_t i = 0; i < count; ++i) { uint32_t u = le32(p + 4 * i); float v; std::memcpy(&v, &u, 4); out[i] = v; }
            break;
        case FMT_F32BE:
            for (size_t i = 0; i < count; ++i) { uint32_t u = be32(p + 4 * i); float v; std::memcpy(&v, &u, 4); out[i] = v; }
            break;
        case FMT_F64LE:
            for (size_t i = 0; i < count; ++i) { uint64_t u = uint64_t(le32(p + 8 * i)) | (uint64_t(le32(p + 8 * i + 4)) << 32); double v; std::memcpy(&v, &u, 8); out[i] = float(v); }
            break;
        case FMT_F64BE:
            for (size_t i = 0; i < count; ++i) { uint64_t u = (uint64_t(be32(p + 8 * i)) << 32) | uint64_t(be32(p + 8 * i + 4)); double v; std::memcpy(&v, &u, 8); out[i] = float(v); }
            break;
        default: for (size_t i = 0; i < count; ++i) out[i] = 0.f; break;
    }
    // NaN / inf from damaged float files must never reach the audio path.
    if (f == FMT_F32LE || f == FMT_F32BE || f == FMT_F64LE || f == FMT_F64BE)
        for (size_t i = 0; i < count; ++i)
            if (!(out[i] > -1e6f && out[i] < 1e6f))
                out[i] = 0.f;
}

// Reads `frameBytes`-sized frames of interleaved samples from the file until `dataBytes` (or the file, or the
// frame limit) runs out.
bool readPcm(File& file, uint64_t dataBytes, bool unbounded, int channels, size_t blockAlign, SampleFormat fmt,
             FrameSink& sink, bool* truncated) {
    const size_t block = 4096;
    std::vector<unsigned char> raw(block * blockAlign);
    std::vector<float> samples(block * size_t(channels));
    uint64_t left = dataBytes;
    while (unbounded || left >= blockAlign) {
        if (sink.full()) {
            // More audio follows that we did not take.
            if (truncated)
                *truncated = unbounded ? true : left >= blockAlign;
            return true;
        }
        size_t want = block * blockAlign;
        if (!unbounded && left < want)
            want = size_t(left / blockAlign) * blockAlign;
        const size_t got = file.read(raw.data(), want);
        const size_t frames = got / blockAlign;
        if (frames == 0)
            break;
        // The sample format decides how wide a sample is (a 24-bit file in a 32-bit container is read as 32-bit).
        convertSamples(raw.data(), frames * size_t(channels), fmt, samples.data());
        sink.push(samples.data(), frames);
        if (!unbounded)
            left -= uint64_t(frames) * blockAlign;
        if (got < want)
            break;
    }
    return true;
}

// ---- WAV ---------------------------------------------------------------------------------------------
bool decodeWav(File& file, AudioData* out, double maxSeconds, std::string* error) {
    unsigned char hdr[12];
    if (!file.readExact(hdr, 12))
        return fail(error, "The file is too short to be a WAV file.");
    if (std::memcmp(hdr + 8, "WAVE", 4) != 0)
        return fail(error, "Not a WAVE file.");

    uint16_t tag = 0, channels = 0, bits = 0, blockAlign = 0, validBits = 0;
    uint32_t rate = 0;
    uint32_t dataSizeField = 0;
    bool haveFmt = false;
    for (;;) {
        unsigned char ch[8];
        if (!file.readExact(ch, 8))
            return fail(error, haveFmt ? "The WAV file has no audio data." : "The WAV file has no format information.");
        const uint32_t size = le32(ch + 4);
        if (std::memcmp(ch, "fmt ", 4) == 0) {
            std::vector<unsigned char> f(std::max<uint32_t>(size, 40));
            std::fill(f.begin(), f.end(), 0);
            const size_t take = std::min<size_t>(size, 4096);
            if (!file.readExact(f.data(), take))
                return fail(error, "The WAV format chunk is damaged.");
            if (size > take)
                file.skip(size - take);
            if (size & 1)
                file.skip(1);
            tag = le16(f.data());
            channels = le16(f.data() + 2);
            rate = le32(f.data() + 4);
            blockAlign = le16(f.data() + 12);
            bits = le16(f.data() + 14);
            validBits = bits;
            if (tag == 0xFFFE && size >= 40) {
                validBits = le16(f.data() + 18);
                tag = le16(f.data() + 24);          // first two bytes of the sub-format GUID
            }
            haveFmt = true;
            continue;
        }
        if (std::memcmp(ch, "data", 4) == 0) {
            if (!haveFmt)
                return fail(error, "The WAV file has its audio before its format information.");
            dataSizeField = size;
            break;
        }
        // Another chunk (LIST, cue, smpl, ...): skip it, remembering chunks are padded to an even size.
        file.skip(uint64_t(size) + (size & 1));
        // (Check for the real end of file so a truncated header does not loop forever.)
        const int c = std::fgetc(file.f);
        if (c == EOF)
            return fail(error, "The WAV file has no audio data.");
        std::ungetc(c, file.f);
    }

    // A size of 0 or 0xFFFFFFFF means "until the end of the file" (streamed or RF64 files).
    uint64_t dataBytes = dataSizeField;
    const bool unbounded = (dataBytes == 0 || dataBytes == 0xFFFFFFFFu);

    if (channels == 0 || !usableRate(double(rate)))
        return fail(error, "The WAV file has an unusable format (channels / sample rate).");
    size_t container = blockAlign / channels;
    if (container == 0)
        container = (bits + 7) / 8;

    SampleFormat fmt = FMT_NONE;
    if (tag == 1) {
        if (container == 1) fmt = FMT_U8;
        else if (container == 2) fmt = FMT_S16LE;
        else if (container == 3) fmt = FMT_S24LE;
        else if (container == 4) fmt = FMT_S32LE;
    }
    else if (tag == 3) {
        if (container == 4) fmt = FMT_F32LE;
        else if (container == 8) fmt = FMT_F64LE;
    }
    else if (tag == 6 && container == 1) fmt = FMT_ALAW;
    else if (tag == 7 && container == 1) fmt = FMT_ULAW;
    if (fmt == FMT_NONE)
        return fail(error, "Unsupported WAV encoding (format tag " + std::to_string(int(tag)) + ", " + std::to_string(int(bits)) + " bits). "
                           "Supported: PCM 8/16/24/32-bit, float 32/64-bit, A-law, mu-law.");
    (void) validBits;
    const size_t frameBytes = container * channels;
    if (blockAlign != frameBytes)
        blockAlign = uint16_t(frameBytes);

    out->sampleRate = double(rate);
    const size_t maxFrames = maxSeconds > 0.0 ? size_t(maxSeconds * double(rate)) : 0;
    FrameSink sink = {out, channels, maxFrames};
    out->left.reserve(maxFrames > 0 ? std::min<size_t>(maxFrames, unbounded ? maxFrames : size_t(dataBytes / frameBytes)) : (unbounded ? 0 : size_t(dataBytes / frameBytes)));
    bool truncated = false;
    readPcm(file, dataBytes, unbounded, channels, frameBytes, fmt, sink, &truncated);
    out->truncated = truncated;
    if (out->left.empty())
        return fail(error, "The WAV file contains no audio.");
    return true;
}

// ---- AIFF / AIFC ---------------------------------------------------------------------------------------
double extended80ToDouble(const unsigned char* p) {
    const int sign = (p[0] & 0x80) ? -1 : 1;
    const int exponent = ((p[0] & 0x7f) << 8) | p[1];
    const uint64_t mant = (uint64_t(be32(p + 2)) << 32) | uint64_t(be32(p + 6));
    if (exponent == 0 && mant == 0)
        return 0.0;
    return sign * std::ldexp(double(mant), exponent - 16383 - 63);
}

bool decodeAiff(File& file, AudioData* out, double maxSeconds, std::string* error) {
    unsigned char hdr[12];
    if (!file.readExact(hdr, 12))
        return fail(error, "The file is too short to be an AIFF file.");
    const bool aifc = std::memcmp(hdr + 8, "AIFC", 4) == 0;
    if (!aifc && std::memcmp(hdr + 8, "AIFF", 4) != 0)
        return fail(error, "Not an AIFF file.");

    int channels = 0, bits = 0;
    uint32_t frames = 0;
    double rate = 0.0;
    char comp[5] = "NONE";
    bool haveComm = false;
    for (;;) {
        unsigned char ch[8];
        if (!file.readExact(ch, 8))
            return fail(error, "The AIFF file has no audio data.");
        const uint32_t size = be32(ch + 4);
        if (std::memcmp(ch, "COMM", 4) == 0) {
            std::vector<unsigned char> c(std::max<uint32_t>(size, 32), 0);
            const size_t take = std::min<size_t>(size, 1024);
            if (!file.readExact(c.data(), take))
                return fail(error, "The AIFF format chunk is damaged.");
            if (size > take)
                file.skip(size - take);
            if (size & 1)
                file.skip(1);
            channels = be16(c.data());
            frames = be32(c.data() + 2);
            bits = be16(c.data() + 6);
            rate = extended80ToDouble(c.data() + 8);
            if (aifc && size >= 22)
                std::memcpy(comp, c.data() + 18, 4);
            comp[4] = 0;
            haveComm = true;
            continue;
        }
        if (std::memcmp(ch, "SSND", 4) == 0) {
            if (!haveComm)
                return fail(error, "The AIFF file has its audio before its format information.");
            unsigned char so[8];
            if (!file.readExact(so, 8))
                return fail(error, "The AIFF sound chunk is damaged.");
            file.skip(be32(so));                                    // offset
            uint64_t dataBytes = size >= 8 ? size - 8 : 0;
            if (channels <= 0 || !usableRate(rate))
                return fail(error, "The AIFF file has an unusable format (channels / sample rate).");
            SampleFormat fmt = FMT_NONE;
            const std::string c = comp;
            const bool little = (c == "sowt");
            const bool isFloat = (c == "fl32" || c == "FL32" || c == "fl64" || c == "FL64");
            if (isFloat) fmt = (c == "fl32" || c == "FL32") ? FMT_F32BE : FMT_F64BE;
            else if (c == "NONE" || c == "twos" || c == "sowt" || c == "raw " || c == "in24" || c == "in32" || c == "42ni" || c == "23ni") {
                const int container = (bits + 7) / 8;
                if (c == "raw ") fmt = FMT_U8;
                else if (container == 1) fmt = FMT_S8;
                else if (container == 2) fmt = little ? FMT_S16LE : FMT_S16BE;
                else if (container == 3) fmt = little ? FMT_S24LE : FMT_S24BE;
                else if (container == 4) fmt = little ? FMT_S32LE : FMT_S32BE;
            }
            else if (c == "alaw" || c == "ALAW") fmt = FMT_ALAW;
            else if (c == "ulaw" || c == "ULAW") fmt = FMT_ULAW;
            if (fmt == FMT_NONE)
                return fail(error, std::string("Unsupported AIFF-C encoding \"") + comp + "\".");
            const size_t container = bytesPerSample(fmt);
            const size_t frameBytes = container * size_t(channels);
            out->sampleRate = rate;
            const size_t maxFrames = maxSeconds > 0.0 ? size_t(maxSeconds * rate) : 0;
            FrameSink sink = {out, channels, maxFrames};
            if (frames > 0 && dataBytes > uint64_t(frames) * frameBytes)
                dataBytes = uint64_t(frames) * frameBytes;
            bool truncated = false;
            readPcm(file, dataBytes, false, channels, frameBytes, fmt, sink, &truncated);
            out->truncated = truncated;
            if (out->left.empty())
                return fail(error, "The AIFF file contains no audio.");
            return true;
        }
        file.skip(uint64_t(size) + (size & 1));
        const int c = std::fgetc(file.f);
        if (c == EOF)
            return fail(error, "The AIFF file has no audio data.");
        std::ungetc(c, file.f);
    }
}

// ---- FLAC / MP3 / Ogg (whole file in memory) ------------------------------------------------------------
bool readWholeFile(const std::string& path, std::vector<unsigned char>* bytes, std::string* error) {
    File f(path);
    if (!f.ok())
        return fail(error, "The file could not be opened.");
    std::fseek(f.f, 0, SEEK_END);
    const long size = std::ftell(f.f);
    std::fseek(f.f, 0, SEEK_SET);
    if (size <= 0)
        return fail(error, "The file is empty.");
    if (size > 400L * 1024L * 1024L)
        return fail(error, "The file is too large (over 400 MB).");
    bytes->resize(size_t(size));
    if (!f.readExact(bytes->data(), size_t(size)))
        return fail(error, "The file could not be read.");
    return true;
}

bool decodeFlac(const std::vector<unsigned char>& bytes, AudioData* out, double maxSeconds, std::string* error) {
    drflac* flac = drflac_open_memory(bytes.data(), bytes.size(), NULL);
    if (!flac)
        return fail(error, "The FLAC file could not be decoded.");
    const int channels = int(flac->channels);
    if (channels < 1 || !usableRate(double(flac->sampleRate))) {
        drflac_close(flac);
        return fail(error, "The FLAC file has an unusable format (channels / sample rate).");
    }
    out->sampleRate = double(flac->sampleRate);
    const size_t maxFrames = maxSeconds > 0.0 ? size_t(maxSeconds * out->sampleRate) : 0;
    FrameSink sink = {out, channels, maxFrames};
    std::vector<float> buf(4096 * size_t(std::max(1, channels)));
    for (;;) {
        if (sink.full()) { out->truncated = flac->currentPCMFrame < flac->totalPCMFrameCount || flac->totalPCMFrameCount == 0; break; }
        const drflac_uint64 got = drflac_read_pcm_frames_f32(flac, 4096, buf.data());
        if (got == 0)
            break;
        sink.push(buf.data(), size_t(got));
    }
    drflac_close(flac);
    if (out->left.empty())
        return fail(error, "The FLAC file contains no audio.");
    return true;
}

bool decodeMp3(const std::vector<unsigned char>& bytes, AudioData* out, double maxSeconds, std::string* error) {
    drmp3 mp3;
    if (!drmp3_init_memory(&mp3, bytes.data(), bytes.size(), NULL))
        return fail(error, "The MP3 file could not be decoded.");
    const int channels = int(mp3.channels);
    if (channels < 1 || !usableRate(double(mp3.sampleRate))) {
        drmp3_uninit(&mp3);
        return fail(error, "The MP3 file has an unusable format (channels / sample rate).");
    }
    out->sampleRate = double(mp3.sampleRate);
    const size_t maxFrames = maxSeconds > 0.0 ? size_t(maxSeconds * out->sampleRate) : 0;
    FrameSink sink = {out, channels, maxFrames};
    std::vector<float> buf(4096 * size_t(std::max(1, channels)));
    for (;;) {
        if (sink.full()) { out->truncated = true; break; }
        const drmp3_uint64 got = drmp3_read_pcm_frames_f32(&mp3, 4096, buf.data());
        if (got == 0)
            break;
        sink.push(buf.data(), size_t(got));
    }
    drmp3_uninit(&mp3);
    if (out->left.empty())
        return fail(error, "The MP3 file contains no audio.");
    return true;
}

bool decodeOgg(const std::vector<unsigned char>& bytes, AudioData* out, double maxSeconds, std::string* error) {
    if (bytes.size() > size_t(0x7fffffff))
        return fail(error, "The file is too large.");
    if (bytes.size() > 36 && std::memcmp(bytes.data() + 28, "OpusHead", 8) == 0)
        return fail(error, "Ogg Opus files are not supported (Ogg Vorbis is).");
    int err = 0;
    stb_vorbis* v = stb_vorbis_open_memory(bytes.data(), int(bytes.size()), &err, NULL);
    if (!v)
        return fail(error, "The Ogg Vorbis file could not be decoded.");
    const stb_vorbis_info info = stb_vorbis_get_info(v);
    const int channels = info.channels;
    if (channels < 1 || !usableRate(double(info.sample_rate))) {
        stb_vorbis_close(v);
        return fail(error, "The Ogg Vorbis file has an unusable format (channels / sample rate).");
    }
    out->sampleRate = double(info.sample_rate);
    const size_t maxFrames = maxSeconds > 0.0 ? size_t(maxSeconds * out->sampleRate) : 0;
    FrameSink sink = {out, channels, maxFrames};
    std::vector<float> buf(4096 * size_t(std::max(1, channels)));
    for (;;) {
        if (sink.full()) { out->truncated = true; break; }
        const int got = stb_vorbis_get_samples_float_interleaved(v, channels, buf.data(), int(buf.size()));
        if (got <= 0)
            break;
        sink.push(buf.data(), size_t(got));
    }
    stb_vorbis_close(v);
    if (out->left.empty())
        return fail(error, "The Ogg Vorbis file contains no audio.");
    return true;
}

}  // namespace

const std::vector<std::string>& audioFileExtensions() {
    static const std::vector<std::string> kExts = {"wav", "wave", "aif", "aiff", "aifc", "flac", "mp3", "ogg", "oga"};
    return kExts;
}

bool isAudioFileName(const std::string& path) {
    const std::string e = lowerExtension(path);
    const std::vector<std::string>& exts = audioFileExtensions();
    return std::find(exts.begin(), exts.end(), e) != exts.end();
}

bool decodeAudioFile(const std::string& path, std::shared_ptr<AudioData>* out, std::string* error, double maxSeconds) {
    std::shared_ptr<AudioData> audio(new AudioData);

    // Decide the format from the file's first bytes (an extension can lie), falling back on the extension for MP3
    // streams that start straight with audio frames.
    unsigned char magic[16] = {0};
    size_t got = 0;
    {
        File f(path);
        if (!f.ok())
            return fail(error, "The file could not be opened.");
        got = f.read(magic, sizeof(magic));
    }
    if (got < 4)
        return fail(error, "The file is too short to be an audio file.");
    const std::string ext = lowerExtension(path);

    enum Kind { K_WAV, K_AIFF, K_FLAC, K_MP3, K_OGG, K_UNKNOWN } kind = K_UNKNOWN;
    if (!std::memcmp(magic, "RIFF", 4) || !std::memcmp(magic, "RF64", 4) || !std::memcmp(magic, "BW64", 4)) kind = K_WAV;
    else if (!std::memcmp(magic, "FORM", 4)) kind = K_AIFF;
    else if (!std::memcmp(magic, "fLaC", 4)) kind = K_FLAC;
    else if (!std::memcmp(magic, "OggS", 4)) kind = K_OGG;
    else if (!std::memcmp(magic, "ID3", 3) || (magic[0] == 0xFF && (magic[1] & 0xE0) == 0xE0)) kind = K_MP3;
    else if (ext == "mp3") kind = K_MP3;
    if (kind == K_UNKNOWN)
        return fail(error, "Not a supported audio file. Supported: WAV, AIFF, FLAC, MP3, Ogg Vorbis.");

    bool ok = false;
    if (kind == K_WAV || kind == K_AIFF) {
        File f(path);
        if (!f.ok())
            return fail(error, "The file could not be opened.");
        ok = kind == K_WAV ? decodeWav(f, audio.get(), maxSeconds, error) : decodeAiff(f, audio.get(), maxSeconds, error);
    }
    else {
        std::vector<unsigned char> bytes;
        if (!readWholeFile(path, &bytes, error))
            return false;
        if (kind == K_FLAC) ok = decodeFlac(bytes, audio.get(), maxSeconds, error);
        else if (kind == K_MP3) ok = decodeMp3(bytes, audio.get(), maxSeconds, error);
        else ok = decodeOgg(bytes, audio.get(), maxSeconds, error);
    }
    if (!ok)
        return false;
    // Whatever the decoder produced (a damaged MP3 or Ogg file can make them produce garbage), nothing that is not a
    // number, or is absurdly large, may reach the audio path.
    for (size_t i = 0; i < audio->left.size(); ++i)
        if (!(audio->left[i] > -1e6f && audio->left[i] < 1e6f))
            audio->left[i] = 0.f;
    for (size_t i = 0; i < audio->right.size(); ++i)
        if (!(audio->right[i] > -1e6f && audio->right[i] < 1e6f))
            audio->right[i] = 0.f;
    // A stereo file whose channels are identical is stored as mono (half the memory, half the work).
    if (!audio->right.empty() && audio->right.size() == audio->left.size() &&
        std::memcmp(audio->left.data(), audio->right.data(), audio->left.size() * sizeof(float)) == 0)
        std::vector<float>().swap(audio->right);
    *out = audio;
    return true;
}

// ---- resampling -------------------------------------------------------------------------------------------
namespace {

double besselI0(double x) {
    double sum = 1.0, term = 1.0;
    const double q = x * x / 4.0;
    for (int k = 1; k < 60; ++k) {
        term *= q / (double(k) * double(k));
        sum += term;
        if (term < 1e-12 * sum)
            break;
    }
    return sum;
}

}  // namespace

void resampleBuffer(const std::vector<float>& in, double sourceRate, double targetRate, std::vector<float>* out) {
    out->clear();
    if (in.empty() || sourceRate <= 0.0 || targetRate <= 0.0)
        return;
    if (std::fabs(sourceRate / targetRate - 1.0) < 1e-9) {
        *out = in;
        return;
    }
    const double ratio = targetRate / sourceRate;            // output samples per input sample
    const double step = 1.0 / ratio;
    // The filter's stop band has to begin at the lower of the two Nyquist frequencies, so that nothing above it
    // can fold back (alias) or mirror (image) into the audible band.  A Kaiser-windowed sinc with `zeros` zero
    // crossings per side has a transition band of about 0.238 * 24 / zeros * cutoff (cycles per input sample);
    // the cut-off is placed half a transition band below the Nyquist so the stop band starts exactly there.
    // With 64 zero crossings the pass band therefore reaches about 91 % of Nyquist (20 kHz for 44.1 kHz audio).
    const double stopEdge = 0.5 * std::min(1.0, ratio);                        // cycles per INPUT sample
    // (A kernel is longer the lower the ratio; for an absurd ratio fewer zero crossings keep the table a sane size.)
    int zeros = 64;
    while (zeros > 8 && double(zeros) / (stopEdge / (1.0 + 0.119 * 24.0 / double(zeros))) > 8192.0)
        zeros -= 8;
    const double cutoff = stopEdge / (1.0 + 0.119 * 24.0 / double(zeros));
    const double support = double(zeros) / (2.0 * cutoff);                      // half-width of the kernel in input samples
    const int half = int(std::ceil(support));
    const int taps = 2 * half;
    const int phases = 1024;
    const double beta = 9.0;
    const double i0beta = besselI0(beta);

    // table[p][k]: weight of input sample (i0 + k - half + 1) for an output sample landing p/phases after i0.
    std::vector<float> table(size_t(phases + 2) * size_t(taps));
    for (int p = 0; p <= phases + 1; ++p) {
        const double frac = double(p) / double(phases);
        double sum = 0.0;
        float* row = &table[size_t(p) * size_t(taps)];
        for (int k = 0; k < taps; ++k) {
            const double x = double(k - half + 1) - frac;      // distance from the output position, in input samples
            double w = 0.0;
            if (std::fabs(x) < support) {
                const double a = 2.0 * cutoff * x;
                const double sinc = std::fabs(a) < 1e-12 ? 1.0 : std::sin(kPi * a) / (kPi * a);
                const double r = x / support;
                const double kaiser = besselI0(beta * std::sqrt(std::max(0.0, 1.0 - r * r))) / i0beta;
                w = 2.0 * cutoff * sinc * kaiser;
            }
            row[k] = float(w);
            sum += w;
        }
        if (sum != 0.0)                                         // unity gain at DC for every phase
            for (int k = 0; k < taps; ++k)
                row[k] = float(double(row[k]) / sum);
    }

    const size_t n = in.size();
    const size_t outCount = size_t(std::floor(double(n) * ratio + 0.5));
    out->resize(outCount);
    for (size_t j = 0; j < outCount; ++j) {
        const double pos = double(j) * step;
        const long i0 = long(std::floor(pos));
        const double fp = (pos - double(i0)) * double(phases);
        const int p0 = int(fp);
        const float w1 = float(fp - double(p0));
        const float* r0 = &table[size_t(p0) * size_t(taps)];
        const float* r1 = r0 + taps;
        const long first = i0 - half + 1;
        double acc = 0.0;
        if (first >= 0 && first + taps <= long(n)) {
            const float* s = &in[size_t(first)];
            float a = 0.f;
            for (int k = 0; k < taps; ++k)
                a += (r0[k] + (r1[k] - r0[k]) * w1) * s[k];
            acc = double(a);
        }
        else {
            for (int k = 0; k < taps; ++k) {
                const long idx = first + k;
                if (idx < 0 || idx >= long(n))
                    continue;
                acc += double(r0[k] + (r1[k] - r0[k]) * w1) * double(in[size_t(idx)]);
            }
        }
        (*out)[j] = float(acc);
    }
}

void resampleAudio(AudioData* audio, double targetRate) {
    if (!audio || audio->left.empty() || targetRate <= 0.0)
        return;
    if (std::fabs(audio->sampleRate / targetRate - 1.0) < 1e-9)
        return;
    std::vector<float> l, r;
    resampleBuffer(audio->left, audio->sampleRate, targetRate, &l);
    if (!audio->right.empty())
        resampleBuffer(audio->right, audio->sampleRate, targetRate, &r);
    audio->left.swap(l);
    audio->right.swap(r);
    audio->sampleRate = targetRate;
}

float normalisePeak(AudioData* audio, float targetPeak, float maxGain) {
    if (!audio || audio->left.empty() || !(targetPeak > 0.f))
        return 1.f;
    float peak = 0.f;
    for (size_t i = 0; i < audio->left.size(); ++i)
        peak = std::max(peak, std::fabs(audio->left[i]));
    for (size_t i = 0; i < audio->right.size(); ++i)
        peak = std::max(peak, std::fabs(audio->right[i]));
    if (peak < 1e-6f)
        return 1.f;
    const float gain = std::min(maxGain, targetPeak / peak);
    if (std::fabs(gain - 1.f) < 1e-6f)
        return 1.f;
    for (size_t i = 0; i < audio->left.size(); ++i)
        audio->left[i] *= gain;
    for (size_t i = 0; i < audio->right.size(); ++i)
        audio->right[i] *= gain;
    return gain;
}

bool writeWavFloat32(const std::string& path, const AudioData& audio, std::string* error) {
    const size_t frames = audio.left.size();
    const int channels = audio.isMono() ? 1 : 2;
    if (frames == 0)
        return fail(error, "Nothing to write.");
    FILE* out = openFile(path, true);
    if (!out)
        return fail(error, "The file could not be created.");
    const uint32_t dataBytes = uint32_t(frames * size_t(channels) * 4);
    unsigned char h[58];
    std::memset(h, 0, sizeof(h));
    auto put32 = [&](size_t o, uint32_t v) { h[o] = v & 255; h[o + 1] = (v >> 8) & 255; h[o + 2] = (v >> 16) & 255; h[o + 3] = (v >> 24) & 255; };
    auto put16 = [&](size_t o, uint16_t v) { h[o] = v & 255; h[o + 1] = (v >> 8) & 255; };
    std::memcpy(h, "RIFF", 4);
    put32(4, 50 + dataBytes);
    std::memcpy(h + 8, "WAVEfmt ", 8);
    put32(16, 18);
    put16(20, 3);                                           // IEEE float
    put16(22, uint16_t(channels));
    put32(24, uint32_t(audio.sampleRate + 0.5));
    put32(28, uint32_t(audio.sampleRate + 0.5) * uint32_t(channels) * 4);
    put16(32, uint16_t(channels * 4));
    put16(34, 32);
    put16(36, 0);                                           // cbSize
    std::memcpy(h + 38, "fact", 4);
    put32(42, 4);
    put32(46, uint32_t(frames));
    std::memcpy(h + 50, "data", 4);
    put32(54, dataBytes);
    bool ok = std::fwrite(h, 1, sizeof(h), out) == sizeof(h);
    std::vector<float> block(4096 * size_t(channels));
    for (size_t pos = 0; ok && pos < frames; pos += 4096) {
        const size_t count = std::min<size_t>(4096, frames - pos);
        for (size_t i = 0; i < count; ++i) {
            block[i * size_t(channels)] = audio.left[pos + i];
            if (channels == 2)
                block[i * 2 + 1] = audio.right[pos + i];
        }
        // Little-endian on every platform Rack runs on.
        ok = std::fwrite(block.data(), sizeof(float), count * size_t(channels), out) == count * size_t(channels);
    }
    std::fclose(out);
    if (!ok)
        return fail(error, "Writing the file failed.");
    return true;
}

}  // namespace DominicStudio
