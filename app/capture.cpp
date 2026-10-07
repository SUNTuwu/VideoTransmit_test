#include "capture.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cctype>
#include <cstring>
#include <iomanip>
#include <mutex>
#include <sstream>
#include <thread>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <dshow.h>
#include <mfapi.h>
#include <mfidl.h>
#include <mfreadwrite.h>
#include <mferror.h>
#include <wrl/client.h>
#else
#include <cerrno>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>
#ifdef DEMO_HAVE_JPEG
#include <cstdio>
#include <csetjmp>
#include <jpeglib.h>
#endif
#endif

namespace demo {

double cameraSteadySeconds() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

namespace {
std::string lowercase(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return char(std::tolower(c)); });
    return s;
}
double modeScore(const CameraFormat& f, const CameraOptions& o) {
    if (f.width <= 0 || f.height <= 0 || f.fps <= 0) return 1e20;
    // Frame rate wins over resolution. Among modes meeting the requested rate,
    // choose the requested raster to avoid decoding unnecessary input pixels.
    return std::max(0.0, o.fps - f.fps) * 10000.0
        + std::abs(std::log(double(f.width) / std::max(1, o.width))) * 1000.0
        + std::abs(std::log(double(f.height) / std::max(1, o.height))) * 1000.0
        // A lower requested source rate is intentional for high-detail capture.
        // Prefer the exact rate over an otherwise identical faster native mode.
        + std::max(0.0, f.fps - o.fps) * 0.01
        - std::min(f.fps, o.fps) + (f.pixelFormat == "NV12" ? 0.2 : (f.pixelFormat == "MJPG" ? 0.1 : 0.0));
}
bool matchesCamera(const CameraDevice& d, const CameraOptions& o) {
    if (o.deviceIndex >= 0) return d.index == o.deviceIndex;
    if (o.preferredName.empty()) return true;
    return lowercase(d.name).find(lowercase(o.preferredName)) != std::string::npos
        || (o.preferredName == "Usb HDCamera" && lowercase(d.identifier).find("vid_eba4") != std::string::npos);
}
}

struct CameraCapture::Impl {
    mutable std::mutex mutex;
    std::condition_variable condition;
    std::thread thread;
    std::atomic<bool> stopping{false};
    bool initialized = false;
    bool ready = false;
    std::string error;
    CameraFormat format;
    CameraGainState gain;
    bool gainQueued = false;
    int requestedGain = 0;
    // Serialize stop with starting a control transaction. Slow camera calls
    // never hold mutex, so neither rendering nor sample delivery waits on them.
    std::mutex controlMutex;
    std::shared_ptr<const CameraFrame> frame;
    // Returning a frame from its shared_ptr deleter creates an explicit mutex
    // handoff from its final reader to the producer. No use_count polling or
    // writes into buffers still referenced by rendering/recorders are needed.
    struct FramePool {
        std::mutex mutex;
        std::vector<std::unique_ptr<CameraFrame>> available;
    };
    std::shared_ptr<FramePool> framePool = std::make_shared<FramePool>();
    std::uint64_t sequence = 0;
    std::shared_ptr<CameraFrame> acquireFrame() {
        std::unique_ptr<CameraFrame> next;
        {
            std::lock_guard<std::mutex> lock(framePool->mutex);
            if (!framePool->available.empty()) {
                next = std::move(framePool->available.back());
                framePool->available.pop_back();
            }
        }
        if (!next) next = std::make_unique<CameraFrame>();
        // The deleter keeps pool state alive even when the reader outlives
        // CameraCapture. Only three idle buffers are retained; busy consumers
        // never block capture waiting for a frame to become available.
        return std::shared_ptr<CameraFrame>(next.release(), [pool = framePool](CameraFrame* value) {
            std::unique_ptr<CameraFrame> returned(value);
            std::lock_guard<std::mutex> lock(pool->mutex);
            if (pool->available.size() < 3) pool->available.push_back(std::move(returned));
        });
    }
    void failure(const std::string& message) {
        std::lock_guard<std::mutex> lock(mutex);
        error = message;
    }
    void started(bool ok) {
        { std::lock_guard<std::mutex> lock(mutex); ready = ok; initialized = true; }
        condition.notify_all();
    }
    void publish(std::shared_ptr<CameraFrame> next) {
        next->sequence = ++sequence;
        next->hostPublishSeconds = cameraSteadySeconds();
        std::atomic_store(&frame, std::shared_ptr<const CameraFrame>(std::move(next)));
    }
    void run(CameraOptions options);
#ifdef _WIN32
    struct Callback;
    Microsoft::WRL::ComPtr<IMFSourceReader> reader;
    int stride = 0;
    void queryGain(IAMVideoProcAmp* control);
    void applyGain(IAMVideoProcAmp* control);
    void sample(HRESULT status, DWORD flags, LONGLONG timestamp, IMFSample* sample);
#endif
};

#ifdef _WIN32
namespace {
using Microsoft::WRL::ComPtr;
std::string hrText(const char* operation, HRESULT hr) {
    std::ostringstream stream;
    stream << operation << " failed (HRESULT 0x" << std::hex << std::uppercase << uint32_t(hr) << ")";
    return stream.str();
}
std::string utf8(const wchar_t* text) {
    if (!text) return {};
    int size = WideCharToMultiByte(CP_UTF8, 0, text, -1, nullptr, 0, nullptr, nullptr);
    if (size <= 1) return {};
    std::string result(size, '\0');
    WideCharToMultiByte(CP_UTF8, 0, text, -1, result.data(), size, nullptr, nullptr);
    result.pop_back();
    return result;
}
std::string attributeText(IMFAttributes* attributes, REFGUID key) {
    wchar_t* value = nullptr;
    UINT32 length = 0;
    std::string result;
    if (SUCCEEDED(attributes->GetAllocatedString(key, &value, &length))) result = utf8(value);
    CoTaskMemFree(value);
    return result;
}
std::string subtypeName(const GUID& subtype) {
    if (subtype == MFVideoFormat_RGB32) return "RGB32";
    if (subtype == MFVideoFormat_RGB24) return "RGB24";
    if (subtype == MFVideoFormat_ARGB32) return "ARGB32";
    char fourcc[5] = {};
    std::memcpy(fourcc, &subtype.Data1, 4);
    for (int i = 0; i < 4; ++i) if (fourcc[i] < 32 || fourcc[i] > 126) return "OTHER";
    return fourcc;
}
CameraFormat describeType(IMFMediaType* type) {
    CameraFormat f;
    UINT32 width = 0, height = 0, numerator = 0, denominator = 0;
    GUID subtype = {};
    MFGetAttributeSize(type, MF_MT_FRAME_SIZE, &width, &height);
    MFGetAttributeRatio(type, MF_MT_FRAME_RATE, &numerator, &denominator);
    type->GetGUID(MF_MT_SUBTYPE, &subtype);
    f.width = int(width); f.height = int(height);
    f.fps = denominator ? double(numerator) / denominator : 0;
    f.pixelFormat = subtypeName(subtype);
    return f;
}
struct MfRuntime {
    HRESULT result;
    bool com = false;
    bool mf = false;
    MfRuntime() {
        result = CoInitializeEx(nullptr, COINIT_MULTITHREADED);
        com = SUCCEEDED(result);
        if (!com && result != RPC_E_CHANGED_MODE) return;
        result = MFStartup(MF_VERSION, MFSTARTUP_FULL);
        mf = SUCCEEDED(result);
    }
    ~MfRuntime() { if (mf) MFShutdown(); if (com) CoUninitialize(); }
};
struct DeviceActivations {
    IMFActivate** values = nullptr;
    UINT32 count = 0;
    HRESULT enumerate() {
        ComPtr<IMFAttributes> attributes;
        HRESULT hr = MFCreateAttributes(&attributes, 1);
        if (FAILED(hr)) return hr;
        attributes->SetGUID(MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE, MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_GUID);
        return MFEnumDeviceSources(attributes.Get(), &values, &count);
    }
    CameraDevice describe(UINT32 index) const {
        CameraDevice device;
        device.index = int(index);
        device.name = attributeText(values[index], MF_DEVSOURCE_ATTRIBUTE_FRIENDLY_NAME);
        device.identifier = attributeText(values[index], MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_SYMBOLIC_LINK);
        return device;
    }
    ~DeviceActivations() {
        for (UINT32 i = 0; i < count; ++i) values[i]->Release();
        CoTaskMemFree(values);
    }
};
}

struct CameraCapture::Impl::Callback final : IMFSourceReaderCallback {
    std::atomic<ULONG> references{1};
    std::mutex gate;
    Impl* owner;
    explicit Callback(Impl* p) : owner(p) {}
    HRESULT STDMETHODCALLTYPE QueryInterface(REFIID iid, void** object) override {
        if (!object) return E_POINTER;
        *object = nullptr;
        if (iid == IID_IUnknown || iid == __uuidof(IMFSourceReaderCallback)) {
            *object = static_cast<IMFSourceReaderCallback*>(this); AddRef(); return S_OK;
        }
        return E_NOINTERFACE;
    }
    ULONG STDMETHODCALLTYPE AddRef() override { return ++references; }
    ULONG STDMETHODCALLTYPE Release() override {
        ULONG remaining = --references;
        if (!remaining) delete this;
        return remaining;
    }
    HRESULT STDMETHODCALLTYPE OnReadSample(HRESULT status, DWORD, DWORD flags, LONGLONG timestamp, IMFSample* sample) override {
        std::lock_guard<std::mutex> lock(gate);
        if (owner && !owner->stopping) owner->sample(status, flags, timestamp, sample);
        return S_OK;
    }
    HRESULT STDMETHODCALLTYPE OnFlush(DWORD) override { return S_OK; }
    HRESULT STDMETHODCALLTYPE OnEvent(DWORD, IMFMediaEvent*) override { return S_OK; }
};

std::vector<CameraDevice> CameraCapture::listDevices(std::string& error) {
    error.clear();
    std::vector<CameraDevice> devices;
    MfRuntime runtime;
    if (FAILED(runtime.result)) { error = hrText("Media Foundation startup", runtime.result); return devices; }
    DeviceActivations activations;
    HRESULT hr = activations.enumerate();
    if (FAILED(hr)) { error = hrText("Camera enumeration", hr); return devices; }
    for (UINT32 i = 0; i < activations.count; ++i) {
        CameraDevice device = activations.describe(i);
        ComPtr<IMFMediaSource> source;
        if (SUCCEEDED(activations.values[i]->ActivateObject(IID_PPV_ARGS(&source)))) {
            ComPtr<IMFSourceReader> reader;
            if (SUCCEEDED(MFCreateSourceReaderFromMediaSource(source.Get(), nullptr, &reader))) {
                for (DWORD n = 0; ; ++n) {
                    ComPtr<IMFMediaType> type;
                    if (FAILED(reader->GetNativeMediaType(MF_SOURCE_READER_FIRST_VIDEO_STREAM, n, &type))) break;
                    device.formats.push_back(describeType(type.Get()));
                }
            }
            reader.Reset();
            source->Shutdown();
            activations.values[i]->ShutdownObject();
        }
        devices.push_back(std::move(device));
    }
    return devices;
}

void CameraCapture::Impl::queryGain(IAMVideoProcAmp* control) {
    CameraGainState state;
    if (!control) {
        state.error = "Camera does not expose hardware gain control";
    } else {
        long minimum = 0, maximum = 0, step = 0, defaultValue = 0, capabilities = 0;
        HRESULT hr = control->GetRange(VideoProcAmp_Gain, &minimum, &maximum, &step, &defaultValue, &capabilities);
        if (FAILED(hr)) {
            state.error = hrText("Camera gain range query", hr);
        } else if (minimum > maximum || step <= 0) {
            state.error = "Camera driver returned an invalid gain range";
        } else {
            state.minimum = int(minimum);
            state.maximum = int(maximum);
            state.step = int(step);
            long value = 0, flags = 0;
            hr = control->Get(VideoProcAmp_Gain, &value, &flags);
            if (FAILED(hr)) {
                state.error = hrText("Camera gain readback", hr);
            } else {
                state.value = int(value);
                state.manual = (flags & VideoProcAmp_Flags_Manual) != 0 && (flags & VideoProcAmp_Flags_Auto) == 0;
                if (!(capabilities & VideoProcAmp_Flags_Manual))
                    state.error = "Camera driver does not support manual gain";
                else if (value < minimum || value > maximum)
                    state.error = "Camera driver returned gain outside its reported range";
                else
                    state.supported = true;
            }
        }
    }
    std::lock_guard<std::mutex> lock(mutex);
    gain = std::move(state);
}

void CameraCapture::Impl::applyGain(IAMVideoProcAmp* control) {
    // Only the capture worker enters this function. Stop takes the same gate,
    // so it cannot mark the camera stopped while a new write is starting.
    std::lock_guard<std::mutex> transaction(controlMutex);
    if (stopping) return;
    int requested = 0;
    {
        std::lock_guard<std::mutex> lock(mutex);
        if (!gainQueued) return;
        requested = requestedGain;
        gainQueued = false;
    }
    std::string why;
    long value = 0, flags = 0;
    HRESULT setResult = control ? control->Set(VideoProcAmp_Gain, requested, VideoProcAmp_Flags_Manual) : E_NOINTERFACE;
    if (FAILED(setResult)) why = hrText("Camera manual gain write", setResult);
    // Always read back, including after a failed Set, rather than displaying a
    // requested value as though the driver actually applied it.
    HRESULT getResult = control ? control->Get(VideoProcAmp_Gain, &value, &flags) : E_NOINTERFACE;
    if (FAILED(getResult)) {
        if (!why.empty()) why += "; ";
        why += hrText("Camera gain readback", getResult);
    } else if (SUCCEEDED(setResult)) {
        if (!(flags & VideoProcAmp_Flags_Manual) || (flags & VideoProcAmp_Flags_Auto))
            why = "Camera gain readback is not in manual mode";
        else if (value != requested)
            why = "Camera gain readback mismatch: requested " + std::to_string(requested) + ", received " + std::to_string(value);
    }
    std::lock_guard<std::mutex> lock(mutex);
    if (SUCCEEDED(getResult)) {
        gain.value = int(value);
        gain.manual = (flags & VideoProcAmp_Flags_Manual) != 0 && (flags & VideoProcAmp_Flags_Auto) == 0;
    }
    gain.error = std::move(why);
    gain.pending = gainQueued;
}

void CameraCapture::Impl::sample(HRESULT status, DWORD flags, LONGLONG timestamp, IMFSample* sampleValue) {
    const double receipt = cameraSteadySeconds();
    if (FAILED(status)) { failure(hrText("Camera ReadSample", status)); stopping = true; condition.notify_all(); return; }
    if (flags & MF_SOURCE_READERF_ENDOFSTREAM) { failure("Camera stream ended"); stopping = true; condition.notify_all(); return; }
    if (flags & MF_SOURCE_READERF_CURRENTMEDIATYPECHANGED) {
        failure("Camera changed its output format unexpectedly; restart capture"); stopping = true; condition.notify_all(); return;
    }
    if (sampleValue) {
        ComPtr<IMFMediaBuffer> buffer;
        HRESULT hr = sampleValue->ConvertToContiguousBuffer(&buffer);
        if (SUCCEEDED(hr)) {
            BYTE* pixels = nullptr;
            DWORD length = 0;
            ComPtr<IMF2DBuffer> buffer2d;
            LONG rowPitch = stride;
            bool locked2d = SUCCEEDED(buffer.As(&buffer2d)) && SUCCEEDED(buffer2d->Lock2D(&pixels, &rowPitch));
            bool locked = locked2d || SUCCEEDED(buffer->Lock(&pixels, nullptr, &length));
            if (locked) {
                const double copyStart = cameraSteadySeconds();
                auto next = acquireFrame();
                next->width = format.width; next->height = format.height;
                next->pixelFormat = imu_demo::PixelFormat::Bgra8;
                next->hostReceiptSeconds = receipt;
                next->sourceTimestampSeconds = double(timestamp) * 1e-7;
                next->sourceTimestampValid = true;
                next->rgba.resize(size_t(next->width) * next->height * 4);
                const size_t required = size_t(std::abs(rowPitch)) * (next->height - 1) + size_t(next->width) * 4;
                if (std::abs(rowPitch) >= next->width * 4 && (locked2d || length >= required)) {
                    // IMF2DBuffer::Lock2D returns logical top row even for a negative
                    // stride. Plain IMFMediaBuffer exposes the allocation start.
                    const BYTE* first = pixels;
                    if (!locked2d && rowPitch < 0) first += size_t(-rowPitch) * (next->height - 1);
                    // Keep the decoder's BGRA bytes. Vulkan's image-view swizzle
                    // handles channel order without a CPU pixel-conversion pass.
                    const size_t rowBytes = size_t(next->width) * 4;
                    if (rowPitch == next->width * 4)
                        std::memcpy(next->rgba.data(), first, rowBytes * next->height);
                    else for (int y = 0; y < next->height; ++y)
                        std::memcpy(next->rgba.data() + size_t(y) * rowBytes,
                                    first + ptrdiff_t(y) * rowPitch, rowBytes);
                    next->rgbaCopyMs = (cameraSteadySeconds() - copyStart) * 1000;
                    publish(std::move(next));
                } else failure("Camera RGB32 buffer is shorter than negotiated dimensions");
                if (locked2d) buffer2d->Unlock2D(); else buffer->Unlock();
            } else failure(hrText("Camera buffer lock", hr));
        } else failure(hrText("Camera contiguous buffer", hr));
    }
    if (!stopping) {
        HRESULT hr = reader->ReadSample(MF_SOURCE_READER_FIRST_VIDEO_STREAM, 0, nullptr, nullptr, nullptr, nullptr);
        if (FAILED(hr)) { failure(hrText("Camera next ReadSample", hr)); stopping = true; condition.notify_all(); }
    }
}

void CameraCapture::Impl::run(CameraOptions options) {
    MfRuntime runtime;
    if (FAILED(runtime.result)) { failure(hrText("Media Foundation startup", runtime.result)); started(false); return; }
    DeviceActivations activations;
    HRESULT hr = activations.enumerate();
    if (FAILED(hr)) { failure(hrText("Camera enumeration", hr)); started(false); return; }
    int selected = -1;
    for (UINT32 i = 0; i < activations.count; ++i) {
        if (matchesCamera(activations.describe(i), options)) { selected = int(i); break; }
    }
    if (selected < 0) { failure("Requested USB camera was not found: " + options.preferredName); started(false); return; }
    ComPtr<IMFMediaSource> source;
    hr = activations.values[selected]->ActivateObject(IID_PPV_ARGS(&source));
    if (FAILED(hr)) { failure(hrText("Camera activation", hr)); started(false); return; }
    ComPtr<Callback> callback;
    callback.Attach(new Callback(this));
    auto setup = [&]() -> HRESULT {
        ComPtr<IMFAttributes> attributes;
        HRESULT value = MFCreateAttributes(&attributes, 5);
        if (FAILED(value)) return value;
        attributes->SetUnknown(MF_SOURCE_READER_ASYNC_CALLBACK, callback.Get());
        // MF_LOW_LATENCY, kept local because older MinGW target guards omit it.
        static const GUID lowLatency = {0x9c27891a, 0xed7a, 0x40e1, {0x88,0xe8,0xb2,0x27,0x27,0xa0,0x24,0xee}};
        attributes->SetUINT32(lowLatency, TRUE);
        attributes->SetUINT32(MF_SOURCE_READER_ENABLE_VIDEO_PROCESSING, TRUE);
        // Software conversion is the portable baseline. Driver-advertised
        // virtual NV12 modes/hardware transforms are unreliable on some UVCs.
        attributes->SetUINT32(MF_READWRITE_ENABLE_HARDWARE_TRANSFORMS, FALSE);
        value = MFCreateSourceReaderFromMediaSource(source.Get(), attributes.Get(), &reader);
        if (FAILED(value)) return value;
        reader->SetStreamSelection(MF_SOURCE_READER_ALL_STREAMS, FALSE);
        reader->SetStreamSelection(MF_SOURCE_READER_FIRST_VIDEO_STREAM, TRUE);
        ComPtr<IMFMediaType> chosen;
        double best = 1e30;
        for (DWORD i = 0; ; ++i) {
            ComPtr<IMFMediaType> type;
            if (FAILED(reader->GetNativeMediaType(MF_SOURCE_READER_FIRST_VIDEO_STREAM, i, &type))) break;
            CameraFormat candidate = describeType(type.Get());
            double score = modeScore(candidate, options);
            if (score < best) { best = score; chosen = type; format = candidate; }
        }
        if (!chosen) return MF_E_INVALIDMEDIATYPE;
        value = reader->SetCurrentMediaType(MF_SOURCE_READER_FIRST_VIDEO_STREAM, nullptr, chosen.Get());
        if (FAILED(value)) return value;
        ComPtr<IMFMediaType> output;
        value = MFCreateMediaType(&output);
        if (FAILED(value)) return value;
        output->SetGUID(MF_MT_MAJOR_TYPE, MFMediaType_Video);
        output->SetGUID(MF_MT_SUBTYPE, MFVideoFormat_RGB32);
        value = reader->SetCurrentMediaType(MF_SOURCE_READER_FIRST_VIDEO_STREAM, nullptr, output.Get());
        if (FAILED(value)) return value;
        ComPtr<IMFMediaType> actual;
        value = reader->GetCurrentMediaType(MF_SOURCE_READER_FIRST_VIDEO_STREAM, &actual);
        if (FAILED(value)) return value;
        CameraFormat decoded = describeType(actual.Get());
        if (decoded.width != format.width || decoded.height != format.height) return MF_E_INVALIDMEDIATYPE;
        UINT32 rawStride = 0;
        if (SUCCEEDED(actual->GetUINT32(MF_MT_DEFAULT_STRIDE, &rawStride))) stride = int32_t(rawStride);
        else { LONG calculated = 0; MFGetStrideForBitmapInfoHeader(MFVideoFormat_RGB32.Data1, format.width, &calculated); stride = calculated; }
        if (!stride) stride = format.width * 4;
        return reader->ReadSample(MF_SOURCE_READER_FIRST_VIDEO_STREAM, 0, nullptr, nullptr, nullptr, nullptr);
    };
    hr = setup();
    if (FAILED(hr)) failure(hrText("Camera format/reader setup", hr));
    // Query controls on the exact source backing this stream. Activating a
    // second source can fail while streaming or select a different camera.
    ComPtr<IAMVideoProcAmp> gainControl;
    if (SUCCEEDED(hr)) {
        source.As(&gainControl);
        queryGain(gainControl.Get());
    }
    started(SUCCEEDED(hr));
    if (SUCCEEDED(hr)) {
        for (;;) {
            {
                std::unique_lock<std::mutex> lock(mutex);
                condition.wait(lock, [&] { return stopping.load() || gainQueued; });
                if (stopping) break;
            }
            applyGain(gainControl.Get());
        }
    }
    stopping = true;
    {
        std::lock_guard<std::mutex> lock(mutex);
        if (gain.pending) gain.error = "Pending camera gain change cancelled because capture stopped";
        gainQueued = false;
        gain.pending = false;
        ready = false;
    }
    // Serialize detachment with a callback already copying a sample, then flush.
    { std::lock_guard<std::mutex> lock(callback->gate); callback->owner = nullptr; }
    if (reader) reader->Flush(MF_SOURCE_READER_ALL_STREAMS);
    gainControl.Reset();
    source->Shutdown();
    reader.Reset();
    activations.values[selected]->ShutdownObject();
}

#else
namespace {
int xioctl(int fd, unsigned long request, void* argument) {
    int result;
    do { result = ioctl(fd, request, argument); } while (result < 0 && errno == EINTR);
    return result;
}
std::string fourccName(uint32_t value) {
    char name[5] = {};
    for (int i = 0; i < 4; ++i) name[i] = char((value >> (8 * i)) & 255);
    return name;
}
std::vector<CameraFormat> linuxFormats(int fd) {
    std::vector<CameraFormat> result;
    v4l2_fmtdesc desc{}; desc.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    for (desc.index = 0; xioctl(fd, VIDIOC_ENUM_FMT, &desc) == 0; ++desc.index) {
        v4l2_frmsizeenum size{}; size.pixel_format = desc.pixelformat;
        for (size.index = 0; xioctl(fd, VIDIOC_ENUM_FRAMESIZES, &size) == 0; ++size.index) {
            if (size.type != V4L2_FRMSIZE_TYPE_DISCRETE) continue;
            CameraFormat format{int(size.discrete.width), int(size.discrete.height), 30, fourccName(desc.pixelformat)};
            bool found = false;
            v4l2_frmivalenum interval{};
            interval.pixel_format = desc.pixelformat;
            interval.width = size.discrete.width; interval.height = size.discrete.height;
            for (interval.index = 0; xioctl(fd, VIDIOC_ENUM_FRAMEINTERVALS, &interval) == 0; ++interval.index) {
                if (interval.type != V4L2_FRMIVAL_TYPE_DISCRETE || !interval.discrete.numerator) continue;
                format.fps = double(interval.discrete.denominator) / interval.discrete.numerator;
                result.push_back(format); found = true;
            }
            if (!found) result.push_back(format);
        }
    }
    return result;
}
uint8_t clamp8(int value) { return uint8_t(std::max(0, std::min(255, value))); }
void yuyvToRgba(const uint8_t* source, int stride, CameraFrame& frame) {
    for (int y = 0; y < frame.height; ++y) {
        const uint8_t* p = source + size_t(y) * stride;
        uint8_t* dst = frame.rgba.data() + size_t(y) * frame.width * 4;
        for (int x = 0; x < frame.width; x += 2, p += 4, dst += 8) {
            int u = int(p[1]) - 128, v = int(p[3]) - 128;
            for (int k = 0; k < 2; ++k) {
                int luma = std::max(0, int(p[k * 2]) - 16) * 298;
                dst[k * 4] = clamp8((luma + 409 * v + 128) >> 8);
                dst[k * 4 + 1] = clamp8((luma - 100 * u - 208 * v + 128) >> 8);
                dst[k * 4 + 2] = clamp8((luma + 516 * u + 128) >> 8);
                dst[k * 4 + 3] = 255;
            }
        }
    }
}
#ifdef DEMO_HAVE_JPEG
struct JpegError { jpeg_error_mgr base; std::jmp_buf jump; };
void jpegFailure(j_common_ptr context) { std::longjmp(reinterpret_cast<JpegError*>(context->err)->jump, 1); }
bool decodeJpeg(const uint8_t* data, size_t size, CameraFrame& frame) {
    jpeg_decompress_struct decoder{}; JpegError error{};
    decoder.err = jpeg_std_error(&error.base); error.base.error_exit = jpegFailure;
    // Allocate C++ storage before setjmp, so libjpeg errors never jump across
    // construction/destruction of an automatic C++ object.
    std::vector<uint8_t> row(size_t(frame.width) * 3);
    if (setjmp(error.jump)) { jpeg_destroy_decompress(&decoder); return false; }
    jpeg_create_decompress(&decoder);
    jpeg_mem_src(&decoder, data, static_cast<unsigned long>(size));
    jpeg_read_header(&decoder, TRUE);
    decoder.out_color_space = JCS_RGB;
    decoder.dct_method = JDCT_FASTEST;
    decoder.do_fancy_upsampling = FALSE;
    jpeg_start_decompress(&decoder);
    if (int(decoder.output_width) != frame.width || int(decoder.output_height) != frame.height || decoder.output_components != 3) {
        jpeg_destroy_decompress(&decoder); return false;
    }
    while (decoder.output_scanline < decoder.output_height) {
        unsigned int y = decoder.output_scanline;
        JSAMPROW scanline = row.data();
        jpeg_read_scanlines(&decoder, &scanline, 1);
        uint8_t* dst = frame.rgba.data() + size_t(y) * frame.width * 4;
        for (int x = 0; x < frame.width; ++x) {
            dst[x * 4] = row[x * 3]; dst[x * 4 + 1] = row[x * 3 + 1]; dst[x * 4 + 2] = row[x * 3 + 2]; dst[x * 4 + 3] = 255;
        }
    }
    jpeg_finish_decompress(&decoder); jpeg_destroy_decompress(&decoder); return true;
}
#endif
}

std::vector<CameraDevice> CameraCapture::listDevices(std::string& error) {
    error.clear();
    std::vector<CameraDevice> devices;
    for (int index = 0; index < 64; ++index) {
        const std::string path = "/dev/video" + std::to_string(index);
        int fd = open(path.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC);
        if (fd < 0) continue;
        v4l2_capability capability{};
        if (xioctl(fd, VIDIOC_QUERYCAP, &capability) == 0) {
            uint32_t caps = capability.capabilities & V4L2_CAP_DEVICE_CAPS ? capability.device_caps : capability.capabilities;
            if ((caps & V4L2_CAP_VIDEO_CAPTURE) && (caps & V4L2_CAP_STREAMING)) {
                CameraDevice device;
                device.index = index; device.identifier = path;
                device.name = reinterpret_cast<const char*>(capability.card);
                device.formats = linuxFormats(fd); devices.push_back(std::move(device));
            }
        }
        close(fd);
    }
    if (devices.empty()) error = "No readable V4L2 streaming capture device; check /dev/video* permissions";
    return devices;
}

void CameraCapture::Impl::run(CameraOptions options) {
    {
        std::lock_guard<std::mutex> lock(mutex);
        gain.error = "Runtime hardware gain control is not implemented for V4L2 yet";
    }
    std::string why;
    auto devices = CameraCapture::listDevices(why);
    auto selected = std::find_if(devices.begin(), devices.end(), [&](const CameraDevice& d) { return matchesCamera(d, options); });
    if (selected == devices.end()) { failure(why.empty() ? "Requested USB camera was not found: " + options.preferredName : why); started(false); return; }
    int fd = open(selected->identifier.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) { failure(std::string("Camera open: ") + std::strerror(errno)); started(false); return; }
    struct Mapping { void* data; size_t length; };
    std::vector<Mapping> mappings;
    bool streaming = false;
    auto cleanup = [&] {
        if (streaming) { int type = V4L2_BUF_TYPE_VIDEO_CAPTURE; xioctl(fd, VIDIOC_STREAMOFF, &type); }
        for (auto mapping : mappings) munmap(mapping.data, mapping.length);
        close(fd);
    };
    uint32_t pixelFormat = 0;
    double best = 1e30;
    for (const auto& candidate : selected->formats) {
        uint32_t code = 0;
        if (candidate.pixelFormat == "YUYV") code = V4L2_PIX_FMT_YUYV;
#ifdef DEMO_HAVE_JPEG
        if (candidate.pixelFormat == "MJPG") code = V4L2_PIX_FMT_MJPEG;
#endif
        if (code && modeScore(candidate, options) < best) {
            best = modeScore(candidate, options); format = candidate; pixelFormat = code;
        }
    }
    auto failSetup = [&](const std::string& message) { failure(message); started(false); cleanup(); };
    if (!pixelFormat) { failSetup("No supported YUYV/MJPEG camera mode (MJPEG requires libjpeg and DEMO_HAVE_JPEG)"); return; }
    v4l2_format fmt{}; fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    fmt.fmt.pix.width = format.width; fmt.fmt.pix.height = format.height;
    fmt.fmt.pix.pixelformat = pixelFormat; fmt.fmt.pix.field = V4L2_FIELD_ANY;
    if (xioctl(fd, VIDIOC_S_FMT, &fmt) < 0 || fmt.fmt.pix.pixelformat != pixelFormat) { failSetup("V4L2 camera format negotiation failed"); return; }
    format.width = int(fmt.fmt.pix.width); format.height = int(fmt.fmt.pix.height);
    if (pixelFormat == V4L2_PIX_FMT_YUYV && (format.width & 1)) { failSetup("YUYV requires even image width"); return; }
    v4l2_streamparm parameters{}; parameters.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    parameters.parm.capture.timeperframe.numerator = 1000;
    parameters.parm.capture.timeperframe.denominator = uint32_t(format.fps * 1000);
    if (xioctl(fd, VIDIOC_S_PARM, &parameters) == 0 && parameters.parm.capture.timeperframe.numerator)
        format.fps = double(parameters.parm.capture.timeperframe.denominator) / parameters.parm.capture.timeperframe.numerator;
    v4l2_requestbuffers request{}; request.count = 3; request.type = V4L2_BUF_TYPE_VIDEO_CAPTURE; request.memory = V4L2_MEMORY_MMAP;
    if (xioctl(fd, VIDIOC_REQBUFS, &request) < 0 || request.count < 2) { failSetup("V4L2 buffer allocation failed"); return; }
    for (uint32_t i = 0; i < request.count; ++i) {
        v4l2_buffer buffer{}; buffer.type = request.type; buffer.memory = request.memory; buffer.index = i;
        if (xioctl(fd, VIDIOC_QUERYBUF, &buffer) < 0) { failSetup("V4L2 QUERYBUF failed"); return; }
        void* memory = mmap(nullptr, buffer.length, PROT_READ | PROT_WRITE, MAP_SHARED, fd, buffer.m.offset);
        if (memory == MAP_FAILED) { failSetup("V4L2 mmap failed"); return; }
        mappings.push_back({memory, buffer.length});
        if (xioctl(fd, VIDIOC_QBUF, &buffer) < 0) { failSetup("V4L2 QBUF failed"); return; }
    }
    int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (xioctl(fd, VIDIOC_STREAMON, &type) < 0) { failSetup("V4L2 STREAMON failed"); return; }
    streaming = true; started(true);
    const int stride = std::max(int(fmt.fmt.pix.bytesperline), format.width * 2);
    while (!stopping) {
        pollfd descriptor{fd, POLLIN, 0};
        int available = poll(&descriptor, 1, 100);
        if (available < 0) { if (errno == EINTR) continue; failure("V4L2 poll failed"); break; }
        if (!available) continue;
        if (descriptor.revents & (POLLHUP | POLLERR | POLLNVAL)) { failure("V4L2 camera disconnected or stream failed"); break; }
        v4l2_buffer newest{}; bool have = false;
        // Drain completed buffers, returning every older buffer immediately.
        for (;;) {
            v4l2_buffer buffer{}; buffer.type = request.type; buffer.memory = request.memory;
            if (xioctl(fd, VIDIOC_DQBUF, &buffer) < 0) break;
            if (have) xioctl(fd, VIDIOC_QBUF, &newest);
            newest = buffer; have = true;
        }
        if (!have) continue;
        const double receipt = cameraSteadySeconds();
        auto next = acquireFrame();
        next->width = format.width; next->height = format.height;
        next->hostReceiptSeconds = receipt;
        next->sourceTimestampSeconds = double(newest.timestamp.tv_sec) + double(newest.timestamp.tv_usec) * 1e-6;
        next->sourceTimestampValid = newest.timestamp.tv_sec != 0 || newest.timestamp.tv_usec != 0;
        next->rgba.resize(size_t(format.width) * format.height * 4);
        bool valid = newest.index < mappings.size() && !(newest.flags & V4L2_BUF_FLAG_ERROR);
        if (valid) {
            const auto& mapping = mappings[newest.index];
            valid = newest.bytesused <= mapping.length;
            if (valid && pixelFormat == V4L2_PIX_FMT_YUYV) {
                valid = newest.bytesused >= size_t(stride) * (format.height - 1) + size_t(format.width) * 2;
                if (valid) yuyvToRgba(static_cast<const uint8_t*>(mapping.data), stride, *next);
            }
#ifdef DEMO_HAVE_JPEG
            else if (valid && pixelFormat == V4L2_PIX_FMT_MJPEG)
                valid = decodeJpeg(static_cast<const uint8_t*>(mapping.data), newest.bytesused, *next);
#endif
        }
        if (valid) publish(std::move(next));
        if (xioctl(fd, VIDIOC_QBUF, &newest) < 0) { failure("V4L2 buffer return failed"); break; }
    }
    cleanup();
}
#endif

CameraCapture::CameraCapture() : impl_(new Impl) {}
CameraCapture::~CameraCapture() { stop(); }
bool CameraCapture::start(const CameraOptions& options, std::string& error) {
    stop();
    impl_.reset(new Impl);
    impl_->thread = std::thread([this, options] { impl_->run(options); });
    std::unique_lock<std::mutex> lock(impl_->mutex);
    impl_->condition.wait(lock, [&] { return impl_->initialized; });
    error = impl_->error;
    return impl_->ready;
}
void CameraCapture::stop() {
    {
        std::lock_guard<std::mutex> transaction(impl_->controlMutex);
        impl_->stopping = true;
    }
    impl_->condition.notify_all();
    if (impl_->thread.joinable()) impl_->thread.join();
    std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->ready = false;
    impl_->gainQueued = false;
    impl_->gain.pending = false;
}
std::shared_ptr<const CameraFrame> CameraCapture::latest() const { return std::atomic_load(&impl_->frame); }
std::string CameraCapture::lastError() const { std::lock_guard<std::mutex> lock(impl_->mutex); return impl_->error; }
CameraFormat CameraCapture::activeFormat() const { std::lock_guard<std::mutex> lock(impl_->mutex); return impl_->format; }
CameraGainState CameraCapture::gainState() const { std::lock_guard<std::mutex> lock(impl_->mutex); return impl_->gain; }
bool CameraCapture::requestGain(int value, std::string& error) {
    {
        std::lock_guard<std::mutex> lock(impl_->mutex);
        error.clear();
        auto& gain = impl_->gain;
        if (!impl_->ready || impl_->stopping) error = "Camera capture is not running";
        else if (!gain.supported) error = gain.error.empty() ? "Camera does not support manual hardware gain" : gain.error;
        else if (value < gain.minimum || value > gain.maximum)
            error = "Camera gain must be between " + std::to_string(gain.minimum) + " and " + std::to_string(gain.maximum);
        else if (gain.step <= 0 || (int64_t(value) - gain.minimum) % gain.step != 0)
            error = "Camera gain must follow the reported step of " + std::to_string(gain.step);
        if (!error.empty()) {
            gain.error = error;
            return false;
        }
        impl_->requestedGain = value;
        impl_->gainQueued = true;
        gain.pending = true;
        gain.error.clear();
    }
    impl_->condition.notify_all();
    return true;
}

} // namespace demo
