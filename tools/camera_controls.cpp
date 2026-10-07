// Camera-control diagnostic. Read-only by default; mutations require explicit flags.
// Build: g++ -std=c++17 tools/camera_controls.cpp -o build/camera_controls.exe
//        -lmfplat -lmf -lmfuuid -lstrmiids -lole32 -loleaut32 -luuid
#define NOMINMAX
#include <windows.h>
#include <mfapi.h>
#include <mfidl.h>
#include <dshow.h>
#include <ks.h>
#include <ksproxy.h>
#include <wrl/client.h>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

using Microsoft::WRL::ComPtr;

struct Options {
    bool exposure = false, gain = false, autoExposure = false, dryRun = false, extended = false;
    double exposureMs = 0;
    long gainValue = 0;
    bool writes() const { return exposure || gain || autoExposure; }
};
struct Range { long low = 0, high = 0, step = 0, initial = 0, capabilities = 0; };
struct Change { bool enabled = false; long id = 0, value = 0, flags = 0; bool verifyValue = true; };
enum class ProbeResult { Unavailable, Success, Failed };

double number(const std::string& text) {
    size_t consumed = 0;
    double value = std::stod(text, &consumed);
    if (consumed != text.size() || !std::isfinite(value))
        throw std::runtime_error("Expected a finite number: " + text);
    return value;
}
bool targetDevice(std::string identity) {
    std::transform(identity.begin(), identity.end(), identity.begin(), [](unsigned char c) { return char(std::tolower(c)); });
    return identity.find("vid_eba4&pid_1303") != std::string::npos;
}
void usage() {
    std::cout << "Usage: camera_controls [--exposure-ms N | --auto-exposure] [--gain N] [--dry-run] [--extended]\n"
                 "Default: read-only. Target USB VID_EBA4 PID_1303 only; no streaming.\n"
                 "Exposure is quantized to supported log2-second steps. All writes are read back.\n"
                 "--dry-run validates and reports selected values, without any Set calls.\n"
                 "--extended also queries the Windows extended exposure interface (GET only).\n";
}

std::string utf8(const wchar_t* value) {
    if (!value) return {};
    int count = WideCharToMultiByte(CP_UTF8, 0, value, -1, nullptr, 0, nullptr, nullptr);
    std::string result(count, '\0');
    WideCharToMultiByte(CP_UTF8, 0, value, -1, result.data(), count, nullptr, nullptr);
    if (!result.empty()) result.pop_back();
    return result;
}
std::string attr(IMFAttributes* attributes, REFGUID key) {
    wchar_t* value = nullptr;
    UINT32 length = 0;
    attributes->GetAllocatedString(key, &value, &length);
    std::string result = utf8(value);
    CoTaskMemFree(value);
    return result;
}
void status(const char* operation, HRESULT hr) {
    std::cout << operation << " HRESULT=0x" << std::hex << std::uppercase
              << static_cast<unsigned long>(hr) << std::dec << '\n';
}
template<class T> void property(T* controls, const char* name, long id, bool exposure = false) {
    long low = 0, high = 0, step = 0, initial = 0, capabilities = 0;
    HRESULT range = controls->GetRange(id, &low, &high, &step, &initial, &capabilities);
    std::cout << name << " range_hr=0x" << std::hex << static_cast<unsigned long>(range) << std::dec;
    if (SUCCEEDED(range)) std::cout << " min=" << low << " max=" << high << " step=" << step
        << " default=" << initial << " capabilities=" << capabilities;
    long value = 0, flags = 0;
    HRESULT current = controls->Get(id, &value, &flags);
    std::cout << " current_hr=0x" << std::hex << static_cast<unsigned long>(current) << std::dec;
    if (SUCCEEDED(current)) {
        std::cout << " value=" << value << " flags=" << flags
                  << " auto=" << ((flags & 1) ? "yes" : "no")
                  << " manual=" << ((flags & 2) ? "yes" : "no");
        if (exposure) std::cout << " nominal_exposure_ms=" << 1000.0 * std::exp2(double(value));
    }
    std::cout << '\n';
}
template<class T> bool readRange(T* control, const char* name, long id, long wantedFlag, Range& range) {
    if (!control) { std::cerr << name << ": required control interface unavailable.\n"; return false; }
    HRESULT hr = control->GetRange(id, &range.low, &range.high, &range.step, &range.initial, &range.capabilities);
    if (FAILED(hr)) { status(name, hr); return false; }
    if (range.low > range.high || range.step <= 0 || (range.capabilities & wantedFlag) == 0) {
        std::cerr << name << ": invalid range/step or requested mode unsupported.\n";
        return false;
    }
    return true;
}
template<class T> bool apply(T* control, const char* name, const Change& change, bool dryRun) {
    if (!change.enabled) return true;
    if (dryRun) { std::cout << name << " DRY_RUN selected_value=" << change.value << " flags=" << change.flags << '\n'; return true; }
    HRESULT hr = control->Set(change.id, change.value, change.flags);
    status(name, hr);
    if (FAILED(hr)) return false;
    long value = 0, flags = 0;
    hr = control->Get(change.id, &value, &flags);
    status("Post-Set Get", hr);
    if (FAILED(hr)) return false;
    bool matches = (flags & (CameraControl_Flags_Auto | CameraControl_Flags_Manual)) == change.flags
        && (!change.verifyValue || value == change.value);
    std::cout << name << " readback_value=" << value << " readback_flags=" << flags
              << " verified=" << (matches ? "yes" : "NO") << '\n';
    if (!matches) std::cerr << name << ": driver readback does not match request.\n";
    return matches;
}
void extendedExposure(IUnknown* source) {
    // Layouts and constants from the Windows SDK ksmedia.h; the installed
    // MinGW SDK predates these extended-camera declarations.
    const GUID ksControlId = {0x28F54685, 0x06FD, 0x11D2, {0xB2,0x7A,0x00,0xA0,0xC9,0x22,0x31,0x96}};
    const GUID extendedSet = {0x1CB79112, 0xC0D2, 0x4213, {0x9C,0xA6,0xCD,0x4F,0xDB,0x92,0x79,0x72}};
    ComPtr<IKsControl> control;
    HRESULT hr = source->QueryInterface(ksControlId, reinterpret_cast<void**>(control.GetAddressOf()));
    status("Query IKsControl (extended exposure GET only)", hr);
    if (!control) return;
    struct ExtendedExposure {
        ULONG version, pinId, size, result;
        ULONGLONG flags, capability;
        ULONG mode;
        LONG minimum, maximum, step;
        ULONGLONG value, reserved;
    } data{};
    static_assert(sizeof(data) == 64, "Windows extended camera payload layout");
    data.version = 1; data.pinId = 0xFFFFFFFF; data.size = sizeof(data);
    KSPROPERTY request{};
    request.Set = extendedSet;
    request.Id = 12; // KSPROPERTY_CAMERACONTROL_EXTENDED_EXPOSUREMODE
    request.Flags = KSPROPERTY_TYPE_GET;
    ULONG returned = 0;
    hr = control->KsProperty(&request, sizeof(request), &data, sizeof(data), &returned);
    status("Extended exposure KsProperty GET", hr);
    if (SUCCEEDED(hr) && returned >= sizeof(data) && data.size >= sizeof(data)) {
        std::cout << "Extended exposure value_100ns=" << data.value << " min_100ns=" << data.minimum
                  << " max_100ns=" << data.maximum << " step_100ns=" << data.step
                  << " flags=" << data.flags << " capabilities=" << data.capability << '\n';
    } else if (SUCCEEDED(hr)) {
        std::cout << "Extended exposure returned incomplete/unexpected payload: " << returned << " bytes.\n";
    }
}
ProbeResult probe(IUnknown* source, const Options& options) {
    if (options.extended) extendedExposure(source);
    ComPtr<IAMCameraControl> camera;
    HRESULT hr = source->QueryInterface(IID_PPV_ARGS(&camera));
    status("Query IAMCameraControl", hr);
    if (camera) {
        property(camera.Get(), "Exposure (log2 seconds)", CameraControl_Exposure, true);
        // WinSDK KSPROPERTY_CAMERACONTROL_AUTO_EXPOSURE_PRIORITY = 19.
        // 0 = fixed frame rate; 1 = device may vary frame rate in auto exposure.
        property(camera.Get(), "AutoExposurePriority", 19);
    }
    ComPtr<IAMVideoProcAmp> video;
    hr = source->QueryInterface(IID_PPV_ARGS(&video));
    status("Query IAMVideoProcAmp", hr);
    if (video) {
        property(video.Get(), "Gain", VideoProcAmp_Gain);
        property(video.Get(), "Brightness", VideoProcAmp_Brightness);
        property(video.Get(), "BacklightCompensation", VideoProcAmp_BacklightCompensation);
    }
    if (!camera && !video) return ProbeResult::Unavailable;
    // Preflight every requested control before the first Set to prevent a bad gain
    // argument, for example, changing exposure before its validation fails.
    Change exposure, gain;
    if (options.exposure || options.autoExposure) {
        Range range;
        long mode = options.autoExposure ? CameraControl_Flags_Auto : CameraControl_Flags_Manual;
        if (!readRange(camera.Get(), "Exposure preflight", CameraControl_Exposure, mode, range)) return ProbeResult::Failed;
        exposure.enabled = true; exposure.id = CameraControl_Exposure; exposure.flags = mode;
        if (options.autoExposure) {
            long oldFlags = 0;
            hr = camera->Get(CameraControl_Exposure, &exposure.value, &oldFlags);
            if (FAILED(hr)) { status("Exposure preflight Get", hr); return ProbeResult::Failed; }
            exposure.verifyValue = false; // Auto mode may immediately change its value.
            std::cout << "Exposure request=AUTO previous_value=" << exposure.value << '\n';
        } else {
            double requestedLog = std::log2(options.exposureMs / 1000.0);
            if (!std::isfinite(requestedLog) || requestedLog < range.low || requestedLog > range.high) {
                std::cerr << "Requested exposure outside supported range [" << 1000.0 * std::exp2(double(range.low))
                          << ", " << 1000.0 * std::exp2(double(range.high)) << "] ms.\n";
                return ProbeResult::Failed;
            }
            const double maxSteps = std::floor((double(range.high) - range.low) / range.step);
            const double selectedSteps = std::clamp(std::round((requestedLog - range.low) / range.step), 0.0, maxSteps);
            exposure.value = static_cast<long>(range.low + selectedSteps * range.step);
            std::cout << "Exposure requested_ms=" << options.exposureMs << " selected_log2_s=" << exposure.value
                      << " selected_ms=" << 1000.0 * std::exp2(double(exposure.value))
                      << " mode=MANUAL (nearest supported log2 step)\n";
        }
    }
    if (options.gain) {
        Range range;
        if (!readRange(video.Get(), "Gain preflight", VideoProcAmp_Gain, VideoProcAmp_Flags_Manual, range)) return ProbeResult::Failed;
        if (options.gainValue < range.low || options.gainValue > range.high
            || (static_cast<long long>(options.gainValue) - range.low) % range.step != 0) {
            std::cerr << "Gain must be in [" << range.low << ", " << range.high << "] with step " << range.step << ".\n";
            return ProbeResult::Failed;
        }
        gain.enabled = true; gain.id = VideoProcAmp_Gain; gain.value = options.gainValue; gain.flags = VideoProcAmp_Flags_Manual;
        std::cout << "Gain requested=" << gain.value << " mode=MANUAL\n";
    }
    if (!apply(camera.Get(), "Exposure Set", exposure, options.dryRun)
        || !apply(video.Get(), "Gain Set", gain, options.dryRun)) {
        std::cerr << "Control operation failed; any preceding verified change remains applied.\n";
        return ProbeResult::Failed;
    }
    return ProbeResult::Success;
}
ProbeResult directShowFallback(const Options& options) {
    ComPtr<ICreateDevEnum> devices;
    HRESULT hr = CoCreateInstance(CLSID_SystemDeviceEnum, nullptr, CLSCTX_INPROC_SERVER, IID_PPV_ARGS(&devices));
    status("DirectShow device enumerator", hr);
    if (!devices) return ProbeResult::Unavailable;
    ComPtr<IEnumMoniker> enumeration;
    hr = devices->CreateClassEnumerator(CLSID_VideoInputDeviceCategory, &enumeration, 0);
    if (hr != S_OK) { status("DirectShow enumeration", hr); return ProbeResult::Unavailable; }
    std::vector<ComPtr<IMoniker>> targets;
    ComPtr<IMoniker> moniker;
    while (enumeration->Next(1, &moniker, nullptr) == S_OK) {
        ComPtr<IPropertyBag> bag;
        moniker->BindToStorage(nullptr, nullptr, IID_PPV_ARGS(&bag));
        VARIANT name, path;
        VariantInit(&name); VariantInit(&path);
        if (bag) { bag->Read(L"FriendlyName", &name, nullptr); bag->Read(L"DevicePath", &path, nullptr); }
        std::string friendly = name.vt == VT_BSTR ? utf8(name.bstrVal) : "";
        std::string identity = path.vt == VT_BSTR ? utf8(path.bstrVal) : "";
        VariantClear(&name); VariantClear(&path);
        if (targetDevice(identity)) {
            std::cout << "DirectShow target: " << friendly << '\n';
            targets.push_back(moniker);
        }
        moniker.Reset();
    }
    if (targets.size() != 1) {
        std::cerr << "Expected one exact VID_EBA4 PID_1303 device, found " << targets.size() << ".\n";
        return ProbeResult::Failed;
    }
    ComPtr<IBaseFilter> filter;
    hr = targets.front()->BindToObject(nullptr, nullptr, IID_PPV_ARGS(&filter));
    status("DirectShow BindToObject (no graph / no stream)", hr);
    return filter ? probe(filter.Get(), options) : ProbeResult::Unavailable;
}
int main(int argc, char** argv) {
    std::cout << std::fixed << std::setprecision(6);
    Options options;
    try {
        for (int i = 1; i < argc; ++i) {
            std::string argument = argv[i];
            if (argument == "--help" || argument == "-h") { usage(); return 0; }
            if (argument == "--dry-run") { options.dryRun = true; continue; }
            if (argument == "--extended") { options.extended = true; continue; }
            if (argument == "--auto-exposure") {
                if (options.autoExposure || options.exposure) throw std::runtime_error("Exposure options must occur once and are mutually exclusive.");
                options.autoExposure = true; continue;
            }
            if (argument == "--exposure-ms" && i + 1 < argc) {
                if (options.exposure || options.autoExposure) throw std::runtime_error("Exposure options must occur once and are mutually exclusive.");
                options.exposureMs = number(argv[++i]);
                if (options.exposureMs <= 0) throw std::runtime_error("Exposure must be positive.");
                options.exposure = true; continue;
            }
            if (argument == "--gain" && i + 1 < argc) {
                if (options.gain) throw std::runtime_error("Gain option must occur once.");
                double value = number(argv[++i]);
                if (std::trunc(value) != value || value < std::numeric_limits<long>::min() || value > std::numeric_limits<long>::max())
                    throw std::runtime_error("Gain must be an integer in the signed 32-bit range.");
                options.gain = true; options.gainValue = static_cast<long>(value); continue;
            }
            throw std::runtime_error("Unknown or incomplete option: " + argument);
        }
    } catch (const std::exception& error) { std::cerr << error.what() << '\n'; usage(); return 2; }
    std::cout << (options.writes() && !options.dryRun
        ? "EXPLICIT CONTROL UPDATE: requested settings only; no streaming.\n"
        : "READ ONLY: Get/GetRange only; no streaming and no control changes.\n");
    HRESULT hr = CoInitializeEx(nullptr, COINIT_MULTITHREADED);
    if (FAILED(hr)) { status("CoInitializeEx", hr); return 1; }
    hr = MFStartup(MF_VERSION, MFSTARTUP_FULL);
    if (FAILED(hr)) { status("MFStartup", hr); CoUninitialize(); return 1; }
    ProbeResult result = ProbeResult::Unavailable;
    {
        ComPtr<IMFAttributes> attributes;
        hr = MFCreateAttributes(&attributes, 1);
        if (FAILED(hr)) { status("MFCreateAttributes", hr); MFShutdown(); CoUninitialize(); return 1; }
        attributes->SetGUID(MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE, MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_GUID);
        IMFActivate** devices = nullptr;
        UINT32 count = 0;
        hr = MFEnumDeviceSources(attributes.Get(), &devices, &count);
        status("MFEnumDeviceSources", hr);
        std::vector<UINT32> targets;
        for (UINT32 i = 0; i < count; ++i) {
            if (targetDevice(attr(devices[i], MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_SYMBOLIC_LINK))) targets.push_back(i);
        }
        if (targets.size() > 1) { std::cerr << "Multiple VID_EBA4 PID_1303 devices; refusing ambiguous target.\n"; result = ProbeResult::Failed; }
        for (UINT32 i : targets) {
            if (result == ProbeResult::Failed) break;
            std::string friendly = attr(devices[i], MF_DEVSOURCE_ATTRIBUTE_FRIENDLY_NAME);
            std::string identity = attr(devices[i], MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_SYMBOLIC_LINK);
            if (targetDevice(identity)) {
                std::cout << "MF target: " << friendly << '\n';
                ComPtr<IMFMediaSource> source;
                hr = devices[i]->ActivateObject(IID_PPV_ARGS(&source));
                status("MF ActivateObject (no SourceReader / no stream)", hr);
                if (source) { result = probe(source.Get(), options); source->Shutdown(); }
                devices[i]->ShutdownObject();
            }
        }
        for (UINT32 i = 0; i < count; ++i) devices[i]->Release();
        CoTaskMemFree(devices);
        if (result == ProbeResult::Unavailable) result = directShowFallback(options);
    }
    std::cout << "Auto exposure readback is a driver control value, not per-frame sensor exposure metadata.\n";
    MFShutdown();
    CoUninitialize();
    return result == ProbeResult::Success ? 0 : 1;
}
