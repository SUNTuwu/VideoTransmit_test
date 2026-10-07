#pragma once

#include "pixel_format.hpp"

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace demo {

// All host timestamps use the same std::chrono::steady_clock epoch.
double cameraSteadySeconds();

struct CameraFrame {
    int width = 0;
    int height = 0;
    // Tightly packed, logical top row first. Name retained for compatibility;
    // byte order is pixelFormat (Windows RGB32 uses Bgra8).
    std::vector<std::uint8_t> rgba;
    imu_demo::PixelFormat pixelFormat = imu_demo::PixelFormat::Rgba8;
    std::uint64_t sequence = 0;
    double hostReceiptSeconds = 0;
    // Immediately before this immutable frame is published to latest().
    double hostPublishSeconds = 0;
    // Native driver/media timestamp; its epoch is NOT the host steady epoch.
    // Neither this nor receipt time is a verified sensor exposure timestamp.
    double sourceTimestampSeconds = 0;
    bool sourceTimestampValid = false;
    // Windows RGB32 path: pool lookup plus CPU byte copy (first use allocates).
    // Excludes driver/MF decoding, buffer locking, and GPU upload; -1 if unmeasured.
    double rgbaCopyMs = -1;
};

struct CameraFormat {
    int width = 0;
    int height = 0;
    double fps = 0;
    std::string pixelFormat;
};

struct CameraDevice {
    int index = -1;
    std::string name;
    std::string identifier;
    std::vector<CameraFormat> formats;
};

struct CameraOptions {
    std::string preferredName = "Usb HDCamera";
    int width = 640;
    int height = 480;
    double fps = 60;
    int deviceIndex = -1;
};

struct CameraGainState {
    bool supported = false;
    bool manual = false;
    bool pending = false;
    int minimum = 0;
    int maximum = 0;
    int step = 1;
    int value = 0;
    std::string error;
};

// The capture producer always overwrites one shared latest-frame slot. Rendering
// never blocks on the camera and never consumes a queue of stale frames.
class CameraCapture {
public:
    CameraCapture();
    ~CameraCapture();
    CameraCapture(const CameraCapture&) = delete;
    CameraCapture& operator=(const CameraCapture&) = delete;
    bool start(const CameraOptions& options, std::string& error);
    void stop();
    std::shared_ptr<const CameraFrame> latest() const;
    std::string lastError() const;
    CameraFormat activeFormat() const;
    // Cached driver readback. No camera/COM calls occur on the calling thread.
    CameraGainState gainState() const;
    // Queue a manual hardware gain change; newer requests replace queued ones.
    // true means accepted. Check gainState().pending/error for completion.
    bool requestGain(int value, std::string& error);
    static std::vector<CameraDevice> listDevices(std::string& error);
private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace demo
