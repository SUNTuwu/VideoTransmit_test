#include "../app/capture.hpp"
#include <chrono>
#include <fstream>
#include <iostream>
#include <thread>
#include <vector>

int main(int argc, char** argv) {
    demo::CameraOptions options;
    std::string output = "camera_sample.ppm";
    double duration = 5.0;
    bool listOnly = false;
    for (int i = 1; i < argc; ++i) {
        std::string argument = argv[i];
        if (argument == "--list") listOnly = true;
        else if (argument == "--output" && i + 1 < argc) output = argv[++i];
        else if (argument == "--name" && i + 1 < argc) options.preferredName = argv[++i];
        else if (argument == "--device" && i + 1 < argc) options.deviceIndex = std::stoi(argv[++i]);
        else if (argument == "--width" && i + 1 < argc) options.width = std::stoi(argv[++i]);
        else if (argument == "--height" && i + 1 < argc) options.height = std::stoi(argv[++i]);
        else if (argument == "--fps" && i + 1 < argc) options.fps = std::stod(argv[++i]);
        else if (argument == "--seconds" && i + 1 < argc) duration = std::stod(argv[++i]);
        else { std::cerr << "Unknown/incomplete option: " << argument << '\n'; return 2; }
    }
    std::string error;
    const auto devices = demo::CameraCapture::listDevices(error);
    for (const auto& device : devices) {
        std::cout << "DEVICE " << device.index << " " << device.name << "\n  " << device.identifier << '\n';
        for (const auto& mode : device.formats)
            std::cout << "  " << mode.width << "x" << mode.height << " @ " << mode.fps << " fps " << mode.pixelFormat << '\n';
    }
    std::cout << std::flush;
    if (!error.empty()) std::cerr << error << '\n';
    if (listOnly) return devices.empty() ? 1 : 0;
    demo::CameraCapture camera;
    if (!camera.start(options, error)) { std::cerr << error << '\n'; return 1; }
    auto mode = camera.activeFormat();
    std::cout << "SELECTED " << mode.width << "x" << mode.height << " @ " << mode.fps << " fps " << mode.pixelFormat << '\n' << std::flush;
    uint64_t previous = 0;
    uint64_t frames = 0;
    double firstTime = 0, lastTime = 0, maxAge = 0, sumAge = 0;
    std::shared_ptr<const demo::CameraFrame> last;
    double deadline = demo::cameraSteadySeconds() + duration;
    while (demo::cameraSteadySeconds() < deadline) {
        auto next = camera.latest();
        if (next && next->sequence != previous) {
            last = next; previous = next->sequence; ++frames;
            if (!firstTime) firstTime = next->hostReceiptSeconds;
            lastTime = next->hostReceiptSeconds;
            double age = (demo::cameraSteadySeconds() - next->hostReceiptSeconds) * 1000;
            maxAge = std::max(maxAge, age); sumAge += age;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    camera.stop();
    if (!last) { std::cerr << "No frames: " << camera.lastError() << '\n'; return 1; }
    std::ofstream file(output, std::ios::binary);
    file << "P6\n" << last->width << ' ' << last->height << "\n255\n";
    for (size_t i = 0; i < last->rgba.size(); i += 4) {
        const auto* pixel = last->rgba.data() + i;
        if (last->pixelFormat == imu_demo::PixelFormat::Bgra8) {
            const char rgb[] = {char(pixel[2]), char(pixel[1]), char(pixel[0])};
            file.write(rgb, 3);
        } else file.write(reinterpret_cast<const char*>(pixel), 3);
    }
    if (!file) { std::cerr << "Failed to save " << output << '\n'; return 1; }
    std::cout << "CAPTURE frames=" << frames << " actual_fps=" << (frames > 1 ? double(frames - 1) / (lastTime - firstTime) : 0)
        << " callback_to_poll_mean_ms=" << sumAge / frames << " callback_to_poll_max_ms=" << maxAge
        << " last_source_timestamp_s=" << last->sourceTimestampSeconds << " sample=" << output << '\n';
    std::cout << "Receipt/poll timing excludes sensor exposure, USB transport and upstream decode latency.\n";
    if (!camera.lastError().empty()) std::cerr << camera.lastError() << '\n';
    return 0;
}
