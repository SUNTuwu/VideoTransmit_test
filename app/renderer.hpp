#pragma once

#include "pixel_format.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace imu_demo {

// Tightly packed 4-byte pixels, top row first. Intrinsics use full-image pixels.
struct RgbaFrame {
    int width = 0, height = 0;
    int full_width = 0, full_height = 0;
    int roi_x = 0, roi_y = 0;
    std::vector<std::uint8_t> pixels;
    PixelFormat pixel_format = PixelFormat::Rgba8;
    std::uint64_t sequence = 0;
};

struct RenderParams {
    // Row-major: source_camera_ray = target_to_source * target_camera_ray.
    // Both camera frames: +X right, +Y down, +Z forward.
    std::array<float, 9> target_to_source{1, 0, 0, 0, 1, 0, 0, 0, 1};
    float fx = 350, fy = 350, cx = 640, cy = 360;
    std::array<float, 4> k{0, 0, 0, 0};
    float output_fov_degrees = 90; // Horizontal pinhole field of view.
    float theta_max_radians = 1.8325957f; // Nominal 210-degree lens / 2.
    float valid_radius_pixels = 0; // Optional circular sensor/lens mask; 0 disables.
    float brightness_gain = 1; // Display RGB multiplier; does not change exposure.
    // Aspect-fit the uploaded image without fisheye mapping, motion or overlay.
    bool raw_preview = false;
    bool show_overlay = false;
    int compensation_mode = 2; // HUD only: 1 = velocity flow, 2 = attitude.
    float camera_latency_ms = 0;
    float prediction_ms = 0;
    int hardware_gain = -1; // Negative: unavailable.
};

struct RendererStats {
    double gpu_ms = 0; // Draw command only; upload is submitted independently.
    double draw_ms = 0;
    double upload_gpu_ms = 0; // Most recently completed upload, not every draw.
    // Cumulative CPU timings; compare deltas over a measurement interval.
    double cpu_frame_wait_ms = 0, cpu_upload_wait_ms = 0;
    double cpu_upload_copy_ms = 0, cpu_acquire_ms = 0, cpu_present_ms = 0;
    // Host steady-clock epoch, matching camera/IMU. Present return is NOT the
    // time a pixel lights up; these delimit only CPU submission/present calls.
    double last_submit_host_seconds = 0, last_present_return_host_seconds = 0;
    std::uint64_t uploaded_bytes = 0;
    std::uint64_t submitted_frames = 0, uploaded_frames = 0;
    std::uint64_t last_source_sequence = 0;
    std::string device_name, present_mode;
    int width = 0, height = 0;
    bool timestamps_supported = false;
    bool screenshot_supported = false;
    bool validation_enabled = false;
    std::uint64_t validation_errors = 0;
};

// All calls must be made on the window/main thread. At most one draw and one
// upload in flight. Upload and draw use independent commands/fences on one queue.
class VulkanRenderer {
public:
    VulkanRenderer();
    ~VulkanRenderer();
    VulkanRenderer(const VulkanRenderer&) = delete;
    VulkanRenderer& operator=(const VulkanRenderer&) = delete;

    void init(int width, int height,
              const std::string& title = "IMU Fisheye Timewarp",
              const std::string& shader_directory = "",
              bool enable_validation = false,
              bool prefer_immediate = false);
    // Copies only this ROI to persistent staging and immediately queues transfer.
    // Repeated display frames do not upload. No draw-fence wait unless resized.
    void upload(const RgbaFrame& frame);
    // The caller owns width * height * 4 readable pixel bytes for this call.
    // Copies directly into staging, avoiding an intermediate full-frame vector.
    void upload_full_frame(int width, int height, const std::uint8_t* rgba,
                           std::uint64_t sequence, PixelFormat format = PixelFormat::Rgba8);
    // rgba points to the first pixel of the full image; row_stride_bytes may
    // include padding. Copies only ROI rows directly, without an intermediate
    // cropped vector. Caller owns (full_height-1)*stride+full_width*4 bytes.
    void upload_roi(int full_width, int full_height, int x, int y,
                    int width, int height, const std::uint8_t* rgba,
                    std::size_t row_stride_bytes, std::uint64_t sequence,
                    PixelFormat format = PixelFormat::Rgba8);
    // Optional late-pose boundary: waits/acquires BEFORE caller samples IMU.
    // A successful acquire is retained until render(); no extra frame is queued.
    bool prepare_frame(bool nonblocking = false);
    // Returns false while minimized or if swapchain recreation deferred the draw.
    // nonblocking also skips busy fences/unavailable swapchain images; resize,
    // diagnostics and driver present calls can still require synchronization.
    bool render(const RenderParams& params, bool nonblocking = false);
    // False while closed/minimized or when the previous GPU submission is busy.
    bool frame_ready() const;
    // Optional latency boundary: call before sampling the latest predicted pose.
    void wait_for_frame();
    void poll_events();
    bool should_close() const;
    bool key_pressed(int glfw_key) const;
    std::pair<int, int> framebuffer_size() const;
    void set_title(const std::string& title);
    void set_position(int x, int y);
    // Move both windows side by side when they fit the other window's monitor.
    // Otherwise put this window at that monitor's right edge; never resize.
    void place_beside(const VulkanRenderer& other);
    // Diagnostic only: next frame waits for readback, then writes binary RGB PPM.
    void request_screenshot(const std::string& ppm_path);
    const RendererStats& stats() const;
    void shutdown();

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace imu_demo
