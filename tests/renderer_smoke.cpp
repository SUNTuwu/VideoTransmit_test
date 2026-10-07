#include "renderer.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

using namespace imu_demo;
namespace fs = std::filesystem;

static std::string json_string(const std::string& value) {
    std::string result = "\"";
    for (const auto c : value) {
        if (c == '\\' || c == '"') result += '\\';
        if (c == '\n') result += "\\n";
        else if (c == '\r') result += "\\r";
        else result += c;
    }
    return result + '"';
}

int main(int argc, char** argv) {
    try {
        std::string shaders = "build/shaders";
        fs::path output = "artifacts/renderer_test";
        bool validation = true, require_validation = false;
        for (int i = 1; i < argc; ++i) {
            const std::string arg = argv[i];
            const auto value = [&]() {
                if (i + 1 >= argc) throw std::invalid_argument("Missing value for " + arg);
                return std::string(argv[++i]);
            };
            if (arg == "--shaders") shaders = value();
            else if (arg == "--output") output = value();
            else if (arg == "--validation") validation = true;
            else if (arg == "--no-validation") validation = false;
            else if (arg == "--require-validation") validation = require_validation = true;
            else if (arg == "--help") {
                std::cout << "renderer_smoke --shaders build/shaders --output artifacts/renderer_test\n"
                             "  [--no-validation | --require-validation]\n"
                             "Then: python tools/test_render_reference.py --input artifacts/renderer_test\n";
                return 0;
            } else throw std::invalid_argument("Unknown option: " + arg);
        }
        if (require_validation && !validation)
            throw std::invalid_argument("--require-validation conflicts with --no-validation");
        fs::create_directories(output);
        VulkanRenderer renderer;
        renderer.init(640, 480, "GPU validation / synthetic fisheye", shaders, validation);
        if (require_validation && !renderer.stats().validation_enabled)
            throw std::runtime_error("Validation layer is unavailable; requested test cannot run");

        RgbaFrame full;
        full.width = full.full_width = 1280;
        full.height = full.full_height = 960;
        full.pixels.resize(1280 * 960 * 4);
        for (int y = 0; y < full.height; ++y) {
            for (int x = 0; x < full.width; ++x) {
                const auto pixel = (y * full.width + x) * 4;
                full.pixels[pixel] = x * 255 / 1279;
                full.pixels[pixel + 1] = y * 255 / 959;
                full.pixels[pixel + 2] = ((x / 32 + y / 32) & 1) ? 220 : 35;
                full.pixels[pixel + 3] = 255;
            }
        }
        RenderParams params;
        params.fx = params.fy = 260;
        params.cx = 639.5f;
        params.cy = 479.5f;
        const auto draw = [&]() {
            // OUT_OF_DATE can legitimately defer one draw after window creation.
            for (int attempt = 0; attempt < 120; ++attempt) {
                renderer.poll_events();
                if (renderer.should_close()) throw std::runtime_error("Test window closed");
                if (renderer.prepare_frame() && renderer.render(params)) return;
            }
            throw std::runtime_error("Swapchain did not become drawable");
        };
        const auto capture = [&](const std::string& name) {
            renderer.request_screenshot((output / (name + ".ppm")).string());
            draw();
            if (renderer.stats().width != 640 || renderer.stats().height != 480)
                throw std::runtime_error("Reference test requires a 640x480 framebuffer");
        };

        renderer.upload(full);
        capture("full");
        // Windows RGB32 stores B,G,R,X. Exercise the sampled-view swizzle with
        // deliberately zero alpha and verify a same-size return to RGBA too.
        auto bgra_full = full;
        bgra_full.pixel_format = PixelFormat::Bgra8;
        for (std::size_t i = 0; i < bgra_full.pixels.size(); i += 4) {
            std::swap(bgra_full.pixels[i], bgra_full.pixels[i + 2]);
            bgra_full.pixels[i + 3] = 0;
        }
        renderer.upload(bgra_full);
        capture("bgra_full");
        renderer.upload(full);
        capture("rgba_after_bgra");
        for (int i = 0; i < 60; ++i) draw();

        RgbaFrame crop;
        crop.width = 700; crop.height = 600;
        crop.full_width = 1280; crop.full_height = 960;
        crop.roi_x = 290; crop.roi_y = 180;
        crop.sequence = 2;
        crop.pixels.resize(700 * 600 * 4);
        for (int y = 0; y < 600; ++y)
            std::memcpy(crop.pixels.data() + y * 700 * 4,
                        full.pixels.data() + ((y + 180) * 1280 + 290) * 4, 700 * 4);
        renderer.upload(crop);
        capture("crop");

        // Exercise the production direct-ROI path with padded full-image rows.
        // There must be no hidden draw-fence wait or full-image staging copy.
        const std::size_t padded_stride = 1280 * 4 + 36;
        std::vector<std::uint8_t> padded(padded_stride * 960, 0xa5);
        for (int y = 0; y < 960; ++y)
            std::memcpy(padded.data() + std::size_t(y) * padded_stride,
                        full.pixels.data() + std::size_t(y) * 1280 * 4, 1280 * 4);
        draw(); // Leave a draw submission in flight before the next upload.
        const auto before_roi = renderer.stats();
        renderer.upload_roi(1280, 960, 290, 180, 700, 600,
                            padded.data(), padded_stride, 3);
        const auto after_roi = renderer.stats();
        if (after_roi.cpu_frame_wait_ms != before_roi.cpu_frame_wait_ms ||
            after_roi.uploaded_frames != before_roi.uploaded_frames + 1 ||
            after_roi.uploaded_bytes != before_roi.uploaded_bytes + 700 * 600 * 4)
            throw std::runtime_error("Direct ROI waited for drawing or uploaded incorrect bytes");
        capture("strided_roi");

        auto bgra_padded = padded;
        for (int y = 0; y < 960; ++y)
            for (int x = 0; x < 1280; ++x) {
                auto* pixel = bgra_padded.data() + std::size_t(y) * padded_stride + x * 4;
                std::swap(pixel[0], pixel[2]);
                pixel[3] = 0;
            }
        renderer.upload_roi(1280, 960, 290, 180, 700, 600,
                            bgra_padded.data(), padded_stride, 30, PixelFormat::Bgra8);
        // Upload must own staging bytes even while the transfer is in flight.
        std::fill(bgra_padded.begin(), bgra_padded.end(), 0);
        capture("bgra_strided_roi");
        renderer.upload_roi(1280, 960, 290, 180, 700, 600,
                            padded.data(), padded_stride, 31, PixelFormat::Rgba8);

        // Invalid stride/coordinates must fail before reading caller memory.
        int invalid_roi_rejections = 0;
        const auto reject = [&](int x, std::size_t stride) {
            try {
                renderer.upload_roi(1280, 960, x, 180, 700, 600,
                                    padded.data(), stride, 99);
            } catch (const std::invalid_argument&) { ++invalid_roi_rejections; }
        };
        reject(-1, padded_stride);
        reject(600, padded_stride);
        reject(290, 1280 * 4 - 1);
        reject(290, std::numeric_limits<std::size_t>::max());
        if (invalid_roi_rejections != 4)
            throw std::runtime_error("Invalid ROI coordinates/strides accepted");

        const float angle = 0.4f;
        params.target_to_source = {std::cos(angle), 0, std::sin(angle),
                                  0, 1, 0, -std::sin(angle), 0, std::cos(angle)};
        capture("rotate");

        // Two queued source replacements before drawing: only the newest content
        // may appear. This also reuses the independent upload command and fence.
        auto dark = crop;
        std::fill(dark.pixels.begin(), dark.pixels.end(), 0);
        renderer.upload(dark);
        renderer.upload_roi(1280, 960, 290, 180, 700, 600,
                            full.pixels.data(), 1280 * 4, 4);
        capture("async_latest");

        renderer.upload(full);
        params.k = {0.02f, -0.003f, 0.0002f, -0.00001f};
        params.valid_radius_pixels = 455;
        capture("polynomial");

        // Gain is applied during every draw, including IMU-generated frames
        // that reuse the same camera texture without another upload.
        const auto uploads_before_gain = renderer.stats().uploaded_frames;
        params.brightness_gain = 0.5f;
        capture("gain_half");
        params.brightness_gain = 2.0f;
        capture("gain_double");
        const auto gain_uploads = renderer.stats().uploaded_frames - uploads_before_gain;
        if (gain_uploads != 0)
            throw std::runtime_error("Changing brightness gain uploaded the camera frame again");
        for (int i = 0; i < 60; ++i) draw();

        // Keep both windows alive: the raw view shares the camera bytes, but has
        // its own Vulkan resources and must not terminate GLFW on destruction.
        VulkanRenderer raw_renderer;
        if (raw_renderer.frame_ready())
            throw std::runtime_error("Uninitialized raw renderer reported a ready frame");
        raw_renderer.init(640, 480, "GPU validation / raw camera", shaders, validation);
        raw_renderer.set_position(700, 100);
        if (require_validation && !raw_renderer.stats().validation_enabled)
            throw std::runtime_error("Raw-view validation layer is unavailable");
        RenderParams raw_params;
        raw_params.raw_preview = true;
        raw_params.target_to_source = {0, 0, -1, 0, -1, 0, -1, 0, 0};
        raw_params.fx = raw_params.fy = 1;
        raw_params.cx = raw_params.cy = -1000;
        raw_params.k = {1, 2, 3, 4};
        raw_params.theta_max_radians = 0.01f;
        raw_params.valid_radius_pixels = 1;
        raw_params.show_overlay = true; // Raw image must stay unobstructed.
        const auto raw_capture = [&](const std::string& name, bool nonblocking = false) {
            raw_renderer.request_screenshot((output / (name + ".ppm")).string());
            for (int attempt = 0; attempt < 120; ++attempt) {
                raw_renderer.poll_events();
                if (raw_renderer.should_close()) throw std::runtime_error("Raw test window closed");
                if (raw_renderer.render(raw_params, nonblocking)) {
                    if (raw_renderer.stats().width != 640 || raw_renderer.stats().height != 480)
                        throw std::runtime_error("Raw reference requires a 640x480 framebuffer");
                    return;
                }
            }
            throw std::runtime_error("Raw swapchain did not become drawable");
        };
        const auto raw_source = [](int width, int height) {
            std::vector<std::uint8_t> pixels(std::size_t(width) * height * 4);
            for (int y = 0; y < height; ++y) {
                for (int x = 0; x < width; ++x) {
                    const auto pixel = (y * width + x) * 4;
                    pixels[pixel] = x * 255 / (width - 1);
                    pixels[pixel + 1] = y * 255 / (height - 1);
                    pixels[pixel + 2] = ((x / 32 + y / 32) & 1) ? 220 : 35;
                    pixels[pixel + 3] = 255;
                }
            }
            return pixels;
        };
        auto raw_pixels = raw_source(1280, 640);
        raw_renderer.upload_full_frame(1280, 640, raw_pixels.data(), 11);
        raw_capture("raw_landscape");
        auto raw_bgra = raw_pixels;
        for (std::size_t i = 0; i < raw_bgra.size(); i += 4) {
            std::swap(raw_bgra[i], raw_bgra[i + 2]);
            raw_bgra[i + 3] = 0;
        }
        raw_renderer.upload_full_frame(1280, 640, raw_bgra.data(), 13, PixelFormat::Bgra8);
        raw_capture("raw_bgra_landscape");
        raw_renderer.wait_for_frame();
        if (!raw_renderer.frame_ready())
            throw std::runtime_error("Raw frame was not ready after waiting for it");
        const auto raw_uploads_before_gain = raw_renderer.stats().uploaded_frames;
        raw_params.brightness_gain = 2;
        raw_capture("raw_gain_double", true);
        const auto raw_gain_uploads = raw_renderer.stats().uploaded_frames - raw_uploads_before_gain;
        if (raw_gain_uploads != 0)
            throw std::runtime_error("Raw brightness change caused an unnecessary upload");
        raw_pixels = raw_source(160, 320);
        raw_renderer.upload_full_frame(160, 320, raw_pixels.data(), 12);
        raw_params.brightness_gain = 1;
        raw_capture("raw_portrait");
        raw_renderer.wait_for_frame();
        const auto raw_stats = raw_renderer.stats();
        raw_renderer.shutdown();
        if (raw_renderer.frame_ready())
            throw std::runtime_error("Closed raw renderer reported a ready frame");
        const auto raw_validation_errors = raw_renderer.stats().validation_errors;
        capture("primary_after_raw_close");
        renderer.wait_for_frame();
        const auto stats = renderer.stats();
        if (!(stats.last_submit_host_seconds > 0 &&
              stats.last_present_return_host_seconds >= stats.last_submit_host_seconds))
            throw std::runtime_error("Renderer submission/present host timestamps are invalid");
        // Include any validation errors from resource destruction in the report.
        renderer.shutdown();
        const auto validation_errors = renderer.stats().validation_errors;
        std::ofstream report(output / "gpu_report.json");
        if (!report) throw std::runtime_error("Cannot create gpu_report.json");
        report << "{\n"
               << "  \"device\": " << json_string(stats.device_name) << ",\n"
               << "  \"present_mode\": " << json_string(stats.present_mode) << ",\n"
               << "  \"output_width\": " << stats.width << ",\n"
               << "  \"output_height\": " << stats.height << ",\n"
               << "  \"submitted_frames\": " << stats.submitted_frames << ",\n"
               << "  \"uploaded_frames\": " << stats.uploaded_frames << ",\n"
               << "  \"brightness_change_uploads\": " << gain_uploads << ",\n"
               << "  \"direct_roi_upload_bytes\": " << after_roi.uploaded_bytes - before_roi.uploaded_bytes << ",\n"
               << "  \"direct_roi_waited_for_draw\": false,\n"
               << "  \"invalid_roi_rejections\": " << invalid_roi_rejections << ",\n"
               << "  \"uploaded_bytes\": " << stats.uploaded_bytes << ",\n"
               << "  \"raw_brightness_change_uploads\": " << raw_gain_uploads << ",\n"
               << "  \"raw_submitted_frames\": " << raw_stats.submitted_frames << ",\n"
               << "  \"raw_uploaded_frames\": " << raw_stats.uploaded_frames << ",\n"
               << "  \"primary_rendered_after_raw_close\": true,\n"
               << "  \"validation_enabled\": " << (stats.validation_enabled ? "true" : "false") << ",\n"
               << "  \"validation_errors\": " << validation_errors + raw_validation_errors << ",\n"
               << "  \"timestamps_supported\": " << (stats.timestamps_supported ? "true" : "false") << ",\n"
               << "  \"last_gpu_ms\": " << stats.gpu_ms << ",\n"
               << "  \"last_draw_ms\": " << stats.draw_ms << ",\n"
               << "  \"last_upload_gpu_ms\": " << stats.upload_gpu_ms << ",\n"
               << "  \"cpu_frame_wait_ms\": " << stats.cpu_frame_wait_ms << ",\n"
               << "  \"cpu_upload_wait_ms\": " << stats.cpu_upload_wait_ms << ",\n"
               << "  \"cpu_upload_copy_ms\": " << stats.cpu_upload_copy_ms << ",\n"
               << "  \"cpu_acquire_ms\": " << stats.cpu_acquire_ms << ",\n"
               << "  \"cpu_present_ms\": " << stats.cpu_present_ms << ",\n"
               << "  \"scope\": \"Synthetic GPU rendering and readback; not motion-to-photon latency\"\n"
               << "}\n";
        if (!report) throw std::runtime_error("Cannot finish gpu_report.json");
        std::cout << "device=" << stats.device_name << " present=" << stats.present_mode
                  << " gpu_ms=" << stats.gpu_ms << " draw_ms=" << stats.draw_ms
                  << " frames=" << stats.submitted_frames << " uploads=" << stats.uploaded_frames
                  << " validation=" << stats.validation_enabled
                  << " errors=" << validation_errors + raw_validation_errors
                  << " output=" << output.string() << '\n';
        return (validation_errors || raw_validation_errors) ? 2 : 0;
    } catch (const std::exception& error) {
        std::cerr << "ERROR: " << error.what() << '\n';
        return 1;
    }
}
