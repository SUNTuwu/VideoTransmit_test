"""Independent CPU reference for the renderer_smoke GPU screenshots.

Uses only the Python standard library. No shader code or project projection
helper is imported. Camera sample values, bilinear weights and the fisheye
projection are computed directly from the synthetic test's specification.
"""

import argparse
import json
import math
from pathlib import Path


def read_ppm(path):
    with path.open("rb") as stream:
        if stream.readline().strip() != b"P6":
            raise ValueError(f"Expected binary RGB PPM: {path}")
        width, height = map(int, stream.readline().split())
        if stream.readline().strip() != b"255":
            raise ValueError(f"Expected 8-bit PPM: {path}")
        pixels = stream.read()
    if (width, height) != (640, 480) or len(pixels) != width * height * 3:
        raise ValueError(f"Expected complete 640x480 RGB image: {path}")
    return pixels


def source_pixel(x, y, width=1280, height=960):
    return (x * 255 // (width - 1), y * 255 // (height - 1),
            220 if (x // 32 + y // 32) & 1 else 35)


def expected_pixel(x, y, angle=0.0, k=(0.0, 0.0, 0.0, 0.0), cropped=False,
                   radius=0, brightness_gain=1.0):
    rx = 2 * ((x + 0.5) / 640) - 1
    ry = (2 * ((y + 0.5) / 480) - 1) * 0.75
    sx = math.cos(angle) * rx + math.sin(angle)
    sz = -math.sin(angle) * rx + math.cos(angle)
    radial = math.hypot(sx, ry)
    theta = math.atan2(radial, sz)
    t2 = theta * theta
    distorted = theta * (1 + t2 * (k[0] + t2 * (k[1] + t2 * (k[2] + t2 * k[3]))))
    u = sx * distorted / max(radial, 1e-8) * 260 + 639.5
    v = ry * distorted / max(radial, 1e-8) * 260 + 479.5
    if (theta > 1.8325957 or
            (radius and math.hypot(u - 639.5, v - 479.5) > radius) or
            (cropped and (u < 290 or u > 989 or v < 180 or v > 779)) or
            (not cropped and (u < 0 or u > 1279 or v < 0 or v > 959))):
        return (0, 0, 0)
    ix, iy = math.floor(u), math.floor(v)
    dx, dy = u - ix, v - iy
    # Integer pixel indices refer to texel centres. Fractional coordinates are
    # bilinearly interpolated, multiplied by the display gain and clamped
    # before the single output conversion to 8-bit UNORM.
    return tuple(round(min(255.0, max(0.0, brightness_gain * sum(
        source_pixel(min(ix + i, 1279), min(iy + j, 959))[channel]
        * (1 - dx if i == 0 else dx) * (1 - dy if j == 0 else dy)
        for i in range(2) for j in range(2))))) for channel in range(3))


def expected_raw_pixel(x, y, source_width, source_height, brightness_gain=1.0):
    # Fit the entire sensor rectangle inside the output, retaining its aspect
    # ratio. Texel centres map to centres; the first/last texels extend to the
    # image boundary when upscaling, without sampling outside the source.
    scale = min(640 / source_width, 480 / source_height)
    left = (640 - source_width * scale) / 2
    top = (480 - source_height * scale) / 2
    screen_x, screen_y = x + 0.5, y + 0.5
    if not (left <= screen_x < 640 - left and top <= screen_y < 480 - top):
        return (0, 0, 0)
    u = min(source_width - 1, max(0, (screen_x - left) / scale - 0.5))
    v = min(source_height - 1, max(0, (screen_y - top) / scale - 0.5))
    ix, iy = math.floor(u), math.floor(v)
    dx, dy = u - ix, v - iy
    return tuple(round(min(255.0, brightness_gain * sum(
        source_pixel(min(ix + i, source_width - 1), min(iy + j, source_height - 1),
                     source_width, source_height)[channel]
        * (1 - dx if i == 0 else dx) * (1 - dy if j == 0 else dy)
        for i in range(2) for j in range(2)))) for channel in range(3))


def compare(directory, tolerance):
    configurations = (
        ("full", 0.0, (0, 0, 0, 0), False, 0, 1.0),
        ("bgra_full", 0.0, (0, 0, 0, 0), False, 0, 1.0),
        ("rgba_after_bgra", 0.0, (0, 0, 0, 0), False, 0, 1.0),
        ("crop", 0.0, (0, 0, 0, 0), True, 0, 1.0),
        ("strided_roi", 0.0, (0, 0, 0, 0), True, 0, 1.0),
        ("bgra_strided_roi", 0.0, (0, 0, 0, 0), True, 0, 1.0),
        ("rotate", 0.4, (0, 0, 0, 0), True, 0, 1.0),
        ("async_latest", 0.4, (0, 0, 0, 0), True, 0, 1.0),
        ("polynomial", 0.4, (0.02, -0.003, 0.0002, -0.00001), False, 455, 1.0),
        ("gain_half", 0.4, (0.02, -0.003, 0.0002, -0.00001), False, 455, 0.5),
        ("gain_double", 0.4, (0.02, -0.003, 0.0002, -0.00001), False, 455, 2.0),
    )
    report = {"comparison": "independent CPU projection and bilinear RGB reference",
              "tolerance_rgb_levels": tolerance, "cases": {}, "passed": True}
    images = {}
    for name, angle, k, cropped, radius, gain in configurations:
        pixels = images[name] = read_ppm(directory / f"{name}.ppm")
        errors = []
        worst = None
        maximum = -1
        saturated_channels = 0
        for y in range(7, 480, 17):
            for x in range(5, 640, 19):
                offset = (y * 640 + x) * 3
                actual = pixels[offset:offset + 3]
                expected = expected_pixel(x, y, angle, k, cropped, radius, gain)
                saturated_channels += sum(channel == 255 for channel in expected)
                sample_errors = [abs(a - e) for a, e in zip(actual, expected)]
                errors.extend(sample_errors)
                if max(sample_errors) > maximum:
                    maximum = max(sample_errors)
                    worst = {"x": x, "y": y, "actual": list(actual), "expected": list(expected)}
        result = {"sampled_pixels": len(errors) // 3,
                  "max_rgb_error": max(errors),
                  "mean_rgb_error": sum(errors) / len(errors),
                  "passed": max(errors) <= tolerance, "worst_sample": worst}
        result["brightness_gain"] = gain
        result["expected_saturated_channels"] = saturated_channels
        if gain > 1:
            # This fixture must exercise clipping, not just unsaturated scaling.
            result["passed"] &= saturated_channels > 0
        report["cases"][name] = result
        report["passed"] &= result["passed"]
        print(f"{'PASS' if result['passed'] else 'FAIL'} {name}: "
              f"pixels={result['sampled_pixels']} max_error={result['max_rgb_error']} "
              f"mean_error={result['mean_rgb_error']:.6f}")
    report["full_vs_crop_byte_identical"] = images["full"] == images["crop"]
    report["full_vs_crop_max_rgb_difference"] = max(
        abs(a - b) for a, b in zip(images["full"], images["crop"]))
    report["strided_roi_matches_packed_roi"] = images["strided_roi"] == images["crop"]
    report["newest_async_upload_matches_reference"] = images["async_latest"] == images["rotate"]
    report["passed"] &= report["strided_roi_matches_packed_roi"]
    report["passed"] &= report["newest_async_upload_matches_reference"]
    report["bgra_matches_rgba"] = (
        images["bgra_full"] == images["full"] == images["rgba_after_bgra"]
        and images["bgra_strided_roi"] == images["crop"])
    report["passed"] &= report["bgra_matches_rgba"]
    for name, width, height, gain in (
            ("raw_landscape", 1280, 640, 1.0),
            ("raw_bgra_landscape", 1280, 640, 1.0),
            ("raw_gain_double", 1280, 640, 2.0),
            ("raw_portrait", 160, 320, 1.0)):
        pixels = read_ppm(directory / f"{name}.ppm")
        # Explicitly include each side of letterbox boundaries and source edges;
        # a regular interior grid alone would miss an uninitialized edge texel.
        xs = sorted(set(range(5, 640, 19)) | {0, 1, 199, 200, 201, 438, 439, 440, 638, 639})
        ys = sorted(set(range(7, 480, 17)) | {0, 1, 79, 80, 81, 398, 399, 400, 478, 479})
        errors = []
        maximum = -1
        worst = None
        for y in ys:
            for x in xs:
                offset = (y * 640 + x) * 3
                actual = pixels[offset:offset + 3]
                expected = expected_raw_pixel(x, y, width, height, gain)
                sample_errors = [abs(a - e) for a, e in zip(actual, expected)]
                errors.extend(sample_errors)
                if max(sample_errors) > maximum:
                    maximum = max(sample_errors)
                    worst = {"x": x, "y": y, "actual": list(actual), "expected": list(expected)}
        result = {"sampled_pixels": len(errors) // 3,
                  "source_width": width, "source_height": height, "brightness_gain": gain,
                  "max_rgb_error": max(errors), "mean_rgb_error": sum(errors) / len(errors),
                  "passed": max(errors) <= tolerance, "worst_sample": worst}
        report["cases"][name] = result
        report["passed"] &= result["passed"]
        print(f"{'PASS' if result['passed'] else 'FAIL'} {name}: "
              f"pixels={result['sampled_pixels']} max_error={result['max_rgb_error']} "
              f"mean_error={result['mean_rgb_error']:.6f}")
    surviving_primary = read_ppm(directory / "primary_after_raw_close.ppm")
    report["primary_unchanged_after_raw_close"] = surviving_primary == images["gain_double"]
    report["passed"] &= report["primary_unchanged_after_raw_close"]
    gpu_report_path = directory / "gpu_report.json"
    if gpu_report_path.exists():
        report["gpu"] = json.loads(gpu_report_path.read_text(encoding="utf-8"))
        report["passed"] &= report["gpu"]["validation_errors"] == 0
        report["passed"] &= report["gpu"]["brightness_change_uploads"] == 0
        report["passed"] &= report["gpu"]["raw_brightness_change_uploads"] == 0
        report["passed"] &= report["gpu"]["primary_rendered_after_raw_close"]
        report["passed"] &= report["gpu"]["direct_roi_upload_bytes"] == 700 * 600 * 4
        report["passed"] &= not report["gpu"]["direct_roi_waited_for_draw"]
        report["passed"] &= report["gpu"]["invalid_roi_rejections"] == 4
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, default=Path("artifacts/renderer_test"))
    parser.add_argument("--report", type=Path, help="Default: INPUT/reference_report.json")
    parser.add_argument("--tolerance", type=int, default=2,
                        help="Allowed 8-bit error; allows texture interpolation rounding across GPUs")
    args = parser.parse_args()
    if args.tolerance < 0:
        parser.error("tolerance must be non-negative")
    report = compare(args.input, args.tolerance)
    report_path = args.report or args.input / "reference_report.json"
    report_path.parent.mkdir(parents=True, exist_ok=True)
    report_path.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(f"Report: {report_path}")
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
