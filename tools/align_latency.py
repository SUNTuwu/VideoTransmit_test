#!/usr/bin/env python3
"""Estimate camera receipt minus image time from recorded video + synced IMU.

No camera or serial device is opened. Dependencies: numpy, opencv-python;
matplotlib is optional for the diagnostic plot. A rejected fit never writes cfg.
"""
import argparse
import json
import math
from pathlib import Path
import struct
import sys

import cv2
import numpy as np


def read_frames(path):
    data = Path(path).read_bytes()
    if len(data) < 16 or data[:8] != b"FSEQ0001":
        raise ValueError("Not an FSEQ0001 frame recording")
    width, height = struct.unpack_from("<II", data, 8)
    if not (8 <= width <= 4096 and 8 <= height <= 4096):
        raise ValueError("Invalid recording dimensions")
    size = 16 + width * height
    if (len(data) - 16) % size:
        raise ValueError("Truncated frame recording: incomplete final record")
    timestamps, frames = [], []
    last_sequence = -1
    for offset in range(16, len(data), size):
        timestamp, sequence = struct.unpack_from("<dQ", data, offset)
        if not math.isfinite(timestamp) or (timestamps and timestamp <= timestamps[-1]) or sequence <= last_sequence:
            raise ValueError("Nonmonotonic frame timestamp/sequence")
        timestamps.append(timestamp)
        frames.append(np.frombuffer(data, np.uint8, width * height, offset + 16).reshape(height, width))
        last_sequence = sequence
    return np.asarray(timestamps), frames


def read_imu(path):
    rows = np.atleast_1d(np.genfromtxt(path, delimiter=",", names=True))
    needed = {"host_time", "gx", "gy", "gz", "synced"}
    if rows.dtype.names is None or not needed.issubset(rows.dtype.names):
        raise ValueError("IMU CSV requires host_time,gx,gy,gz,synced columns")
    rows = rows[rows["synced"] > 0]
    times = np.asarray(rows["host_time"], float)
    gyro = np.column_stack([rows[key] for key in ("gx", "gy", "gz")])
    keep = np.isfinite(times) & np.all(np.isfinite(gyro), axis=1)
    times, gyro = times[keep], gyro[keep]
    if len(times) < 200 or np.any(np.diff(times) <= 0):
        raise ValueError("Need at least 200 monotonically timestamped, clock-synchronized IMU samples")
    return times, gyro


def resolve_intrinsics(args, width, height):
    """Scale demo calibration pixels to the recorder raster; CLI values win."""
    config = {}
    path = getattr(args, "config", None)
    known = {"calibration_width", "calibration_height", "fx", "fy", "cx", "cy",
             "theta_max_deg", "valid_radius", "k1", "k2", "k3", "k4"}
    if path:
        for number, line in enumerate(Path(path).read_text(encoding="utf-8-sig").splitlines(), 1):
            line = line.split("#", 1)[0].strip()
            if not line or "=" not in line:
                continue
            key, value = (part.strip() for part in line.split("=", 1))
            if key in known:
                try:
                    config[key] = float(value)
                except ValueError as error:
                    raise ValueError(f"Invalid numeric {key} in {path}:{number}") from error
    calibration_width = config.get("calibration_width", width)
    calibration_height = config.get("calibration_height", height)
    if calibration_width <= 0 or calibration_height <= 0 or not all(math.isfinite(value) for value in config.values()):
        raise ValueError("Calibration dimensions must be positive and intrinsics finite")
    scale_x, scale_y = width / calibration_width, height / calibration_height
    default_fx = width / 2 / math.radians(args.fov / 2)
    from_config_fx = config.get("fx", 0) * scale_x
    from_config_fy = config.get("fy", 0) * scale_y
    fx = args.fx if args.fx is not None else (from_config_fx if from_config_fx > 0 else default_fx)
    fy = args.fy if args.fy is not None else (from_config_fy if from_config_fy > 0 else fx)
    # Zero in demo config means automatic center; explicit --cx 0 remains valid.
    cx = args.cx if args.cx is not None else (config["cx"] * scale_x if config.get("cx", 0) else (width - 1) / 2)
    cy = args.cy if args.cy is not None else (config["cy"] * scale_y if config.get("cy", 0) else (height - 1) / 2)
    if fx <= 0 or fy <= 0 or not all(math.isfinite(v) for v in (fx, fy, cx, cy)):
        raise ValueError("Resolved focal lengths must be positive and intrinsics finite")
    coefficients = tuple(config.get(f"k{i}", 0.) for i in range(1, 5))
    theta_max = math.radians(config.get("theta_max_deg", args.fov / 2))
    valid_radius = config.get("valid_radius", 0.) * scale_x
    validate_fisheye_model(coefficients, theta_max)
    if not math.isfinite(valid_radius) or valid_radius < 0:
        raise ValueError("valid_radius must be finite and nonnegative")
    args.fx, args.fy, args.cx, args.cy = fx, fy, cx, cy
    args.k, args.theta_max, args.valid_radius = coefficients, theta_max, valid_radius
    return {
        "config_path": str(Path(path).resolve()) if path else None,
        "calibration_width": calibration_width, "calibration_height": calibration_height,
        "recorded_width": width, "recorded_height": height,
        "fx": fx, "fy": fy, "cx": cx, "cy": cy,
        "model": "opencv_fisheye",
        "distortion_coefficients": list(coefficients),
        "theta_max_deg": math.degrees(theta_max), "valid_radius": valid_radius,
        "nonzero_distortion_ignored": False,
        "source_mode_note": "Recording header stores downsampled dimensions only. Use the same capture mode as the demo; source FPS/format are not encoded.",
    }


def distorted_radius(theta, coefficients):
    """Same angular polynomial as the demo fragment shader (skew is zero)."""
    theta = np.asarray(theta, float)
    return theta * np.polynomial.polynomial.polyval(theta * theta, (1., *coefficients))


def validate_fisheye_model(coefficients, theta_max):
    """Reject folded or ill-conditioned radial mappings over the whole lens."""
    coefficients = np.asarray(coefficients, float)
    if coefficients.shape != (4,) or not np.all(np.isfinite(coefficients)):
        raise ValueError("Fisheye k1..k4 must be four finite coefficients")
    if not math.isfinite(theta_max) or not 0 < theta_max <= math.pi:
        raise ValueError("Require 0 < theta_max_deg <= 180")
    # d(theta_d)/d(theta) is a quartic in u=theta^2. Checking its endpoints
    # AND every real stationary point avoids missing a narrow interior fold.
    with np.errstate(over="ignore", invalid="ignore"):
        derivative = np.r_[1., coefficients * [3., 5., 7., 9.]]
        stationary = derivative[1:] * np.arange(1., 5.)
    if not np.all(np.isfinite(derivative)) or not np.all(np.isfinite(stationary)):
        raise ValueError("Fisheye distortion polynomial overflows")
    candidates = [0., theta_max * theta_max]
    try:
        roots = np.polynomial.polynomial.polyroots(stationary)
    except np.linalg.LinAlgError as error:
        raise ValueError("Cannot validate fisheye distortion polynomial") from error
    for root in roots:
        if abs(root.imag) <= 1e-8 * max(1., abs(root.real)) and 0 < root.real < candidates[1]:
            candidates.append(float(root.real))
    with np.errstate(over="ignore", invalid="ignore"):
        slopes = np.polynomial.polynomial.polyval(candidates, derivative)
        maximum_radius = float(distorted_radius(theta_max, coefficients))
    if (not np.all(np.isfinite(slopes)) or np.min(slopes) <= 1e-8 or
            not math.isfinite(maximum_radius) or maximum_radius <= 0):
        raise ValueError("Fisheye radial model must be finite and strictly monotonic through theta_max_deg")
    return maximum_radius


def bearing_mask(points, fx, fy, cx, cy, coefficients, theta_max, valid_radius=0.):
    """Exclude points outside the calibrated angular support / optical circle."""
    p = np.asarray(points, float).reshape(-1, 2)
    offset = p - [cx, cy]
    radius = np.linalg.norm(offset / [fx, fy], axis=1)
    maximum_radius = validate_fisheye_model(coefficients, theta_max)
    valid = np.all(np.isfinite(p), axis=1) & (radius <= maximum_radius + 1e-12)
    if valid_radius > 0:
        valid &= np.linalg.norm(offset, axis=1) <= valid_radius
    return valid


def bearings(points, width, height, fx, fy, cx, cy, coefficients=(0., 0., 0., 0.), theta_max=math.pi):
    p = np.asarray(points, float).reshape(-1, 2)
    if not all(math.isfinite(value) for value in (fx, fy, cx, cy)) or min(fx, fy) <= 0:
        raise ValueError("Bearing intrinsics must be finite with positive focal lengths")
    xy = (p - [cx, cy]) / [fx, fy]
    radius = np.linalg.norm(xy, axis=1)
    maximum_radius = validate_fisheye_model(coefficients, theta_max)
    if not np.all(np.isfinite(radius)) or np.any(radius > maximum_radius + 1e-12):
        raise ValueError("Image point is outside finite calibrated fisheye angular support")
    if np.any(coefficients):
        # Bracketed inversion is robust at >90 degrees and for all accepted
        # monotonic models. Pinhole undistortPoints can lose this hemisphere.
        lower, upper = np.zeros_like(radius), np.full_like(radius, theta_max)
        for _ in range(48):
            middle = (lower + upper) * .5
            below = distorted_radius(middle, coefficients) < radius
            lower = np.where(below, middle, lower)
            upper = np.where(below, upper, middle)
        theta = (lower + upper) * .5
        theta = np.where(radius == 0, 0., theta)
    else:
        theta = radius
    scale = np.divide(np.sin(theta), radius, out=np.ones_like(theta), where=radius > 1e-10)
    return np.column_stack([xy * scale[:, None], np.cos(theta)])


def fit_rotation(before, after):
    keep = np.ones(len(before), dtype=bool)
    rotation = np.eye(3)
    for _ in range(4):
        u, _, vt = np.linalg.svd(before[keep].T @ after[keep])
        correction = np.diag([1., 1., np.linalg.det(vt.T @ u.T)])
        rotation = vt.T @ correction @ u.T
        residual = np.linalg.norm(before @ rotation.T - after, axis=1)
        threshold = max(0.006, float(np.median(residual)) * 2.5)
        keep = residual <= min(0.04, threshold)
        if keep.sum() < 12:
            return None
    if float(np.median(residual[keep])) > 0.015:
        return None
    return -cv2.Rodrigues(rotation)[0].ravel(), int(keep.sum())


def visual_motion(times, frames, args):
    height, width = frames[0].shape
    fx = args.fx or width / 2 / math.radians(args.fov / 2)
    fy = args.fy or fx
    cx = args.cx if args.cx is not None else (width - 1) / 2
    cy = args.cy if args.cy is not None else (height - 1) / 2
    coefficients = getattr(args, "k", (0., 0., 0., 0.))
    theta_max = getattr(args, "theta_max", math.radians(args.fov / 2))
    valid_radius = getattr(args, "valid_radius", 0.)
    intervals, rotations, qualities = [], [], []
    yy, xx = np.indices((height, width))
    spatial = ((xx - cx) / (width * .46)) ** 2 + ((yy - cy) / (height * .46)) ** 2 < 1
    spatial &= bearing_mask(np.column_stack([xx.ravel(), yy.ravel()]), fx, fy, cx, cy,
                            coefficients, theta_max, valid_radius).reshape(height, width)
    for i in range(1, len(frames)):
        dt = times[i] - times[i - 1]
        if not (0.002 < dt < 0.15):
            continue
        old, new = frames[i - 1], frames[i]
        mask = (spatial & (old > 12)).astype(np.uint8) * 255
        points = cv2.goodFeaturesToTrack(old, maxCorners=180, qualityLevel=.015, minDistance=4, mask=mask, blockSize=5)
        if points is None or len(points) < 15:
            continue
        moved, good, _ = cv2.calcOpticalFlowPyrLK(old, new, points, None, winSize=(15, 15), maxLevel=3)
        if moved is None:
            continue
        backward, good_back, _ = cv2.calcOpticalFlowPyrLK(new, old, moved, None, winSize=(15, 15), maxLevel=3)
        if backward is None:
            continue
        p, q = points.reshape(-1, 2), moved.reshape(-1, 2)
        valid = (good.ravel() != 0) & (good_back.ravel() != 0) & (np.linalg.norm(backward.reshape(-1, 2) - p, axis=1) < 1)
        valid &= (q[:, 0] >= 0) & (q[:, 0] < width) & (q[:, 1] >= 0) & (q[:, 1] < height)
        valid &= bearing_mask(p, fx, fy, cx, cy, coefficients, theta_max, valid_radius)
        valid &= bearing_mask(q, fx, fy, cx, cy, coefficients, theta_max, valid_radius)
        if valid.sum() < 15:
            continue
        result = fit_rotation(bearings(p[valid], width, height, fx, fy, cx, cy, coefficients, theta_max),
                              bearings(q[valid], width, height, fx, fy, cx, cy, coefficients, theta_max))
        if result is None:
            continue
        rotation, count = result
        intervals.append([times[i - 1], times[i]])
        rotations.append(rotation / dt)
        qualities.append(count)
    if len(intervals) < 60:
        raise ValueError(f"Only {len(intervals)} usable frame pairs; need at least 60 (texture/blur/motion issue)")
    return np.asarray(intervals), np.asarray(rotations), np.asarray(qualities)


def cumulative_gyro(times, gyro):
    return np.vstack([np.zeros(3), np.cumsum((gyro[:-1] + gyro[1:]) * .5 * np.diff(times)[:, None], axis=0)])


def interval_gyro(intervals, times, integrated, lag):
    starts, ends = intervals[:, 0] - lag, intervals[:, 1] - lag
    values = np.column_stack([
        (np.interp(ends, times, integrated[:, k]) - np.interp(starts, times, integrated[:, k])) / (ends - starts)
        for k in range(3)
    ])
    return values


def correlation(a, b):
    a, b = np.asarray(a, float), np.asarray(b, float)
    a, b = a - a.mean(), b - b.mean()
    denominator = np.linalg.norm(a) * np.linalg.norm(b)
    return float(np.dot(a, b) / denominator) if denominator > 1e-9 else -1.


def estimate_lag(intervals, visual, imu_times, gyro, max_ms=400):
    integrated = cumulative_gyro(imu_times, gyro)
    lags = np.arange(-100, max_ms + 1, dtype=float) * .001
    # Use the same support for every trial lag to prevent edge-biased peaks.
    keep = (intervals[:, 0] - lags[-1] >= imu_times[0]) & (intervals[:, 1] - lags[0] <= imu_times[-1])
    intervals, visual = intervals[keep], visual[keep]
    if len(intervals) < 60:
        raise ValueError("Insufficient video/IMU overlap after lag search margins")
    speed = np.linalg.norm(visual, axis=1)
    predictions = np.asarray([interval_gyro(intervals, imu_times, integrated, lag) for lag in lags])
    norms = np.linalg.norm(predictions, axis=2)
    scores = np.asarray([correlation(speed, norm) for norm in norms])
    best = int(np.argmax(scores))
    lag_ms = float(lags[best] * 1000)
    distant = np.abs(lags - lags[best]) >= .050
    gap = float(scores[best] - np.max(scores[distant])) if distant.any() else 0.
    near_peak = lags[scores >= scores[best] - .03]
    peak_width_ms = float((near_peak.max() - near_peak.min()) * 1000)
    split_lags, split_validation = [], []
    midpoint = intervals.mean(axis=1)
    split_time = (intervals[0, 0] + intervals[-1, 1]) * .5
    # Tracking rejects blurred/moving frames more often than static frames.
    # Split by elapsed time, NEVER by surviving sample count: otherwise a dense
    # initial stationary segment can become an entire artificial "first half".
    for selector in (midpoint < split_time, midpoint >= split_time):
        part = intervals[selector]
        active_count = int(np.count_nonzero(speed[selector] > .15))
        count = int(np.count_nonzero(selector))
        span = float(part[-1, 1] - part[0, 0]) if count else 0.
        info = {"pairs": count, "span_seconds": span, "active_pairs": active_count}
        if count < 20 or span < 2 or active_count < 12 or np.std(speed[selector]) < .04:
            split_lags.append(None)
            info["valid"] = False
        else:
            split_scores = np.asarray([correlation(speed[selector], norm[selector]) for norm in norms])
            split_best = int(np.argmax(split_scores))
            split_lags.append(float(lags[split_best] * 1000))
            outside = np.abs(lags - lags[split_best]) >= .050
            margin = float(split_scores[split_best] - np.max(split_scores[outside]))
            near = lags[split_scores >= split_scores[split_best] - .03]
            width = float((near.max() - near.min()) * 1000)
            info.update(correlation=float(split_scores[split_best]), distant_peak_margin=margin,
                        peak_width_ms=width, valid=bool(split_scores[split_best] >= .70 and
                        margin >= .04 and width <= 100 and 0 < lags[split_best] < lags[-1]))
        split_validation.append(info)
    median_frame_ms = float(np.median(intervals[:, 1] - intervals[:, 0]) * 1000)
    reasons = []
    if intervals[-1, 1] - intervals[0, 0] < 6: reasons.append("Need at least 6 seconds of usable motion data")
    if np.percentile(speed, 90) < .15 or np.std(speed) < .06: reasons.append("Insufficient variation in rotational motion")
    if scores[best] < .70: reasons.append("Video/IMU correlation below 0.70")
    if gap < .04: reasons.append("Competing lag peak: use irregular movements, not a periodic oscillation")
    if peak_width_ms > 100: reasons.append("Correlation peak too broad (>100 ms)")
    if lag_ms <= 0 or best == len(lags) - 1: reasons.append("Lag at invalid/search boundary; check clocks or increase --max-ms")
    if any(x is None for x in split_lags): reasons.append("Both halves must contain varying motion")
    elif abs(split_lags[0] - split_lags[1]) > max(25, median_frame_ms): reasons.append("Lag inconsistent between first/second half")
    if any(not half["valid"] for half in split_validation): reasons.append("Independent time-half confidence check failed")
    # First clear motion onset is diagnostic, never sufficient by itself.
    def onset(t, values):
        baseline = values[t <= t[0] + .8]
        threshold = max(.20, float(np.median(baseline)) + 5 * float(np.std(baseline)))
        active = np.flatnonzero((values > threshold) & (t > t[0] + .8))
        return float(t[active[0]]) if len(active) else None
    video_onset = onset(midpoint, speed)
    imu_onset = onset(imu_times, np.linalg.norm(gyro, axis=1))
    report = {
        "accepted": not reasons, "camera_latency_ms": lag_ms,
        "correlation": float(scores[best]), "distant_peak_margin": gap,
        "peak_width_ms": peak_width_ms, "split_lags_ms": split_lags,
        "split_basis": "elapsed_time_midpoint", "split_validation": split_validation,
        "timing_resolution_floor_ms": median_frame_ms / 2,
        "estimated_uncertainty_ms": max(median_frame_ms / 2, peak_width_ms / 2),
        "usable_pairs": len(speed), "visual_speed_std_rad_s": float(np.std(speed)),
        "onset_delay_ms": (video_onset - imu_onset) * 1000 if video_onset is not None and imu_onset is not None else None,
        "onset_note": "Diagnostic only: first clear crossing of at least 0.20 rad/s; isolated small twitches are ignored. Correlation determines the calibrated lag.",
        "rejection_reasons": reasons,
        "definition": "effective image time = hostReceiptSeconds - camera_latency_ms/1000",
        "limits": "Lens calibration accuracy, rolling shutter, exposure and temporal filtering limit accuracy. 1 ms search step is not 1 ms accuracy.",
    }
    plot_data = (midpoint, speed, norms[best], lags * 1000, scores)
    return report, plot_data


def remove_startup_bias(times, gyro):
    """Recorder instructions explicitly require an initial two-second hold."""
    baseline = gyro[times <= times[0] + .8]
    if len(baseline) < 100:
        raise ValueError("Need an initial stationary IMU segment for gyro bias")
    bias = np.median(baseline, axis=0)
    if np.linalg.norm(bias) > .12 or np.std(baseline, axis=0).max() > .02:
        raise ValueError("IMU moved during initial hold; keep camera and IMU still for two seconds")
    return gyro - bias, bias


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("prefix", help="Same PREFIX used by imu_fisheye --record-sync PREFIX")
    parser.add_argument("--output", default="config/latency.cfg")
    parser.add_argument("--config", help="Demo intrinsics cfg; automatically scaled to recorded frame dimensions")
    parser.add_argument("--max-ms", type=int, default=400)
    parser.add_argument("--fov", type=float, default=210)
    parser.add_argument("--fx", type=float, help="Fisheye fx in recorded (160 px) image coordinates")
    parser.add_argument("--fy", type=float)
    parser.add_argument("--cx", type=float)
    parser.add_argument("--cy", type=float)
    parser.add_argument("--no-plot", action="store_true")
    args = parser.parse_args()
    report_path = Path(args.prefix + ".latency.json")
    try:
        times, frames = read_frames(args.prefix + ".frames")
        imu_times, gyro = read_imu(args.prefix + ".imu.csv")
        gyro, bias = remove_startup_bias(imu_times, gyro)
        if len(frames) < 61: raise ValueError("Need at least 61 captured frames")
        if not (0 < args.fov < 360) or not (1 <= args.max_ms <= 3000):
            raise ValueError("Require 0 < --fov < 360 and 1 <= --max-ms <= 3000")
        intrinsics = resolve_intrinsics(args, frames[0].shape[1], frames[0].shape[0])
        intervals, visual, counts = visual_motion(times, frames, args)
        report, plot_data = estimate_lag(intervals, visual, imu_times, gyro, args.max_ms)
        report["startup_gyro_bias_rad_s"] = bias.tolist()
        report["median_tracked_inliers"] = float(np.median(counts))
        report["source_prefix"] = str(Path(args.prefix).resolve())
        report["intrinsics"] = intrinsics
        if not args.no_plot:
            try:
                import matplotlib
                matplotlib.use("Agg")
                import matplotlib.pyplot as plt
                t, observed, predicted, lags, scores = plot_data
                fig, axes = plt.subplots(2, 1, figsize=(10, 7), constrained_layout=True)
                axes[0].plot(t - t[0], observed, label="Video bearing rotation")
                axes[0].plot(t - t[0], predicted, label="IMU aligned to best lag", alpha=.8)
                axes[0].set(xlabel="Recording time (s)", ylabel="Angular speed (rad/s)")
                axes[0].legend()
                axes[1].plot(lags, scores)
                axes[1].axvline(report["camera_latency_ms"], color="orange")
                axes[1].set(xlabel="Camera receipt delay (ms)", ylabel="Correlation")
                fig.suptitle(f"{'ACCEPTED' if report['accepted'] else 'REJECTED'}: {report['camera_latency_ms']:.0f} ms, correlation {report['correlation']:.3f}")
                fig.savefig(args.prefix + ".latency.png", dpi=150)
                plt.close(fig)
            except ImportError:
                report["plot_note"] = "Install matplotlib for diagnostic PNG"
        report_path.write_text(json.dumps(report, indent=2), encoding="utf-8")
        if report["accepted"]:
            target = Path(args.output)
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_text(f"# Measured from {Path(args.prefix).name}; corr={report['correlation']:.4f}; uncertainty~{report['estimated_uncertainty_ms']:.1f} ms\n"
                              f"camera_latency_ms={report['camera_latency_ms']:.3f}\nlatency_calibrated=1\n", encoding="utf-8")
            print(f"ACCEPTED: {report['camera_latency_ms']:.1f} ms (uncertainty ~{report['estimated_uncertainty_ms']:.1f} ms). Wrote {target}")
            return 0
        print("REJECTED; configuration was not changed: " + "; ".join(report["rejection_reasons"]), file=sys.stderr)
        return 2
    except (ValueError, OSError, cv2.error) as error:
        report_path.parent.mkdir(parents=True, exist_ok=True)
        report_path.write_text(json.dumps({"accepted": False, "rejection_reasons": [str(error)]}, indent=2), encoding="utf-8")
        print(f"REJECTED; configuration was not changed: {error}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
