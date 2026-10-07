#!/usr/bin/env python3
"""Collect chessboards and fit the OpenCV fisheye model used by the Vulkan demo.

No camera is opened in --images or --make-board mode. Failed fits never replace
an existing demo configuration. Image coordinates always refer to native pixels.
"""
import argparse
from datetime import datetime, timezone
import glob
import json
import math
import os
from pathlib import Path
import sys

import cv2
import numpy as np


def object_points(cols, rows, square_mm):
    points = np.zeros((1, cols * rows, 3), dtype=np.float64)
    points[0, :, :2] = np.mgrid[:cols, :rows].T.reshape(-1, 2) * square_mm
    return points


def read_config(path):
    values = {}
    if path:
        for line in Path(path).read_text(encoding="utf-8-sig").splitlines():
            line = line.split("#", 1)[0].strip()
            if "=" in line:
                key, value = line.split("=", 1)
                values[key.strip()] = float(value)
    return values


def initial_intrinsics(size, config):
    width, height = size
    sx = width / config.get("calibration_width", width)
    sy = height / config.get("calibration_height", height)
    fx = config.get("fx", 0) * sx or width / math.pi
    fy = config.get("fy", 0) * sy or fx
    cx = config.get("cx", 0) * sx or (width - 1) / 2
    cy = config.get("cy", 0) * sy or (height - 1) / 2
    matrix = np.array([[fx, 0., cx], [0., fy, cy], [0., 0., 1.]])
    if not np.isfinite(matrix).all() or fx <= 0 or fy <= 0:
        raise ValueError("Invalid initial calibration dimensions or focal lengths")
    return matrix


def detect_board(image, pattern, min_sharpness=30.):
    """Find the whole pattern, then refine at full resolution (never save a crop)."""
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    scale = min(1., 1600. / max(gray.shape))
    small = cv2.resize(gray, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA) if scale < 1 else gray
    flags = cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY
    found, corners = cv2.findChessboardCornersSB(small, pattern, flags=flags)
    if not found:
        return None, {"reason": "whole chessboard not found"}
    # Use the actual resize ratios; rounded dimensions can differ from scale.
    corners = corners.astype(np.float32)
    corners[:, 0, 0] *= gray.shape[1] / small.shape[1]
    corners[:, 0, 1] *= gray.shape[0] / small.shape[0]
    cv2.cornerSubPix(gray, corners, (4, 4), (-1, -1),
                     (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 40, .01))
    xy = corners[:, 0]
    area = float(cv2.contourArea(cv2.convexHull(xy))) / gray.size
    x, y, w, h = cv2.boundingRect(xy)
    roi = gray[max(0, y):min(gray.shape[0], y+h), max(0, x):min(gray.shape[1], x+w)]
    sharpness = float(cv2.Laplacian(roi, cv2.CV_64F).var())
    info = {"board_area_fraction": area, "sharpness": sharpness}
    if area < .005:
        return None, {**info, "reason": "board too small (less than 0.5% image area)"}
    if sharpness < min_sharpness:
        return None, {**info, "reason": "board blurred / low contrast"}
    if np.any(xy < 3) or np.any(xy[:, 0] > gray.shape[1]-4) or np.any(xy[:, 1] > gray.shape[0]-4):
        return None, {**info, "reason": "corners touch image boundary"}
    return np.ascontiguousarray(corners, dtype=np.float64), info


def duplicate_view(corners, previous, size):
    diagonal = math.hypot(*size)
    # A detector may reverse the corner ordering when the board rotates 180 deg.
    return any(min(np.sqrt(np.mean(np.sum((corners-p)**2, axis=2))),
                   np.sqrt(np.mean(np.sum((corners-p[::-1])**2, axis=2)))) < .012 * diagonal
               for p in previous)


def image_paths(specs):
    paths = []
    extensions = {".png", ".jpg", ".jpeg", ".bmp", ".tif", ".tiff"}
    for spec in specs:
        path = Path(spec)
        matches = path.iterdir() if path.is_dir() else (Path(p) for p in glob.glob(spec))
        paths.extend(p.resolve() for p in matches if p.is_file() and p.suffix.lower() in extensions)
    return sorted(set(paths))


def load_observations(paths, pattern, min_sharpness):
    observations, names, rejected = [], [], []
    size = None
    for path in paths:
        # imdecode supports Windows paths containing non-ASCII characters.
        image = cv2.imdecode(np.fromfile(path, dtype=np.uint8), cv2.IMREAD_COLOR)
        if image is None:
            rejected.append({"image": str(path), "reason": "unreadable image"})
            continue
        current_size = (image.shape[1], image.shape[0])
        if size is not None and current_size != size:
            raise ValueError(f"Mixed image sizes: {path} is {current_size}, expected {size}. Calibrate each camera mode separately.")
        corners, info = detect_board(image, pattern, min_sharpness)
        if corners is not None and size is None:
            size = current_size
        if corners is not None and duplicate_view(corners, observations, size):
            corners, info = None, {**info, "reason": "near-duplicate board pose"}
        if corners is None:
            rejected.append({"image": str(path), **info})
            print(f"REJECT {path.name}: {info['reason']}", flush=True)
        else:
            observations.append(corners)
            names.append(str(path))
            print(f"KEEP   {path.name}: {len(observations)} views", flush=True)
    return observations, names, size, rejected


def projection_derivative(distortion, theta):
    theta = np.asarray(theta)
    derivative = np.ones_like(theta, dtype=np.float64)
    for index, coefficient in enumerate(np.ravel(distortion)):
        derivative += (2*index+3) * coefficient * theta**(2*index+2)
    return derivative


def fit_once(objects, observations, size, guess, fit_order):
    flags = (cv2.fisheye.CALIB_USE_INTRINSIC_GUESS | cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC |
             cv2.fisheye.CALIB_CHECK_COND | cv2.fisheye.CALIB_FIX_SKEW)
    if fit_order == 2:
        flags |= cv2.fisheye.CALIB_FIX_K3 | cv2.fisheye.CALIB_FIX_K4
    rms, matrix, distortion, rotations, translations = cv2.fisheye.calibrate(
        [objects.copy() for _ in observations], observations, size,
        guess.copy(), np.zeros((4, 1), np.float64), flags=flags,
        criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 150, 1e-9))
    errors = []
    max_theta = 0.
    normals = []
    for corners, rotation, translation in zip(observations, rotations, translations):
        projected, _ = cv2.fisheye.projectPoints(objects, rotation, translation, matrix, distortion)
        errors.append(float(np.sqrt(np.mean(np.sum((projected.reshape(-1, 2)-corners.reshape(-1, 2))**2, axis=1)))))
        rotation_matrix = cv2.Rodrigues(rotation)[0]
        camera_points = objects.reshape(-1, 3) @ rotation_matrix.T + translation.ravel()
        if np.any(camera_points[:, 2] <= 0):
            raise ValueError("Estimated board crosses camera z=0; standard OpenCV fit cannot validate behind-camera rays")
        max_theta = max(max_theta, float(np.max(np.arctan2(np.linalg.norm(camera_points[:, :2], axis=1), camera_points[:, 2]))))
        normals.append(rotation_matrix[:, 2])
    return float(rms), matrix, distortion, np.asarray(errors), max_theta, np.asarray(normals)


def calibrate(observations, names, size, args):
    """Fit, remove bounded per-view outliers, then enforce geometry/error gates."""
    report = {"accepted": False, "opencv_version": cv2.__version__, "model": "opencv_fisheye",
              "skew_fixed_zero": True, "fit_order": args.fit_order,
              "image_size": list(size) if size else None,
              "pattern_inner_corners": [args.cols, args.rows], "square_mm": args.square_mm,
              "input_view_count": len(observations), "rejection_reasons": [], "warnings": [],
              "removed_views": []}
    if len(observations) < args.min_views:
        report["rejection_reasons"].append(f"Need at least {args.min_views} distinct usable views; have {len(observations)}")
        return report
    objects = object_points(args.cols, args.rows, args.square_mm)
    guess = initial_intrinsics(size, read_config(args.initial_config))
    kept = list(range(len(observations)))
    removal_limit = max(1, int(len(kept) * .2))
    try:
        while True:
            result = fit_once(objects, [observations[i] for i in kept], size, guess, args.fit_order)
            rms, matrix, distortion, errors, max_theta, normals = result
            median = float(np.median(errors))
            sigma = 1.4826 * float(np.median(np.abs(errors-median)))
            threshold = min(args.max_view_error, max(.35, median + 3.5*sigma))
            worst = int(np.argmax(errors))
            if errors[worst] <= threshold:
                break
            if len(kept) <= args.min_views or len(report["removed_views"]) >= removal_limit:
                report["rejection_reasons"].append("Too many inconsistent / high-error views; inspect individual images and recapture")
                break
            original = kept.pop(worst)
            report["removed_views"].append({"image": names[original], "rms_px": float(errors[worst])})
            # Restart from the original guess rather than a fit contaminated by an outlier.
    except (cv2.error, ValueError) as error:
        report["rejection_reasons"].append(f"Fisheye solver failed (check varied tilted poses and full board detection): {error}")
        return report
    width, height = size
    points = np.concatenate([observations[i].reshape(-1, 2) for i in kept])
    centers = np.array([observations[i].reshape(-1, 2).mean(axis=0) for i in kept])
    coverage = np.ptp(points, axis=0) / [width, height]
    center_span = np.ptp(centers, axis=0) / [width, height]
    normal_spread = float(np.rad2deg(np.arccos(np.clip(normals @ normals.T, -1., 1.))).max())
    theta_max = math.radians(args.theta_max_deg)
    derivative = projection_derivative(distortion, np.linspace(0., theta_max, 2049))
    report.update({"kept_view_count": len(kept), "rms_px": rms,
                   "K": matrix.tolist(), "D": distortion.ravel().tolist(),
                   "per_view": [{"image": names[index], "rms_px": float(error)} for index, error in zip(kept, errors)],
                   "coverage_xy_fraction": coverage.tolist(), "board_center_span_xy_fraction": center_span.tolist(),
                   "board_normal_spread_deg": normal_spread, "observed_theta_max_deg": math.degrees(max_theta),
                   "theta_max_deg": args.theta_max_deg, "valid_radius": args.valid_radius,
                   "minimum_projection_derivative": float(derivative.min()),
                   "validation_note": "Reprojection and data-diversity gates; not independent optical ground truth."})
    reasons = report["rejection_reasons"]
    if not np.isfinite(matrix).all() or not np.isfinite(distortion).all() or not math.isfinite(rms):
        reasons.append("Non-finite fitted parameters")
    if not (.05*width < matrix[0, 0] < 3*width and .05*height < matrix[1, 1] < 3*height):
        reasons.append("Focal lengths outside plausible bounds")
    if not (0 < matrix[0, 2] < width and 0 < matrix[1, 2] < height):
        reasons.append("Principal point outside image (unsupported by this demo calibration workflow)")
    if rms > args.max_rms or float(errors.max()) > args.max_view_error:
        reasons.append(f"Reprojection error exceeds RMS {args.max_rms:g}px / individual {args.max_view_error:g}px limits")
    if coverage[0] < .35 or coverage[1] < .30 or np.any(center_span < .12):
        reasons.append("Insufficient spatial coverage; move board to left/right/top/bottom, not only image center")
    if normal_spread < 15.:
        reasons.append("Insufficient board tilt diversity (normal spread below 15 degrees)")
    if not np.isfinite(derivative).all() or derivative.min() <= .02:
        reasons.append("Distortion polynomial folds or flattens before requested theta_max; add peripheral views / use --fit-order 2 / reduce theta-max")
    if args.theta_max_deg > math.degrees(max_theta) + 5:
        report["warnings"].append("Requested outer lens angle extends beyond observed board rays; outer-ring mapping is extrapolation, not validated calibration")
    if args.theta_max_deg > 90:
        report["warnings"].append("Standard OpenCV fisheye calibration constrains front-hemisphere board rays; nominal >180-degree lens coverage is not fully validated")
    if args.valid_radius == 0:
        report["warnings"].append("Circular black-border mask disabled (valid_radius=0); image boundaries still apply. Measure optical radius manually if needed")
    report["accepted"] = not reasons
    return report


def atomic_write(path, text):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(path.name + f".{os.getpid()}.tmp")
    try:
        temporary.write_text(text, encoding="utf-8")
        temporary.replace(path)
    finally:
        temporary.unlink(missing_ok=True)


def save_result(report, output, report_path):
    # Always preserve failure diagnostics; only accepted results replace cfg.
    atomic_write(report_path, json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False) + "\n")
    if not report["accepted"]:
        return False
    width, height = report["image_size"]
    matrix, distortion = np.array(report["K"]), report["D"]
    lines = ["# OpenCV fisheye: theta_d = theta * (1+k1*theta^2+...+k4*theta^8)",
             "# Skew fixed to zero to match the Vulkan shader.",
             f"# RMS {report['rms_px']:.4f} px; {report['kept_view_count']} views; report {Path(report_path).name}",
             "# Use only for this sensor crop/mode; proportional resize is supported.",
             f"calibration_width={width}", f"calibration_height={height}",
             f"fx={matrix[0, 0]:.12g}", f"fy={matrix[1, 1]:.12g}",
             f"cx={matrix[0, 2]:.12g}", f"cy={matrix[1, 2]:.12g}"]
    lines += [f"k{i+1}={value:.12g}" for i, value in enumerate(distortion)]
    lines += [f"theta_max_deg={report['theta_max_deg']:.12g}", f"valid_radius={report['valid_radius']:.12g}"]
    atomic_write(output, "\n".join(lines) + "\n")
    return True


def make_board(path, cols, rows, square_mm):
    margin = square_mm / 2
    width, height = (cols+2)*square_mm, (rows+2)*square_mm
    svg = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}mm" height="{height}mm" viewBox="0 0 {width} {height}">',
           '<rect width="100%" height="100%" fill="white"/>']
    for y in range(rows+1):
        for x in range(cols+1):
            if (x+y) % 2 == 0:
                svg.append(f'<rect x="{margin+x*square_mm}" y="{margin+y*square_mm}" width="{square_mm}" height="{square_mm}" fill="black"/>')
    svg.append('</svg>')
    atomic_write(path, "\n".join(svg))
    print(f"Board written: {path}; {width:g} x {height:g} mm; print at 100%, verify square size with ruler.")


def live_capture(args):
    session = Path(args.session or "artifacts/fisheye-" + datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ"))
    session.mkdir(parents=True, exist_ok=True)
    backends = {"dshow": cv2.CAP_DSHOW, "msmf": cv2.CAP_MSMF, "any": cv2.CAP_ANY}
    capture = cv2.VideoCapture(args.device, backends[args.backend])
    if not capture.isOpened():
        raise ValueError("Cannot open camera. Close the demo/other camera app; if USB is unresponsive, unplug/replug it manually.")
    capture.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    capture.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
    capture.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
    capture.set(cv2.CAP_PROP_FPS, args.fps)
    observations, names = [], []
    size = None
    message = "SPACE capture | C calibrate | ESC quit (images retained)"
    window = "Fisheye lens calibration"
    try:
        cv2.namedWindow(window, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(window, 1200, 900)
        while True:
            ok, frame = capture.read()
            if not ok:
                raise ValueError("Camera read failed. Saved images remain available; check cable and manually reconnect if needed.")
            current_size = (frame.shape[1], frame.shape[0])
            if size is None:
                size = current_size
                print(f"Actual camera image: {size[0]}x{size[1]}; backend={capture.getBackendName()}", flush=True)
                if size != (args.width, args.height):
                    raise ValueError(f"Camera negotiated {size}, requested {(args.width, args.height)}. Select a supported mode explicitly; no silent resolution fallback.")
                atomic_write(session / "capture.json", json.dumps({
                    "actual_size": size, "requested_fps": args.fps,
                    "reported_fps": capture.get(cv2.CAP_PROP_FPS), "backend": capture.getBackendName(),
                    "device_index": args.device, "pattern": [args.cols, args.rows], "square_mm": args.square_mm,
                    "note": "Camera indices/backend order may differ from the demo. Confirm camera in preview."}, indent=2))
            if current_size != size:
                raise ValueError("Camera resolution changed during collection; saved session is not mixed")
            preview = cv2.resize(frame, (min(1200, size[0]), round(size[1]*min(1200, size[0])/size[0])))
            cv2.putText(preview, f"{size[0]}x{size[1]} | {len(observations)} saved (min {args.min_views})", (12, 28), cv2.FONT_HERSHEY_SIMPLEX, .65, (0, 255, 0), 2)
            cv2.putText(preview, message[:100], (12, 56), cv2.FONT_HERSHEY_SIMPLEX, .5, (0, 255, 255), 1)
            cv2.imshow(window, preview)
            key = cv2.waitKey(1) & 0xff
            if key == 27 or cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1:
                print(f"Capture ended; {len(observations)} images saved in {session}. No configuration changed.")
                return None
            if key in (ord('c'), ord('C')):
                return observations, names, size, [], session
            if key != ord(' '):
                continue
            print("Detecting board in captured native-resolution frame...", flush=True)
            corners, info = detect_board(frame, (args.cols, args.rows), args.min_sharpness)
            if corners is not None and duplicate_view(corners, observations, size):
                corners, info = None, {**info, "reason": "near-duplicate pose: move or tilt board"}
            if corners is None:
                message = "REJECT: " + info["reason"]
                print(message, flush=True)
                continue
            path = session / f"board-{len(observations):03d}.png"
            if path.exists():
                raise ValueError(f"Existing capture {path}; choose a new --session directory to avoid overwriting images")
            encoded, data = cv2.imencode(".png", frame)
            if not encoded:
                raise ValueError("PNG encoding failed")
            data.tofile(path)
            observations.append(corners)
            names.append(str(path.resolve()))
            message = f"Saved {len(observations)}. Move/tilt board; SPACE next | C fit | ESC quit"
            print(message, flush=True)
    finally:
        capture.release()
        cv2.destroyAllWindows()


def parser():
    result = argparse.ArgumentParser(description=__doc__)
    mode = result.add_mutually_exclusive_group()
    mode.add_argument("--images", nargs="+", help="Offline image directories or quoted globs; no camera is opened")
    mode.add_argument("--make-board", help="Generate printable SVG board and exit; no camera is opened")
    result.add_argument("--cols", type=int, default=9, help="Inner corners horizontally, NOT squares (default 9)")
    result.add_argument("--rows", type=int, default=6, help="Inner corners vertically (default 6)")
    result.add_argument("--square-mm", type=float, default=25.)
    result.add_argument("--device", type=int, default=0)
    result.add_argument("--backend", choices=("dshow", "msmf", "any"), default="dshow" if os.name == "nt" else "any")
    result.add_argument("--width", type=int, default=2592)
    result.add_argument("--height", type=int, default=1944)
    result.add_argument("--fps", type=float, default=30.)
    result.add_argument("--session", help="New directory for full-resolution collected PNG images")
    result.add_argument("--initial-config", default="config/default.cfg", help="Initial focal/center guess; no parameters are overwritten")
    result.add_argument("--output", default="config/lens-detail.cfg")
    result.add_argument("--report", help="Report JSON path (default OUTPUT with .json suffix)")
    result.add_argument("--fit-order", type=int, choices=(2, 4), default=2, help="Default fit k1,k2; fix k3,k4=0 for less extrapolation overfit")
    result.add_argument("--min-views", type=int, default=15)
    result.add_argument("--max-rms", type=float, default=1.)
    result.add_argument("--max-view-error", type=float, default=1.5)
    result.add_argument("--min-sharpness", type=float, default=30., help="Minimum variance of board-region Laplacian")
    result.add_argument("--theta-max-deg", type=float, default=105., help="Half-angle angular clipping; nominal 210-degree lens => 105")
    result.add_argument("--valid-radius", type=float, default=0., help="Measured optical circle radius in native pixels, 0 disables circle mask; never inferred from black scenery")
    return result


def main(argv=None):
    args = parser().parse_args(argv)
    if not (3 <= args.cols <= 30 and 3 <= args.rows <= 30 and args.square_mm > 0 and math.isfinite(args.square_mm)):
        raise SystemExit("Board must have 3..30 inner corners per axis and positive finite square length")
    if not (args.min_views >= 8 and 0 < args.max_rms <= args.max_view_error and
            math.isfinite(args.max_view_error) and 0 <= args.min_sharpness < 1e9 and
            0 <= args.valid_radius < 1e6 and 20 <= args.theta_max_deg < 180 and
            args.width >= 64 and args.height >= 64 and 0 < args.fps <= 500):
        raise SystemExit("Invalid capture / quality / angular coverage parameters")
    if args.make_board:
        make_board(args.make_board, args.cols, args.rows, args.square_mm)
        return 0
    report_path = args.report or str(Path(args.output).with_suffix(".json"))
    if Path(report_path).resolve() == Path(args.output).resolve():
        raise SystemExit("--report and --output must be different paths")
    try:
        if args.images:
            paths = image_paths(args.images)
            if not paths:
                raise ValueError("No matching images")
            observations, names, size, rejected = load_observations(paths, (args.cols, args.rows), args.min_sharpness)
        else:
            collected = live_capture(args)
            if collected is None:
                return 0
            observations, names, size, rejected, _ = collected
        report = calibrate(observations, names, size, args)
        report["detection_rejected"] = rejected
    except (ValueError, OSError, cv2.error) as error:
        report = {"accepted": False, "rejection_reasons": [str(error)]}
    success = save_result(report, args.output, report_path)
    print(f"Report: {report_path}")
    for reason in report.get("rejection_reasons", []):
        print("REJECT: " + reason)
    for warning in report.get("warnings", []):
        print("NOTE: " + warning)
    if success:
        print(f"ACCEPTED: RMS {report['rms_px']:.4f} px, {report['kept_view_count']} views; wrote {args.output}")
        print("Load AFTER default/profile configs: --config " + args.output)
    else:
        print("Calibration rejected. Existing demo configuration preserved.")
    return 0 if success else 2


if __name__ == "__main__":
    sys.exit(main())
