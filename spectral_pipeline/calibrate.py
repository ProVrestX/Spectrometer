"""Fit the neon wavelength calibration and convert motor positions or image pixels to nm."""

import argparse
import csv
from pathlib import Path
import json
from tempfile import NamedTemporaryFile

import numpy as np
from numpy.polynomial import Polynomial
from PIL import Image, ImageDraw, ImageFont
from scipy.ndimage import gaussian_filter1d, zoom
from scipy.signal import find_peaks
from .focus import fit_focus, focus_position
from .frames import read_rgb, scan_sources

WIDTH, HEIGHT = 2560, 1440
REFERENCE_Y = 720
REFERENCE_CALIBRATION = Path(__file__).with_name("reference_calibration.json")
RESULTS = Path("results")
NIST = "https://physics.nist.gov/PhysRefData/Handbook/Tables/neontable2.htm"

# Approximate positions locate the observed peaks. Reference wavelengths are in air.
# The unresolved 597.46–597.55 nm feature has no single reference wavelength.
LINES = [
    (171.7, 724.51666), (202.0, 703.24131), (216.8, 692.94673),
    (247.1, 671.70430), (252.55, 667.82762), (263.8, 659.89529),
    (273.3, 653.28822), (277.0, 650.65281), (291.8, 640.22480),
    (294.6, 638.29917), (301.55, 633.44278), (305.8, 630.47889),
    (311.13, 626.64950), (318.1, 621.72812), (325.65, 616.35939),
    (328.6, 614.30626), (335.3, 609.61631), (338.36, 607.43377),
    (344.6, 602.99969), (352.4, None), (356.75, 594.48342),
    (365.66, 588.18952), (369.73, 585.24879),
]
BLEND_LABEL = "597,46–597,55"
MEASUREMENT_ROWS = [300, 600, REFERENCE_Y, 950, 1150]
STRIP_START, STRIP_END, ROW_BIN = 450, 1050, 5


def _describe_frame(name, data, *, profiles, strips):
    rgb = read_rgb(name, data)
    height, width = rgb.shape[:2]
    if (width, height) != (WIDTH, HEIGHT):
        if width < 2 or height < 2 or width * HEIGHT != height * WIDTH:
            raise ValueError(f"{name}: expected a 16:9 frame with the calibrated orientation")
        # Match the calibration coordinates using linear interpolation with aligned endpoints.
        rgb = zoom(rgb, (HEIGHT / height, WIDTH / width, 1), order=1)
    row_profiles = np.stack([rgb[y-12:y+13].mean(axis=0) for y in MEASUREMENT_ROWS]) if profiles else None
    strip = rgb[STRIP_START:STRIP_END].reshape(-1, ROW_BIN, WIDTH, 3).mean(axis=1) if strips else None
    return row_profiles, strip


def describe_scan(groups, read, *, profiles=True, strips=True):
    """Average repeated actual encoder positions before stitching or fitting."""
    for position, names in groups.items():
        row_profiles, strip = _describe_frame(names[0], read(names[0]), profiles=profiles, strips=strips)
        for name in names[1:]:
            next_profile, next_strip = _describe_frame(name, read(name), profiles=profiles, strips=strips)
            if profiles:
                row_profiles += next_profile
            if strips:
                strip += next_strip
        if len(names) > 1:
            if profiles:
                row_profiles /= len(names)
            if strips:
                strip /= len(names)
        yield position, (row_profiles, strip)


def read_scan(path, *, profiles=True, strips=True):
    """Read frames ordered by actual encoder position at each frame's right edge."""
    with scan_sources(path) as (groups, read):
        return dict(describe_scan(groups, read, profiles=profiles, strips=strips))


def subpixel_peak(signal, x):
    left, center, right = signal[x-1:x+2]
    curvature = left - 2 * center + right
    return x + 0.5 * (left - right) / curvature if curvature < 0 else float(x)


def measure(scans):
    observations = []
    slopes = []
    for series, frames in scans.items():
        for p, (profiles, _) in frames.items():
            signals = gaussian_filter1d(profiles.sum(axis=2), 3, axis=1)
            central = signals[2]
            peaks, props = find_peaks(central, prominence=24, distance=24)
            for index, (seed, wavelength) in enumerate(LINES):
                expected = WIDTH - 1 - (seed - p) * 125.7
                candidates = np.flatnonzero((abs(peaks - expected) < 85) &
                                            (peaks > 40) & (peaks < WIDTH - 41))
                if not candidates.size:
                    continue
                candidate = candidates[np.argmax(props["prominences"][candidates])]
                x = peaks[candidate]
                # The opening frame of this scan has a split, distorted image of 724.52 nm.
                if series.endswith("171044") and p == 164 and index == 0:
                    continue
                observations.append((index, p, subpixel_peak(central, x)))
                if wavelength is not None and props["prominences"][candidate] > 75:
                    local_peaks = np.argmax(signals[:, x-25:x+26], axis=1) + x-25
                    slopes.append(np.polyfit(MEASUREMENT_ROWS, local_peaks, 1)[0])
    if not observations or not slopes:
        raise ValueError("The scan has no usable neon reference lines")
    return np.asarray(observations), float(np.median(slopes))


def fit_model(observations):
    """Estimate image scale from repeated views of each line, then fit dispersion."""
    groups = {int(j): observations[observations[:, 0] == j, 1:] for j in np.unique(observations[:, 0])}
    centered = np.concatenate([group - group.mean(axis=0) for group in groups.values()])
    p, x = centered.T
    motion = x @ p
    if motion <= 0:
        raise ValueError("Measured reference lines do not establish positive motion across frames")
    scale = (x @ x) / motion
    centers = {j: float(np.median(group[:, 0] + (WIDTH - 1 - group[:, 1]) / scale))
               for j, group in groups.items()}
    reference = np.array([LINES[j][1] for j in centers])
    model = Polynomial.fit(list(centers.values()), reference, 2, domain=[170, 370])
    return scale, centers, model


def build_model(observations, tilt):
    reference_ids = [j for j, (_, wavelength) in enumerate(LINES) if wavelength is not None]
    calibration_frames = observations[np.isin(observations[:, 0], reference_ids)]
    if set(calibration_frames[:, 0]) != set(reference_ids):
        raise ValueError("One or more reference lines were not found")
    scale, _, model = fit_model(calibration_frames)
    errors = []
    for index in reference_ids:
        keep = calibration_frames[:, 0] != index
        test_scale, _, test_model = fit_model(calibration_frames[keep])
        p, x = calibration_frames[~keep, 1:].T
        q = p + (WIDTH - 1 - x) / test_scale
        errors.extend(test_model(q) - LINES[index][1])
    q = calibration_frames[:, 1] + (WIDTH - 1 - calibration_frames[:, 2]) / scale
    residuals = model(q) - np.array([LINES[int(j)][1] for j in calibration_frames[:, 0]])
    return {
        "source": NIST,
        "width_px": WIDTH,
        "height_px": HEIGHT,
        "right_edge_x_px": WIDTH - 1,
        "reference_y_px": REFERENCE_Y,
        "scale_px_per_position": float(scale),
        "tilt_dx_per_dy": float(tilt),
        "q_min": float(np.floor(q.min() * 10) / 10),
        "q_max": float(np.ceil(q.max() * 10) / 10),
        "wavelength_min_nm": min(LINES[j][1] for j in reference_ids),
        "wavelength_max_nm": max(LINES[j][1] for j in reference_ids),
        "polynomial_origin": 270,
        "polynomial_scale": 100,
        "coefficients_nm_ascending": model.coef.tolist(),
        "reference_line_count": len(reference_ids),
        "peak_measurement_count": len(calibration_frames),
        "fit_rmse_nm": float(np.sqrt(np.mean(residuals**2))),
        "leave_one_line_out_frame_rmse_nm": float(np.sqrt(np.mean(np.square(errors)))),
        "leave_one_line_out_frame_max_abs_nm": float(np.max(np.abs(errors))),
    }


def wavelength(position, model, *, extrapolate=False):
    """Evaluate the air wavelength in nm at a calibrated position q."""
    q = np.asarray(position, dtype=float)
    if not np.all(np.isfinite(q)):
        raise ValueError("Position must be finite.")
    if not extrapolate and np.any((q < model["q_min"]) | (q > model["q_max"])):
        raise ValueError("Outside the calibrated range. Use --extrapolate to estimate.")
    t = (q - model["polynomial_origin"]) / model["polynomial_scale"]
    value = np.polynomial.polynomial.polyval(t, model["coefficients_nm_ascending"])
    return float(value) if value.ndim == 0 else value


def pixel_position(frame_position, x, y, model):
    """Map a raw image pixel (zero-based, from top left) to position q."""
    x, y = np.asarray(x, dtype=float), np.asarray(y, dtype=float)
    if not np.all((0 <= x) & (x <= model["width_px"] - 1)) or not np.all((0 <= y) & (y <= model["height_px"] - 1)):
        raise ValueError("Pixel is outside the frame.")
    dx = model["tilt_dx_per_dy"] * (y - model["reference_y_px"])
    return frame_position + (model["right_edge_x_px"] - x + dx) / model["scale_px_per_position"]


def stitch(series, frames, model, span_px, *, bounds=None, calibration_preview=False):
    x_scale = (WIDTH - 1) / (model["width_px"] - 1)
    y_scale = (HEIGHT - 1) / (model["height_px"] - 1)
    scale = model["scale_px_per_position"] * x_scale
    right_edge = model["right_edge_x_px"] * x_scale
    reach = right_edge / scale
    low, high = bounds if bounds is not None else (min(frames), max(frames) + reach)
    q = np.linspace(high, low, span_px, dtype=np.float64)
    rows = np.arange((STRIP_END - STRIP_START) // ROW_BIN)
    y = STRIP_START + (ROW_BIN - 1) / 2 + ROW_BIN * rows
    tilt = (y / y_scale - model["reference_y_px"]) * model["tilt_dx_per_dy"] * x_scale
    merged = np.zeros((len(rows), span_px, 3), dtype=np.float64)
    weights = np.zeros(merged.shape[:2], dtype=np.float64)
    for p, (_, strip) in (frames.items() if isinstance(frames, dict) else frames):
        cols = np.flatnonzero((q >= p - 0.2) & (q <= p + reach + 0.2))
        if not cols.size:
            continue
        x = right_edge - (q[cols][None, :] - p) * scale + tilt[:, None]
        edge = np.minimum(x, WIDTH - 1 - x)
        weight = np.where(edge >= 0, np.clip(edge / 400, 0.003, 1)**2, 0.)
        if calibration_preview and series.endswith("171044") and p == 164:
            # Later views cover this line with substantially higher contrast.
            weight *= np.clip((170 - q[cols]) / 2, 0, 1)
        strip = gaussian_filter1d(strip, 1.5, axis=1)
        contrast = strip - gaussian_filter1d(strip, 75, axis=1)
        safe_x = x.clip(0, WIDTH - 1.001)
        ix = safe_x.astype(int)
        alpha = (safe_x - ix)[..., None]
        color = (1 - alpha) * contrast[rows[:, None], ix] + alpha * contrast[rows[:, None], ix+1]
        merged[:, cols] += color * weight[..., None]
        weights[:, cols] += weight
    result = merged / np.maximum(weights[..., None], 1e-10)
    rgb = (14 + 3.2 * result).clip(0, 255).astype(np.uint8)
    return q, result, Image.fromarray(rgb), weights > 0


def panorama_centers(q, strip):
    center_row = (REFERENCE_Y - STRIP_START) // ROW_BIN
    profile = gaussian_filter1d(strip[center_row-20:center_row+20].mean(axis=0).sum(axis=1), 0.45)
    centers = {}
    for index, (seed, _) in enumerate(LINES):
        near = np.flatnonzero(abs(q - seed) < 0.85)
        x = near[np.argmax(profile[near])]
        if x in (0, len(q) - 1) or profile[x] < 10:
            raise ValueError(f"Missing panorama peak near position {seed}")
        centers[index] = float(np.interp(subpixel_peak(profile, x), np.arange(len(q)), q))
    return centers


def draw_panorama(series, frames, output, model):
    left, span = 125, 3550
    q, strip, image, _ = stitch(series, frames, model, span, calibration_preview=True)
    centers = panorama_centers(q, strip)

    def x_at(position):
        return round(left + (q[0] - position) * (span - 1) / (q[0] - q[-1]))

    def font(size):
        return ImageFont.truetype("DejaVuSans.ttf", size)

    top, bottom = 175, 466
    canvas = Image.new("RGB", (left * 2 + span, 745), "#f7f8fa")
    draw = ImageDraw.Draw(canvas)
    ink, secondary, rules = "#102133", "#40556d", "#8e9caf"

    draw.text((left, 36), "Спектр неона", font=font(48), fill=ink)
    draw.text((left, 100), f"{series}  ·  {len(frames)} кадров", font=font(22), fill=secondary)
    draw.text((left + span, 56), "Позиция правого края исходного кадра", font=font(26),
              fill=ink, anchor="ra")
    canvas.paste(image.resize((span, bottom - top), Image.Resampling.BICUBIC), (left, top))
    draw.rectangle((left, top, left + span - 1, bottom), outline=rules, width=2)

    for p in frames:
        x = x_at(p)
        draw.line((x, top-14, x, top), fill=secondary, width=2)
        draw.text((x, top-22), f"{p:g}", font=font(21), fill=ink, anchor="ms")

    for index, position in centers.items():
        x = x_at(position)
        draw.line((x, bottom, x, bottom+14), fill=secondary, width=2)
        wavelength_nm = LINES[index][1]
        label = BLEND_LABEL if wavelength_nm is None else f"{wavelength_nm:.2f}".replace(".", ",")
        label_font = font(23)
        length = round(label_font.getlength(label)) + 7
        tag = Image.new("RGBA", (length, 31))
        ImageDraw.Draw(tag).text((0, 14), label, font=label_font, fill=ink, anchor="lm")
        tag = tag.rotate(270, expand=True)
        canvas.paste(tag, (x - tag.width // 2, bottom + 19), tag)

    draw.line((left, 669, left + span, 669), fill=rules, width=1)
    draw.text((left, 691), "Длины волн в воздухе, нм", font=font(25), fill=ink)
    info = (f"Калибровка по линиям Ne I  ·  "
            f"λ {model['wavelength_min_nm']:.2f}–{model['wavelength_max_nm']:.2f} нм").replace(".", ",")
    draw.text((left + span, 693), info, font=font(23), fill=secondary, anchor="ra")
    canvas.save(output / f"{series}_panorama.png")
    return centers


def load_calibration(path):
    """Read a calibration in the shared schema or normalize the application's legacy file."""
    model = json.loads(Path(path).read_text(encoding="utf-8-sig"))
    if not isinstance(model, dict) or model.get("schema_version", 1) not in (1, 2):
        raise ValueError("Unsupported calibration schema version")
    try:
        if "wavelength_poly_nm" in model:
            polynomial = model["wavelength_poly_nm"]
            width = int(model["image_width"])
            height = round(width * HEIGHT / WIDTH)
            model = {
                "schema_version": 1,
                "width_px": width,
                "height_px": height,
                "right_edge_x_px": model["x_max"],
                "reference_y_px": height // 2,
                "scale_px_per_position": model["pixels_per_tick"],
                "tilt_dx_per_dy": 0.0,
                # Legacy files specify a polynomial but no measured validity interval.
                "q_min": -np.inf,
                "q_max": np.inf,
                "polynomial_origin": 0.0,
                "polynomial_scale": 1.0,
                "coefficients_nm_ascending": [polynomial[key] for key in ("c0", "c1", "c2")],
                "focus": model.get("focus"),
            }
        for key in (
            "right_edge_x_px", "reference_y_px", "scale_px_per_position", "tilt_dx_per_dy",
            "polynomial_origin", "polynomial_scale", "q_min", "q_max",
        ):
            model[key] = float(model[key])
        model["coefficients_nm_ascending"] = [float(value) for value in model["coefficients_nm_ascending"]]
        width, height = model["width_px"], model["height_px"]
        finite_geometry = (
            "right_edge_x_px", "reference_y_px", "scale_px_per_position", "tilt_dx_per_dy",
            "polynomial_origin", "polynomial_scale",
        )
        coefficients = model["coefficients_nm_ascending"]
        if not (
            type(width) is int and type(height) is int and width > 1 and height > 1
            and all(np.isfinite(model[key]) for key in finite_geometry)
            and 0 < model["right_edge_x_px"] < width and 0 <= model["reference_y_px"] < height
            and model["scale_px_per_position"] > 0 and model["polynomial_scale"] > 0
            and model["q_min"] < model["q_max"]
            and 2 <= len(coefficients) <= 3 and np.all(np.isfinite(coefficients))
        ):
            raise ValueError("Invalid wavelength calibration")
    except (KeyError, TypeError, OverflowError) as error:
        raise ValueError("Invalid wavelength calibration") from error
    model.setdefault("focus", None)
    return model


def build(paths, output, *, focus_samples=None, panoramas=False):
    """Fit and save calibration coefficients without stitching by default."""
    paths = [Path(path) for path in paths]
    output = Path(output)
    if len({path.stem for path in paths}) != len(paths):
        raise ValueError("Calibration scans must have distinct names")
    scans = {path.stem: read_scan(path, strips=panoramas) for path in paths}
    observations, tilt = measure(scans)
    model = build_model(observations, tilt)
    model["schema_version"] = 2
    model["focus"] = fit_focus(focus_samples) if focus_samples is not None else None
    output.mkdir(parents=True, exist_ok=True)
    calibration_file = output / "calibration.json"
    content = json.dumps(model, indent=2, allow_nan=False) + "\n"
    with NamedTemporaryFile(dir=output, encoding="utf-8", mode="w", delete=False) as file:
        file.write(content)
    temporary = Path(file.name)
    try:
        temporary.replace(calibration_file)
    finally:
        temporary.unlink(missing_ok=True)
    if panoramas:
        write_neon_panoramas(scans, output, model)
    return model


def write_neon_panoramas(scans, output, model):
    centers = {series: draw_panorama(series, frames, output, model) for series, frames in scans.items()}
    with (output / "lines.csv").open("w", encoding="utf-8-sig", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(["wavelength_air_nm", "used_in_fit", *[f"position_{s}" for s in centers]])
        for j, (_, ref) in enumerate(LINES):
            writer.writerow([f"{ref:.5f}" if ref is not None else "597.46273–597.55340",
                             int(ref is not None), *[f"{series[j]:.4f}" for series in centers.values()]])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    assemble = commands.add_parser("build")
    assemble.add_argument("archives", nargs="+", type=Path, help="Neon scans as ZIPs or folders")
    assemble.add_argument("--output", type=Path, default=RESULTS)
    assemble.add_argument("--focus-samples", type=Path, help="Scan positions.json or a legacy focus CSV")
    assemble.add_argument("--panoramas", action="store_true", help="Save the optional annotated neon panoramas")
    by_position = commands.add_parser("position")
    by_position.add_argument("q", type=float)
    by_pixel = commands.add_parser("pixel")
    by_pixel.add_argument("p", type=float, help="frame position from the file name")
    by_pixel.add_argument("x", type=float, help="pixel column from the left, zero-based")
    by_pixel.add_argument("--y", type=float, default=REFERENCE_Y, help="pixel row from the top")
    by_focus = commands.add_parser("focus")
    by_focus.add_argument("p", type=float, help="scan position, in motor units")
    for query in (by_position, by_pixel, by_focus):
        query.add_argument("--extrapolate", action="store_true")
        query.add_argument("--model", type=Path, default=REFERENCE_CALIBRATION)
    args = parser.parse_args()
    try:
        if args.command == "build":
            build(args.archives, args.output, focus_samples=args.focus_samples, panoramas=args.panoramas)
            print(args.output / "calibration.json")
            return
        model = load_calibration(args.model)
        if args.command == "focus":
            value = focus_position(args.p, model, extrapolate=args.extrapolate)
            knots = model["focus"]["scan_positions"]
            suffix = " (extrapolation)" if not knots[0] <= args.p <= knots[-1] else ""
            print(f"p = {args.p:g}, focus = {value:.4f} motor units{suffix}")
            return
        q = args.q if args.command == "position" else pixel_position(args.p, args.x, args.y, model)
        value = wavelength(q, model, extrapolate=args.extrapolate)
    except (OSError, ValueError) as error:
        parser.error(str(error))
    suffix = " (extrapolation)" if not (model["q_min"] <= q <= model["q_max"]) else ""
    print(f"q = {q:.4f}, lambda = {value:.3f} nm{suffix}")


if __name__ == "__main__":
    main()
