"""Produce a wavelength-labelled spectrum and numerical RGB profile from an image series."""

import argparse
import csv
from pathlib import Path

import numpy as np
from scipy.signal import find_peaks

from .calibrate import describe_scan, stitch, subpixel_peak, load_calibration, wavelength
from .frames import scan_metadata, scan_sources

DEFAULT_PROMINENCE = 18.0


def build_spectrum(scan, calibration, *, samples=4096, prominence=DEFAULT_PROMINENCE, extrapolate=False):
    """Return sample positions, wavelengths, coverage, RGB strip and measured peaks."""
    if samples < 3 or not np.isfinite(prominence) or prominence <= 0:
        raise ValueError("Use at least three samples and a positive, finite prominence")
    scan = Path(scan)
    span = calibration["right_edge_x_px"] / calibration["scale_px_per_position"]
    metadata = scan_metadata(scan)
    image_format = metadata.get("image_format")
    frame_divisor = float(metadata.get("frames_per_position") or 1) if image_format == "sum_rgb_uint16" else 1.0
    frame_divisor = max(frame_divisor, 1.0)
    with scan_sources(scan) as (groups, read):
        lower, upper = min(groups), max(groups) + span
        if not extrapolate:
            lower = max(lower, calibration["q_min"])
            upper = min(upper, calibration["q_max"])
        relevant = {position: names for position, names in groups.items() if position < upper and position + span > lower}
        if lower >= upper or not relevant:
            raise ValueError("The scan has no coverage inside the chosen calibration range")
        # Decode and stitch one actual position at a time; large scans need not be held in memory.
        frames = describe_scan(relevant, read, profiles=False, image_format=image_format)
        q, signal, image, covered = stitch(
            scan.stem, frames, calibration, samples, bounds=(lower, upper), signal_scale=frame_divisor,
        )
    valid = covered.any(axis=0)
    counts = covered.sum(axis=0)
    rgb_raw = signal.sum(axis=0) / np.maximum(counts[:, None], 1)
    rgb_raw[~valid] = np.nan
    nm = wavelength(q, calibration, extrapolate=extrapolate)
    if not (np.all(np.diff(nm) > 0) or np.all(np.diff(nm) < 0)):
        raise ValueError("The wavelength calibration must be monotonic over the scan")
    peak_positions = []
    changes = np.flatnonzero(np.diff(np.r_[False, valid, False]))
    # Detect lines on the un-averaged sum16 signal before normalizing to per-frame DN.
    distance = max(1, round(0.15 * (samples - 1) / abs(nm[-1] - nm[0])))
    for start, stop in changes.reshape(-1, 2):
        profile = rgb_raw[start:stop].sum(axis=1)
        peaks, _ = find_peaks(profile, prominence=prominence, distance=distance)
        peak_positions.extend(start + subpixel_peak(profile, peak) for peak in peaks)
    rgb = rgb_raw / frame_divisor
    centers = np.interp(peak_positions, np.arange(samples), q)
    return {
        "position": q, "wavelength_nm": nm, "rgb_signal": rgb, "covered": valid, "image": image,
        "frame_positions": list(relevant), "peak_positions": centers,
        "peak_wavelengths_nm": wavelength(centers, calibration, extrapolate=extrapolate),
        "extrapolated": (q < calibration["q_min"]) | (q > calibration["q_max"]),
    }


def write_spectrum_csv(path, spectrum):
    with Path(path).open("w", encoding="utf-8", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(["position", "wavelength_nm", "r_dn", "g_dn", "b_dn", "covered", "extrapolated"])
        for q, nm, rgb, covered, extrapolated in zip(
            spectrum["position"], spectrum["wavelength_nm"], spectrum["rgb_signal"],
            spectrum["covered"], spectrum["extrapolated"],
        ):
            writer.writerow([f"{q:.6f}", f"{nm:.6f}", *[f"{v:.5f}" if covered else "" for v in rgb],
                             int(covered), int(extrapolated)])


def draw_spectrum(path, spectrum, title="Спектр"):
    from matplotlib.figure import Figure
    from matplotlib.ticker import MaxNLocator

    q = spectrum["position"]
    nm = spectrum["wavelength_nm"]
    fig = Figure(figsize=(19, 5), dpi=190, facecolor="#f7f8fa")
    axes = fig.add_axes((0.07, 0.37, 0.89, 0.45))
    axes.imshow(np.asarray(spectrum["image"]), aspect="auto",
                extent=(q[0], q[-1], 0, 1), interpolation="nearest")
    axes.set(xlim=(q[0], q[-1]), yticks=[])
    fig.text(0.07, 0.94, title, fontsize=21, color="#102133")

    top = axes.secondary_xaxis("top")
    top.set_xlabel("Позиции правых краёв кадров", labelpad=8)
    positions = [p for p in spectrum["frame_positions"] if q[-1] <= p <= q[0]]
    labels = []
    for position in positions:
        if not labels or position - labels[-1] >= abs(q[0] - q[-1]) / 48:
            labels.append(position)
    top.set_xticks(labels, [f"{p:g}" for p in labels], fontsize=7)
    top.set_xticks([p for p in positions if p not in labels], minor=True)

    def format_nm(value):
        return f"{value:g}".replace(".", ",")

    ticks = MaxNLocator(nbins=12).tick_values(nm.min(), nm.max())
    ticks = ticks[(ticks >= nm.min()) & (ticks <= nm.max())]
    order = slice(None) if nm[-1] > nm[0] else slice(None, None, -1)
    axes.set_xticks(np.interp(ticks, nm[order], q[order]), [format_nm(v) for v in ticks], fontsize=8)
    axes.set_xlabel("Длина волны в воздухе, нм")
    last_lane = [-np.inf] * 4
    minimum_spacing = abs(q[0] - q[-1]) / 155
    for p, value in reversed(list(zip(spectrum["peak_positions"], spectrum["peak_wavelengths_nm"]))):
        lane = min(range(len(last_lane)), key=last_lane.__getitem__)
        if p - last_lane[0] >= minimum_spacing:
            lane = 0
        last_lane[lane] = p
        axes.plot([p, p], [0, -0.07], transform=axes.get_xaxis_transform(),
                  clip_on=False, linewidth=0.75, color="#51697f")
        label = f"{value:.2f}".replace(".", ",")
        axes.annotate(label, (p, -0.24 - 0.12 * lane), xycoords=axes.get_xaxis_transform(),
                      rotation=90, ha="center", va="top", fontsize=7, color="#102133")
    for start, stop in np.flatnonzero(np.diff(np.r_[False, spectrum["extrapolated"], False])).reshape(-1, 2):
        axes.axvspan(q[start], q[stop-1], alpha=0.2, color="#fab65a")
    note = "Подписи под шкалой отмечают измеренные максимумы"
    if np.any(spectrum["extrapolated"]):
        note += "   ·   Выделены участки экстраполяции"
    fig.text(0.07, 0.03, note, fontsize=9, color="#40556d")
    fig.savefig(path)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scan", type=Path, help="ZIP or folder of frames named after their right-edge positions")
    parser.add_argument("--calibration", type=Path, required=True)
    parser.add_argument("--output", type=Path, default=Path("spectrum.png"))
    parser.add_argument("--prominence", type=float, default=DEFAULT_PROMINENCE)
    parser.add_argument("--samples", type=int, default=4096)
    parser.add_argument("--extrapolate", action="store_true")
    args = parser.parse_args()
    if args.output.suffix.lower() != ".png":
        parser.error("--output must be a PNG path")
    try:
        spectrum = build_spectrum(args.scan, load_calibration(args.calibration), samples=args.samples,
                                  prominence=args.prominence, extrapolate=args.extrapolate)
        args.output.parent.mkdir(parents=True, exist_ok=True)
        draw_spectrum(args.output, spectrum)
        table = args.output.with_suffix(".csv")
        write_spectrum_csv(table, spectrum)
    except (OSError, ValueError) as error:
        parser.error(str(error))
    print(f"{args.output}, {table} ({len(spectrum['peak_positions'])} peaks)")


if __name__ == "__main__":
    main()
