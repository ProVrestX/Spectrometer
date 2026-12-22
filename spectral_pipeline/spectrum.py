"""Построение спектра, поиск пиков и сохранение результата в PNG и CSV.

Основные этапы (`build_spectrum`):
1. Сшивка кадров серии с учётом калибровки и формата `sum_rgb_uint16`.
2. Перевод координат в длины волн λ(q) и проверка монотонности.
3. Детекция пиков по ненормированному RGB-сигналу (`_detect_segment_peaks`) с робастной
   оценкой шума MAD и слиянием неразрешённых подпиков на широких линиях (`_merge_unresolved_peaks`).
4. Отрисовка цветной полосы спектра и графика интенсивности (`draw_spectrum`) и выгрузка CSV.
"""

import argparse
import csv
from pathlib import Path

import numpy as np
from scipy.ndimage import gaussian_filter1d, median_filter
from scipy.signal import find_peaks, peak_widths

from .calibrate import describe_scan, stitch, subpixel_peak, load_calibration, wavelength
from .frames import scan_metadata, scan_sources

DEFAULT_PROMINENCE = 18.0


# --- Поиск и группировка спектральных пиков ---


def _valley_ratio(s_rgb, a, b, chan_thresh, pad) -> float:
    """Минимальное отношение глубины провала к высоте пиков по суммарной яркости и каналам RGB."""
    n = len(s_rgb)
    lo = max(0, a - pad)
    hi = min(n, b + pad + 1)
    ratios = []
    tot = s_rgb.sum(axis=1)
    floor_tot = float(min(tot[lo : a + 1].min(), tot[b : hi].min()))
    h_tot = float(min(tot[a], tot[b])) - floor_tot
    if h_tot > 0:
        ratios.append(max(0.0, float(tot[a : b + 1].min()) - floor_tot) / h_tot)
    for c in range(3):
        col = s_rgb[:, c]
        floor_c = float(min(col[lo : a + 1].min(), col[b : hi].min()))
        hc = float(min(col[a], col[b])) - floor_c
        if hc >= chan_thresh[c]:
            ratios.append(max(0.0, float(col[a : b + 1].min()) - floor_c) / hc)
    return min(ratios) if ratios else 1.0


def _is_wing_peak(tot, fwhm_map, seg_nm, a, b, min_excess, dnm) -> bool:
    """Определяет узкую линию, сидящую на спадающем крыле более яркого пика."""
    if abs(float(seg_nm[b] - seg_nm[a])) < 0.80:
        return False
    n = len(tot)
    v = int(a + np.argmin(tot[a : b + 1]))
    min_fwhm = max(0.25, 2.5 * dnm)
    step = max(4, round(1.0 / dnm))

    def exceeds_wing(sat: int, left_idx: int, right_idx: int) -> bool:
        wing = tot[left_idx] + (sat - left_idx) / (right_idx - left_idx) * (tot[right_idx] - tot[left_idx])
        return (tot[sat] - wing) >= max(min_excess, 0.16 * wing)

    if tot[a] >= 1.35 * tot[b] and v < b:
        r = min(n - 1, b + max(b - v, step))
        return fwhm_map[b] >= min_fwhm and r > b and tot[r] < 0.68 * tot[v] and exceeds_wing(b, v, r)
    if tot[b] >= 1.35 * tot[a] and a < v:
        l = max(0, a - max(v - a, step))
        return fwhm_map[a] >= min_fwhm and l < a and tot[l] < 0.68 * tot[v] and exceeds_wing(a, l, v)
    return False


def _merge_unresolved_peaks(raw_peaks, s_rgb, score, chan_thresh, seg_nm, dnm, max_valley_ratio=0.50) -> list[float]:
    """Объединяет неразрешённые подпики широких линий в один взвешенный центр."""
    if not len(raw_peaks):
        return []
    widths = peak_widths(score, raw_peaks, rel_height=0.5)[0] * dnm
    fwhm_map = {int(p): float(w) for p, w in zip(raw_peaks, widths)}
    intensity = s_rgb.sum(axis=1)
    min_excess = float(chan_thresh.sum())
    pad = max(6, round(2.5 / dnm))
    groups = [[int(raw_peaks[0])]]
    for p in raw_peaks[1:]:
        p = int(p)
        prev = groups[-1][-1]
        if (
            _valley_ratio(s_rgb, prev, p, chan_thresh, pad) > max_valley_ratio
            and not _is_wing_peak(intensity, fwhm_map, seg_nm, prev, p, min_excess, dnm)
        ):
            groups[-1].append(p)
        else:
            groups.append([p])

    n = len(intensity)
    centers: list[float] = []
    for gi, grp in enumerate(groups):
        if len(grp) == 1:
            centers.append(subpixel_peak(score, grp[0]))
            continue
        bound_l = 0 if gi == 0 else int(groups[gi - 1][-1] + np.argmin(intensity[groups[gi - 1][-1] : grp[0] + 1]))
        bound_r = n - 1 if gi == len(groups) - 1 else int(grp[-1] + np.argmin(intensity[grp[-1] : groups[gi + 1][0] + 1]))
        half = 0.5 * float(intensity[grp[0] : grp[-1] + 1].max())
        left = grp[0]
        while left > bound_l and intensity[left] >= half:
            left -= 1
        right = grp[-1]
        while right < bound_r and intensity[right] >= half:
            right += 1
        xs = np.arange(left, right + 1, dtype=np.float64)
        w = np.maximum(intensity[left : right + 1] - half, 0.0)
        centers.append(float(np.sum(xs * w) / np.sum(w)) if w.sum() > 0 else 0.5 * (left + right))
    return centers


def _detect_segment_peaks(seg, seg_nm, *, dnm, distance, noise_wlen, peak_wlen, smooth_sigma, sqrt_div, prominence):
    """Ищет пики на одном непрерывном покрытом сегменте по ненормированному RGB-сигналу."""
    s_rgb = gaussian_filter1d(seg, smooth_sigma, axis=0) if smooth_sigma >= 0.25 and len(seg) >= 5 else seg
    if len(s_rgb) >= 9:
        # Вычитаем медианный фон и оцениваем σ шума каждого канала через робастный MAD.
        med_size = min(noise_wlen | 1, len(s_rgb) - (1 - len(s_rgb) % 2))
        bg_rgb = np.stack([median_filter(s_rgb[:, c], size=med_size) for c in range(3)], axis=1)
        res_rgb = s_rgb - bg_rgb
        mads = np.array([1.4826 * np.median(np.abs(res_rgb[:, c] - np.median(res_rgb[:, c]))) for c in range(3)], dtype=np.float64)
    else:
        mads = np.zeros(3, dtype=np.float64)
    chan_thresh = np.maximum((prominence / 6.0) * sqrt_div, 14.0 * mads)
    score = np.linalg.norm(np.maximum(s_rgb, 0.0) / chan_thresh[None, :], axis=1)
    raw_peaks, _ = find_peaks(score, prominence=1.0, distance=distance, wlen=min(peak_wlen, max(3, len(s_rgb))))
    return _merge_unresolved_peaks(raw_peaks, s_rgb, score, chan_thresh, seg_nm, dnm)


# --- Сборка спектра и экспорт ---


def build_spectrum(scan, calibration, *, samples=4096, prominence=DEFAULT_PROMINENCE, extrapolate=False):
    """Возвращает словарь с координатами, длинами волн, RGB-профилем, изображением и пиками."""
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
        # Декодируем и сшиваем по одной фактической позиции за раз, не держа всю серию в памяти.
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
    # Ищем линии на неусреднённом сигнале sum16 до нормировки к яркости одного кадра.
    dnm = abs(nm[-1] - nm[0]) / (samples - 1)
    distance = max(1, round(0.15 / dnm))
    noise_wlen = max(5, round(2.0 / dnm))
    peak_wlen = max(9, round(6.0 / dnm))
    smooth_sigma = min(0.7, 0.035 / dnm)
    sqrt_div = float(np.sqrt(frame_divisor))
    for start, stop in changes.reshape(-1, 2):
        centers_in_seg = _detect_segment_peaks(
            rgb_raw[start:stop], nm[start:stop],
            dnm=dnm, distance=distance, noise_wlen=noise_wlen,
            peak_wlen=peak_wlen, smooth_sigma=smooth_sigma,
            sqrt_div=sqrt_div, prominence=prominence,
        )
        peak_positions.extend(start + center for center in centers_in_seg)
    rgb = rgb_raw / frame_divisor
    centers = np.interp(peak_positions, np.arange(samples), q)
    return {
        "position": q, "wavelength_nm": nm, "rgb_signal": rgb, "covered": valid, "image": image,
        "frame_positions": list(relevant), "peak_positions": centers,
        "peak_wavelengths_nm": wavelength(centers, calibration, extrapolate=extrapolate),
        "extrapolated": (q < calibration["q_min"]) | (q > calibration["q_max"]),
    }


def write_spectrum_csv(path, spectrum):
    """Сохраняет таблицу спектра (позиция, длина волны, R/G/B и флаги покрытия)."""
    with Path(path).open("w", encoding="utf-8", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(["position", "wavelength_nm", "r_dn", "g_dn", "b_dn", "covered", "extrapolated"])
        for q, nm, rgb, covered, extrapolated in zip(
            spectrum["position"], spectrum["wavelength_nm"], spectrum["rgb_signal"],
            spectrum["covered"], spectrum["extrapolated"],
        ):
            writer.writerow([f"{q:.6f}", f"{nm:.6f}", *[f"{v:.5f}" if covered else "" for v in rgb],
                             int(covered), int(extrapolated)])


def _wavelength_ticks(nm, q):
    """Вычисляет позиции и подписи делений шкалы длин волн с шагом 10 нм."""
    from matplotlib.ticker import MaxNLocator

    first_tick = np.ceil(nm.min() / 10.0) * 10.0
    last_tick = np.floor(nm.max() / 10.0) * 10.0
    ticks = np.arange(first_tick, last_tick + 0.5, 10.0) if last_tick >= first_tick else np.array([])
    if len(ticks) < 2:
        ticks = MaxNLocator(nbins=8).tick_values(nm.min(), nm.max())
        ticks = ticks[(ticks >= nm.min()) & (ticks <= nm.max())]
    order = slice(None) if nm[-1] > nm[0] else slice(None, None, -1)
    tick_positions = np.interp(ticks, nm[order], q[order])
    tick_labels = [f"{v:g}".replace(".", ",") for v in ticks]
    return tick_positions, tick_labels


def draw_spectrum(path, spectrum, title="Спектр"):
    """Рисует полосу спектра, подписи найденных пиков (в 3 яруса) и график интенсивности."""
    from matplotlib.figure import Figure

    q = spectrum["position"]
    nm = spectrum["wavelength_nm"]
    fig = Figure(figsize=(19, 8.6), dpi=190, facecolor="#f7f8fa")
    axes = fig.add_axes((0.07, 0.60, 0.89, 0.27))
    axes.imshow(np.asarray(spectrum["image"]), aspect="auto",
                extent=(q[0], q[-1], 0, 1), interpolation="nearest")
    axes.set(xlim=(q[0], q[-1]), yticks=[])
    fig.text(0.07, 0.955, title, fontsize=21, color="#102133")

    tick_positions, tick_labels = _wavelength_ticks(nm, q)

    top = axes.secondary_xaxis("top")
    top.set_xlabel("Длина волны в воздухе, нм", labelpad=8)
    top.set_xticks(tick_positions, tick_labels, fontsize=7)

    axes.set_xticks(tick_positions)
    axes.tick_params(axis="x", bottom=False, labelbottom=False)
    last_lane = [-np.inf] * 3
    minimum_spacing = abs(q[0] - q[-1]) / 155
    for p, value in reversed(list(zip(spectrum["peak_positions"], spectrum["peak_wavelengths_nm"]))):
        lane = min(range(len(last_lane)), key=last_lane.__getitem__)
        if p - last_lane[0] >= minimum_spacing:
            lane = 0
        last_lane[lane] = p
        axes.plot([p, p], [0, -0.07], transform=axes.get_xaxis_transform(),
                  clip_on=False, linewidth=0.75, color="#51697f")
        label = f"{value:.2f}".replace(".", ",")
        axes.annotate(label, (p, -0.14 - 0.24 * lane), xycoords=axes.get_xaxis_transform(),
                      rotation=90, ha="center", va="top", fontsize=7, color="#102133")

    intensity_axes = fig.add_axes((0.07, 0.10, 0.89, 0.25), facecolor="#ffffff")
    intensity_axes.set_xlim(q[0], q[-1])
    intensity_axes.set_xticks(tick_positions, tick_labels, fontsize=7)
    intensity_axes.set_xlabel("Длина волны в воздухе, нм")
    intensity_axes.grid(True, linestyle="--", alpha=0.35, color="#8e9caf")
    covered = np.asarray(spectrum["covered"], dtype=bool)
    rgb_values = np.asarray(spectrum["rgb_signal"], dtype=np.float64)
    intensity = np.full(len(q), np.nan, dtype=np.float64)
    if np.any(covered):
        intensity[covered] = np.nanmean(rgb_values[covered], axis=1)
    ymax = float(np.nanmax(intensity)) if np.any(np.isfinite(intensity)) else 1.0
    for p in spectrum["peak_positions"]:
        intensity_axes.axvline(p, color="#51697f", linewidth=0.6, alpha=0.28)
    intensity_axes.fill_between(q, 0.0, intensity, color="#3b7ea1", alpha=0.18)
    intensity_axes.plot(q, intensity, color="#1b4965", linewidth=1.0)
    intensity_axes.set_ylim(0, max(ymax * 1.08, 1.0))
    intensity_axes.set_ylabel("Интенсивность", fontsize=9, color="#102133")
    intensity_axes.tick_params(axis="y", labelsize=8)

    fig.text(0.07, 0.02, "Подписи под спектром отмечают измеренные максимумы", fontsize=9, color="#40556d")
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
