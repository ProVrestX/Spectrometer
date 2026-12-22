"""Калибровка длин волн по эталонным лампам (неон / ртуть) и сшивка панорам.

Этапы построения калибровки (`build`):
1. Чтение кадров и усреднение повторяющихся позиций энкодера (`describe_scan`).
2. Выделение пиков и сопоставление с каталогом линий NIST Ne I / Hg I (`measure`).
3. Оценка масштаба (пикс/тик) по смещению одних и тех же линий между кадрами
   и аппроксимация дисперсионной кривой λ(q) полиномом до 3-й степени (`fit_model`, `build_model`).
4. Опциональное построение модели фокуса и сохранение `calibration.json`.
"""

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
from .frames import read_rgb, scan_metadata, scan_sources

WIDTH, HEIGHT = 2560, 1440
REFERENCE_Y = 720
REFERENCE_CALIBRATION = Path(__file__).with_name("reference_calibration.json")
RESULTS = Path("results")
NIST = "https://physics.nist.gov/PhysRefData/Handbook/Tables/neontable2.htm"
NIST_MERCURY = "https://physics.nist.gov/PhysRefData/Handbook/Tables/mercurytable2.htm"

# Приблизительные позиции задают область поиска пиков; эталонные длины волн приведены для воздуха.
# Неразрешённый дублет 597.46–597.55 нм не имеет одной эталонной длины волны (помечен None).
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
NEON_LINES = LINES
# Опорные линии Hg I в видимом и ближнем УФ диапазоне (длины волн в воздухе, нм) и примерные позиции в тиках.
MERCURY_LINES = [
    (193.8, 708.1900),
    (218.7, 690.7460),
    (314.4, 623.4370),
    (326.5, 614.9500),
    (378.6, 579.0670),
    (381.6, 576.9610),
    (425.2, 546.0750),
    (501.7, 491.6068),
    (579.6, 435.8335),
    (618.6, 407.7837),
    (622.9, 404.6565),
    (678.1, 366.3279),
    (679.3, 365.4836),
    (679.9, 365.0153),
]
MERCURY_CORE_INDICES = {4, 5, 6, 8, 10, 13}
LAMP_MODES = ("neon", "mercury", "neon+mercury")
SEED_SCALE = 124.53
SEED_OFFSET_LIMIT = 25.0
MIN_REFERENCE_LINES = 6
MIN_MERCURY_LINES = 4
WAVELENGTH_POLY_DEGREE = 3
BLEND_LABEL = "597,46–597,55"
MEASUREMENT_ROWS = [300, 600, REFERENCE_Y, 950, 1150]
STRIP_START, STRIP_END, ROW_BIN = 450, 1050, 5


# --- Чтение кадров и выделение профилей ---


def _describe_frame(name, data, *, profiles, strips, image_format=None):
    """Декодирует кадр, приводит к 2560×1440 (16:9) и строит профили строк и полосу для сшивки."""
    rgb = read_rgb(name, data, image_format=image_format)
    height, width = rgb.shape[:2]
    if (width, height) != (WIDTH, HEIGHT):
        if width < 2 or height < 2 or width * HEIGHT != height * WIDTH:
            raise ValueError(f"{name}: expected a 16:9 frame with the calibrated orientation")
        # Приводим кадр к калибровочному размеру линейной интерполяцией с выровненными краями.
        rgb = zoom(rgb, (HEIGHT / height, WIDTH / width, 1), order=1)
    row_profiles = np.stack([rgb[y-12:y+13].mean(axis=0) for y in MEASUREMENT_ROWS]) if profiles else None
    strip = rgb[STRIP_START:STRIP_END].reshape(-1, ROW_BIN, WIDTH, 3).mean(axis=1) if strips else None
    return row_profiles, strip


def describe_scan(groups, read, *, profiles=True, strips=True, image_format=None):
    """Поочерёдно читает и усредняет кадры с одинаковой фактической позицией энкодера."""
    for position, names in groups.items():
        row_profiles, strip = _describe_frame(names[0], read(names[0]), profiles=profiles, strips=strips, image_format=image_format)
        for name in names[1:]:
            next_profile, next_strip = _describe_frame(name, read(name), profiles=profiles, strips=strips, image_format=image_format)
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
    """Читает всю серию в словарь `{позиция_правого_края: (row_profiles, strip)}`."""
    image_format = scan_metadata(path).get("image_format")
    with scan_sources(path) as (groups, read):
        return dict(describe_scan(groups, read, profiles=profiles, strips=strips, image_format=image_format))


def subpixel_peak(signal, x):
    """Уточняет положение максимума по параболе через три соседние точки."""
    left, center, right = signal[x-1:x+2]
    curvature = left - 2 * center + right
    return x + 0.5 * (left - right) / curvature if curvature < 0 else float(x)


# --- Поиск и сопоставление эталонных линий ---


def _estimate_seed_offset(q_vals):
    """Оценивает глобальный сдвиг энкодера между найденными пиками и опорными позициями неона."""
    if q_vals.size == 0:
        return 0.0
    seeds = np.array([seed for seed, _ in LINES], dtype=np.float64)
    best_score = (-1, -np.inf)
    best_dq = 0.0
    for d in np.linspace(-SEED_OFFSET_LIMIT, SEED_OFFSET_LIMIT, 1001):
        min_dist = np.abs(q_vals[:, None] - (seeds[None, :] + d)).min(axis=0)
        hits = min_dist < 0.6
        score = (int(hits.sum()), -float(min_dist[hits].sum()) if hits.any() else -np.inf)
        if score > best_score:
            best_score = score
            best_dq = float(d)
    inlier_diffs = []
    for seed in seeds:
        mask = np.abs(q_vals - (seed + best_dq)) < 0.7
        if mask.any():
            inlier_diffs.extend((q_vals[mask] - seed).tolist())
    return float(np.median(inlier_diffs)) if inlier_diffs else best_dq


def _line_catalog(lamp):
    if lamp == "neon":
        return NEON_LINES, MIN_REFERENCE_LINES, NIST
    if lamp == "mercury":
        return MERCURY_LINES, MIN_MERCURY_LINES, NIST_MERCURY
    if lamp == "neon+mercury":
        return NEON_LINES + MERCURY_LINES, MIN_REFERENCE_LINES, f"{NIST} ; {NIST_MERCURY}"
    raise ValueError(f"Unsupported calibration lamp: {lamp}")


def _extract_series_peaks(frames):
    frame_data = []
    for p, (profiles, _) in frames.items():
        signals = gaussian_filter1d(profiles.sum(axis=2), 3, axis=1)
        central = signals[2]
        peaks, props = find_peaks(central, prominence=24, distance=24)
        valid = (peaks > 40) & (peaks < WIDTH - 41)
        frame_data.append((p, signals, central, peaks[valid], props["prominences"][valid]))
    return frame_data


def _match_neon_series(series, frame_data):
    q_vals = [p + (WIDTH - 1 - x) / SEED_SCALE for p, _, _, peaks, _ in frame_data for x in peaks]
    if not q_vals:
        return [], [], set()
    delta_q = _estimate_seed_offset(np.asarray(q_vals, dtype=np.float64))
    obs = []
    slopes = []
    used_peaks = set()
    for p, signals, central, peaks, proms in frame_data:
        for index, (seed, wl) in enumerate(NEON_LINES):
            expected = WIDTH - 1 - (seed + delta_q - p) * SEED_SCALE
            candidates = np.flatnonzero(np.abs(peaks - expected) < 110)
            if not candidates.size:
                continue
            candidate = candidates[np.argmax(proms[candidates])]
            x = int(peaks[candidate])
            # Первый кадр этой серии содержит раздвоенное искажённое изображение линии 724.52 нм.
            if series.endswith("171044") and p == 164 and index == 0:
                continue
            obs.append((index, p, subpixel_peak(central, x)))
            used_peaks.add((p, x))
            if wl is not None and proms[candidate] > 75:
                local_peaks = np.argmax(signals[:, x-25:x+26], axis=1) + x-25
                slopes.append(np.polyfit(MEASUREMENT_ROWS, local_peaks, 1)[0])
    return obs, slopes, used_peaks


def _cluster_peaks(frame_data, *, excluded=(), min_q=None):
    pts = []
    for frame_idx, (p, _, _, peaks, proms) in enumerate(frame_data):
        for x, prom in zip(peaks, proms):
            xi = int(x)
            if (p, xi) in excluded:
                continue
            q = p + (WIDTH - 1 - xi) / SEED_SCALE
            if min_q is not None and q < min_q:
                continue
            pts.append((q, float(prom), p, xi, frame_idx))
    pts.sort(key=lambda item: item[0])
    clusters = []
    for q, prom, p, x, frame_idx in pts:
        # Сохраняем разделение УФ-триплета 365.02 / 365.48 / 366.33 нм (~0.66 и ~1.18 тика между линиями).
        if clusters and q - clusters[-1]["qs"][-1] < 0.50:
            clusters[-1]["qs"].append(q)
            clusters[-1]["prom"] = max(clusters[-1]["prom"], prom)
            clusters[-1]["members"].append((p, x, prom, frame_idx))
        else:
            clusters.append({"qs": [q], "prom": prom, "members": [(p, x, prom, frame_idx)]})
    for cluster in clusters:
        cluster["q"] = float(np.median(cluster["qs"]))
    return clusters


def _greedy_pair_matches(q_obs, q_pred, tol):
    """Жадно сопоставляет эталонные позиции `q_pred` с ближайшими пиками `q_obs` в пределах `tol`."""
    pairs = {}
    used_obs = set()
    candidates = sorted(
        (float(abs(q_obs[k] - q_pred[r])), r, k)
        for r in range(len(q_pred)) for k in range(len(q_obs))
        if abs(q_obs[k] - q_pred[r]) < tol
    )
    for _, r, k in candidates:
        if r not in pairs and k not in used_obs:
            pairs[r] = k
            used_obs.add(k)
    return pairs


def _refine_mercury_pairs(pairs, q_obs, wls):
    """Двумя проходами подгоняет полином q(λ) и пересобирает пары с уменьшающимся допуском."""
    for refine_pass in range(2):
        r_ids = sorted(pairs)
        qs_m = np.array([q_obs[pairs[r]] for r in r_ids])
        wl_m = np.array([wls[r] for r in r_ids])
        deg = 3 if (refine_pass > 0 and len(r_ids) >= 6) else (2 if len(r_ids) >= 3 else 1)
        poly_wl = Polynomial.fit(qs_m, wl_m, deg)
        grid = np.linspace(qs_m.min(), qs_m.max(), 40)
        deriv = poly_wl.deriv()(grid)
        # Отсекаем немонотонные или физически невозможные наклоны дисперсии (нм/тик).
        if not np.all((deriv < -0.20) & (deriv > -1.8)):
            return {}
        q_refined = Polynomial.fit(wl_m, qs_m, deg)(wls)
        tol_refine = 3.5 if refine_pass == 0 else 1.2
        pairs = _greedy_pair_matches(q_obs, q_refined, tol_refine)
        if len(pairs) < MIN_MERCURY_LINES:
            return pairs
    return pairs


def _match_mercury_clusters(clusters, *, max_candidates=16):
    """Ищет лучшее соответствие кластеров пиков эталонным линиям ртути перебором пар точек."""
    top = sorted(clusters, key=lambda c: c["prom"], reverse=True)[:max_candidates]
    top.sort(key=lambda c: c["q"])
    n_obs = len(top)
    n_ref = len(MERCURY_LINES)
    if n_obs < MIN_MERCURY_LINES:
        return {}
    q_obs = np.array([c["q"] for c in top], dtype=np.float64)
    proms = np.array([c["prom"] for c in top], dtype=np.float64)
    seeds = np.array([s for s, _ in MERCURY_LINES], dtype=np.float64)
    wls = np.array([w for _, w in MERCURY_LINES], dtype=np.float64)

    best = None
    seen_initial = set()
    for ia in range(n_obs):
        for ib in range(ia + 1, n_obs):
            dq_obs = q_obs[ib] - q_obs[ia]
            if dq_obs < 20.0:
                continue
            for ri in range(n_ref):
                for rj in range(ri + 1, n_ref):
                    ds = seeds[rj] - seeds[ri]
                    if ds < 35.0:
                        continue
                    stretch = dq_obs / ds
                    if not 0.55 <= stretch <= 2.4:
                        continue
                    q_pred = q_obs[ia] + stretch * (seeds - seeds[ri])
                    tol = max(4.0, 0.09 * dq_obs)
                    pairs = _greedy_pair_matches(q_obs, q_pred, tol)
                    if len(pairs) < MIN_MERCURY_LINES:
                        continue
                    signature = tuple(sorted(pairs.items()))
                    if signature in seen_initial:
                        continue
                    seen_initial.add(signature)
                    pairs = _refine_mercury_pairs(pairs, q_obs, wls)
                    if len(pairs) < MIN_MERCURY_LINES:
                        continue
                    r_ids = sorted(pairs)
                    qs_m = np.array([q_obs[pairs[r]] for r in r_ids])
                    wl_m = np.array([wls[r] for r in r_ids])
                    poly_wl = Polynomial.fit(qs_m, wl_m, 3 if len(r_ids) >= 6 else 2)
                    rmse = float(np.sqrt(np.mean((poly_wl(qs_m) - wl_m) ** 2)))
                    if rmse > 1.5:
                        continue
                    total_prom = float(sum(proms[pairs[r]] for r in r_ids))
                    core_hits = sum(1 for r in MERCURY_CORE_INDICES if r in pairs)
                    score = (len(pairs), core_hits, round(-rmse, 3), round(total_prom, 1))
                    if best is None or score > best[0]:
                        best = (score, {r: top[k] for r, k in pairs.items()})
    return best[1] if best is not None else {}


def _collect_cluster_observations(matched, frame_data, *, line_offset=0):
    obs = []
    slopes = []
    for ref_idx, cluster in matched.items():
        by_frame = {}
        for p, x, prom, frame_idx in cluster["members"]:
            if frame_idx not in by_frame or prom > by_frame[frame_idx][2]:
                by_frame[frame_idx] = (p, x, prom)
        for frame_idx, (p, x, prom) in by_frame.items():
            _, signals, central, _, _ = frame_data[frame_idx]
            obs.append((line_offset + ref_idx, p, subpixel_peak(central, x)))
            if prom > 50:
                local_peaks = np.argmax(signals[:, x-25:x+26], axis=1) + x-25
                slopes.append(np.polyfit(MEASUREMENT_ROWS, local_peaks, 1)[0])
    return obs, slopes


def measure(scans, *, lamp="neon"):
    _line_catalog(lamp)
    observations = []
    slopes = []
    for series, frames in scans.items():
        frame_data = _extract_series_peaks(frames)
        if lamp == "neon":
            obs, ser_slopes, _ = _match_neon_series(series, frame_data)
            observations.extend(obs)
            slopes.extend(ser_slopes)
        elif lamp == "mercury":
            clusters = _cluster_peaks(frame_data)
            matched = _match_mercury_clusters(clusters)
            obs, ser_slopes = _collect_cluster_observations(matched, frame_data)
            observations.extend(obs)
            slopes.extend(ser_slopes)
        else:
            neon_obs, neon_slopes, used = _match_neon_series(series, frame_data)
            neon_ids = {row[0] for row in neon_obs if NEON_LINES[row[0]][1] is not None}
            if len(neon_ids) >= MIN_REFERENCE_LINES:
                observations.extend(neon_obs)
                slopes.extend(neon_slopes)
            else:
                used = set()
            hg_clusters = _cluster_peaks(frame_data, excluded=used, min_q=370.0)
            matched = _match_mercury_clusters(hg_clusters)
            hg_obs, hg_slopes = _collect_cluster_observations(matched, frame_data, line_offset=len(NEON_LINES))
            observations.extend(hg_obs)
            slopes.extend(hg_slopes)
    if not observations or not slopes:
        message = "The scan has no usable neon reference lines" if lamp == "neon" else "The scan has no usable reference lines"
        raise ValueError(message)
    return np.asarray(observations), float(np.median(slopes))


# --- Построение и применение модели дисперсии ---


def fit_model(observations, *, lines=LINES, domain=None):
    """Оценивает масштаб (пикс/тик) по повторным наблюдениям линий и подгоняет полином λ(q)."""
    groups = {int(j): observations[observations[:, 0] == j, 1:] for j in np.unique(observations[:, 0])}
    centered = np.concatenate([group - group.mean(axis=0) for group in groups.values()])
    p, x = centered.T
    motion = x @ p
    if motion <= 0:
        raise ValueError("Measured reference lines do not establish positive motion across frames")
    scale = (x @ x) / motion
    centers = {j: float(np.median(group[:, 0] + (WIDTH - 1 - group[:, 1]) / scale))
               for j, group in groups.items()}
    reference = np.array([lines[j][1] for j in centers])
    fit_domain = [170, 370] if domain is None and lines is LINES else domain
    degree = min(WAVELENGTH_POLY_DEGREE, max(1, len(centers) - 1))
    model = Polynomial.fit(list(centers.values()), reference, degree, domain=fit_domain)
    return scale, centers, model


def build_model(observations, tilt, *, lamp="neon"):
    """Строит словарь модели калибровки и оценивает ошибку кросс-валидацией leave-one-line-out."""
    lines, min_lines, source = _line_catalog(lamp)
    reference_ids = [j for j, (_, wl) in enumerate(lines) if wl is not None]
    calibration_frames = observations[np.isin(observations[:, 0], reference_ids)]
    present_ids = sorted(int(j) for j in np.unique(calibration_frames[:, 0]))
    if len(present_ids) < min_lines:
        label = "neon " if lamp == "neon" else ""
        raise ValueError(f"Too few {label}reference lines were found")
    if lamp == "neon":
        domain = [170.0, 370.0]
        origin, poly_scale = 270.0, 100.0
    else:
        _, centers, _ = fit_model(calibration_frames, lines=lines)
        d_low = float(np.floor(min(centers.values())))
        d_high = float(np.ceil(max(centers.values())))
        if d_high <= d_low:
            d_high = d_low + 1.0
        domain = [d_low, d_high]
        origin = 0.5 * (d_low + d_high)
        poly_scale = 0.5 * (d_high - d_low)
    scale, _, model = fit_model(calibration_frames, lines=lines, domain=domain)
    errors = []
    for index in present_ids:
        keep = calibration_frames[:, 0] != index
        try:
            test_scale, _, test_model = fit_model(calibration_frames[keep], lines=lines, domain=domain)
        except ValueError:
            continue
        p, x = calibration_frames[~keep, 1:].T
        q = p + (WIDTH - 1 - x) / test_scale
        errors.extend(test_model(q) - lines[index][1])
    q = calibration_frames[:, 1] + (WIDTH - 1 - calibration_frames[:, 2]) / scale
    residuals = model(q) - np.array([lines[int(j)][1] for j in calibration_frames[:, 0]])
    return {
        "source": source,
        "lamp": lamp,
        "width_px": WIDTH,
        "height_px": HEIGHT,
        "right_edge_x_px": WIDTH - 1,
        "reference_y_px": REFERENCE_Y,
        "scale_px_per_position": float(scale),
        "tilt_dx_per_dy": float(tilt),
        "q_min": float(np.floor(q.min() * 10) / 10),
        "q_max": float(np.ceil(q.max() * 10) / 10),
        "wavelength_min_nm": min(lines[j][1] for j in present_ids),
        "wavelength_max_nm": max(lines[j][1] for j in present_ids),
        "polynomial_origin": origin,
        "polynomial_scale": poly_scale,
        "coefficients_nm_ascending": model.coef.tolist(),
        "reference_line_count": len(present_ids),
        "peak_measurement_count": len(calibration_frames),
        "fit_rmse_nm": float(np.sqrt(np.mean(residuals**2))),
        "leave_one_line_out_frame_rmse_nm": float(np.sqrt(np.mean(np.square(errors)))) if errors else 0.0,
        "leave_one_line_out_frame_max_abs_nm": float(np.max(np.abs(errors))) if errors else 0.0,
    }


def wavelength(position, model, *, extrapolate=False):
    """Вычисляет длину волны в воздухе (нм) для калиброванной координаты `q`."""
    q = np.asarray(position, dtype=float)
    if not np.all(np.isfinite(q)):
        raise ValueError("Position must be finite.")
    if not extrapolate and np.any((q < model["q_min"]) | (q > model["q_max"])):
        raise ValueError("Outside the calibrated range. Use --extrapolate to estimate.")
    t = (q - model["polynomial_origin"]) / model["polynomial_scale"]
    value = np.polynomial.polynomial.polyval(t, model["coefficients_nm_ascending"])
    return float(value) if value.ndim == 0 else value


def pixel_position(frame_position, x, y, model):
    """Переводит пиксель исходного кадра `(x, y)` (с учётом наклона линий) в координату `q`."""
    x, y = np.asarray(x, dtype=float), np.asarray(y, dtype=float)
    if not np.all((0 <= x) & (x <= model["width_px"] - 1)) or not np.all((0 <= y) & (y <= model["height_px"] - 1)):
        raise ValueError("Pixel is outside the frame.")
    dx = model["tilt_dx_per_dy"] * (y - model["reference_y_px"])
    return frame_position + (model["right_edge_x_px"] - x + dx) / model["scale_px_per_position"]


# --- Выравнивание и сшивка кадров ---


def _frame_gradient_profile(strip, tilt):
    """Спрямляет наклон линий, суммирует каналы и возвращает сглаженный пространственный градиент."""
    x_grid = np.arange(WIDTH, dtype=np.float64)
    row_sum = strip.sum(axis=2)
    acc = np.zeros(WIDTH, dtype=np.float64)
    cnt = np.zeros(WIDTH, dtype=np.float64)
    for r_idx, t in enumerate(tilt):
        src_x = x_grid + t
        valid = (src_x >= 0) & (src_x <= WIDTH - 1.001)
        ix = src_x[valid].astype(int)
        al = src_x[valid] - ix
        acc[valid] += (1 - al) * row_sum[r_idx, ix] + al * row_sum[r_idx, ix + 1]
        cnt[valid] += 1.0
    prof = acc / np.maximum(cnt, 1.0)
    # Дифференцирование подавляет постоянную засветку и широкие ореолы.
    return np.gradient(gaussian_filter1d(prof, 3.0))


def _pair_shift_ticks(g1_full, g2_full, dx_nom, scale, shifts, max_shift_px, margin, min_amp):
    """Находит поправку смещения (в тиках) между двумя соседними кадрами по кросс-корреляции градиентов."""
    d_base = int(round(dx_nom))
    corrs = np.zeros(len(shifts), dtype=np.float64)
    max_amp = 0.0
    for k, sh in enumerate(shifts):
        d_int = d_base + int(sh)
        lo1 = max(margin, margin - d_int)
        hi1 = min(WIDTH - margin, WIDTH - margin - d_int)
        if hi1 - lo1 < 150:
            continue
        g1 = g1_full[lo1:hi1]
        g2 = g2_full[lo1 + d_int : hi1 + d_int]
        a1 = float(np.max(np.abs(g1)))
        a2 = float(np.max(np.abs(g2)))
        if a1 < min_amp or a2 < min_amp:
            continue
        max_amp = max(max_amp, min(a1, a2))
        denom = float(np.linalg.norm(g1) * np.linalg.norm(g2))
        if denom > 1e-6:
            corrs[k] = float(np.dot(g1, g2) / denom)
    best_k = int(np.argmax(corrs))
    best_corr = float(corrs[best_k])
    if not (0 < best_k < len(corrs) - 1) or max_amp < min_amp or best_corr < 0.80 or best_corr - float(np.median(corrs)) < 0.20:
        return None
    sh_sub = subpixel_peak(corrs, best_k) - max_shift_px
    return (sh_sub + (d_base - dx_nom)) / scale


def _estimate_frame_offsets(positions, frames_rgb, scale, tilt, *, min_amp=1.5):
    """Выравнивает перекрывающиеся кадры методом МНК по сдвигам градиентных профилей."""
    n = len(positions)
    if n < 2:
        return np.zeros(n, dtype=np.float64)
    grads = [_frame_gradient_profile(strip, tilt) for strip in frames_rgb]

    max_shift_px = min(int(round(1.35 * scale)), WIDTH // 6)
    shifts = np.arange(-max_shift_px, max_shift_px + 1)
    margin = 20
    # Слабая регуляризация привязывает общую систему координат к показаниям энкодера.
    A = np.eye(n, dtype=np.float64) * 0.005
    b = np.zeros(n, dtype=np.float64)
    for i in range(n - 1):
        dx_nom = (positions[i + 1] - positions[i]) * scale
        if dx_nom <= 0 or dx_nom >= WIDTH - 200:
            continue
        r_ticks = _pair_shift_ticks(grads[i], grads[i + 1], dx_nom, scale, shifts, max_shift_px, margin, min_amp)
        if r_ticks is None:
            continue
        A[i, i] += 1.0
        A[i + 1, i + 1] += 1.0
        A[i, i + 1] -= 1.0
        A[i + 1, i] -= 1.0
        b[i] -= r_ticks
        b[i + 1] += r_ticks
    return np.clip(np.linalg.solve(A, b), -1.5, 1.5)


def stitch(series, frames, model, span_px, *, bounds=None, calibration_preview=False, signal_scale=1.0):
    """Сшивает полосы кадров в единую панораму с коррекцией наклона, фона и весовым смешиванием краёв."""
    items = sorted((float(p), strip) for p, (_, strip) in (frames.items() if isinstance(frames, dict) else frames))
    x_scale = (WIDTH - 1) / (model["width_px"] - 1)
    y_scale = (HEIGHT - 1) / (model["height_px"] - 1)
    scale = model["scale_px_per_position"] * x_scale
    right_edge = model["right_edge_x_px"] * x_scale
    reach = right_edge / scale
    positions = np.array([p for p, _ in items], dtype=np.float64)
    low, high = bounds if bounds is not None else (float(positions[0]), float(positions[-1]) + reach)
    q = np.linspace(high, low, span_px, dtype=np.float64)
    rows = np.arange((STRIP_END - STRIP_START) // ROW_BIN)
    y = STRIP_START + (ROW_BIN - 1) / 2 + ROW_BIN * rows
    tilt = (y / y_scale - model["reference_y_px"]) * model["tilt_dx_per_dy"] * x_scale
    max_val = 255.0 * max(float(signal_scale), 1.0)
    cleaned = []
    for _, strip in items:
        smooth = gaussian_filter1d(strip, 1.5, axis=1)
        # Вычитаем медиану кадра с сохранением точки белого, чтобы засветка не инвертировала цвета ярких линий.
        baseline = np.minimum(np.percentile(smooth, 50, axis=(0, 1), keepdims=True), 0.90 * max_val)
        cleaned.append(np.maximum(smooth - baseline, 0.0) * (max_val / (max_val - baseline)))
    offsets = _estimate_frame_offsets(positions, cleaned, scale, tilt, min_amp=1.5 * float(np.sqrt(max(signal_scale, 1.0))))
    merged = np.zeros((len(rows), span_px, 3), dtype=np.float64)
    weights = np.zeros(merged.shape[:2], dtype=np.float64)
    for (p, _), frame_rgb, offset in zip(items, cleaned, offsets):
        p_aligned = p + float(offset)
        cols = np.flatnonzero((q >= p_aligned - 0.2) & (q <= p_aligned + reach + 0.2))
        if not cols.size:
            continue
        x = right_edge - (q[cols][None, :] - p_aligned) * scale + tilt[:, None]
        edge = np.minimum(x, WIDTH - 1 - x)
        weight = np.where(edge >= 0, np.clip(edge / 400, 0.003, 1)**2, 0.)
        if calibration_preview and series.endswith("171044") and p == 164:
            # Последующие кадры перекрывают эту линию с существенно более высоким контрастом.
            weight *= np.clip((170 - q[cols]) / 2, 0, 1)
        safe_x = x.clip(0, WIDTH - 1.001)
        ix = safe_x.astype(int)
        alpha = (safe_x - ix)[..., None]
        color = (1 - alpha) * frame_rgb[rows[:, None], ix] + alpha * frame_rgb[rows[:, None], ix+1]
        merged[:, cols] += color * weight[..., None]
        weights[:, cols] += weight
    result = merged / np.maximum(weights[..., None], 1e-10)
    display = result / max(float(signal_scale), 1.0)
    # Для наглядного отображения сжимаем динамический диапазон степенной гаммой 0.65.
    rgb = (255.0 * (np.clip(display, 0.0, 255.0) / 255.0) ** 0.65).clip(0, 255).astype(np.uint8)
    return q, result, Image.fromarray(rgb), weights > 0


def panorama_centers(q, strip, model=None):
    lines = _line_catalog(model.get("lamp", "neon"))[0] if model is not None else LINES
    center_row = (REFERENCE_Y - STRIP_START) // ROW_BIN
    profile = gaussian_filter1d(strip[center_row-20:center_row+20].mean(axis=0).sum(axis=1), 0.45)
    centers = {}
    if model is not None:
        nm = wavelength(q, model, extrapolate=True)
        order = slice(None) if nm[-1] > nm[0] else slice(None, None, -1)
        ref_shifts = []
        for seed, ref_nm in lines:
            if ref_nm is not None and nm.min() <= ref_nm <= nm.max():
                ref_shifts.append(float(np.interp(ref_nm, nm[order], q[order])) - seed)
        blend_shift = float(np.median(ref_shifts)) if ref_shifts else 0.0
    else:
        nm = None
        blend_shift = 0.0
    for index, (seed, ref_nm) in enumerate(lines):
        if nm is not None:
            if ref_nm is None:
                target_q = seed + blend_shift
            elif nm.min() <= ref_nm <= nm.max():
                target_q = float(np.interp(ref_nm, nm[order], q[order]))
            else:
                continue
            if not q.min() <= target_q <= q.max():
                continue
        else:
            target_q = seed
        near = np.flatnonzero(abs(q - target_q) < 0.85)
        if not near.size:
            continue
        x = near[np.argmax(profile[near])]
        if x in (0, len(q) - 1) or profile[x] < 10:
            if model is not None:
                continue
            raise ValueError(f"Missing panorama peak near position {target_q}")
        centers[index] = float(np.interp(subpixel_peak(profile, x), np.arange(len(q)), q))
    return centers


def draw_panorama(series, frames, output, model):
    left, span = 125, 3550
    q, strip, image, _ = stitch(series, frames, model, span, calibration_preview=True)
    centers = panorama_centers(q, strip, model)

    def x_at(position):
        return round(left + (q[0] - position) * (span - 1) / (q[0] - q[-1]))

    def font(size):
        return ImageFont.truetype("DejaVuSans.ttf", size)

    top, bottom = 175, 466
    canvas = Image.new("RGB", (left * 2 + span, 745), "#f7f8fa")
    draw = ImageDraw.Draw(canvas)
    ink, secondary, rules = "#102133", "#40556d", "#8e9caf"

    lamp = model.get("lamp", "neon")
    lines = _line_catalog(lamp)[0]
    titles = {"neon": ("Спектр неона", "Ne I"), "mercury": ("Спектр ртути", "Hg I"), "neon+mercury": ("Спектр неона и ртути", "Ne I + Hg I")}
    title, lamp_label = titles.get(lamp, titles["neon"])

    draw.text((left, 36), title, font=font(48), fill=ink)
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
        wavelength_nm = lines[index][1]
        label = BLEND_LABEL if wavelength_nm is None else f"{wavelength_nm:.2f}".replace(".", ",")
        label_font = font(23)
        length = round(label_font.getlength(label)) + 7
        tag = Image.new("RGBA", (length, 31))
        ImageDraw.Draw(tag).text((0, 14), label, font=label_font, fill=ink, anchor="lm")
        tag = tag.rotate(270, expand=True)
        canvas.paste(tag, (x - tag.width // 2, bottom + 19), tag)

    draw.line((left, 669, left + span, 669), fill=rules, width=1)
    draw.text((left, 691), "Длины волн в воздухе, нм", font=font(25), fill=ink)
    info = (f"Калибровка по линиям {lamp_label}  ·  "
            f"λ {model['wavelength_min_nm']:.2f}–{model['wavelength_max_nm']:.2f} нм").replace(".", ",")
    draw.text((left + span, 693), info, font=font(23), fill=secondary, anchor="ra")
    canvas.save(output / f"{series}_panorama.png")
    return centers


# --- Загрузка и сохранение calibration.json ---


def _upgrade_legacy_calibration(model):
    """Приводит старый формат файла с `wavelength_poly_nm` к общей схеме калибровки."""
    polynomial = model["wavelength_poly_nm"]
    width = int(model["image_width"])
    height = round(width * HEIGHT / WIDTH)
    return {
        "schema_version": 1,
        "width_px": width,
        "height_px": height,
        "right_edge_x_px": model["x_max"],
        "reference_y_px": height // 2,
        "scale_px_per_position": model["pixels_per_tick"],
        "tilt_dx_per_dy": 0.0,
        # Старый формат не хранит границы калиброванного интервала.
        "q_min": -np.inf,
        "q_max": np.inf,
        "polynomial_origin": 0.0,
        "polynomial_scale": 1.0,
        "coefficients_nm_ascending": [polynomial[key] for key in ("c0", "c1", "c2")],
        "focus": model.get("focus"),
    }


def load_calibration(path):
    """Читает `calibration.json` (версий 1/2) или прежний формат приложения и проверяет поля."""
    model = json.loads(Path(path).read_text(encoding="utf-8-sig"))
    if not isinstance(model, dict) or model.get("schema_version", 1) not in (1, 2):
        raise ValueError("Unsupported calibration schema version")
    try:
        if "wavelength_poly_nm" in model:
            model = _upgrade_legacy_calibration(model)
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
            and 2 <= len(coefficients) <= 5 and np.all(np.isfinite(coefficients))
        ):
            raise ValueError("Invalid wavelength calibration")
    except (KeyError, TypeError, OverflowError) as error:
        raise ValueError("Invalid wavelength calibration") from error
    model.setdefault("focus", None)
    return model


def build(paths, output, *, focus_samples=None, panoramas=False, lamp="neon"):
    """Рассчитывает модель калибровки по сериям снимков и атомарно записывает `calibration.json`."""
    paths = [Path(path) for path in paths]
    output = Path(output)
    if len({path.stem for path in paths}) != len(paths):
        raise ValueError("Calibration scans must have distinct names")
    scans = {path.stem: read_scan(path, strips=panoramas) for path in paths}
    observations, tilt = measure(scans, lamp=lamp)
    model = build_model(observations, tilt, lamp=lamp)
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
    lines = _line_catalog(model.get("lamp", "neon"))[0]
    centers = {series: draw_panorama(series, frames, output, model) for series, frames in scans.items()}
    with (output / "lines.csv").open("w", encoding="utf-8-sig", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(["wavelength_air_nm", "used_in_fit", *[f"position_{s}" for s in centers]])
        for j, (_, ref) in enumerate(lines):
            writer.writerow([f"{ref:.5f}" if ref is not None else "597.46273–597.55340",
                             int(ref is not None), *[f"{series[j]:.4f}" if j in series else "" for series in centers.values()]])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    assemble = commands.add_parser("build")
    assemble.add_argument("archives", nargs="+", type=Path, help="Calibration scans as ZIPs or folders")
    assemble.add_argument("--output", type=Path, default=RESULTS)
    assemble.add_argument("--focus-samples", nargs="+", type=Path, help="Scan positions.json or legacy focus CSV")
    assemble.add_argument("--lamp", choices=LAMP_MODES, default="neon", help="Reference lamp spectrum")
    assemble.add_argument("--panoramas", action="store_true", help="Save the optional annotated lamp panoramas")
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
            focus_input = args.focus_samples[0] if args.focus_samples and len(args.focus_samples) == 1 else args.focus_samples
            build(args.archives, args.output, focus_samples=focus_input, panoramas=args.panoramas, lamp=args.lamp)
            print(args.output / "calibration.json")
            return
        model = load_calibration(args.model)
        if args.command == "focus":
            value = focus_position(args.p, model, extrapolate=args.extrapolate)
            focus_model = model["focus"]
            if focus_model.get("type") == "polynomial":
                low, high = focus_model["p_min"], focus_model["p_max"]
            else:
                knots = focus_model["scan_positions"]
                low, high = knots[0], knots[-1]
            suffix = " (extrapolation)" if not low <= args.p <= high else ""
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
