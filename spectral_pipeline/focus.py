"""Калибровка позиции фокуса матрицы в зависимости от положения призмы.

Аппроксимирует замеры из `positions.json` (или старых таблиц CSV) полиномом
степени не выше `MAX_FOCUS_DEGREE`. При чтении также поддерживается прежний
кусочно-линейный формат модели фокуса.
"""

import csv
import json
from pathlib import Path

import numpy as np
from numpy.polynomial import Polynomial

MAX_FOCUS_DEGREE = 3


def _read_focus_csv(path):
    """Читает старую таблицу CSV с колонками `scan_position,focus_position`."""
    with path.open(encoding="utf-8-sig", newline="") as file:
        reader = csv.DictReader(file)
        if not {"scan_position", "focus_position"}.issubset(reader.fieldnames or ()):
            raise ValueError("Focus CSV requires scan_position,focus_position")
        try:
            return sorted((float(row["scan_position"]), float(row["focus_position"])) for row in reader)
        except (ValueError, TypeError) as error:
            raise ValueError(f"{path}:{reader.line_num}: invalid focus sample") from error


def _read_focus_positions(path):
    """Извлекает пары `(actual_encoder_ticks, matrix_steps)` из манифеста `positions.json`."""
    data = json.loads(path.read_text(encoding="utf-8-sig"))
    samples = {}
    try:
        if data["format_version"] != 1 or not isinstance(data["positions"], list):
            raise ValueError(f"{path}: unsupported position manifest")
        for row in data["positions"]:
            value = row.get("matrix_steps")
            if value is not None:
                position, focus = float(row["actual_encoder_ticks"]), float(value)
                if not np.isfinite(position) or not np.isfinite(focus):
                    raise ValueError(f"{path}: focus samples must be finite")
                samples[position] = focus
    except (AttributeError, KeyError, TypeError, OverflowError) as error:
        raise ValueError(f"{path}: invalid position manifest") from error
    return sorted(samples.items())


def fit_focus(samples_path):
    """Строит полиномиальную модель фокуса по одному или нескольким файлам замеров."""
    paths = [Path(samples_path)] if isinstance(samples_path, (str, Path)) else [Path(p) for p in samples_path]
    if not paths:
        return None
    merged = {}
    all_json = True
    for path in paths:
        if path.suffix.lower() == ".json":
            rows = _read_focus_positions(path)
        else:
            all_json = False
            rows = _read_focus_csv(path)
        for position, focus in rows:
            merged[position] = focus
    samples = sorted(merged.items())
    if all_json and len(samples) < 2:
        return None
    if len(samples) < 2:
        raise ValueError("At least two best-focus measurements are required")
    x, y = np.asarray(samples, dtype=float).T
    if not np.all(np.isfinite([x, y])) or np.any(np.diff(x) <= 0):
        raise ValueError("Focus samples must be finite with unique scan positions")
    degree = min(MAX_FOCUS_DEGREE, len(x) - 1)
    # Нормируем координату к [-1, 1] для численной устойчивости коэффициентов полинома.
    p_min, p_max = float(x[0]), float(x[-1])
    origin = 0.5 * (p_min + p_max)
    scale = 0.5 * (p_max - p_min)
    poly = Polynomial.fit(x, y, degree, domain=[p_min, p_max])
    residuals = poly(x) - y
    return {
        "type": "polynomial",
        "degree": int(degree),
        "p_min": p_min,
        "p_max": p_max,
        "polynomial_origin": origin,
        "polynomial_scale": scale,
        "coefficients_steps_ascending": poly.coef.tolist(),
        "sample_count": int(len(x)),
        "fit_rmse_steps": float(np.sqrt(np.mean(residuals**2))),
    }


def focus_position(scan_position, calibration, *, extrapolate=False):
    """Вычисляет целевое положение матрицы для позиции призмы `scan_position`."""
    model = calibration.get("focus")
    if model is None:
        raise ValueError("Focus is uncalibrated. Rebuild with --focus-samples.")
    x = np.asarray(scan_position, dtype=float)
    if not np.all(np.isfinite(x)):
        raise ValueError("Scan position must be finite")
    if model.get("type") == "polynomial":
        if not extrapolate and np.any((x < model["p_min"]) | (x > model["p_max"])):
            raise ValueError("Outside the measured focus range. Use --extrapolate to estimate.")
        t = (x - model["polynomial_origin"]) / model["polynomial_scale"]
        result = np.polynomial.polynomial.polyval(t, model["coefficients_steps_ascending"])
        return float(result) if x.ndim == 0 else result
    # Поддержка прежней кусочно-линейной схемы калибровки фокуса.
    knots = model["scan_positions"]
    if not extrapolate and np.any((x < knots[0]) | (x > knots[-1])):
        raise ValueError("Outside the measured focus range. Use --extrapolate to estimate.")
    index = np.clip(np.searchsorted(knots, x, side="right") - 1, 0, len(knots) - 2)
    result = np.asarray(model["focus_positions"])[index] + (x - np.asarray(knots)[index]) * np.asarray(model["slopes"])[index]
    return float(result) if x.ndim == 0 else result
