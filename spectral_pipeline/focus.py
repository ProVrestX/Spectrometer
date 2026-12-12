"""Calibration of the focus motor against the scan motor."""

import csv
import json
from pathlib import Path

import numpy as np


def _read_focus_csv(path):
    with path.open(encoding="utf-8-sig", newline="") as file:
        reader = csv.DictReader(file)
        if not {"scan_position", "focus_position"}.issubset(reader.fieldnames or ()):
            raise ValueError("Focus CSV requires scan_position,focus_position")
        try:
            return sorted((float(row["scan_position"]), float(row["focus_position"])) for row in reader)
        except (ValueError, TypeError) as error:
            raise ValueError(f"{path}:{reader.line_num}: invalid focus sample") from error


def _read_focus_positions(path):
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
    """Fit a piecewise-linear curve from a scan manifest or a legacy focus table."""
    path = Path(samples_path)
    if path.suffix.lower() == ".json":
        samples = _read_focus_positions(path)
        if len(samples) < 2:
            return None
    else:
        samples = _read_focus_csv(path)
    if len(samples) < 2:
        raise ValueError("At least two best-focus measurements are required")
    x, y = np.asarray(samples).T
    if not np.all(np.isfinite([x, y])) or np.any(np.diff(x) <= 0):
        raise ValueError("Focus samples must be finite with unique scan positions")
    return {
        "type": "piecewise_linear",
        "scan_positions": x.tolist(),
        "focus_positions": y.tolist(),
        "slopes": (np.diff(y) / np.diff(x)).tolist(),
    }


def focus_position(scan_position, calibration, *, extrapolate=False):
    """Evaluate the focus motor setting for a scan motor position p."""
    model = calibration.get("focus")
    if model is None:
        raise ValueError("Focus is uncalibrated. Rebuild with --focus-samples.")
    x = np.asarray(scan_position, dtype=float)
    knots = model["scan_positions"]
    if not np.all(np.isfinite(x)):
        raise ValueError("Scan position must be finite")
    if not extrapolate and np.any((x < knots[0]) | (x > knots[-1])):
        raise ValueError("Outside the measured focus range. Use --extrapolate to estimate.")
    index = np.clip(np.searchsorted(knots, x, side="right") - 1, 0, len(knots) - 2)
    result = np.asarray(model["focus_positions"])[index] + (x - np.asarray(knots)[index]) * np.asarray(model["slopes"])[index]
    return float(result) if x.ndim == 0 else result
