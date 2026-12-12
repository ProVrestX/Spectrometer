"""Calibration of the focus motor against the scan motor."""

import csv
from pathlib import Path

import numpy as np


def fit_focus(samples_csv):
    """Fit a continuous piecewise-linear curve to measured best-focus motor positions."""
    with Path(samples_csv).open(encoding="utf-8-sig", newline="") as file:
        reader = csv.DictReader(file)
        if not {"scan_position", "focus_position"}.issubset(reader.fieldnames or ()):
            raise ValueError("Focus CSV requires scan_position,focus_position")
        try:
            samples = sorted((float(row["scan_position"]), float(row["focus_position"]))
                             for row in reader)
        except (ValueError, TypeError) as error:
            raise ValueError(f"{samples_csv}:{reader.line_num}: invalid focus sample") from error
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
