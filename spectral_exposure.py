"""Meter exposure from the spectral lines crossing the center of the image."""

import numpy as np
from PySide6.QtGui import QImage


START_EXPOSURE_MS = 8.0
MIN_EXPOSURE_MS = 0.5
MAX_EXPOSURE_MS = 32.0
EXPOSURE_TIMEOUT_MS = 12_000
TARGET_LEVEL = 180.0
LEVEL_RANGE = (110.0, 232.0)


def stripe_level(image: QImage) -> float | None:
    if image.isNull():
        return None
    width, height = image.width(), image.height()
    rows = min(height, max(3, height // 60))
    strip = image.copy(0, (height - rows) // 2, width, rows).convertToFormat(QImage.Format.Format_RGB888)
    if strip.isNull():
        return None
    pixels = np.ndarray(
        (rows, width, 3), dtype=np.uint8, buffer=strip.constBits(),
        strides=(strip.bytesPerLine(), 3, 1),
    )
    # A line covers neighboring rows. Their median rejects isolated hot pixels.
    return float(np.median(pixels, axis=0).max())


def next_exposure_ms(current: float, level: float) -> float | None:
    low, high = LEVEL_RANGE
    if low <= level <= high:
        return None
    # Allow a small readback tolerance at the bounds for hardware shutter steps.
    if (level < low and current >= 0.97 * MAX_EXPOSURE_MS) or (
        level > high and current <= 1.03 * MIN_EXPOSURE_MS
    ):
        return None
    ratio = 0.5 if level >= 245 else min(2.5, max(0.5, TARGET_LEVEL / max(level, 1.0)))
    target = round(min(MAX_EXPOSURE_MS, max(MIN_EXPOSURE_MS, current * ratio)), 1)
    if (level < low and target <= current) or (level > high and target >= current):
        return None
    return target
