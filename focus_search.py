"""Incremental search for a measured maximum of the sharpness curve."""

from bisect import bisect_left
from collections import deque
import math


_FINE_TOLERANCE = 4
_MAX_FINE_POINTS = 24
_LOCAL_MIN_RELATIVE_CONTRAST = 0.02


class FocusSearch:
    """Search near the previous focus first, then refine around the best tested point."""

    def __init__(self, minimum: int, maximum: int, coarse_step: int, hint: int | None = None):
        if minimum > maximum or coarse_step < 1:
            raise ValueError("Invalid focus interval or step")
        self._minimum = minimum
        self._maximum = maximum
        self._coarse_step = coarse_step
        self._hint = min(maximum, max(minimum, hint)) if hint is not None else None
        self._scores: dict[int, float | None] = {}
        self._pending: int | None = None
        self._fine_points = 0
        self._stage = "coarse" if self._hint is None else "local"
        if self._hint is None:
            self._queue = self._coarse_positions()
        else:
            radius = max(1, coarse_step // 2)
            self._queue = deque(dict.fromkeys((
                self._hint, max(minimum, self._hint - radius), min(maximum, self._hint + radius),
            )))

    @property
    def best_position(self) -> int | None:
        reference = self._minimum if self._hint is None else self._hint
        valid = (
            (score, -abs(position - reference), position)
            for position, score in self._scores.items() if score is not None
        )
        return max(valid, default=(None, 0, None))[2]

    def next_position(self) -> int | None:
        """Return the next motor position, or None when the search is complete."""
        if self._pending is not None:
            return self._pending
        while self._queue:
            position = self._queue.popleft()
            if position not in self._scores:
                self._pending = position
                return position

        if self._stage == "local" and not self._has_local_peak():
            self._stage = "coarse"
            self._queue = self._coarse_positions()
            return self.next_position()

        self._stage = "fine"
        if self._fine_points < _MAX_FINE_POINTS:
            self._pending = self._midpoint_near_best()
            if self._pending is not None:
                self._fine_points += 1
        return self._pending

    def record(self, position: int, score: float | None) -> None:
        """Record a measured score or mark the position as having no usable frame."""
        if self._pending is None or self._pending != position:
            raise ValueError("Focus score does not match the requested position")
        if score is not None and (not math.isfinite(score) or score < 0):
            score = None
        self._scores[position] = score
        self._pending = None

    def _coarse_positions(self):
        positions = deque(range(self._minimum, self._maximum, self._coarse_step))
        positions.append(self._maximum)
        return positions

    def _has_local_peak(self) -> bool:
        best = self.best_position
        scores = [score for score in self._scores.values() if score is not None]
        if best is None or len(scores) != len(self._scores) or len(scores) < 2:
            return False
        if best == min(self._scores) and best > self._minimum:
            return False
        if best == max(self._scores) and best < self._maximum:
            return False
        return max(scores) - min(scores) > max(scores) * _LOCAL_MIN_RELATIVE_CONTRAST

    def _midpoint_near_best(self) -> int | None:
        best = self.best_position
        if best is None:
            return None
        measured = sorted(self._scores)
        index = bisect_left(measured, best)
        neighbors = measured[max(0, index - 1):index] + measured[index + 1:index + 2]
        neighbor = max(neighbors, key=lambda position: abs(position - best), default=best)
        return (best + neighbor) // 2 if abs(neighbor - best) > _FINE_TOLERANCE else None
