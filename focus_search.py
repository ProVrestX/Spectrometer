"""Search for the position with the highest measured sharpness."""

import math


FINE_STEP = 50


class FocusSearch:
    def __init__(self, minimum: int, maximum: int, coarse_step: int, *, refinements=(FINE_STEP,), descending=False):
        if minimum > maximum or coarse_step < 1:
            raise ValueError("Invalid focus interval or step")
        self._minimum = minimum
        self._maximum = maximum
        self._step = coarse_step
        self._refinements = iter(refinements)
        if descending:
            self._positions = iter([*range(maximum, minimum, -coarse_step), minimum])
        else:
            self._positions = iter([*range(minimum, maximum, coarse_step), maximum])
        self._pending: int | None = None
        self._scores: dict[int, float | None] = {}

    @property
    def best_position(self) -> int | None:
        measured = ((score, position) for position, score in self._scores.items() if score is not None)
        return max(measured, key=lambda sample: sample[0], default=(None, None))[1]

    def next_position(self) -> int | None:
        if self._pending is not None:
            return self._pending
        for position in self._positions:
            if position not in self._scores:
                self._pending = position
                return position

        best = self.best_position
        step = next(self._refinements, None)
        if step is None or best is None:
            return None

        lower = max(self._minimum, best - self._step)
        upper = min(self._maximum, best + self._step)
        self._positions = iter(range(lower, upper + 1, step))
        self._step = step
        return self.next_position()

    def record(self, position: int, score: float | None) -> None:
        if self._pending is None or self._pending != position:
            raise ValueError("Focus score does not match the requested position")
        if score is not None and (not math.isfinite(score) or score < 0):
            score = None
        self._scores[position] = score
        self._pending = None
