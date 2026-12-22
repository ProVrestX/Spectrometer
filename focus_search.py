"""Поиск позиции матрицы с максимальной резкостью (грубый и уточняющие проходы)."""

import math


FINE_STEP = 50
COARSE_DROP_FRACTION = 0.5   # Доля от пика резкости, после которой грубый проход завершается
COARSE_MISSES_LIMIT = 3      # Число пустых точек подряд для раннего останова грубого прохода


class FocusSearch:
    """Генератор позиций матрицы для поиска максимума резкости методом сужающихся сеток."""

    def __init__(
        self, minimum: int, maximum: int, coarse_step: int, *,
        refinements=(FINE_STEP,), descending=False, stop_coarse_early=False, stop_on_misses=True,
    ):
        if minimum > maximum or coarse_step < 1:
            raise ValueError("Invalid focus interval or step")
        self._minimum = minimum
        self._maximum = maximum
        self._step = coarse_step
        self._refinements = iter(refinements)
        self._coarse_misses = 0 if stop_coarse_early else None
        self._stop_on_misses = stop_on_misses
        if descending:
            self._positions = iter([*range(maximum, minimum, -coarse_step), minimum])
        else:
            self._positions = iter([*range(minimum, maximum, coarse_step), maximum])
        self._pending: int | None = None
        self._scores: dict[int, float | None] = {}

    @property
    def best_position(self) -> int | None:
        """Позиция матрицы с наибольшей измеренной резкостью (или None, если сигнала нет)."""
        measured = ((score, position) for position, score in self._scores.items() if score is not None)
        return max(measured, key=lambda sample: sample[0], default=(None, None))[1]

    def next_position(self) -> int | None:
        """Возвращает следующую непроверенную позицию или переключается на более мелкий шаг."""
        if self._pending is not None:
            return self._pending
        for position in self._positions:
            if position not in self._scores:
                self._pending = position
                return position

        # Грубый проход завершён: уточняем в окне ±предыдущий шаг вокруг лучшей точки.
        self._coarse_misses = None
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
        """Сохраняет оценку резкости и при необходимости досрочно завершает грубый проход."""
        if self._pending is None or self._pending != position:
            raise ValueError("Focus score does not match the requested position")
        if score is not None and (not math.isfinite(score) or score < 0):
            score = None
        if self._coarse_misses is not None:
            if score == 0:
                score = None
            self._coarse_misses = self._coarse_misses + 1 if score is None else 0
            peak = max((value for value in self._scores.values() if value is not None), default=0.0)
            dropped = peak > 0 and (score or 0.0) <= COARSE_DROP_FRACTION * peak
            if dropped or (self._stop_on_misses and self._coarse_misses >= COARSE_MISSES_LIMIT):
                self._positions = iter(())
        self._scores[position] = score
        self._pending = None
