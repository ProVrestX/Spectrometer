import math
import unittest

from focus_search import FocusSearch


def _run(search, score):
    seen = []
    while (position := search.next_position()) is not None:
        if position in seen:
            raise AssertionError(f"Retested position {position}")
        seen.append(position)
        search.record(position, score(position))
    return seen, search.best_position


def _peak(position, center, width=220):
    return math.exp(-((position - center) / width) ** 2)


class FocusSearchTests(unittest.TestCase):
    def test_coarse_grid_and_fixed_fine_window(self):
        samples, measured_best = _run(FocusSearch(0, 1000, 250), lambda position: _peak(position, 600))
        self.assertEqual(samples[:5], [0, 250, 500, 750, 1000])
        self.assertEqual(samples[5:], [300, 350, 400, 450, 550, 600, 650, 700])
        self.assertEqual(measured_best, 600)

    def test_fine_window_stays_within_limits(self):
        samples, measured_best = _run(FocusSearch(75, 500, 250), lambda position: _peak(position, 500))
        self.assertEqual(samples[:3], [75, 325, 500])
        self.assertEqual(samples[3:], [250, 300, 350, 400, 450])
        self.assertEqual(measured_best, 500)

    def test_no_signal_ends_after_coarse_pass(self):
        samples, measured_best = _run(FocusSearch(0, 500, 250), lambda _position: None)
        self.assertEqual(samples, [0, 250, 500])
        self.assertIsNone(measured_best)

    def test_calibration_passes_start_at_last_focus_and_refine_twice(self):
        samples, measured_best = _run(
            FocusSearch(0, 7400, 500, refinements=(100, 50), descending=True),
            lambda position: _peak(position, 6250),
        )
        coarse = list(range(7400, 0, -500)) + [0]
        self.assertEqual(samples[:len(coarse)], coarse)
        medium = [6000, 6100, 6200, 6300, 6500, 6600, 6700, 6800]
        self.assertEqual(samples[len(coarse):len(coarse) + len(medium)], medium)
        self.assertIn(6250, samples[len(coarse) + len(medium):])
        self.assertEqual(measured_best, 6250)

    def test_early_drop_refines_peak_without_scanning_to_zero(self):
        samples, measured_best = _run(
            FocusSearch(0, 7400, 500, refinements=(100, 50), descending=True, stop_coarse_early=True),
            lambda position: _peak(position, 6250),
        )
        self.assertEqual(samples[:4], [7400, 6900, 6400, 5900])
        self.assertEqual(samples[4:12], [6000, 6100, 6200, 6300, 6500, 6600, 6700, 6800])
        self.assertIn(6250, samples[12:])
        self.assertEqual(min(samples), 5900)
        self.assertEqual(measured_best, 6250)

    def test_early_stop_treats_zero_and_missing_scores_as_no_signal(self):
        scores = iter((0.0, None, 0.0))
        samples, measured_best = _run(
            FocusSearch(0, 7400, 500, refinements=(100, 50), descending=True, stop_coarse_early=True),
            lambda _position: next(scores),
        )
        self.assertEqual(samples, [7400, 6900, 6400])
        self.assertIsNone(measured_best)
