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
    def test_initial_coarse_sweep_refines_between_grid_positions(self):
        samples, measured_best = _run(FocusSearch(0, 7400, 250), lambda position: _peak(position, 3867))
        self.assertIn(7400, samples)
        self.assertLessEqual(abs(measured_best - 3867), 4)
        self.assertIn(measured_best, samples)

    def test_hint_reduces_moves_when_focus_changes_slightly(self):
        score = lambda position: _peak(position, 3867)
        global_samples, _ = _run(FocusSearch(0, 7400, 250), score)
        local_samples, measured_best = _run(FocusSearch(0, 7400, 250, hint=3820), score)
        self.assertEqual(local_samples[0], 3820)
        self.assertNotIn(0, local_samples)
        self.assertLess(len(local_samples), len(global_samples) // 2)
        self.assertLessEqual(abs(measured_best - 3867), 4)

    def test_peak_at_local_edge_triggers_broad_search(self):
        def score(position):
            return _peak(position, 3844) + 2 * _peak(position, 6718)

        samples, measured_best = _run(FocusSearch(0, 7400, 250, hint=3600), score)
        self.assertIn(7400, samples)
        self.assertLessEqual(abs(measured_best - 6718), 4)

    def test_weak_local_frames_fall_back_without_repeating_points(self):
        def score(position):
            return None if position < 1500 else _peak(position, 1855)

        samples, measured_best = _run(FocusSearch(0, 2000, 250, hint=250), score)
        self.assertEqual(samples.count(250), 1)
        self.assertLessEqual(abs(measured_best - 1855), 4)

    def test_physical_endpoint_can_be_best_and_no_signal_is_reported(self):
        _, measured_best = _run(FocusSearch(0, 4000, 250, hint=12), lambda position: _peak(position, 0))
        self.assertEqual(measured_best, 0)
        _, measured_best = _run(FocusSearch(0, 4000, 250), lambda _position: None)
        self.assertIsNone(measured_best)
