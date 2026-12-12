import csv
import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import numpy as np
from PySide6.QtCore import QEventLoop, QTimer
from PySide6.QtGui import QImage
from PySide6.QtWidgets import QApplication

from main_window import CALIBRATION_FILE, MainWindow
from spectral_pipeline.calibrate import LINES, WIDTH, build, load_calibration, pixel_position, wavelength
from spectral_pipeline.focus import focus_position
from spectral_pipeline.frames import read_rgb, scan_sources
from sum_photos import _write_png_rgb16


class SpectrumPipelineTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.qt = QApplication.instance() or QApplication([])

    def test_reference_calibration_matches_control_value(self):
        model = load_calibration(CALIBRATION_FILE)
        q = pixel_position(280, 1089, 720, model)
        self.assertAlmostEqual(wavelength(q, model), 640.329, places=3)

    def test_build_saves_wavelength_and_focus_models_together(self):
        scale = 124.5
        observations = np.array([
            (index, position, WIDTH - 1 - (seed - position) * scale)
            for index, (seed, reference) in enumerate(LINES)
            if reference is not None
            for position in (seed - 7, seed - 11, seed - 15)
        ])
        with TemporaryDirectory() as folder:
            path = Path(folder)
            focus_csv = path / "focus.csv"
            focus_csv.write_text("scan_position,focus_position\n180,1000\n320,1140\n", encoding="utf-8")
            with patch("spectral_pipeline.calibrate.read_scan", return_value={}), patch(
                "spectral_pipeline.calibrate.measure", return_value=(observations, 0.02)
            ):
                build([path / "neon.zip"], path / "model", focus_samples=focus_csv)
            saved = load_calibration(path / "model" / "calibration.json")
            self.assertAlmostEqual(saved["scale_px_per_position"], scale)
            self.assertAlmostEqual(focus_position(250, saved), 1070)

    def test_scan_shows_labelled_spectrum_and_preserves_input_precision(self):
        with TemporaryDirectory() as folder:
            path = Path(folder)
            width, height = 1280, 720
            pixels = np.full((height, width, 3), 101, dtype=">u2")
            pixels[:, 300:308, 0] = 60502
            pixels[:, 740:750, 1] = 26400
            for name in ("1.png", "2.png"):
                _write_png_rgb16(path / name, width, height, pixels.tobytes())
            positions = [
                {"file": "1.png", "target_encoder_ticks": 202, "actual_encoder_ticks": 203},
                {"file": "2.png", "target_encoder_ticks": 217, "actual_encoder_ticks": 216},
            ]
            (path / "positions.json").write_text(json.dumps({"format_version": 1, "positions": positions}), encoding="utf-8")
            with scan_sources(path) as (groups, read):
                self.assertEqual(list(groups), [203, 216])
                plain = read_rgb("1.png", read("1.png"))
                self.assertAlmostEqual(float(plain[0, 0, 0]), 101 / 257, places=5)

            window = MainWindow()
            self.addCleanup(window.close)
            window.show()
            ready = []
            loop = QEventLoop()
            window.spectrum_view.result_ready.connect(ready.append)
            window.spectrum_view.busy_changed.connect(lambda busy: loop.quit() if not busy else None)
            timeout = QTimer()
            timeout.setSingleShot(True)
            timeout.timeout.connect(loop.quit)
            with patch("spectrum_view.QDesktopServices.openUrl", return_value=True) as open_folder:
                window.calibration.spectrum_saved.emit(path)
                self.assertEqual(window.bottom_tabs.tabText(0), "Обмен с платой")
                self.assertEqual(window.bottom_tabs.tabText(1), "Спектр")
                self.assertIs(window.bottom_tabs.currentWidget(), window.spectrum_view)
                self.assertTrue(window.ports.isVisible())
                self.assertIs(window.file_settings.menu(), window.spectrum_view.file_menu)
                timeout.start(20000)
                loop.exec()
                timeout.stop()
                open_folder.assert_called_once()
                folder_url = open_folder.call_args.args[0]
                self.assertEqual(Path(folder_url.toLocalFile()), path / "spectrum_result")
            self.assertTrue(ready, window.spectrum_view.status.text())
            image = QImage(str(ready[0]))
            self.assertFalse(image.isNull())
            with ready[0].with_suffix(".csv").open(encoding="utf-8", newline="") as table:
                data = list(csv.DictReader(table))
            self.assertTrue(any(row["covered"] == "1" for row in data))
            covered = [row for row in data if row["covered"] == "1"]
            self.assertAlmostEqual(min(float(row["b_camera_dn"]) for row in covered), 101 / 257, places=5)
            self.assertTrue(all(float(row["b_dn"]) == 0 for row in covered))
            self.assertAlmostEqual(float(data[0]["position"]), 216 + 2559 / 124.53063139313021, places=4)
            self.assertAlmostEqual(float(data[-1]["position"]), 203, places=4)
            window.close()
