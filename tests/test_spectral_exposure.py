import unittest
from unittest.mock import patch

import numpy as np
from PySide6.QtGui import QImage
from PySide6.QtWidgets import QApplication

from camera import CameraController
from spectral_exposure import stripe_level


def line_image(level):
    pixels = np.zeros((180, 640, 3), dtype=np.uint8)
    pixels[:, 537:539, 2] = level
    pixels[89, 15, 0] = 255
    return QImage(pixels.tobytes(), 640, 180, 1920, QImage.Format.Format_RGB888).copy()


class SpectralExposureTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication(["test_exposure", "-platform", "offscreen"])

    def test_reads_narrow_colored_line_and_ignores_isolated_hot_pixel(self):
        self.assertEqual(stripe_level(line_image(37)), 37)
        self.assertEqual(stripe_level(line_image(0)), 0)

    def test_selects_exposure_for_bright_and_weak_lines_and_freezes_it_for_capture(self):
        camera = CameraController()
        self.addCleanup(camera.close)
        camera.pause_spectral_exposure(True)
        camera.set_spectral_exposure_enabled(True)
        camera._video_enabled = True
        applied = []

        def set_camera(milliseconds):
            applied.append(milliseconds)
            return milliseconds

        def adjust(brightness_per_ms):
            settled = []
            self.assertTrue(camera.prepare_spectral_exposure(lambda: settled.append(camera.exposure_ms)))
            for _ in range(40):
                exposure = camera.exposure_ms or 8
                level = min(255, round(exposure * brightness_per_ms))
                camera._meter_spectral_exposure(line_image(level))
                if settled:
                    break
            self.assertTrue(settled)
            return settled[0]

        with patch.object(camera, "_set_hardware_exposure", side_effect=set_camera):
            self.assertEqual(adjust(1), 32.0)
            bright = adjust(60)
            self.assertGreaterEqual(bright, 110 / 60)
            self.assertLessEqual(bright, 232 / 60)
            before_capture = applied.copy()
            for _ in range(10):
                camera._meter_spectral_exposure(line_image(5))
            self.assertEqual(applied, before_capture)
